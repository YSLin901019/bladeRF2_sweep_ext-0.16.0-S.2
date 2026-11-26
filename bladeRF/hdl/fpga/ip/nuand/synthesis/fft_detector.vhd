-- This file is part of the bladeRF project:
--   http://www.github.com/nuand/bladeRF
--
-- Copyright (C) 2026 Nuand LLC
--
-- This program is free software; you can redistribute it and/or modify
-- it under the terms of the GNU General Public License as published by
-- the Free Software Foundation; either version 2 of the License, or
-- (at your option) any later version.
--
-- This program is distributed in the hope that it will be useful,
-- but WITHOUT ANY WARRANTY; without even the implied warranty of
-- MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
-- GNU General Public License for more details.
--
-- You should have received a copy of the GNU General Public License
-- along with this program; if not, write to the Free Software
-- Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA

-- Per-bin linear power detectors over one dwell of `frames` FFT frames.
--
-- Bins arrive in the FFT's bit-reversed order; the accumulators are indexed
-- by that arrival position, so the natural bin k lives at address
-- bitrev(k). The first frame of a dwell overwrites the accumulators, so no
-- clearing pass is needed. After the last frame the dwell is emitted as a
-- step frame (see fpga_common/include/sweep_frame.h): a six-word header,
-- the AVG plane (sum >> acc_shift) and/or the MAX plane in natural bin
-- order, and an XOR trailer, as 32-bit words packed into 16-bit I/Q samples.
--
-- Free-running mode (trig_mode = '0'): dwells follow each other back to
-- back; bins arriving while a dwell is being emitted are dropped and the
-- next dwell starts at the next frame boundary.
--
-- Step-triggered mode (trig_mode = '1'): the Nios writes step_word (bit 31
-- toggling) when a new LO is active. The detector then drops settle_frames
-- frame starts, integrates the next `frames` frames, emits them and waits
-- for the next trigger. A trigger during settle/integration abandons that
-- dwell (flag RESTARTED); a trigger during emission is honoured after the
-- emission (flag TRIG_LATE). A trigger with bit 30 set is a flush request:
-- PAD_WORDS zero words are emitted so that the frames before it leave the
-- packetized sample FIFO / USB buffers without waiting for more data.
--
-- Channel selection: chan_out tells the FFT input mux which ADC channel to
-- stream. With dual_en = '0' it follows chan_sel. With dual_en = '1' (step-
-- triggered mode) every step integrates channel 0, emits it, switches to
-- channel 1, drops DUAL_SETTLE frames (FFT pipeline flush), integrates and
-- emits a second frame flagged CHAN1. Both RX channels share the RX LO.
--
-- acc_shift is a two's complement shift of the AVG sum (negative = left
-- shift): 12-bit ADC data leaves 8 bits of headroom in the 33-bit power
-- words, which a left shift turns into dynamic range below the LSB.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

entity fft_detector is
    generic (
        LOG2N       : natural := 10;
        BIN_WIDTH   : natural := 16;
        ACC_WIDTH   : natural := 40     -- 33-bit power plus 7-bit frame count (<= 127 frames)
    );
    port (
        clock       : in  std_logic;
        reset       : in  std_logic;

        bin_re      : in  signed(BIN_WIDTH-1 downto 0);
        bin_im      : in  signed(BIN_WIDTH-1 downto 0);
        bin_sof     : in  std_logic;    -- first bin of a frame
        bin_v       : in  std_logic;
        bin_ovf     : in  std_logic := '0';  -- bin was saturated by the FFT

        frames      : in  unsigned(7 downto 0);   -- frames per dwell, >= 1
        avg_en      : in  std_logic;
        max_en      : in  std_logic;
        window_en   : in  std_logic := '0';  -- reported in the header only
        acc_shift   : in  signed(3 downto 0);

        trig_mode     : in  std_logic := '0';
        run_tag       : in  std_logic_vector(3 downto 0) := (others => '0');  -- copied into the header
        settle_frames : in  unsigned(7 downto 0) := (others => '0');
        step_word     : in  std_logic_vector(31 downto 0) := (others => '0');
        timestamp     : in  unsigned(63 downto 0) := (others => '0');

        chan_sel    : in  std_logic := '0';
        dual_en     : in  std_logic := '0';
        chan_out    : out std_logic := '0';

        out_i       : out signed(15 downto 0);
        out_q       : out signed(15 downto 0);
        out_v       : out std_logic
    );
end entity;

architecture arch of fft_detector is

    constant N : natural := 2**LOG2N;

    constant HDR_WORDS   : natural := 6;
    constant VERSION     : std_logic_vector(7 downto 0) := x"01";

    type sum_mem_t is array (0 to N-1) of unsigned(ACC_WIDTH-1 downto 0);
    type max_mem_t is array (0 to N-1) of unsigned(31 downto 0);
    signal sum_mem      : sum_mem_t;
    signal max_mem      : max_mem_t;

    type state_t is (IDLE, SETTLE, ACCUM, WAIT_DONE, EMIT_HDR, EMIT_AVG, EMIT_MAX, EMIT_TRL, EMIT_PAD);
    signal state        : state_t := ACCUM;

    -- Zero words emitted on a flush trigger so that preceding frames are
    -- pushed through the (metadata-packetized) sample FIFO and the USB
    -- buffers. Must cover two 8 KiB messages (2044 samples each).
    constant PAD_WORDS  : natural := 4096;
    signal pad_k        : unsigned(12 downto 0) := (others => '0');

    -- Frames dropped after switching the FFT input to channel 1: the frame
    -- in progress at the switch and the one in the FFT pipeline.
    constant DUAL_SETTLE : natural := 2;
    signal cur_chan     : std_logic := '0';

    -- step trigger
    signal step_tog_d   : std_logic := '0';
    signal trig_wait    : unsigned(2 downto 0) := (others => '0');
    signal trig_pulse   : std_logic := '0';
    signal step_latched : std_logic_vector(30 downto 0) := (others => '0');
    signal trig_pending : std_logic := '0';
    signal settle_count : unsigned(7 downto 0) := (others => '0');

    -- per-dwell header fields
    signal cur_step     : std_logic_vector(30 downto 0) := (others => '0');
    signal dwell_ts     : unsigned(63 downto 0) := (others => '0');
    signal dwell_ovf    : std_logic := '0';
    signal flag_restart : std_logic := '0';
    signal flag_late    : std_logic := '0';
    signal dwell_count  : unsigned(15 downto 0) := (others => '0');

    -- accumulate pipeline
    signal pos          : unsigned(LOG2N-1 downto 0) := (others => '0');
    signal frame_count  : unsigned(7 downto 0) := (others => '0');
    signal first_frame  : std_logic := '1';
    signal wait_sof     : std_logic := '1';
    signal restart_req  : std_logic := '0';

    signal p1_v         : std_logic := '0';
    signal p1_pos       : unsigned(LOG2N-1 downto 0);
    signal p1_first     : std_logic;
    signal p1_last      : std_logic;      -- last bin of the dwell
    signal p1_sq_re     : unsigned(2*BIN_WIDTH-1 downto 0);
    signal p1_sq_im     : unsigned(2*BIN_WIDTH-1 downto 0);

    signal p2_v         : std_logic := '0';
    signal p2_pos       : unsigned(LOG2N-1 downto 0);
    signal p2_first     : std_logic;
    signal p2_last      : std_logic;
    signal p2_pwr       : unsigned(32 downto 0);
    signal rd_sum       : unsigned(ACC_WIDTH-1 downto 0);
    signal rd_max       : unsigned(31 downto 0);

    -- stage 3: sum and comparison; stage 4: write back (consecutive bins
    -- use different addresses, so the delayed write cannot be read early)
    signal p3_v         : std_logic := '0';
    signal p3_last      : std_logic;
    signal p3_pos       : unsigned(LOG2N-1 downto 0);
    signal p3_sum       : unsigned(ACC_WIDTH-1 downto 0);
    signal p3_pwr       : unsigned(31 downto 0);
    signal p3_max       : unsigned(31 downto 0);
    signal p3_gt        : std_logic;

    signal wr_en        : std_logic := '0';
    signal wr_addr      : unsigned(LOG2N-1 downto 0);
    signal wr_sum       : unsigned(ACC_WIDTH-1 downto 0);
    signal wr_max       : unsigned(31 downto 0);
    signal dwell_done   : std_logic := '0';

    -- emit pipeline
    signal em_k         : unsigned(LOG2N-1 downto 0) := (others => '0');
    signal em_phase     : std_logic := '0';
    signal em_rd_sum    : unsigned(ACC_WIDTH-1 downto 0);
    signal em_rd_max    : unsigned(31 downto 0);
    signal rd_addr      : unsigned(LOG2N-1 downto 0);
    signal crc          : unsigned(31 downto 0) := (others => '0');
    -- Emission pipeline: em_pre holds the word (the AVG sum shifted left by
    -- 8 - coarse part of the shift), em_word the saturated 32-bit value.
    signal em_pre       : unsigned(ACC_WIDTH+7 downto 0) := (others => '0');
    signal em_pre_v     : std_logic := '0';
    signal em_pre_avg   : std_logic := '0';
    signal em_word      : unsigned(31 downto 0) := (others => '0');
    signal em_word_v    : std_logic := '0';
    signal trl_wait     : unsigned(1 downto 0) := (others => '0');
    -- While idle in step-triggered mode one zero word is emitted per frame
    -- of input so that the USB stream keeps completing transfers.
    signal ka_count     : unsigned(LOG2N-1 downto 0) := (others => '0');

    function bitrev(x : unsigned) return unsigned is
        variable r : unsigned(x'range);
    begin
        for i in x'range loop
            r(i) := x(x'high - i);
        end loop;
        return r;
    end function;

    -- The readout shift s (-8..7) is applied as (sum << 8) >> (s + 8) in two
    -- stages: multiples of 4 when the word is read, the remainder (with the
    -- saturation to 32 bits) in the next clock.
    function shift_coarse(x : unsigned; s : signed) return unsigned is
        variable t : unsigned(ACC_WIDTH+7 downto 0);
        variable a : natural range 0 to 15;
    begin
        a := to_integer(resize(s, 5) + 8);
        t := shift_left(resize(x, t'length), 8);
        return shift_right(t, a - (a mod 4));
    end function;

    function shift_fine_sat(x : unsigned; s : signed) return unsigned is
        variable t   : unsigned(x'length-1 downto 0);
        variable sat : unsigned(31 downto 0) := (others => '1');
        variable a   : natural range 0 to 15;
    begin
        a := to_integer(resize(s, 5) + 8);
        t := shift_right(x, a mod 4);
        if t(t'high downto 32) /= 0 then
            return sat;
        else
            return t(31 downto 0);
        end if;
    end function;

    function header_word(k        : unsigned;
                         flags    : std_logic_vector(7 downto 0);
                         tag      : std_logic_vector(3 downto 0);
                         step     : std_logic_vector(30 downto 0);
                         cfg      : std_logic_vector(15 downto 0);
                         payload  : unsigned(15 downto 0);
                         dcount   : unsigned(15 downto 0);
                         ts       : unsigned(63 downto 0)) return unsigned is
        variable w : std_logic_vector(31 downto 0);
    begin
        case to_integer(k) is
            when 0      => w := flags & VERSION & x"5A5A";
            when 1      => w := tag & step(27 downto 16) & step(15 downto 0);
            when 2      => w := std_logic_vector(to_unsigned(N, 16)) & cfg;
            when 3      => w := std_logic_vector(payload) & std_logic_vector(dcount);
            when 4      => w := std_logic_vector(ts(31 downto 0));
            when others => w := std_logic_vector(ts(63 downto 32));
        end case;
        return unsigned(w);
    end function;

begin

    -- Accumulator memories: simple dual port (one write, one read). The
    -- read port is shared because accumulation and emission never overlap.
    rd_addr <= bitrev(em_k) when (state = EMIT_AVG or state = EMIT_MAX) else p1_pos;

    mems : process(clock)
    begin
        if rising_edge(clock) then
            if wr_en = '1' then
                sum_mem(to_integer(wr_addr)) <= wr_sum;
                max_mem(to_integer(wr_addr)) <= wr_max;
            end if;
            rd_sum <= sum_mem(to_integer(rd_addr));
            rd_max <= max_mem(to_integer(rd_addr));
        end if;
    end process;

    em_rd_sum <= rd_sum;
    em_rd_max <= rd_max;
    chan_out  <= cur_chan;

    -- Step trigger: bit 31 of the (synchronized) step word toggles on every
    -- Nios write. The other bits are sampled a few clocks later so that
    -- synchronizer skew between bits cannot be observed.
    trigger : process(clock, reset)
    begin
        if reset = '1' then
            step_tog_d <= step_word(31);
            trig_wait  <= (others => '0');
            trig_pulse <= '0';
        elsif rising_edge(clock) then
            trig_pulse <= '0';
            step_tog_d <= step_word(31);
            if step_word(31) /= step_tog_d then
                trig_wait <= to_unsigned(4, trig_wait'length);
            elsif trig_wait /= 0 then
                trig_wait <= trig_wait - 1;
                if trig_wait = 1 then
                    trig_pulse   <= '1';
                    step_latched <= step_word(30 downto 0);
                end if;
            end if;
        end if;
    end process;

    -- Stage 1: squares; frame/position bookkeeping. Bins are only accepted
    -- while accumulating, and a dwell starts on a frame boundary.
    stage1 : process(clock, reset)
        variable accept : boolean;
    begin
        if reset = '1' then
            p1_v        <= '0';
            pos         <= (others => '0');
            frame_count <= (others => '0');
            first_frame <= '1';
            wait_sof    <= '1';
            dwell_ovf   <= '0';
        elsif rising_edge(clock) then
            p1_v <= '0';
            if restart_req = '1' then
                -- dwell abandoned by a new step trigger
                wait_sof    <= '1';
                frame_count <= (others => '0');
                first_frame <= '1';
            elsif bin_v = '1' and state = ACCUM then
                -- A dwell only starts on a frame boundary: after reset or
                -- an emission, bins are dropped until the next bin_sof.
                accept := true;
                if bin_sof = '1' then
                    pos      <= (others => '0');
                    wait_sof <= '0';
                    if frame_count = 0 then
                        first_frame <= '1';
                        dwell_ts    <= timestamp;
                        dwell_ovf   <= bin_ovf;
                    else
                        first_frame <= '0';
                    end if;
                elsif wait_sof = '1' then
                    accept := false;
                end if;

                if accept then
                    p1_v     <= '1';
                    p1_sq_re <= unsigned(bin_re * bin_re);
                    p1_sq_im <= unsigned(bin_im * bin_im);
                    if bin_ovf = '1' then
                        dwell_ovf <= '1';
                    end if;
                    if bin_sof = '1' then
                        p1_pos   <= (others => '0');
                        if frame_count = 0 then
                            p1_first <= '1';
                        else
                            p1_first <= '0';
                        end if;
                        p1_last  <= '0';
                    else
                        p1_pos   <= pos;
                        p1_first <= first_frame;
                        if pos = N - 1 and frame_count = frames - 1 then
                            -- Last bin of the dwell: stop accepting right
                            -- away, before the next frame's first bin
                            -- (which is two clocks behind) can be added.
                            p1_last     <= '1';
                            wait_sof    <= '1';
                            frame_count <= (others => '0');
                            first_frame <= '1';
                        else
                            p1_last <= '0';
                            if pos = N - 1 then
                                frame_count <= frame_count + 1;
                            end if;
                        end if;
                    end if;
                    if bin_sof = '1' then
                        pos <= to_unsigned(1, LOG2N);
                    else
                        pos <= pos + 1;
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- Stage 2: power, aligned with the memory read of the same bin
    stage2 : process(clock, reset)
    begin
        if reset = '1' then
            p2_v <= '0';
        elsif rising_edge(clock) then
            p2_v     <= p1_v;
            p2_pos   <= p1_pos;
            p2_first <= p1_first;
            p2_last  <= p1_last;
            p2_pwr   <= resize(p1_sq_re, 33) + resize(p1_sq_im, 33);
        end if;
    end process;

    -- Stage 3: accumulate / compare; stage 4: write back
    stage3 : process(clock, reset)
    begin
        if reset = '1' then
            p3_v <= '0';
        elsif rising_edge(clock) then
            p3_v    <= p2_v;
            p3_pos  <= p2_pos;
            p3_last <= p2_last;
            p3_pwr  <= resize(p2_pwr, 32);
            if p2_first = '1' then
                p3_sum <= resize(p2_pwr, ACC_WIDTH);
                p3_max <= (others => '0');
                p3_gt  <= '1';
            else
                p3_sum <= rd_sum + resize(p2_pwr, ACC_WIDTH);
                p3_max <= rd_max;
                if resize(p2_pwr, 32) > rd_max then
                    p3_gt <= '1';
                else
                    p3_gt <= '0';
                end if;
            end if;
        end if;
    end process;

    stage4 : process(clock, reset)
    begin
        if reset = '1' then
            wr_en      <= '0';
            dwell_done <= '0';
        elsif rising_edge(clock) then
            wr_en      <= '0';
            dwell_done <= '0';
            if p3_v = '1' then
                wr_en   <= '1';
                wr_addr <= p3_pos;
                wr_sum  <= p3_sum;
                if p3_gt = '1' then
                    wr_max <= p3_pwr;
                else
                    wr_max <= p3_max;
                end if;
                if p3_last = '1' then
                    dwell_done <= '1';
                end if;
            end if;
        end if;
    end process;

    -- Control and emission: one sample every other clock so the downstream
    -- sample path sees the same rate as the ADC stream. Each word passes
    -- through em_pre (header mux / coarse shift), em_word (fine shift and
    -- saturation) and the output stage with the running XOR, one clock
    -- each.
    control : process(clock, reset)
        variable flags   : std_logic_vector(7 downto 0);
        variable cfg     : std_logic_vector(15 downto 0);
        variable payload : unsigned(15 downto 0);
        variable start   : boolean;
    begin
        if reset = '1' then
            if trig_mode = '1' then
                state <= IDLE;
            else
                state <= ACCUM;
            end if;
            out_v        <= '0';
            em_k         <= (others => '0');
            em_phase     <= '0';
            em_pre_v     <= '0';
            em_word_v    <= '0';
            trl_wait     <= (others => '0');
            ka_count     <= (others => '0');
            dwell_count  <= (others => '0');
            trig_pending <= '0';
            restart_req  <= '0';
            flag_restart <= '0';
            flag_late    <= '0';
            cur_step     <= (others => '0');
            crc          <= (others => '0');
            cur_chan     <= chan_sel and not dual_en;
        elsif rising_edge(clock) then
            out_v       <= '0';
            restart_req <= '0';

            -- output stage
            if em_word_v = '1' then
                out_i     <= signed(em_word(15 downto 0));
                out_q     <= signed(em_word(31 downto 16));
                out_v     <= '1';
                crc       <= crc xor em_word;
                em_word_v <= '0';
            end if;
            if em_pre_v = '1' then
                if em_pre_avg = '1' then
                    em_word <= shift_fine_sat(em_pre, acc_shift);
                else
                    em_word <= em_pre(31 downto 0);
                end if;
                em_word_v <= '1';
                em_pre_v  <= '0';
            end if;

            if trig_pulse = '1' then
                trig_pending <= '1';
            end if;

            case state is
                when IDLE =>
                    -- step-triggered mode only: wait for a trigger
                    em_k     <= (others => '0');
                    em_phase <= '0';
                    cur_chan <= chan_sel and not dual_en;
                    if bin_v = '1' then
                        ka_count <= ka_count + 1;
                        if ka_count = 0 then
                            out_i <= (others => '0');   -- keepalive word
                            out_q <= (others => '0');
                            out_v <= '1';
                        end if;
                    end if;
                    start := (trig_pending = '1') or (trig_pulse = '1');
                    if trig_mode = '0' then
                        state <= ACCUM;
                    elsif start then
                        trig_pending <= '0';
                        cur_step     <= step_latched;
                        settle_count <= settle_frames;
                        pad_k        <= (others => '0');
                        if step_latched(30) = '1' then
                            state <= EMIT_PAD;      -- flush request
                        elsif settle_frames = 0 then
                            state <= ACCUM;
                        else
                            state <= SETTLE;
                        end if;
                    end if;

                when SETTLE =>
                    if trig_pulse = '1' then
                        -- new step before this one was integrated
                        trig_pending <= '0';
                        cur_step     <= step_latched;
                        settle_count <= settle_frames;
                        cur_chan     <= chan_sel and not dual_en;
                        if step_latched(30) = '1' then
                            -- flush request: abandon the dwell, pad the stream
                            pad_k <= (others => '0');
                            state <= EMIT_PAD;
                        else
                            flag_restart <= '1';
                        end if;
                    elsif bin_v = '1' and bin_sof = '1' then
                        settle_count <= settle_count - 1;
                        if settle_count = 1 then
                            state <= ACCUM;   -- bins of this frame are still dropped (wait_sof)
                        end if;
                    end if;

                when ACCUM =>
                    em_k     <= (others => '0');
                    em_phase <= '0';
                    -- Leave ACCUM as soon as the last bin is accepted so the
                    -- next frame's first bin (two clocks behind) is dropped
                    -- while the accumulate pipeline drains.
                    if p1_v = '1' and p1_last = '1' then
                        state <= WAIT_DONE;
                    elsif trig_mode = '1' and trig_pulse = '1' then
                        trig_pending <= '0';
                        restart_req  <= '1';
                        cur_step     <= step_latched;
                        settle_count <= settle_frames;
                        cur_chan     <= chan_sel and not dual_en;
                        if step_latched(30) = '1' then
                            -- flush request: abandon the dwell, pad the stream
                            pad_k <= (others => '0');
                            state <= EMIT_PAD;
                        else
                            flag_restart <= '1';
                            if settle_frames = 0 then
                                state <= ACCUM;
                            else
                                state <= SETTLE;
                            end if;
                        end if;
                    end if;

                when WAIT_DONE =>
                    em_phase <= '0';
                    em_k     <= (others => '0');
                    crc      <= (others => '0');
                    if dwell_done = '1' then
                        state <= EMIT_HDR;
                    end if;

                when EMIT_HDR =>
                    em_phase <= not em_phase;
                    if em_phase = '1' then
                        flags := '0' & cur_chan & (not trig_mode) & dwell_ovf &
                                 cur_step(29) & cur_step(28) & flag_late & flag_restart;
                        cfg   := std_logic_vector(acc_shift) & trig_mode & max_en &
                                 avg_en & window_en & std_logic_vector(frames);
                        if avg_en = '1' and max_en = '1' then
                            payload := to_unsigned(2 * N, 16);
                        elsif avg_en = '1' or max_en = '1' then
                            payload := to_unsigned(N, 16);
                        else
                            payload := (others => '0');
                        end if;
                        em_pre     <= resize(header_word(em_k(2 downto 0), flags, run_tag, cur_step,
                                                         cfg, payload, dwell_count, dwell_ts),
                                             em_pre'length);
                        em_pre_avg <= '0';
                        em_pre_v   <= '1';
                        if em_k = HDR_WORDS - 1 then
                            em_k <= (others => '0');
                            if avg_en = '1' then
                                state <= EMIT_AVG;
                            elsif max_en = '1' then
                                state <= EMIT_MAX;
                            else
                                state <= EMIT_TRL;
                            end if;
                        else
                            em_k <= em_k + 1;
                        end if;
                    end if;

                when EMIT_AVG | EMIT_MAX =>
                    -- em_phase = '0': address presented (em_rd_* valid next
                    -- cycle); em_phase = '1': register the word
                    em_phase <= not em_phase;
                    if em_phase = '1' then
                        if state = EMIT_AVG then
                            em_pre     <= shift_coarse(em_rd_sum, acc_shift);
                            em_pre_avg <= '1';
                        else
                            em_pre     <= resize(em_rd_max, em_pre'length);
                            em_pre_avg <= '0';
                        end if;
                        em_pre_v <= '1';
                        if em_k = N - 1 then
                            em_k <= (others => '0');
                            if state = EMIT_AVG and max_en = '1' then
                                state <= EMIT_MAX;
                            else
                                state <= EMIT_TRL;
                            end if;
                        else
                            em_k <= em_k + 1;
                        end if;
                    end if;

                when EMIT_TRL =>
                    -- the last word leaves the output stage in the second
                    -- clock of this state; the trailer follows two clocks later
                    trl_wait <= trl_wait + 1;
                    if trl_wait = 3 then
                        trl_wait     <= (others => '0');
                        out_i        <= signed(crc(15 downto 0));
                        out_q        <= signed(crc(31 downto 16));
                        out_v        <= '1';
                        dwell_count  <= dwell_count + 1;
                        flag_restart <= '0';
                        flag_late    <= '0';
                        em_k         <= (others => '0');
                        em_phase     <= '0';
                        if trig_mode = '1' then
                            state <= IDLE;
                            -- a trigger that arrived during emission starts
                            -- the next dwell immediately, flagged as late
                            if trig_pending = '1' or trig_pulse = '1' then
                                flag_late <= '1';
                            elsif dual_en = '1' and cur_chan = '0' then
                                -- second dwell of the step on channel 1
                                cur_chan     <= '1';
                                settle_count <= to_unsigned(DUAL_SETTLE, settle_count'length);
                                state        <= SETTLE;
                            end if;
                        else
                            state <= ACCUM;
                        end if;
                    end if;

                when EMIT_PAD =>
                    em_phase <= not em_phase;
                    if em_phase = '1' then
                        out_i <= (others => '0');
                        out_q <= (others => '0');
                        out_v <= '1';
                        if pad_k = PAD_WORDS - 1 then
                            pad_k <= (others => '0');
                            state <= IDLE;
                        else
                            pad_k <= pad_k + 1;
                        end if;
                    end if;
            end case;
        end if;
    end process;

end architecture;
