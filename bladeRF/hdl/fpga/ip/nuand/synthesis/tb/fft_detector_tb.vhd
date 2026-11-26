-- Testbench for fft_r2sdf + fft_detector: streams frames from "det_in.txt"
-- (re im per line) at one sample per two clocks with the given detector
-- configuration, and writes every emitted 32-bit word ("lo hi" per line)
-- to "det_out.txt".
--
-- In step-triggered mode (TRIG = 1) the step word is written from
-- "det_trig.txt": one "sample_index step seq flags" line per trigger, where
-- flags bit 0 = unlocked, bit 1 = late and bit 2 = flush request. The `timestamp` input counts
-- input samples. While the detector selects channel 1 (chan_out) the input
-- is the complex conjugate of the file data, so the two channels have
-- mirrored spectra. SHIFT is the two's complement readout shift.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use std.textio.all;

entity fft_detector_tb is
    generic (
        LOG2N     : natural := 10;
        FRAMES    : natural := 6;
        WINDOW    : natural := 0;
        AVG       : natural := 1;
        MAXD      : natural := 1;
        SHIFT     : integer := 3;
        TRIG      : natural := 0;
        SETTLE    : natural := 0;
        CHAN      : natural := 0;
        DUAL      : natural := 0;
        IN_FILE   : string  := "det_in.txt";
        TRIG_FILE : string  := "det_trig.txt";
        OUT_FILE  : string  := "det_out.txt"
    );
end entity;

architecture arch of fft_detector_tb is

    constant N : natural := 2**LOG2N;

    signal clock    : std_logic := '0';
    signal reset    : std_logic := '1';
    signal in_re    : signed(15 downto 0) := (others => '0');
    signal in_im    : signed(15 downto 0) := (others => '0');
    signal in_v     : std_logic := '0';
    signal in_sof   : std_logic := '0';
    signal fft_re   : signed(15 downto 0);
    signal fft_im   : signed(15 downto 0);
    signal fft_sof  : std_logic;
    signal fft_v    : std_logic;
    signal fft_ovf  : std_logic;
    signal out_i    : signed(15 downto 0);
    signal out_q    : signed(15 downto 0);
    signal out_v    : std_logic;
    signal step_word : std_logic_vector(31 downto 0) := (others => '0');
    signal ts       : unsigned(63 downto 0) := (others => '0');
    signal chan_out : std_logic;
    signal done     : boolean := false;

    function sl(x : natural) return std_logic is
    begin
        if x /= 0 then return '1'; else return '0'; end if;
    end function;

begin

    clock <= not clock after 5 ns when not done else '0';

    U_fft : entity work.fft_r2sdf
        generic map ( LOG2N => LOG2N )
        port map (
            clock     => clock,
            reset     => reset,
            in_re     => in_re,
            in_im     => in_im,
            in_v      => in_v,
            in_sof    => in_sof,
            window_en => sl(WINDOW),
            out_re    => fft_re,
            out_im    => fft_im,
            out_bin   => open,
            out_sof   => fft_sof,
            out_v     => fft_v,
            overflow  => fft_ovf
        );

    U_det : entity work.fft_detector
        generic map ( LOG2N => LOG2N )
        port map (
            clock         => clock,
            reset         => reset,
            bin_re        => fft_re,
            bin_im        => fft_im,
            bin_sof       => fft_sof,
            bin_v         => fft_v,
            bin_ovf       => fft_ovf,
            frames        => to_unsigned(FRAMES, 8),
            avg_en        => sl(AVG),
            max_en        => sl(MAXD),
            window_en     => sl(WINDOW),
            acc_shift     => to_signed(SHIFT, 4),
            trig_mode     => sl(TRIG),
            settle_frames => to_unsigned(SETTLE, 8),
            step_word     => step_word,
            timestamp     => ts,
            chan_sel      => sl(CHAN),
            dual_en       => sl(DUAL),
            chan_out      => chan_out,
            out_i         => out_i,
            out_q         => out_q,
            out_v         => out_v
        );

    stimulus : process
        file f        : text;
        file tf       : text;
        variable l    : line;
        variable r, i : integer;
        variable cnt  : natural := 0;
        variable trig_sample : integer := -1;
        variable trig_step, trig_seq, trig_flags : integer := 0;
        variable toggle : std_logic := '0';
        variable have_trig : boolean := false;

        procedure next_trigger is
        begin
            have_trig := false;
            if TRIG /= 0 and not endfile(tf) then
                readline(tf, l);
                read(l, trig_sample);
                read(l, trig_step);
                read(l, trig_seq);
                read(l, trig_flags);
                have_trig := true;
            end if;
        end procedure;

        procedure push_sample(re, im : integer) is
            variable w : std_logic_vector(31 downto 0);
        begin
            if have_trig and cnt = trig_sample then
                toggle := not toggle;
                w := (others => '0');
                w(31) := toggle;
                w(15 downto 0)  := std_logic_vector(to_unsigned(trig_step, 16));
                w(27 downto 16) := std_logic_vector(to_unsigned(trig_seq, 12));
                if (trig_flags mod 2) = 1 then w(28) := '1'; end if;
                if (trig_flags / 2) mod 2 = 1 then w(29) := '1'; end if;
                if (trig_flags / 4) mod 2 = 1 then w(30) := '1'; end if;   -- flush
                step_word <= w;
                next_trigger;
            end if;
            in_re  <= to_signed(re, 16);
            if chan_out = '1' then
                in_im <= to_signed(-im, 16);
            else
                in_im <= to_signed(im, 16);
            end if;
            in_v   <= '1';
            if (cnt mod N) = 0 then in_sof <= '1'; else in_sof <= '0'; end if;
            ts     <= to_unsigned(cnt, 64);
            cnt := cnt + 1;
            wait until rising_edge(clock);
            in_v   <= '0';
            in_sof <= '0';
            wait until rising_edge(clock);
        end procedure;
    begin
        file_open(f, IN_FILE, read_mode);
        if TRIG /= 0 then
            file_open(tf, TRIG_FILE, read_mode);
        end if;
        next_trigger;
        wait for 50 ns;
        reset <= '0';
        wait until rising_edge(clock);
        while not endfile(f) loop
            readline(f, l);
            read(l, r);
            read(l, i);
            push_sample(r, i);
        end loop;
        file_close(f);
        -- drain: zeros for several frames so the last dwell is emitted
        for k in 0 to 6*N-1 loop
            push_sample(0, 0);
        end loop;
        wait for 1 us;
        done <= true;
        wait;
    end process;

    capture : process(clock)
        file f     : text open write_mode is OUT_FILE;
        variable l : line;
    begin
        if rising_edge(clock) then
            if out_v = '1' then
                write(l, to_integer(unsigned(std_logic_vector(out_i))));
                write(l, string'(" "));
                write(l, to_integer(unsigned(std_logic_vector(out_q))));
                write(l, string'(" "));
                write(l, to_integer(ts(30 downto 0)));   -- input sample count at emission
                writeline(f, l);
            end if;
        end if;
    end process;

end architecture;
