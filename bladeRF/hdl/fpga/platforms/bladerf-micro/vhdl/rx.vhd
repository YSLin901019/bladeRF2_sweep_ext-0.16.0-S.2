-- Copyright (c) 2017 Nuand LLC
--
-- Permission is hereby granted, free of charge, to any person obtaining a copy
-- of this software and associated documentation files (the "Software"), to deal
-- in the Software without restriction, including without limitation the rights
-- to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
-- copies of the Software, and to permit persons to whom the Software is
-- furnished to do so, subject to the following conditions:
--
-- The above copyright notice and this permission notice shall be included in
-- all copies or substantial portions of the Software.
--
-- THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
-- IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
-- FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
-- AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
-- LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
-- OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
-- THE SOFTWARE.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.bladerf_p.all;
    use work.fifo_readwrite_p.all;

entity rx is
    generic (
        NUM_STREAMS          : natural := 2;
        SWEEP_ENABLE         : boolean := false  -- FFT power detector behind the FFT mux modes
    );
    port (
        rx_reset               : in    std_logic;
        rx_clock               : in    std_logic;
        rx_enable              : in    std_logic;

        meta_en                : in    std_logic := '0';
        timestamp_reset        : out   std_logic := '1';
        usb_speed              : in    std_logic;
        rx_mux_sel             : in    unsigned;
        dsp_ctrl               : in    std_logic_vector(31 downto 0) := (others => '0');
        dsp_step               : in    std_logic_vector(31 downto 0) := (others => '0');
        rx_overflow_led        : out   std_logic := '1';
        rx_timestamp           : in    unsigned(63 downto 0);

        -- Triggering
        trigger_arm            : in    std_logic;
        trigger_fire           : in    std_logic;
        trigger_master         : in    std_logic;
        trigger_line           : inout std_logic; -- this is not good, should be in/out/oe
        trigger_signal_sync_tb : out   std_logic;

        -- 8-bit mode
        eight_bit_mode_en      : in std_logic := '0';
        highly_packed_mode_en  : in std_logic := '0';

        -- Packet to host via FX3
        packet_en              : in    std_logic;
        packet_control         : in    packet_control_t;
        packet_ready           : out   std_logic;

        -- Samples to host via FX3
        sample_fifo_rclock     : in    std_logic;
        sample_fifo_raclr      : in    std_logic;
        sample_fifo_rreq       : in    std_logic;
        sample_fifo_rdata      : out   std_logic_vector(RX_FIFO_T_DEFAULT.rdata'range);
        sample_fifo_rempty     : out   std_logic;
        sample_fifo_rfull      : out   std_logic;
        sample_fifo_rused      : out   std_logic_vector(RX_FIFO_T_DEFAULT.rused'range);

        -- Mini expansion signals
        mini_exp               : in    std_logic_vector(1 downto 0);

        -- Metadata to host via FX3
        meta_fifo_rclock       : in    std_logic;
        meta_fifo_raclr        : in    std_logic;
        meta_fifo_rreq         : in    std_logic;
        meta_fifo_rdata        : out   std_logic_vector(META_FIFO_RX_T_DEFAULT.rdata'range);
        meta_fifo_rempty       : out   std_logic;
        meta_fifo_rfull        : out   std_logic;
        meta_fifo_rused        : out   std_logic_vector(META_FIFO_RX_T_DEFAULT.rused'range);

        -- Digital Loopback Interface
        loopback_fifo_wenabled : out   std_logic;
        loopback_fifo_wreset   : in    std_logic;
        loopback_fifo_wclock   : in    std_logic;
        loopback_fifo_wdata    : in    std_logic_vector(LOOPBACK_FIFO_T_DEFAULT.wdata'range);
        loopback_fifo_wreq     : in    std_logic;
        loopback_fifo_wfull    : out   std_logic;
        loopback_fifo_wused    : out   std_logic_vector(LOOPBACK_FIFO_T_DEFAULT.wused'range);

        -- RFFE Interface
        adc_controls           : in    sample_controls_t(0 to NUM_STREAMS-1) := (others => SAMPLE_CONTROL_DISABLE);
        adc_streams            : in    sample_streams_t(0 to NUM_STREAMS-1)  := (others => ZERO_SAMPLE)
    );
end entity;

architecture arch of rx is

    signal rx_packet : packet_control_t;

    -- Can be set from libbladeRF using bladerf_set_rx_mux()
    type rx_mux_mode_t is (
        RX_MUX_NORMAL,
        RX_MUX_12BIT_COUNTER,
        RX_MUX_32BIT_COUNTER,
        RX_MUX_ENTROPY,
        RX_MUX_DIGITAL_LOOPBACK,
        RX_MUX_FFT,
        RX_MUX_FFT_COUNTER
    );

    signal rx_mux_mode              : rx_mux_mode_t       := RX_MUX_NORMAL;

    signal sample_fifo              : rx_fifo_t           := RX_FIFO_T_DEFAULT;
    signal loopback_fifo            : loopback_fifo_t     := LOOPBACK_FIFO_T_DEFAULT;
    signal meta_fifo                : meta_fifo_rx_t      := META_FIFO_RX_T_DEFAULT;

    signal loopback_streams         : sample_streams_t(adc_streams'range) := (others => ZERO_SAMPLE);
    signal loopback_enabled         : std_logic           := '0';
    signal loopback_fifo_wenabled_i : std_logic           := '0';

    signal rx_gen_mode              : std_logic;
    signal rx_gen_i                 : signed(15 downto 0);
    signal rx_gen_q                 : signed(15 downto 0);
    signal rx_gen_valid             : std_logic;

    signal mux_streams              : sample_streams_t(adc_streams'range) := (others => ZERO_SAMPLE);

    -- Streaming FFT of channel 0; bins replace samples in the FFT mux modes
    signal fft_reset                : std_logic           := '1';
    signal fft_in                   : sample_stream_t     := ZERO_SAMPLE;
    signal fft_in_sof               : std_logic           := '0';
    signal fft_frame_count          : unsigned(9 downto 0) := (others => '0');
    signal fft_out_re               : signed(15 downto 0) := (others => '0');
    signal fft_out_im               : signed(15 downto 0) := (others => '0');
    signal fft_out_v                : std_logic           := '0';
    signal fft_out_sof              : std_logic           := '0';
    signal fft_out_ovf              : std_logic           := '0';
    signal det_out_i                : signed(15 downto 0) := (others => '0');
    signal det_out_q                : signed(15 downto 0) := (others => '0');
    signal det_out_v                : std_logic           := '0';
    signal det_chan                 : std_logic           := '0';
    -- dsp_ctrl: [7:0] frames per dwell (0 = raw bins), [8] window,
    -- [9] AVG, [10] MAX, [11] step-triggered dwells, [15:12] accumulator
    -- readout shift (two's complement), [23:16] settle frames after a step
    -- trigger, [27:24] run tag copied into every step frame, [28] FFT input
    -- channel, [29] both channels per step (see fft_detector.vhd)
    signal dsp_frames               : unsigned(7 downto 0);
    signal dsp_window               : std_logic;
    signal dsp_avg                  : std_logic;
    signal dsp_max                  : std_logic;
    signal dsp_shift                : signed(3 downto 0);
    signal dsp_trig                 : std_logic;
    signal dsp_settle               : unsigned(7 downto 0);
    signal dsp_tag                  : std_logic_vector(3 downto 0);
    signal dsp_chan                 : std_logic;
    signal dsp_dual                 : std_logic;
    -- In the FFT mux modes only stream 0 carries data (the detector words)
    signal writer_controls          : sample_controls_t(adc_controls'range) := (others => SAMPLE_CONTROL_DISABLE);

    signal trigger_signal_out       : std_logic;
    signal trigger_signal_out_sync  : std_logic;

begin

    rx_mux_mode            <= rx_mux_mode_t'val(to_integer(rx_mux_sel));
    loopback_fifo_wenabled <= loopback_fifo_wenabled_i;

    set_timestamp_reset : process(rx_clock, rx_reset)
    begin
        if( rx_reset = '1' ) then
            timestamp_reset <= '1';
        elsif( rising_edge(rx_clock) ) then
            if( meta_en = '1' ) then
                timestamp_reset <= '0';
            else
                timestamp_reset <= '1';
            end if;
        end if;
    end process;


    -- RX sample FIFO
    sample_fifo.aclr   <= sample_fifo_raclr;
    sample_fifo.wclock <= rx_clock;
    U_rx_sample_fifo : entity work.rx_fifo
        generic map (
            LPM_NUMWORDS        => 2**(sample_fifo.wused'length)
        ) port map (
            aclr                => sample_fifo.aclr,

            wrclk               => sample_fifo.wclock,
            wrreq               => sample_fifo.wreq,
            data                => sample_fifo.wdata,
            wrempty             => sample_fifo.wempty,
            wrfull              => sample_fifo.wfull,
            wrusedw             => sample_fifo.wused,

            rdclk               => sample_fifo_rclock,
            rdreq               => sample_fifo_rreq,
            q                   => sample_fifo_rdata,
            rdempty             => sample_fifo_rempty,
            rdfull              => sample_fifo_rfull,
            rdusedw             => sample_fifo_rused
        );


    -- RX meta FIFO
    meta_fifo.aclr   <= meta_fifo_raclr;
    meta_fifo.wclock <= rx_clock;
    U_rx_meta_fifo : entity work.rx_meta_fifo
        generic map (
            LPM_NUMWORDS        => 2**(meta_fifo.wused'length)
        ) port map (
            aclr                => meta_fifo.aclr,

            wrclk               => meta_fifo.wclock,
            wrreq               => meta_fifo.wreq,
            data                => meta_fifo.wdata,
            wrempty             => meta_fifo.wempty,
            wrfull              => meta_fifo.wfull,
            wrusedw             => meta_fifo.wused,

            rdclk               => meta_fifo_rclock,
            rdreq               => meta_fifo_rreq,
            q                   => meta_fifo_rdata,
            rdempty             => meta_fifo_rempty,
            rdfull              => meta_fifo_rfull,
            rdusedw             => meta_fifo_rused
        );


    -- RX loopback FIFO
    loopback_fifo.aclr   <= '1' when ( (loopback_fifo_wreset = '1') or (loopback_fifo_wenabled_i = '0') ) else '0';
    loopback_fifo.rclock <= rx_clock;

    U_rx_loopback_fifo : entity work.lb_fifo
        generic map (
            LPM_NUMWORDS        => 2**(loopback_fifo.rused'length)
        )
        port map (
            aclr                => loopback_fifo.aclr,

            wrclk               => loopback_fifo_wclock,
            wrreq               => loopback_fifo_wreq,
            data                => loopback_fifo_wdata,
            wrempty             => open,
            wrfull              => loopback_fifo_wfull,
            wrusedw             => loopback_fifo_wused,

            rdclk               => loopback_fifo.rclock,
            rdreq               => loopback_fifo.rreq,
            q                   => loopback_fifo.rdata,
            rdempty             => loopback_fifo.rempty,
            rdfull              => loopback_fifo.rfull,
            rdusedw             => loopback_fifo.rused
        );


    -- Sample bridge
    U_fifo_writer : entity work.fifo_writer
        generic map (
            NUM_STREAMS           => NUM_STREAMS,
            FIFO_USEDW_WIDTH      => sample_fifo.wused'length,
            FIFO_DATA_WIDTH       => sample_fifo.wdata'length,
            META_FIFO_USEDW_WIDTH => meta_fifo.wused'length,
            META_FIFO_DATA_WIDTH  => meta_fifo.wdata'length
        )
        port map (
            clock               =>  rx_clock,
            reset               =>  rx_reset,
            enable              =>  rx_enable,

            usb_speed           =>  usb_speed,
            meta_en             =>  meta_en,
            packet_en           =>  packet_en,
            timestamp           =>  rx_timestamp,
            mini_exp            =>  mini_exp,

            fifo_full           =>  sample_fifo.wfull,
            fifo_usedw          =>  sample_fifo.wused,
            fifo_data           =>  sample_fifo.wdata,
            fifo_write          =>  sample_fifo.wreq,

            packet_control      =>  packet_control,
            packet_ready        =>  packet_ready,

            eight_bit_mode_en   => eight_bit_mode_en,
            highly_packed_mode_en => highly_packed_mode_en,

            meta_fifo_full      =>  meta_fifo.wfull,
            meta_fifo_usedw     =>  meta_fifo.wused,
            meta_fifo_data      =>  meta_fifo.wdata,
            meta_fifo_write     =>  meta_fifo.wreq,

            in_sample_controls  =>  writer_controls,
            in_samples          =>  mux_streams,

            overflow_led        =>  rx_overflow_led,
            overflow_count      =>  open,
            overflow_duration   =>  x"ffff"
        );


    loopback_fifo_control : process( rx_reset, loopback_fifo.rclock )
        variable offset     : natural range 0 to loopback_fifo.rdata'length;
        variable remaining  : natural range 0 to loopback_fifo.rdata'length/16;
        variable loopdata   : std_logic_vector(loopback_fifo.rdata'range);
    begin
        if( rx_reset = '1' ) then
            loopback_enabled    <= '0';
            loopback_fifo.rreq  <= '0';
            loopback_streams    <= (others => ZERO_SAMPLE);
            remaining           := 0;
        elsif( rising_edge(loopback_fifo.rclock) ) then

            -- Is loopback enabled?
            if( rx_mux_mode = RX_MUX_DIGITAL_LOOPBACK and rx_enable = '1' ) then
                loopback_enabled    <= '1';
            else
                loopback_enabled    <= '0';
                loopback_fifo.rreq  <= '0';
                remaining           := 0;
            end if;

            -- Clear data valids
            for i in loopback_streams'range loop
                loopback_streams(i).data_v <= '0';
            end loop;

            -- Handle loopback FIFO
            if( loopback_fifo.rreq = '1' ) then
                -- We have fresh data!
                loopback_fifo.rreq <= '0';
                loopdata    := loopback_fifo.rdata;
                if( eight_bit_mode_en = '0' ) then
                    remaining := loopback_fifo.rdata'length/32;
                else
                    remaining := loopback_fifo.rdata'length/16;
                end if;
            elsif( remaining = 0 and sample_fifo.wfull = '0' and loopback_fifo.rempty = '0' ) then
                -- Read more from the FIFO if we can
                loopback_fifo.rreq <= '1';
            end if;

            -- Do the loopback
            for i in loopback_streams'range loop
                if( eight_bit_mode_en = '0' ) then
                    offset := loopdata'length - (remaining*32);
                else
                    offset := loopdata'length - (remaining*16);
                end if;

                if( adc_controls(i).enable = '1' and remaining > 0 ) then
                    if( eight_bit_mode_en = '0' ) then
                        loopback_streams(i).data_i <=
                            resize(signed(loopdata(offset+11 downto offset+0)),
                                    loopback_streams(i).data_i'length);

                        loopback_streams(i).data_q <=
                            resize(signed(loopdata(offset+27 downto offset+16)),
                                    loopback_streams(i).data_q'length);
                    else
                        loopback_streams(i).data_i <=
                            shift_left(resize(signed(loopdata(offset+7 downto offset+0)),
                                    loopback_streams(i).data_i'length), 4);

                        loopback_streams(i).data_q <=
                            shift_left(resize(signed(loopdata(offset+15 downto offset+8)),
                                    loopback_streams(i).data_q'length), 4);
                    end if;

                    loopback_streams(i).data_v <= '1';

                    -- Shift our loopdata index
                    if( remaining > 0 ) then
                        remaining := remaining - 1;
                    end if;
                end if;
            end loop;
        end if;
    end process;


    U_rx_siggen : entity work.signal_generator
        port map (
            clock           =>  rx_clock,
            reset           =>  rx_reset,
            enable          =>  rx_enable,

            mode            =>  rx_gen_mode,
            eightbit_en     => eight_bit_mode_en,

            sample_i        =>  rx_gen_i,
            sample_q        =>  rx_gen_q,
            sample_valid    =>  rx_gen_valid
        );


    writer_controls_mux : process(all)
        variable any_en : std_logic;
    begin
        writer_controls <= adc_controls;
        if( rx_mux_mode = RX_MUX_FFT or rx_mux_mode = RX_MUX_FFT_COUNTER ) then
            -- detector words leave on stream 0 whichever RX channel is enabled
            any_en := '0';
            for i in adc_controls'range loop
                any_en := any_en or adc_controls(i).enable;
            end loop;
            writer_controls(0).enable <= any_en;
            for i in 1 to adc_controls'high loop
                writer_controls(i).enable <= '0';
            end loop;
        end if;
    end process;

    gen_sweep : if SWEEP_ENABLE generate

    -- Frames are aligned to timestamp multiples of the FFT length so that
    -- the host can locate bin 0 from the metadata timestamps. The timestamp
    -- counter only runs with metadata enabled; otherwise a local sample
    -- counter provides the frame boundaries.
    fft_input : process(rx_clock)
        variable sample_v : std_logic;
    begin
        if( rising_edge(rx_clock) ) then
            if( rx_mux_mode = RX_MUX_FFT_COUNTER ) then
                fft_in.data_i <= rx_gen_i;
                fft_in.data_q <= rx_gen_q;
                fft_in.data_v <= rx_gen_valid;
                sample_v      := rx_gen_valid;
            elsif( det_chan = '1' ) then
                fft_in   <= adc_streams(1);
                sample_v := adc_streams(1).data_v;
            else
                fft_in   <= adc_streams(0);
                sample_v := adc_streams(0).data_v;
            end if;
            if( fft_reset = '1' ) then
                fft_frame_count <= (others => '0');
            elsif( sample_v = '1' ) then
                fft_frame_count <= fft_frame_count + 1;
            end if;
            if( (meta_en = '1' and rx_timestamp(9 downto 0) = 0) or
                (meta_en = '0' and fft_frame_count = 0) ) then
                fft_in_sof <= '1';
            else
                fft_in_sof <= '0';
            end if;
            if( rx_reset = '1' or rx_enable = '0' or
                (rx_mux_mode /= RX_MUX_FFT and rx_mux_mode /= RX_MUX_FFT_COUNTER) ) then
                fft_reset <= '1';
            else
                fft_reset <= '0';
            end if;
        end if;
    end process;

    U_rx_fft : entity work.fft_r2sdf
        generic map (
            LOG2N       => 10,
            IN_WIDTH    => 16,
            DATA_WIDTH  => 18,
            OUT_WIDTH   => 16,
            -- 12-bit ADC data: four unscaled stages fit the 18-bit datapath and
            -- the 16-bit output (X = FFT/64, 12 dB finer than FFT/256)
            SHIFT_MASK  => x"03F0"
        )
        port map (
            clock       => rx_clock,
            reset       => fft_reset,
            in_re       => fft_in.data_i,
            in_im       => fft_in.data_q,
            in_v        => fft_in.data_v,
            in_sof      => fft_in_sof,
            window_en   => dsp_window,
            out_re      => fft_out_re,
            out_im      => fft_out_im,
            out_bin     => open,
            out_sof     => fft_out_sof,
            out_v       => fft_out_v,
            overflow    => fft_out_ovf
        );

    dsp_ctrl_sync : process(rx_clock)
    begin
        if( rising_edge(rx_clock) ) then
            dsp_frames <= unsigned(dsp_ctrl(7 downto 0));
            dsp_window <= dsp_ctrl(8);
            dsp_avg    <= dsp_ctrl(9);
            dsp_max    <= dsp_ctrl(10);
            dsp_shift  <= signed(dsp_ctrl(15 downto 12));
            dsp_trig   <= dsp_ctrl(11);
            dsp_settle <= unsigned(dsp_ctrl(23 downto 16));
            dsp_tag    <= dsp_ctrl(27 downto 24);
            dsp_chan   <= dsp_ctrl(28);
            dsp_dual   <= dsp_ctrl(29);
        end if;
    end process;

    U_rx_fft_detector : entity work.fft_detector
        generic map (
            LOG2N       => 10,
            BIN_WIDTH   => 16,
            ACC_WIDTH   => 41
        )
        port map (
            clock       => rx_clock,
            reset       => fft_reset,
            bin_re      => fft_out_re,
            bin_im      => fft_out_im,
            bin_sof     => fft_out_sof,
            bin_v       => fft_out_v,
            bin_ovf     => fft_out_ovf,
            frames      => dsp_frames,
            avg_en      => dsp_avg,
            max_en      => dsp_max,
            window_en   => dsp_window,
            acc_shift   => dsp_shift,
            trig_mode     => dsp_trig,
            run_tag       => dsp_tag,
            settle_frames => dsp_settle,
            step_word     => dsp_step,
            timestamp     => rx_timestamp,
            chan_sel      => dsp_chan,
            dual_en       => dsp_dual,
            chan_out      => det_chan,
            out_i       => det_out_i,
            out_q       => det_out_q,
            out_v       => det_out_v
        );

    end generate gen_sweep;

    gen_no_sweep : if not SWEEP_ENABLE generate
        dsp_frames <= (others => '0');
    end generate gen_no_sweep;

    rx_mux : process(rx_reset, rx_clock)
    begin
        if( rx_reset = '1' ) then
            mux_streams  <= (others => ZERO_SAMPLE);
            rx_gen_mode  <= '0';
        elsif( rising_edge(rx_clock) ) then
            case rx_mux_mode is
                when RX_MUX_NORMAL =>
                    mux_streams <= adc_streams;
                    if( trigger_signal_out_sync = '0' ) then
                        for i in mux_streams'range loop
                            mux_streams(i).data_v <= '0';
                        end loop;
                    end if;
                when RX_MUX_12BIT_COUNTER | RX_MUX_32BIT_COUNTER =>
                    for i in mux_streams'range loop
                        mux_streams(i).data_i <= rx_gen_i;
                        mux_streams(i).data_q <= rx_gen_q;
                        mux_streams(i).data_v <= rx_gen_valid;
                    end loop;

                    if( rx_mux_mode = RX_MUX_32BIT_COUNTER ) then
                        rx_gen_mode <= '1';
                    else
                        rx_gen_mode <= '0';
                    end if;
                when RX_MUX_ENTROPY =>
                    -- Not yet implemented
                    mux_streams  <= (others => ZERO_SAMPLE);
                when RX_MUX_DIGITAL_LOOPBACK =>
                    mux_streams  <= loopback_streams;
                when RX_MUX_FFT | RX_MUX_FFT_COUNTER =>
                    mux_streams            <= (others => ZERO_SAMPLE);
                    if( dsp_frames = 0 ) then
                        mux_streams(0).data_i  <= fft_out_re;
                        mux_streams(0).data_q  <= fft_out_im;
                        mux_streams(0).data_v  <= fft_out_v;
                    else
                        mux_streams(0).data_i  <= det_out_i;
                        mux_streams(0).data_q  <= det_out_q;
                        mux_streams(0).data_v  <= det_out_v;
                    end if;
                    rx_gen_mode            <= '0';
                when others =>
                    mux_streams  <= (others => ZERO_SAMPLE);
            end case;
        end if;
    end process;


    -- RX Trigger
    rxtrig : entity work.trigger(async)
        generic map (
            DEFAULT_OUTPUT  => '0'
        )
        port map (
            armed           => trigger_arm,       -- in  sl
            fired           => trigger_fire,      -- in  sl
            master          => trigger_master,    -- in  sl
            trigger_in      => trigger_line,      -- in  sl
            trigger_out     => trigger_line,      -- out sl
            signal_in       => rx_enable,         -- in  sl
            signal_out      => trigger_signal_out -- out sl
        );


    U_reset_sync_loopback : entity work.reset_synchronizer
        generic map (
            INPUT_LEVEL         => '0',
            OUTPUT_LEVEL        => '0'
        )
        port map (
            clock               =>  loopback_fifo_wclock,
            async               =>  loopback_enabled,
            sync                =>  loopback_fifo_wenabled_i
        );


    U_sync_rxtrig_signal_out : entity work.synchronizer
        generic map (
            RESET_LEVEL =>  '0'
        )
        port map (
            reset       =>  rx_reset,
            clock       =>  rx_clock,
            async       =>  trigger_signal_out,
            sync        =>  trigger_signal_out_sync
        );
        trigger_signal_sync_tb <= trigger_signal_out_sync;

end architecture;
