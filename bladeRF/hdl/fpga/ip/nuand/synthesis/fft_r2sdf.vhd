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
-- Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  06110-1301  USA

-- Streaming radix-2 DIF single-path delay-feedback FFT, one sample in and
-- one bin out per valid strobe. Output bins are in bit-reversed order;
-- out_bin carries the natural bin index. Scaling: each stage with a '1' in
-- SHIFT_MASK halves its results, so X_out = FFT(x) * 2^-popcount(SHIFT_MASK)
-- before the final saturation to OUT_WIDTH bits.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use ieee.math_real.all;

entity fft_r2sdf is
    generic (
        LOG2N       : natural := 10;
        IN_WIDTH    : natural := 16;
        DATA_WIDTH  : natural := 18;
        OUT_WIDTH   : natural := 16;
        -- bit s = right shift applied in stage s (stage 0 = first)
        SHIFT_MASK  : std_logic_vector(15 downto 0) := x"03F0"
    );
    port (
        clock       : in  std_logic;
        reset       : in  std_logic;
        in_re       : in  signed(IN_WIDTH-1 downto 0);
        in_im       : in  signed(IN_WIDTH-1 downto 0);
        in_v        : in  std_logic;
        in_sof      : in  std_logic;   -- in_v sample is the first of a frame
        window_en   : in  std_logic := '0';  -- apply a Hann window
        out_re      : out signed(OUT_WIDTH-1 downto 0);
        out_im      : out signed(OUT_WIDTH-1 downto 0);
        out_bin     : out unsigned(LOG2N-1 downto 0);
        out_sof     : out std_logic;
        out_v       : out std_logic;
        overflow    : out std_logic    -- a result was saturated
    );
end entity;

architecture arch of fft_r2sdf is

    constant N : natural := 2**LOG2N;

    type re_arr_t  is array (0 to LOG2N) of signed(DATA_WIDTH-1 downto 0);
    type pos_arr_t is array (0 to LOG2N) of unsigned(LOG2N-1 downto 0);

    signal s_re, s_im   : re_arr_t;
    signal s_pos        : pos_arr_t;
    signal s_v          : std_logic_vector(0 to LOG2N) := (others => '0');

    signal in_pos       : unsigned(LOG2N-1 downto 0) := (others => '0');
    signal in_started   : std_logic := '0';

    -- Hann window, half table (symmetric), Q15 with 32768 = 1.0
    constant WIN_ONE : natural := 32768;
    type win_mem_t is array (0 to N/2) of unsigned(15 downto 0);
    function win_init return win_mem_t is
        variable mem : win_mem_t;
        variable w   : real;
    begin
        for k in 0 to N/2 loop
            w := 0.5 - 0.5 * cos(2.0 * 3.14159265358979323846 * real(k) / real(N));
            mem(k) := to_unsigned(integer(round(w * real(WIN_ONE))), 16);
        end loop;
        return mem;
    end function;
    signal win_rom      : win_mem_t := win_init;

    signal a_re, a_im   : signed(IN_WIDTH-1 downto 0);
    signal a_pos        : unsigned(LOG2N-1 downto 0);
    signal a_v          : std_logic := '0';
    signal b_re, b_im   : signed(IN_WIDTH-1 downto 0);
    signal b_pos        : unsigned(LOG2N-1 downto 0);
    signal b_v          : std_logic := '0';
    signal b_coef       : signed(16 downto 0);
    signal c_re, c_im   : signed(IN_WIDTH+16 downto 0);
    signal c_pos        : unsigned(LOG2N-1 downto 0);
    signal c_v          : std_logic := '0';
    signal c_raw_re     : signed(IN_WIDTH-1 downto 0);
    signal c_raw_im     : signed(IN_WIDTH-1 downto 0);

    signal out_count    : unsigned(LOG2N-1 downto 0) := (others => '0');

    function bitrev(x : unsigned) return unsigned is
        variable r : unsigned(x'range);
    begin
        for i in x'range loop
            r(i) := x(x'high - i);
        end loop;
        return r;
    end function;

    function saturate(x : signed; w : natural) return signed is
        constant MAXV : signed(x'range) := to_signed(2**(w-1) - 1, x'length);
        constant MINV : signed(x'range) := to_signed(-(2**(w-1)), x'length);
    begin
        if x > MAXV then
            return resize(MAXV, w);
        elsif x < MINV then
            return resize(MINV, w);
        else
            return resize(x, w);
        end if;
    end function;

begin

    -- Frame position for the first stage. Input is ignored until a sample
    -- flagged in_sof arrives so that frames stay aligned to the caller.
    position : process(clock, reset)
    begin
        if reset = '1' then
            in_pos     <= (others => '0');
            in_started <= '0';
            a_v        <= '0';
        elsif rising_edge(clock) then
            a_v <= '0';
            if in_v = '1' then
                if in_sof = '1' then
                    in_started <= '1';
                    in_pos     <= to_unsigned(1, LOG2N);
                    a_pos      <= (others => '0');
                    a_v        <= '1';
                elsif in_started = '1' then
                    in_pos <= in_pos + 1;
                    a_pos  <= in_pos;
                    a_v    <= '1';
                end if;
                a_re <= in_re;
                a_im <= in_im;
            end if;
        end if;
    end process;

    -- Window: coefficient lookup, multiply, round (bypassed when disabled)
    window : process(clock, reset)
        variable idx : unsigned(LOG2N-1 downto 0);
        variable r, i : signed(IN_WIDTH+16 downto 0);
    begin
        if reset = '1' then
            b_v    <= '0';
            c_v    <= '0';
            s_v(0) <= '0';
        elsif rising_edge(clock) then
            -- lookup
            b_v   <= a_v;
            b_pos <= a_pos;
            b_re  <= a_re;
            b_im  <= a_im;
            if a_pos(LOG2N-1) = '1' then
                idx := (not a_pos) + 1;      -- N - pos
            else
                idx := a_pos;
            end if;
            if a_pos = 0 then
                b_coef <= (others => '0');
            else
                b_coef <= signed('0' & std_logic_vector(win_rom(to_integer(idx))));
            end if;
            -- multiply
            c_v      <= b_v;
            c_pos    <= b_pos;
            c_re     <= b_re * b_coef;
            c_im     <= b_im * b_coef;
            c_raw_re <= b_re;
            c_raw_im <= b_im;
            -- round to IN_WIDTH, or bypass
            s_v(0)   <= c_v;
            s_pos(0) <= c_pos;
            if window_en = '1' then
                r := c_re + to_signed(WIN_ONE / 2, c_re'length);
                i := c_im + to_signed(WIN_ONE / 2, c_im'length);
                s_re(0) <= resize(shift_right(r, 15), DATA_WIDTH);
                s_im(0) <= resize(shift_right(i, 15), DATA_WIDTH);
            else
                s_re(0) <= resize(c_raw_re, DATA_WIDTH);
                s_im(0) <= resize(c_raw_im, DATA_WIDTH);
            end if;
        end if;
    end process;

    stages : for s in 0 to LOG2N-1 generate
        constant SHIFT : natural := to_integer(unsigned'("" & SHIFT_MASK(s)));
    begin
        U_stage : entity work.fft_sdf_stage
            generic map (
                LOG2N      => LOG2N,
                STAGE      => s,
                DATA_WIDTH => DATA_WIDTH,
                SHIFT      => SHIFT
            )
            port map (
                clock   => clock,
                reset   => reset,
                in_re   => s_re(s),
                in_im   => s_im(s),
                in_pos  => s_pos(s),
                in_v    => s_v(s),
                out_re  => s_re(s+1),
                out_im  => s_im(s+1),
                out_pos => s_pos(s+1),
                out_v   => s_v(s+1)
            );
    end generate;

    -- Output: count bins as they come out (bit-reversed order), saturate
    collect : process(clock, reset)
        variable r, i : signed(OUT_WIDTH-1 downto 0);
    begin
        if reset = '1' then
            out_v     <= '0';
            out_sof   <= '0';
            overflow  <= '0';
            out_count <= (others => '0');
        elsif rising_edge(clock) then
            out_v    <= s_v(LOG2N);
            overflow <= '0';
            if s_v(LOG2N) = '1' then
                r := saturate(s_re(LOG2N), OUT_WIDTH);
                i := saturate(s_im(LOG2N), OUT_WIDTH);
                if resize(r, DATA_WIDTH) /= s_re(LOG2N) or
                   resize(i, DATA_WIDTH) /= s_im(LOG2N) then
                    overflow <= '1';
                end if;
                out_re  <= r;
                out_im  <= i;
                -- The last stage emits bins in bit-reversed order starting
                -- with bin 0 of each frame; s_pos tracks the frame phase.
                out_bin <= bitrev(out_count);
                if out_count = 0 then
                    out_sof <= '1';
                else
                    out_sof <= '0';
                end if;
                out_count <= out_count + 1;
            else
                out_sof <= '0';
            end if;
        end if;
    end process;

end architecture;
