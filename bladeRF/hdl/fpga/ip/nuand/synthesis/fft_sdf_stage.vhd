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

-- One radix-2 decimation-in-frequency single-path delay-feedback stage.
--
-- Within every block of 2*L input samples, the first L samples are stored
-- in the delay line while the differences left over from the previous block
-- are emitted; during the second L samples the butterfly runs: the sum goes
-- straight to the output and the difference, multiplied by W(2L)^k, goes
-- back into the delay line. Output order is therefore sums of block n
-- followed by differences of block n, which is what the next (half-length)
-- stage expects. Frame position travels with the data so no stage needs
-- its own frame counter.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use ieee.math_real.all;

entity fft_sdf_stage is
    generic (
        LOG2N       : natural;              -- full transform size
        STAGE       : natural;              -- 0 = first (L = N/2)
        DATA_WIDTH  : natural;              -- internal complex component width
        TW_WIDTH    : natural := 16;        -- twiddle component width
        SHIFT       : natural range 0 to 1  -- right shift after butterfly
    );
    port (
        clock       : in  std_logic;
        reset       : in  std_logic;
        in_re       : in  signed(DATA_WIDTH-1 downto 0);
        in_im       : in  signed(DATA_WIDTH-1 downto 0);
        in_pos      : in  unsigned(LOG2N-1 downto 0);
        in_v        : in  std_logic;
        out_re      : out signed(DATA_WIDTH-1 downto 0);
        out_im      : out signed(DATA_WIDTH-1 downto 0);
        out_pos     : out unsigned(LOG2N-1 downto 0);
        out_v       : out std_logic
    );
end entity;

architecture arch of fft_sdf_stage is

    constant LOG2L   : natural := LOG2N - 1 - STAGE;
    constant L       : natural := 2**LOG2L;
    constant HALF    : natural := LOG2L;    -- in_pos bit selecting block half
    constant TW_ONE  : integer := 2**(TW_WIDTH-1) - 1;

    -- Address/index width; the last stage (L = 1) still needs one bit
    function max1(x : natural) return natural is
    begin
        if x < 1 then
            return 1;
        else
            return x;
        end if;
    end function;
    constant KW      : natural := max1(LOG2L);

    -- Delay line: L complex words plus their frame position
    type delay_word_t is record
        re  : signed(DATA_WIDTH-1 downto 0);
        im  : signed(DATA_WIDTH-1 downto 0);
        pos : unsigned(LOG2N-1 downto 0);
    end record;
    type delay_mem_t is array (0 to L-1) of delay_word_t;
    signal delay_mem    : delay_mem_t;
    signal delay_wr     : delay_word_t;
    signal delay_rd     : delay_word_t;
    signal delay_rd_eff : delay_word_t;
    signal delay_we     : std_logic := '0';
    signal delay_addr   : unsigned(KW-1 downto 0) := (others => '0');
    signal delay_fwd    : std_logic := '0';
    signal delay_fwd_data : delay_word_t;
    signal delay_waddr  : unsigned(KW-1 downto 0) := (others => '0');

    -- Inputs registered so that the delay-line read (issued with the
    -- combinational address) lines up with the sample it belongs to
    signal in_re_r      : signed(DATA_WIDTH-1 downto 0);
    signal in_im_r      : signed(DATA_WIDTH-1 downto 0);
    signal in_pos_r     : unsigned(LOG2N-1 downto 0) := (others => '0');
    signal in_v_r       : std_logic := '0';

    -- Twiddle ROM: W(2L)^k = exp(-j*2*pi*k/(2L)), k = 0..L-1
    type tw_mem_t is array (0 to L-1) of signed(TW_WIDTH-1 downto 0);

    function tw_init(cosine : boolean) return tw_mem_t is
        variable mem : tw_mem_t;
        variable ang : real;
        variable val : real;
    begin
        for k in 0 to L-1 loop
            ang := -2.0 * 3.14159265358979323846 * real(k) / real(2*L);
            if cosine then
                val := cos(ang);
            else
                val := sin(ang);
            end if;
            mem(k) := to_signed(integer(round(val * real(TW_ONE))), TW_WIDTH);
        end loop;
        return mem;
    end function;

    signal tw_cos : tw_mem_t := tw_init(true);
    signal tw_sin : tw_mem_t := tw_init(false);

    -- Pipeline: butterfly -> (register) -> twiddle multiply -> round
    signal bf_re, bf_im   : signed(DATA_WIDTH downto 0);   -- one growth bit
    signal bf_pos         : unsigned(LOG2N-1 downto 0);
    signal bf_v           : std_logic := '0';
    signal bf_twiddle     : std_logic := '0';
    signal bf_k           : unsigned(KW-1 downto 0);

    signal m_re, m_im     : signed(DATA_WIDTH downto 0);
    signal m_pos          : unsigned(LOG2N-1 downto 0);
    signal m_v            : std_logic := '0';
    signal m_twiddle      : std_logic := '0';
    signal m_cos, m_sin   : signed(TW_WIDTH-1 downto 0);

    -- Second register stage so the twiddle ROM (M10K output register) does
    -- not drive the multipliers directly
    signal m2_re, m2_im   : signed(DATA_WIDTH downto 0);
    signal m2_pos         : unsigned(LOG2N-1 downto 0);
    signal m2_v           : std_logic := '0';
    signal m2_twiddle     : std_logic := '0';
    signal m2_cos, m2_sin : signed(TW_WIDTH-1 downto 0);

    signal p_rr, p_ii, p_ri, p_ir : signed(DATA_WIDTH+TW_WIDTH downto 0);
    signal p_re, p_im     : signed(DATA_WIDTH downto 0);
    signal p_pos          : unsigned(LOG2N-1 downto 0);
    signal p_v            : std_logic := '0';
    signal p_twiddle      : std_logic := '0';

    signal primed         : std_logic := '0';

    function to_std_logic(b : boolean) return std_logic is
    begin
        if b then
            return '1';
        else
            return '0';
        end if;
    end function;

    function shr_round(x : signed; n : natural; w : natural) return signed is
        variable t : signed(x'length downto 0);
    begin
        if n = 0 then
            return resize(x, w);
        else
            t := resize(x, x'length + 1) + to_signed(2**(n-1), x'length + 1);
            return resize(shift_right(t, n), w);
        end if;
    end function;

    -- Round a (DATA_WIDTH+1) x TW_WIDTH product back to DATA_WIDTH+1 bits
    function tw_round(x : signed) return signed is
        variable t : signed(x'length downto 0);
    begin
        t := resize(x, x'length + 1) + to_signed(2**(TW_WIDTH-2), x'length + 1);
        return resize(shift_right(t, TW_WIDTH-1), DATA_WIDTH + 1);
    end function;

begin

    -- Delay line as simple dual-port memory indexed by position within L.
    -- The read for a sample is issued with the combinational address while
    -- the sample itself is registered, so both reach the butterfly together.
    delay_addr <= resize(in_pos(LOG2L-1 downto 0), KW);

    -- A write that lands on the same edge as a read of the same address
    -- would return stale data (this happens every sample when L = 1), so
    -- the written word is forwarded instead. Inputs must be at least two
    -- clocks apart for this single level of forwarding to be sufficient.
    delay_ram : process(clock)
    begin
        if rising_edge(clock) then
            if delay_we = '1' then
                delay_mem(to_integer(delay_waddr)) <= delay_wr;
            end if;
            delay_rd  <= delay_mem(to_integer(delay_addr));
            delay_fwd <= delay_we and to_std_logic(delay_waddr = delay_addr);
            delay_fwd_data <= delay_wr;
        end if;
    end process;

    delay_rd_eff <= delay_fwd_data when delay_fwd = '1' else delay_rd;

    register_inputs : process(clock, reset)
    begin
        if reset = '1' then
            in_v_r <= '0';
        elsif rising_edge(clock) then
            in_v_r   <= in_v;
            in_pos_r <= in_pos;
            in_re_r  <= in_re;
            in_im_r  <= in_im;
        end if;
    end process;

    butterfly : process(clock, reset)
        variable d_re, d_im : signed(DATA_WIDTH downto 0);
        variable x_re, x_im : signed(DATA_WIDTH downto 0);
    begin
        if reset = '1' then
            bf_v       <= '0';
            bf_twiddle <= '0';
            delay_we   <= '0';
            primed     <= '0';
        elsif rising_edge(clock) then
            bf_v     <= '0';
            delay_we <= '0';

            if in_v_r = '1' then
                x_re := resize(in_re_r, DATA_WIDTH + 1);
                x_im := resize(in_im_r, DATA_WIDTH + 1);
                d_re := resize(delay_rd_eff.re, DATA_WIDTH + 1);
                d_im := resize(delay_rd_eff.im, DATA_WIDTH + 1);

                delay_waddr <= resize(in_pos_r(LOG2L-1 downto 0), KW);

                if in_pos_r(HALF) = '0' then
                    -- First half: fill, emit stored differences
                    delay_wr.re  <= in_re_r;
                    delay_wr.im  <= in_im_r;
                    delay_wr.pos <= in_pos_r;
                    delay_we     <= '1';

                    bf_re      <= d_re;
                    bf_im      <= d_im;
                    bf_pos     <= delay_rd_eff.pos;
                    bf_k       <= resize(in_pos_r(LOG2L-1 downto 0), KW);
                    bf_twiddle <= '1';
                    bf_v       <= primed;
                else
                    -- Second half: sum out, difference back into the line
                    bf_re      <= d_re + x_re;
                    bf_im      <= d_im + x_im;
                    bf_pos     <= in_pos_r;
                    bf_k       <= (others => '0');
                    bf_twiddle <= '0';
                    bf_v       <= '1';

                    delay_wr.re  <= shr_round(d_re - x_re, SHIFT, DATA_WIDTH);
                    delay_wr.im  <= shr_round(d_im - x_im, SHIFT, DATA_WIDTH);
                    delay_wr.pos <= in_pos_r;
                    delay_we     <= '1';

                    if to_integer(resize(in_pos_r(LOG2L-1 downto 0), KW)) = L-1 then
                        primed <= '1';
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- Twiddle lookup (differences were already scaled when stored, sums are
    -- scaled here so both paths see the same shift)
    lookup : process(clock, reset)
    begin
        if reset = '1' then
            m_v <= '0';
        elsif rising_edge(clock) then
            m_v       <= bf_v;
            m_pos     <= bf_pos;
            m_twiddle <= bf_twiddle;
            m_cos     <= tw_cos(to_integer(bf_k));
            m_sin     <= tw_sin(to_integer(bf_k));
            if bf_twiddle = '1' then
                m_re <= bf_re;
                m_im <= bf_im;
            else
                m_re <= resize(shr_round(bf_re, SHIFT, DATA_WIDTH), DATA_WIDTH + 1);
                m_im <= resize(shr_round(bf_im, SHIFT, DATA_WIDTH), DATA_WIDTH + 1);
            end if;
        end if;
    end process;

    relay : process(clock, reset)
    begin
        if reset = '1' then
            m2_v <= '0';
        elsif rising_edge(clock) then
            m2_v       <= m_v;
            m2_pos     <= m_pos;
            m2_twiddle <= m_twiddle;
            m2_cos     <= m_cos;
            m2_sin     <= m_sin;
            m2_re      <= m_re;
            m2_im      <= m_im;
        end if;
    end process;

    multiply : process(clock, reset)
    begin
        if reset = '1' then
            p_v <= '0';
        elsif rising_edge(clock) then
            p_v       <= m2_v;
            p_pos     <= m2_pos;
            p_twiddle <= m2_twiddle;
            p_rr      <= m2_re * m2_cos;
            p_ii      <= m2_im * m2_sin;
            p_ri      <= m2_re * m2_sin;
            p_ir      <= m2_im * m2_cos;
            p_re      <= m2_re;
            p_im      <= m2_im;
        end if;
    end process;

    -- (re + j im) * (cos + j sin)
    output : process(clock, reset)
        variable r, i : signed(DATA_WIDTH downto 0);
    begin
        if reset = '1' then
            out_v <= '0';
        elsif rising_edge(clock) then
            out_v   <= p_v;
            out_pos <= p_pos;
            if p_twiddle = '1' then
                r := tw_round(p_rr - p_ii);
                i := tw_round(p_ri + p_ir);
            else
                r := p_re;
                i := p_im;
            end if;
            out_re <= resize(r, DATA_WIDTH);
            out_im <= resize(i, DATA_WIDTH);
        end if;
    end process;

end architecture;
