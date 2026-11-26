-- Testbench for fft_r2sdf: streams frames read from "fft_in.txt" (one
-- "re im" pair per line, frames back to back) at one sample every two
-- clocks and writes "bin re im sof overflow" lines to "fft_out.txt".

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use std.textio.all;

entity fft_r2sdf_tb is
    generic (
        LOG2N    : natural := 10;
        IN_FILE  : string  := "fft_in.txt";
        OUT_FILE : string  := "fft_out.txt"
    );
end entity;

architecture arch of fft_r2sdf_tb is

    constant N : natural := 2**LOG2N;

    signal clock    : std_logic := '0';
    signal reset    : std_logic := '1';
    signal in_re    : signed(15 downto 0) := (others => '0');
    signal in_im    : signed(15 downto 0) := (others => '0');
    signal in_v     : std_logic := '0';
    signal in_sof   : std_logic := '0';
    signal out_re   : signed(15 downto 0);
    signal out_im   : signed(15 downto 0);
    signal out_bin  : unsigned(LOG2N-1 downto 0);
    signal out_sof  : std_logic;
    signal out_v    : std_logic;
    signal overflow : std_logic;
    signal done     : boolean := false;
    signal in_count : natural := 0;

begin

    clock <= not clock after 5 ns when not done else '0';

    U_dut : entity work.fft_r2sdf
        generic map ( LOG2N => LOG2N )
        port map (
            clock    => clock,
            reset    => reset,
            in_re    => in_re,
            in_im    => in_im,
            in_v     => in_v,
            in_sof   => in_sof,
            out_re   => out_re,
            out_im   => out_im,
            out_bin  => out_bin,
            out_sof  => out_sof,
            out_v    => out_v,
            overflow => overflow
        );

    stimulus : process
        file f        : text;
        variable l    : line;
        variable r, i : integer;
        variable cnt  : natural := 0;
        variable gap  : natural;
    begin
        file_open(f, IN_FILE, read_mode);
        wait for 50 ns;
        reset <= '0';
        wait until rising_edge(clock);

        while not endfile(f) loop
            readline(f, l);
            read(l, r);
            read(l, i);
            in_re  <= to_signed(r, 16);
            in_im  <= to_signed(i, 16);
            in_v   <= '1';
            if (cnt mod N) = 0 then
                in_sof <= '1';
            else
                in_sof <= '0';
            end if;
            cnt := cnt + 1;
            in_count <= cnt;
            wait until rising_edge(clock);
            in_v   <= '0';
            in_sof <= '0';
            wait until rising_edge(clock);
        end loop;
        file_close(f);

        -- flush: idle input while the pipeline drains, then drive zeros
        -- for one more frame so the last real frame can be emitted
        for k in 0 to 2*N-1 loop
            in_re <= (others => '0');
            in_im <= (others => '0');
            in_v  <= '1';
            if (cnt mod N) = 0 then
                in_sof <= '1';
            else
                in_sof <= '0';
            end if;
            cnt := cnt + 1;
            wait until rising_edge(clock);
            in_v   <= '0';
            in_sof <= '0';
            wait until rising_edge(clock);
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
                write(l, to_integer(out_bin));
                write(l, string'(" "));
                write(l, to_integer(out_re));
                write(l, string'(" "));
                write(l, to_integer(out_im));
                write(l, string'(" "));
                write(l, std_logic'image(out_sof));
                write(l, string'(" "));
                write(l, std_logic'image(overflow));
                write(l, string'(" "));
                write(l, in_count);
                writeline(f, l);
            end if;
        end if;
    end process;

end architecture;
