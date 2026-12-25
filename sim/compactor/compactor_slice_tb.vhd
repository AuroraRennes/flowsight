library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

-- Register slice testbench
--
-- A source sends numbered entries and a sink takes them, each pausing at random; the sink checks
-- they come in order, none lost or repeated. Then both always ready, which must give an entry
-- every cycle; a stall of the sink, which must hold the output and stop the source after two
-- entries; and a reset. Inputs change on the falling clock edge; a handshake is seen 1 ns later
-- and happens on the next rising edge.

entity compactor_slice_tb is
end entity;

architecture sim of compactor_slice_tb is

    constant WIDTH : positive := 67;
    constant COUNT : positive := 2000;

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal s_valid : std_logic := '0';
    signal s_entry : std_logic_vector(WIDTH - 1 downto 0) := (others => '0');
    signal s_ready : std_logic;
    signal m_valid : std_logic;
    signal m_entry : std_logic_vector(WIDTH - 1 downto 0);
    signal m_ready : std_logic := '0';

    signal taken : natural := 0;  -- entries the sink took

    function entry(n : natural) return std_logic_vector is
    begin
        return std_logic_vector(to_unsigned(n, WIDTH));
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    dut : entity work.compactor_slice
        generic map (
            WIDTH => WIDTH
        )
        port map (
            aclk    => aclk,
            aresetn => aresetn,
            s_valid => s_valid,
            s_entry => s_entry,
            s_ready => s_ready,
            m_valid => m_valid,
            m_entry => m_entry,
            m_ready => m_ready
        );

    stimulus : process
        variable seed1, seed2 : positive := 11;
        variable r            : real;
        variable n            : natural := 0;  -- entries the source sent
        variable cycles       : natural;
    begin
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);
        aresetn <= '1';

        -- 1: random pauses on both sides
        while n < COUNT loop
            uniform(seed1, seed2, r);
            s_valid <= '1' when r < 0.6 else '0';
            s_entry <= entry(n);
            uniform(seed1, seed2, r);
            m_ready <= '1' when r < 0.6 else '0';
            wait for 1 ns;
            if s_valid = '1' and s_ready = '1' then
                n := n + 1;
            end if;
            wait until falling_edge(aclk);
        end loop;
        s_valid <= '0';
        m_ready <= '1';
        for i in 1 to 3 loop
            wait until falling_edge(aclk);
        end loop;
        assert taken = COUNT and m_valid = '0'
            report "1: taken " & integer'image(taken) & " of " & integer'image(COUNT)
            severity error;

        -- 2: both always ready: an entry every cycle
        s_valid <= '1';
        cycles  := 0;
        while n < 2 * COUNT loop
            s_entry <= entry(n);
            wait for 1 ns;
            assert s_ready = '1' report "2: not ready" severity error;
            n      := n + 1;
            cycles := cycles + 1;
            wait until falling_edge(aclk);
        end loop;
        s_valid <= '0';
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);
        assert taken = 2 * COUNT and cycles = COUNT
            report "2: taken " & integer'image(taken) & " in " & integer'image(cycles) & " cycles"
            severity error;

        -- 3: the sink stalls: the output holds, the source stops after two entries
        m_ready <= '0';
        s_valid <= '1';
        for i in 1 to 5 loop
            s_entry <= entry(n);
            wait for 1 ns;
            if s_ready = '1' then
                n := n + 1;
            end if;
            wait until falling_edge(aclk);
        end loop;
        assert n = 2 * COUNT + 2 and s_ready = '0' and m_valid = '1'
               and m_entry = entry(2 * COUNT)
            report "3: stall: " & integer'image(n - 2 * COUNT) & " taken in" severity error;
        s_valid <= '0';
        m_ready <= '1';
        for i in 1 to 3 loop
            wait until falling_edge(aclk);
        end loop;
        assert taken = 2 * COUNT + 2 and m_valid = '0' and s_ready = '1'
            report "3: after the stall, taken " & integer'image(taken) severity error;

        -- 4: a reset empties both registers
        m_ready <= '0';
        s_valid <= '1';
        s_entry <= entry(n);
        wait until falling_edge(aclk);
        s_entry <= entry(n + 1);
        wait until falling_edge(aclk);
        assert m_valid = '1' and s_ready = '0' report "4: not full" severity error;
        s_valid <= '0';
        aresetn <= '0';
        wait until falling_edge(aclk);
        aresetn <= '1';
        assert m_valid = '0' and s_ready = '1' report "4: not empty after reset" severity error;

        report "compactor_slice_tb: done";
        done <= true;
        wait;
    end process;

    -- Each entry taken must be the next one
    sink : process
    begin
        wait until falling_edge(aclk);
        wait for 1 ns;
        if aresetn = '1' and m_valid = '1' and m_ready = '1' then
            assert m_entry = entry(taken)
                report "entry " & integer'image(to_integer(unsigned(m_entry))) & ", expected "
                       & integer'image(taken) severity error;
            taken <= taken + 1;
        end if;
    end process;

end architecture;
