library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.env.finish;

-- Back end FIFO testbench
--
-- Directed and random tests of backend_fifo against a model of its two flags
-- (the slots in the memory, the output register's), the slots coming out in
-- the order pushed, each once. Slot k pushed is k on WIDTH bits; execute's
-- side pops only a valid slot. Inputs change and outputs are checked on the
-- falling clock edge.

entity backend_fifo_tb is
    generic (
        DEPTH : positive := 4
    );
end entity;

architecture sim of backend_fifo_tb is

    constant WIDTH : positive := 16;

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal clear : std_logic := '0';
    signal push  : std_logic := '0';
    signal data  : std_logic_vector(WIDTH - 1 downto 0) := (others => '0');
    signal full  : std_logic;
    signal valid : std_logic;
    signal head  : std_logic_vector(WIDTH - 1 downto 0);
    signal pop   : std_logic := '0';

    -- The model
    signal m_count : natural := 0;        -- slots in the memory
    signal m_out   : std_logic := '0';    -- the output register holds a slot
    signal pushed  : natural := 0;        -- slots pushed since the last clear
    signal popped  : natural := 0;        -- slots popped since the last clear

    function slot(k : natural) return std_logic_vector is
    begin
        return std_logic_vector(to_unsigned(k mod 2 ** WIDTH, WIDTH));
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 2 ms;
        assert done report "backend_fifo_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.backend_fifo
        generic map (
            WIDTH => WIDTH,
            DEPTH => DEPTH
        )
        port map (
            aclk => aclk, aresetn => aresetn, i_clear => clear,
            i_push => push, i_data => data, o_full => full,
            o_valid => valid, o_data => head, i_pop => pop
        );

    model : process(aclk)
        variable m_full, took, load : boolean;
    begin
        if rising_edge(aclk) then
            m_full := m_count = DEPTH;
            took   := push = '1' and not m_full;
            load   := m_count /= 0 and (m_out = '0' or pop = '1');
            if aresetn = '0' or clear = '1' then
                m_count <= 0;
                m_out   <= '0';
                pushed  <= 0;
                popped  <= 0;
            else
                if took and not load then
                    m_count <= m_count + 1;
                elsif load and not took then
                    m_count <= m_count - 1;
                end if;
                if load then
                    m_out <= '1';
                elsif pop = '1' then
                    m_out <= '0';
                end if;
                if took then
                    pushed <= pushed + 1;
                end if;
                if pop = '1' then
                    popped <= popped + 1;
                end if;
            end if;
        end if;
    end process;

    data <= slot(pushed);

    stimulus : process
        variable s1, s2 : positive := 7;
        variable x      : real;

        procedure check is
        begin
            assert (full = '1') = (m_count = DEPTH)
                report "backend_fifo_tb: o_full is " & std_logic'image(full) severity error;
            assert valid = m_out
                report "backend_fifo_tb: o_valid is " & std_logic'image(valid) severity error;
            if valid = '1' then
                assert head = slot(popped)
                    report "backend_fifo_tb: slot " & integer'image(to_integer(unsigned(head)))
                           & " out, " & integer'image(popped) & " expected" severity error;
            end if;
            assert popped <= pushed report "backend_fifo_tb: a slot popped twice" severity error;
        end procedure;

        -- One cycle: push and pop with these chances (a pop only of a valid slot)
        procedure step(p_push, p_pop : real) is
        begin
            wait until falling_edge(aclk);
            check;
            uniform(s1, s2, x);
            push <= '0';
            if x < p_push then
                push <= '1';
            end if;
            uniform(s1, s2, x);
            pop <= '0';
            if x < p_pop and valid = '1' then
                pop <= '1';
            end if;
        end procedure;

        procedure idle(cycles : natural) is
        begin
            for i in 1 to cycles loop
                step(0.0, 0.0);
            end loop;
        end procedure;

    begin
        wait until falling_edge(aclk);
        aresetn <= '1';

        -- 1. Empty after reset
        idle(3);
        assert full = '0' and valid = '0' report "backend_fifo_tb: not empty" severity error;

        -- 2. Pushes every cycle, no pop: DEPTH slots in the memory and one out, then full
        for i in 1 to DEPTH + 6 loop
            step(1.0, 0.0);
        end loop;
        idle(3);
        assert full = '1' and valid = '1' and pushed = DEPTH + 1
            report "backend_fifo_tb: " & integer'image(pushed) & " slots taken, "
                   & integer'image(DEPTH + 1) & " expected" severity error;

        -- 3. One pop: room for one more, taken, full again
        step(0.0, 1.0);
        idle(2);
        assert full = '0' report "backend_fifo_tb: still full after a pop" severity error;
        step(1.0, 0.0);
        idle(2);
        assert full = '1' and pushed = DEPTH + 2 report "backend_fifo_tb: not refilled"
            severity error;

        -- 4. Push and pop every cycle while full: the flags hold
        for i in 1 to 20 loop
            step(1.0, 1.0);
        end loop;

        -- 5. Drain: every slot out in order
        for i in 1 to DEPTH + 6 loop
            step(0.0, 1.0);
        end loop;
        idle(3);
        assert full = '0' and valid = '0' and popped = pushed
            report "backend_fifo_tb: not drained" severity error;

        -- 6. Random traffic: filling, balanced, draining
        for i in 1 to 3000 loop
            step(0.8, 0.3);
        end loop;
        for i in 1 to 3000 loop
            step(0.5, 0.5);
        end loop;
        for i in 1 to 3000 loop
            step(0.3, 0.8);
        end loop;

        -- 7. Clear while full drops every slot
        for i in 1 to DEPTH + 6 loop
            step(1.0, 0.0);
        end loop;
        wait until falling_edge(aclk);
        check;
        push  <= '0';
        clear <= '1';
        wait until falling_edge(aclk);
        clear <= '0';
        idle(3);
        assert full = '0' and valid = '0' and pushed = 0 report "backend_fifo_tb: not cleared"
            severity error;
        for i in 1 to 500 loop
            step(0.7, 0.5);
        end loop;

        -- 8. Reset in the middle of traffic
        wait until falling_edge(aclk);
        aresetn <= '0';
        push    <= '1';
        pop     <= '0';
        wait until falling_edge(aclk);
        aresetn <= '1';
        push    <= '0';
        idle(3);
        assert full = '0' and valid = '0' report "backend_fifo_tb: not reset" severity error;
        for i in 1 to 500 loop
            step(0.7, 0.5);
        end loop;

        report "backend_fifo_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
