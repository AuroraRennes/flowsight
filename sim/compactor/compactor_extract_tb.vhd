library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

use work.drain_pkg.all;
use work.compactor_pkg.all;

-- Extractor testbench
--
-- Directed cases from short traces of an A53 traced in [LOW, HIGH), as entries, each against
-- the literal events it gives. Every case runs once with both streams always ready, then once
-- with gaps on the entries and stalls on the events, then both again with the queue's pairing:
-- atoms whose only E is the last and the address after them as one BRANCH entry, for the same
-- events. Enable is pulsed before each case so it starts with the position unknown. Then the
-- counters, and a reset with an event held.

entity compactor_extract_tb is
end entity;

architecture sim of compactor_extract_tb is

    subtype entry_t is std_logic_vector(ENTRY_WIDTH - 1 downto 0);
    subtype event_t is std_logic_vector(63 downto 0);
    type entries_t is array (natural range <>) of entry_t;
    type events_t is array (natural range <>) of event_t;

    constant LOW    : std_logic_vector(63 downto 0) := x"0000AAAAAAAA0000";
    constant HIGH   : std_logic_vector(63 downto 0) := x"0000AAAAAABB4000";
    constant VECTOR : std_logic_vector(63 downto 0) := x"FFFF800080010C00";
    constant NONE   : events_t(1 to 0) := (others => (others => '0'));

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal enable     : std_logic := '1';
    signal trace_low  : std_logic_vector(63 downto 0) := LOW;
    signal trace_high : std_logic_vector(63 downto 0) := HIGH;
    signal trace_bias : std_logic_vector(63 downto 0) := LOW;

    signal s_valid : std_logic := '0';
    signal s_entry : entry_t   := (others => '0');
    signal s_ready : std_logic;

    signal m_valid : std_logic;
    signal m_data  : event_t;
    signal m_ready : std_logic := '0';

    signal atoms_outside, events, overflows, errors : std_logic_vector(31 downto 0);

    -- The case: its entries and the events expected
    signal tnum     : natural := 0;
    signal mode     : natural := 0;  -- 0 always ready, 1 gaps and stalls, 2 events blocked
    signal paired   : boolean := false;
    signal ins      : entries_t(0 to 15);
    signal ins_n    : natural := 0;
    signal exp      : events_t(0 to 15);
    signal exp_n    : natural := 0;
    signal exp_base : natural := 0;
    signal go       : boolean := false;
    signal src_done : boolean := false;

    -- From the sink
    signal got     : natural := 0;
    signal got_ovf : natural := 0;
    signal got_err : natural := 0;

    -- Atoms, oldest first
    function atoms(s : string) return entry_t is
        variable bits : std_logic_vector(23 downto 0) := (others => '0');
    begin
        for i in 0 to s'length - 1 loop
            if s(s'low + i) = 'E' then
                bits(i) := '1';
            end if;
        end loop;
        return ENTRY_ATOMS & 64x"0" & std_logic_vector(to_unsigned(s'length, 5)) & bits;
    end function;

    function exception(t : natural) return entry_t is
    begin
        return ENTRY_EXCEPTION & 88x"0" & std_logic_vector(to_unsigned(t, 5));
    end function;

    function address(a : std_logic_vector(63 downto 0)) return entry_t is
    begin
        return ENTRY_ADDRESS & 29x"0" & a;
    end function;

    -- An address in the range
    function at(offset : natural) return entry_t is
    begin
        return ENTRY_ADDRESS & 29x"0" & std_logic_vector(unsigned(LOW) + offset);
    end function;

    -- Whether an entry is atoms whose only E is the last
    function waits(e : entry_t) return boolean is
        variable n : natural;
    begin
        n := to_integer(unsigned(e(28 downto 24)));
        if e(95 downto 93) /= ENTRY_ATOMS or n = 0 then
            return false;
        end if;
        for i in 0 to n - 2 loop
            if e(i) = '1' then
                return false;
            end if;
        end loop;
        return e(n - 1) = '1';
    end function;

    function branch(s : string; target : std_logic_vector(31 downto 0)) return event_t is
        variable e : entry_t := atoms(s);
    begin
        return KIND_BRANCH & e(28 downto 24) & e(23 downto 0) & target;
    end function;

    function atoms_event(s : string) return event_t is
        variable e : entry_t := atoms(s);
    begin
        return KIND_ATOMS & e(28 downto 24) & e(23 downto 0) & x"00000000";
    end function;

    function exception_event(t : natural; target : std_logic_vector(31 downto 0)) return event_t is
    begin
        return KIND_EXCEPTION & std_logic_vector(to_unsigned(t, 5)) & x"000000" & target;
    end function;

    function error_event(code : natural) return event_t is
    begin
        return KIND_ERROR & std_logic_vector(to_unsigned(code, 5)) & 56x"0";
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    dut : entity work.compactor_extract
        port map (
            aclk => aclk, aresetn => aresetn,
            i_enable => enable, i_trace_low => trace_low, i_trace_high => trace_high,
            i_trace_bias => trace_bias,
            s_valid => s_valid, s_entry => s_entry, s_ready => s_ready,
            m_event_tvalid => m_valid, m_event_tdata => m_data, m_event_tready => m_ready,
            o_atoms_outside => atoms_outside, o_events => events, o_overflows => overflows,
            o_errors => errors
        );

    -- The case's entries, one held until taken, with gaps in mode 1
    source : process
        variable s1, s2 : positive := 3;
        variable r      : real;
    begin
        wait on go;
        for i in 0 to ins_n - 1 loop
            if mode = 1 then
                loop
                    uniform(s1, s2, r);
                    exit when r < 0.5;
                    s_valid <= '0';
                    wait until falling_edge(aclk);
                end loop;
            end if;
            s_valid <= '1';
            s_entry <= ins(i);
            wait until rising_edge(aclk) and s_ready = '1';
            wait until falling_edge(aclk);
        end loop;
        s_valid  <= '0';
        src_done <= not src_done;
    end process;

    ready : process
        variable s1, s2 : positive := 11;
        variable r      : real;
    begin
        wait until falling_edge(aclk);
        uniform(s1, s2, r);
        if mode = 0 then
            m_ready <= '1';
        elsif mode = 1 and r < 0.4 then
            m_ready <= '1';
        else
            m_ready <= '0';
        end if;
    end process;

    -- Each event taken, against the case's next
    sink : process(aclk)
        variable k : natural;
    begin
        if rising_edge(aclk) then
            if m_valid = '1' and m_ready = '1' then
                k := got - exp_base;
                assert k < exp_n
                    report integer'image(tnum) & ": extra event " & to_hstring(m_data)
                    severity error;
                if k < exp_n then
                    assert m_data = exp(k)
                        report integer'image(tnum) & ": event " & integer'image(k) & " "
                            & to_hstring(m_data) & ", expected " & to_hstring(exp(k))
                        severity error;
                end if;
                got <= got + 1;
                if m_data(63 downto 61) = KIND_OVERFLOW then
                    got_ovf <= got_ovf + 1;
                end if;
                if m_data(63 downto 61) = KIND_ERROR then
                    got_err <= got_err + 1;
                end if;
            end if;
        end if;
    end process;

    stimulus : process

        -- Loads a case, its atoms and their target paired when paired
        procedure load(i : entries_t; e : events_t) is
            variable n    : natural := 0;
            variable cur  : entry_t;
            variable last : entry_t;
        begin
            for k in 0 to i'length - 1 loop
                cur := i(i'low + k);
                if paired and n > 0 and waits(last) and cur(95 downto 93) = ENTRY_ADDRESS then
                    last := ENTRY_BRANCH & last(28 downto 0) & cur(63 downto 0);
                    ins(n - 1) <= last;
                else
                    ins(n) <= cur;
                    last   := cur;
                    n      := n + 1;
                end if;
            end loop;
            for k in 0 to e'length - 1 loop
                exp(k) <= e(e'low + k);
            end loop;
            ins_n <= n;
            exp_n <= e'length;
        end procedure;

        -- Runs the loaded case, after an enable pulse when forget
        procedure run(t : natural; forget : boolean) is
        begin
            tnum <= t;
            if forget then
                enable <= '0';
                wait until falling_edge(aclk);
                enable <= '1';
            end if;
            wait until falling_edge(aclk);
            exp_base <= got;
            go       <= not go;
            wait on src_done;
            for i in 1 to 40 loop
                wait until falling_edge(aclk);
            end loop;
            assert got - exp_base = exp_n
                report integer'image(t) & ": " & integer'image(got - exp_base)
                    & " events, expected " & integer'image(exp_n)
                severity error;
        end procedure;

    begin
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);
        aresetn <= '1';

        for round in 0 to 3 loop
            mode   <= round mod 2;
            paired <= round >= 2;
            wait until falling_edge(aclk);

            -- 1. Atoms ending in E take the next address as target
            load((at(16#DB00#), atoms("NNE"), at(16#D9E0#), atoms("NN"), atoms("E"), at(16#D5A8#)),
                 (branch("", x"0000DB00"), branch("NNE", x"0000D9E0"), atoms_event("NN"),
                  branch("E", x"0000D5A8")));
            run(1, true);

            -- 2. Atoms outside the range are dropped until execution comes back (4 atoms)
            load((at(16#D5C0#), atoms("E"), address(x"0000FFFFF7FD4CE8"), atoms("EEN"), atoms("E"),
                  at(16#D5D4#)),
                 (branch("", x"0000D5C0"), branch("E", OUTSIDE), branch("", x"0000D5D4")));
            run(2, true);

            -- 3. A trap: the branch, then where execution resumes; the kernel; back one further
            load((at(16#3800#), atoms("NE"), exception(3), at(16#3900#), address(VECTOR),
                  at(16#3904#)),
                 (branch("", x"00003800"), branch("NE", x"00003900"),
                  exception_event(3, x"00003900"), branch("", x"00003904")));
            run(3, true);

            -- 4. An IRQ right after a branch, at its target, then two with their branch
            load((at(16#DB34#), atoms("E"), at(16#DB44#), exception(16#E#), at(16#DB44#),
                  address(VECTOR), at(16#DB50#), atoms("NE"), exception(16#E#), at(16#DB60#),
                  at(16#DB70#), atoms("E"), exception(3), at(16#DB80#)),
                 (branch("", x"0000DB34"), branch("E", x"0000DB44"),
                  exception_event(16#E#, x"0000DB44"), branch("", x"0000DB50"),
                  branch("NE", x"0000DB60"), exception_event(16#E#, x"0000DB60"),
                  branch("", x"0000DB70"), branch("E", x"0000DB80"),
                  exception_event(3, x"0000DB80")));
            run(4, true);

            -- 5. An exception outside the range gives nothing
            load((address(x"0000FFFFF7FD47AC"), exception(16#C#), address(x"0000FFFFF7FD47B0"),
                  address(VECTOR)),
                 NONE);
            run(5, true);

            -- 6. An E before the last atom
            load((at(0), atoms("EN")), (branch("", x"00000000"), error_event(1)));
            run(6, true);

            -- 7. An E without an address, the next atoms dropped (1 atom)
            load((at(0), atoms("E"), atoms("N")), (branch("", x"00000000"), error_event(2)));
            run(7, true);

            -- 8. Offsets that do not fit in 32 bits: too far, OUTSIDE itself, below the bias
            trace_bias <= (others => '0');
            load((0 => at(0)), (0 => error_event(3)));
            run(8, true);
            trace_bias <= LOW;
            trace_low  <= x"0000AAAAAAA9FFF0";
            trace_high <= x"0000AAACAAAA0000";
            load((address(x"0000AAABAAA9FFFE"), address(x"0000AAABAAA9FFFF"), at(4),
                  address(x"0000AAAAAAA9FFFC")),
                 (branch("", x"FFFFFFFE"), error_event(3), branch("", x"00000004"),
                  error_event(3)));
            run(8, true);

            -- 9. An address too wide for waiting atoms and exception: one error, the position lost
            --    (1 atom)
            load((at(0), atoms("E"), exception(3), address(x"0000AAABAAAA0000"), atoms("N"),
                  at(16#10#)),
                 (branch("", x"00000000"), error_event(3), branch("", x"00000010")));
            run(9, true);
            trace_low  <= LOW;
            trace_high <= HIGH;

            -- 10. An overflow forgets where execution is (3 atoms)
            load((at(0), atoms("E"), (ENTRY_OVERFLOW & 93x"0"), atoms("NNE"), at(16#40#)),
                 (branch("", x"00000000"), KIND_OVERFLOW & 61x"0", branch("", x"00000040")));
            run(10, true);

            -- 11. So do the slots the queue dropped (1 atom)
            load((at(0), (ENTRY_LOST & 69x"0" & x"0003E8"), atoms("N"), at(8)),
                 (branch("", x"00000000"), KIND_LOST & 5x"0" & x"0003E8" & x"00000000",
                  branch("", x"00000008")));
            run(11, true);

            -- 12. Waiting atoms and exception, execution resumes outside: the branch only (1 atom)
            load((at(0), atoms("E"), exception(16#E#), address(x"0000FFFFF7FD4CE8"), atoms("N")),
                 (branch("", x"00000000"), branch("E", OUTSIDE)));
            run(12, true);

            -- 13. The range's ends: leaving without a branch, outside, back at LOW
            load((at(0), address(HIGH), address(x"0000AAAAAABB4004"), at(0)),
                 (branch("", x"00000000"), branch("", OUTSIDE), branch("", x"00000000")));
            run(13, true);

            -- 14. The longest packets: format 3 ending in E, format 5 all N, format 6 at 24 atoms
            --     (23 E, then N) breaking the E-last rule
            load((at(0), atoms("NNE"), at(16#10#), atoms("NNNNN"),
                  atoms("EEEEEEEEEEEEEEEEEEEEEEEN")),
                 (branch("", x"00000000"), branch("NNE", x"00000010"), atoms_event("NNNNN"),
                  error_event(1)));
            run(14, true);

            -- 15. The position stays from one case to the next, until enable rises (1 atom)
            load((0 => at(0)), (0 => branch("", x"00000000")));
            run(15, true);
            load((0 => atoms("N")), (0 => atoms_event("N")));
            run(15, false);
            load((0 => atoms("N")), NONE);
            run(15, true);

            -- 16. Atoms ending in E while others wait for their target, theirs in the range, then
            --     outside it, where the position is unknown and gives nothing (4 atoms)
            load((at(0), atoms("E"), atoms("NE"), at(16#20#)),
                 (branch("", x"00000000"), error_event(2), branch("", x"00000020")));
            run(16, true);
            load((at(0), atoms("E"), atoms("NE"), address(x"0000FFFFF7FD4CE8"), at(16#24#)),
                 (branch("", x"00000000"), error_event(2), branch("", x"00000024")));
            run(16, true);

            -- 17. Atoms ending in E while an exception waits for its address
            load((at(0), exception(3), atoms("E"), at(16#30#)),
                 (branch("", x"00000000"), branch("E", x"00000030"),
                  exception_event(3, x"00000030")));
            run(17, true);
        end loop;

        -- 18. The counters: 16 atoms dropped a round
        assert to_integer(unsigned(atoms_outside)) = 64
            report "18: atoms outside " & integer'image(to_integer(unsigned(atoms_outside)))
            severity error;
        assert to_integer(unsigned(events)) = got and to_integer(unsigned(overflows)) = got_ovf
               and to_integer(unsigned(errors)) = got_err and got_ovf = 4 and got_err = 36
            report "18: events " & integer'image(to_integer(unsigned(events))) & "/"
                & integer'image(got) & ", overflows " & integer'image(got_ovf) & ", errors "
                & integer'image(got_err)
            severity error;

        -- 19. A reset drops the event held and the position, and clears the counters
        mode <= 2;
        load((0 => at(0)), NONE);
        run(19, true);
        assert m_valid = '1' and m_data = branch("", x"00000000") report "19: held" severity error;
        aresetn <= '0';
        wait until falling_edge(aclk);
        aresetn <= '1';
        wait for 1 ns;
        assert m_valid = '0' and unsigned(atoms_outside) = 0 and unsigned(events) = 0
               and unsigned(overflows) = 0 and unsigned(errors) = 0
            report "19: after reset" severity error;
        mode <= 0;
        load((atoms("N"), at(4)), (0 => branch("", x"00000004")));
        run(19, false);
        assert to_integer(unsigned(atoms_outside)) = 1 report "19: atoms outside" severity error;

        report "compactor_extract_tb: done";
        done <= true;
        wait;
    end process;

end architecture;
