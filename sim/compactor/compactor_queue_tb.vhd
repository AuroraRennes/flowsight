library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

use work.compactor_pkg.all;

-- Slot queue testbench
--
-- Directed checks of each entry kind and of the pairing of atoms with their target against
-- literal entries, then random traffic and reader stalls that fill the queue, enable low, and a
-- reset in the middle of traffic. A model of the queue samples the DUT's inputs on each rising
-- edge, writes them one edge later, and checks m_valid and every entry taken. Inputs change on
-- the falling clock edge.

entity compactor_queue_tb is
end entity;

architecture sim of compactor_queue_tb is

    constant DEPTH : positive := 16;

    subtype entry_t is std_logic_vector(ENTRY_WIDTH - 1 downto 0);
    type entries_t is array (natural range <>) of entry_t;
    type v4 is array (0 to 3) of std_logic;
    type a64 is array (0 to 3) of std_logic_vector(63 downto 0);
    type a24 is array (0 to 3) of std_logic_vector(23 downto 0);
    type a5 is array (0 to 3) of std_logic_vector(4 downto 0);

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal enable   : std_logic := '1';
    signal atom_v   : v4  := (others => '0');
    signal exc_v    : v4  := (others => '0');
    signal addr_v   : v4  := (others => '0');
    signal addr     : a64 := (others => (others => '0'));
    signal elems    : a24 := (others => (others => '0'));
    signal nb       : a5  := (others => (others => '0'));
    signal exc_type : a5  := (others => (others => '0'));
    signal overflow : std_logic_vector(2 downto 0) := "000";

    signal m_valid : std_logic;
    signal m_entry : entry_t;
    signal m_ready : std_logic := '0';

    signal slots_dropped : std_logic_vector(31 downto 0);
    signal queue_peak    : std_logic_vector(15 downto 0);

    -- From the model, for the stimulus
    signal lost_seen : natural := 0;  -- sum of the LOST counts taken
    signal losts     : natural := 0;  -- LOST entries taken
    signal grown     : natural := 0;  -- cycles a LOST entry grew in place
    signal held      : natural := 0;  -- entries in the queue
    signal branches  : natural := 0;  -- BRANCH entries taken
    signal rejoined  : natural := 0;  -- targets joined to the last entry of the cycle before

    function lost_entry(n : natural) return entry_t is
    begin
        return ENTRY_LOST & 69x"0" & std_logic_vector(to_unsigned(n, 24));
    end function;

    -- Whether an entry is atoms whose only E is the last
    function waits(e : entry_t) return boolean is
        variable n : natural;
    begin
        n := to_integer(unsigned(e(28 downto 24)));
        if e(95 downto 93) /= ENTRY_ATOMS or n = 0 or n > 24 then
            return false;
        end if;
        for i in 0 to n - 2 loop
            if e(i) = '1' then
                return false;
            end if;
        end loop;
        return e(n - 1) = '1';
    end function;

    function branch(atoms, target : entry_t) return entry_t is
    begin
        return ENTRY_BRANCH & atoms(28 downto 0) & target(63 downto 0);
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    dut : entity work.compactor_queue
        generic map (DEPTH => DEPTH)
        port map (
            aclk => aclk, aresetn => aresetn, i_enable => enable,
            i_atom_valid0 => atom_v(0), i_exception_valid0 => exc_v(0), i_address_valid0 => addr_v(0),
            i_address_reg_0_0 => addr(0), i_atom_elements0 => elems(0), i_atom_nb0 => nb(0),
            i_exception_type0 => exc_type(0),
            i_atom_valid1 => atom_v(1), i_exception_valid1 => exc_v(1), i_address_valid1 => addr_v(1),
            i_address_reg_0_1 => addr(1), i_atom_elements1 => elems(1), i_atom_nb1 => nb(1),
            i_exception_type1 => exc_type(1),
            i_atom_valid2 => atom_v(2), i_exception_valid2 => exc_v(2), i_address_valid2 => addr_v(2),
            i_address_reg_0_2 => addr(2), i_atom_elements2 => elems(2), i_atom_nb2 => nb(2),
            i_exception_type2 => exc_type(2),
            i_atom_valid3 => atom_v(3), i_exception_valid3 => exc_v(3), i_address_valid3 => addr_v(3),
            i_address_reg_0_3 => addr(3), i_atom_elements3 => elems(3), i_atom_nb3 => nb(3),
            i_exception_type3 => exc_type(3),
            i_overflow_count => overflow,
            m_valid => m_valid, m_entry => m_entry, m_ready => m_ready,
            o_slots_dropped => slots_dropped, o_queue_peak => queue_peak
        );

    model : process(aclk)
        variable q        : entries_t(0 to DEPTH - 1);
        variable head     : natural := 0;
        variable count    : natural := 0;
        variable tail     : natural;
        variable cyc      : entries_t(0 to 3);  -- sampled at the last edge
        variable cyc_n    : natural := 0;
        variable cyc_s    : natural := 0;      -- the slots in them, for the LOST counts
        variable gap      : boolean := false;  -- a cycle with enable low since the last write
        variable pairs    : boolean;
        variable new_n    : natural;
        variable dropping : boolean := false;
        variable lost_at  : natural := 0;
        variable lost_n   : natural := 0;
        variable written  : natural;
        variable popped   : natural;
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                head := 0; count := 0; cyc_n := 0; cyc_s := 0; dropping := false; gap := false;
                lost_seen <= 0; losts <= 0; grown <= 0; branches <= 0; rejoined <= 0;
            else
                assert (m_valid = '1') = (count /= 0) report "queue: m_valid" severity error;

                -- The entry taken, as it was before this edge
                popped := 0;
                if m_ready = '1' and count /= 0 then
                    assert m_entry = q(head)
                        report "queue: entry " & to_hstring(m_entry) & ", expected " & to_hstring(q(head))
                        severity error;
                    if q(head)(95 downto 93) = ENTRY_BRANCH then
                        branches <= branches + 1;
                    end if;
                    if q(head)(95 downto 93) = ENTRY_LOST then
                        lost_seen <= lost_seen + to_integer(unsigned(q(head)(23 downto 0)));
                        losts     <= losts + 1;
                    end if;
                    popped := 1;
                end if;

                -- The last edge's entries: the first joining the last entry still held if it is
                -- its target, written leaving one free, else counted in a LOST entry
                tail  := (head + count) mod DEPTH;
                pairs := count - popped >= 1 and not gap and cyc_n > 0
                         and waits(q((tail + DEPTH - 1) mod DEPTH))
                         and cyc(0)(95 downto 93) = ENTRY_ADDRESS;
                new_n := cyc_n;
                if pairs then
                    new_n := cyc_n - 1;
                end if;
                if count + new_n + 1 <= DEPTH then
                    if pairs then
                        q((tail + DEPTH - 1) mod DEPTH) := branch(q((tail + DEPTH - 1) mod DEPTH),
                                                                  cyc(0));
                        rejoined <= rejoined + 1;
                    end if;
                    for j in 0 to new_n - 1 loop
                        q((tail + j) mod DEPTH) := cyc(cyc_n - new_n + j);
                    end loop;
                    written  := new_n;
                    dropping := false;
                    if new_n > 0 then
                        gap := false;
                    end if;
                elsif dropping then
                    lost_n     := lost_n + cyc_s;
                    q(lost_at) := lost_entry(lost_n);
                    written    := 0;
                    grown      <= grown + 1;
                else
                    lost_at  := tail;
                    lost_n   := cyc_s;
                    q(tail)  := lost_entry(lost_n);
                    written  := 1;
                    dropping := true;
                end if;
                head  := (head + popped) mod DEPTH;
                count := count + written - popped;

                -- This edge's sample, the overflow first, an address joining the atoms before it
                cyc_n := 0;
                cyc_s := 0;
                if overflow /= "000" then
                    cyc(0) := ENTRY_OVERFLOW & 93x"0";
                    cyc_n  := 1;
                    cyc_s  := 1;
                end if;
                for k in 0 to 3 loop
                    if atom_v(k) = '1' then
                        cyc(cyc_n) := ENTRY_ATOMS & 64x"0" & nb(k) & elems(k);
                        cyc_n := cyc_n + 1;
                        cyc_s := cyc_s + 1;
                    elsif exc_v(k) = '1' then
                        cyc(cyc_n) := ENTRY_EXCEPTION & 88x"0" & exc_type(k);
                        cyc_n := cyc_n + 1;
                        cyc_s := cyc_s + 1;
                    elsif addr_v(k) = '1' then
                        if cyc_n > 0 and waits(cyc(cyc_n - 1)) then
                            cyc(cyc_n - 1) := branch(cyc(cyc_n - 1),
                                                     ENTRY_ADDRESS & 29x"0" & addr(k));
                        else
                            cyc(cyc_n) := ENTRY_ADDRESS & 29x"0" & addr(k);
                            cyc_n := cyc_n + 1;
                        end if;
                        cyc_s := cyc_s + 1;
                    end if;
                end loop;
                if enable = '0' then
                    cyc_n := 0;
                    cyc_s := 0;
                    gap   := true;
                end if;
            end if;
            held <= count;
        end if;
    end process;

    stimulus : process
        variable s1, s2 : positive := 7;
        variable r      : real;
        variable before : natural;
        variable atom_k : boolean := false;  -- the last slot driven was atoms

        -- One random cycle of the decoder: each slot an atom, an exception or an address with
        -- probability density, mostly an address after atoms, sometimes an overflow (then at
        -- most 3 other slots)
        procedure drive(density : real) is
            variable used : natural := 0;
            variable w, v : real;
            variable n    : natural;
        begin
            atom_v <= (others => '0'); exc_v <= (others => '0'); addr_v <= (others => '0');
            overflow <= "000";
            uniform(s1, s2, r);
            if r < 0.02 then
                overflow <= "001";
                used := 1;
            end if;
            for k in 0 to 3 loop
                uniform(s1, s2, r);
                if r < density and used < 4 then
                    used := used + 1;
                    uniform(s1, s2, w);
                    if atom_k then
                        w := 0.4 + w * 0.6;
                    end if;
                    atom_k := w < 0.5;
                    if w < 0.5 then
                        atom_v(k) <= '1';
                    elsif w < 0.6 then
                        exc_v(k) <= '1';
                    else
                        addr_v(k) <= '1';
                    end if;
                end if;
                uniform(s1, s2, w);
                addr(k)(31 downto 0)  <= std_logic_vector(to_unsigned(integer(w * 2.0 ** 30), 32));
                uniform(s1, s2, w);
                addr(k)(63 downto 32) <= std_logic_vector(to_unsigned(integer(w * 2.0 ** 30), 32));
                uniform(s1, s2, w);
                uniform(s1, s2, v);
                n := integer(w * 23.0) + 1;
                elems(k)    <= std_logic_vector(to_unsigned(integer(w * 2.0 ** 23), 24));
                if v < 0.5 then
                    -- Ending in their only E, as atoms before a target mostly are
                    elems(k)        <= (others => '0');
                    elems(k)(n - 1) <= '1';
                end if;
                nb(k)       <= std_logic_vector(to_unsigned(n, 5));
                exc_type(k) <= std_logic_vector(to_unsigned(integer(w * 31.0), 5));
            end loop;
        end procedure;

        procedure idle is
        begin
            atom_v <= (others => '0'); exc_v <= (others => '0'); addr_v <= (others => '0');
            overflow <= "000";
        end procedure;

        -- Takes the head entry, checked against e
        procedure take(e : entry_t; what : string) is
        begin
            assert m_valid = '1' and m_entry = e
                report "1: " & what & ": " & to_hstring(m_entry) & ", expected " & to_hstring(e)
                severity error;
            m_ready <= '1';
            wait until falling_edge(aclk);
            m_ready <= '0';
        end procedure;

    begin
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);
        aresetn <= '1';
        wait until falling_edge(aclk);

        -- 1. Each kind, in each slot, against literal entries
        atom_v(2) <= '1'; nb(2) <= "00101"; elems(2) <= x"00001A";
        wait until falling_edge(aclk);
        idle;
        exc_v(0) <= '1'; exc_type(0) <= "01110";
        addr_v(3) <= '1'; addr(3) <= x"FFFF800080010C00";
        overflow <= "010";
        wait until falling_edge(aclk);
        idle;
        addr_v(0) <= '1'; addr(0) <= x"0000000000400010";
        atom_v(1) <= '1'; nb(1) <= "11000"; elems(1) <= x"FFFFFF";
        exc_v(2) <= '1'; exc_type(2) <= "00011";
        atom_v(3) <= '1'; nb(3) <= "00001"; elems(3) <= x"000000";
        wait until falling_edge(aclk);
        idle;
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);
        take("000" & 29x"0" & x"000000000500001A", "atoms in slot 2");
        take("011" & 29x"0" & x"0000000000000000", "overflow before its cycle");
        take("001" & 29x"0" & x"000000000000000E", "exception in slot 0");
        take("010" & 29x"0" & x"FFFF800080010C00", "address in slot 3");
        take("010" & 29x"0" & x"0000000000400010", "address in slot 0");
        take("000" & 29x"0" & x"0000000018FFFFFF", "24 atoms in slot 1");
        take("001" & 29x"0" & x"0000000000000003", "exception in slot 2");
        take("000" & 29x"0" & x"0000000001000000", "an N in slot 3");
        assert m_valid = '0' report "1: empty" severity error;

        -- 1b. Pairing: across an empty slot, into the cycle before; not after an exception, an
        --     E before the last, an overflow or a cycle with enable low
        atom_v(0) <= '1'; nb(0) <= "00011"; elems(0) <= x"000004";
        addr_v(2) <= '1'; addr(2) <= x"0000AAAAAAAA0100";
        atom_v(3) <= '1'; nb(3) <= "00001"; elems(3) <= x"000001";
        wait until falling_edge(aclk);
        idle;
        addr_v(0) <= '1'; addr(0) <= x"0000AAAAAAAA0200";
        exc_v(1) <= '1'; exc_type(1) <= "00011";
        addr_v(2) <= '1'; addr(2) <= x"0000AAAAAAAA0300";
        wait until falling_edge(aclk);
        idle;
        atom_v(0) <= '1'; nb(0) <= "00010"; elems(0) <= x"000003";
        addr_v(1) <= '1'; addr(1) <= x"0000AAAAAAAA0400";
        atom_v(3) <= '1'; nb(3) <= "00001"; elems(3) <= x"000001";
        wait until falling_edge(aclk);
        idle;
        overflow <= "001";
        addr_v(0) <= '1'; addr(0) <= x"0000AAAAAAAA0500";
        atom_v(3) <= '1'; nb(3) <= "00001"; elems(3) <= x"000001";
        wait until falling_edge(aclk);
        idle;
        enable <= '0';
        wait until falling_edge(aclk);
        enable <= '1';
        addr_v(0) <= '1'; addr(0) <= x"0000AAAAAAAA0600";
        wait until falling_edge(aclk);
        idle;
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);
        take("101" & "00011" & x"000004" & x"0000AAAAAAAA0100", "1b: in the cycle");
        take("101" & "00001" & x"000001" & x"0000AAAAAAAA0200", "1b: into the cycle before");
        take("001" & 29x"0" & x"0000000000000003", "1b: exception");
        take("010" & 29x"0" & x"0000AAAAAAAA0300", "1b: after the exception");
        take("000" & 29x"0" & x"0000000002000003", "1b: an E before the last");
        take("010" & 29x"0" & x"0000AAAAAAAA0400", "1b: after it");
        take("000" & 29x"0" & x"0000000001000001", "1b: before the overflow");
        take("011" & 93x"0", "1b: overflow");
        take("010" & 29x"0" & x"0000AAAAAAAA0500", "1b: after the overflow");
        take("000" & 29x"0" & x"0000000001000001", "1b: before enable low");
        take("010" & 29x"0" & x"0000AAAAAAAA0600", "1b: after enable low");
        assert m_valid = '0' report "1b: empty" severity error;

        -- 2. Light traffic, the reader mostly ready: nothing dropped
        for i in 1 to 1500 loop
            drive(0.08);
            uniform(s1, s2, r);
            m_ready <= '1' when r < 0.9 else '0';
            wait until falling_edge(aclk);
        end loop;
        assert unsigned(slots_dropped) = 0 report "2: dropped" severity error;

        -- 2b. Medium traffic, the reader stalled half the time: entries wait, targets join them
        for i in 1 to 3000 loop
            drive(0.15);
            uniform(s1, s2, r);
            m_ready <= '1' when r < 0.5 else '0';
            wait until falling_edge(aclk);
        end loop;
        assert branches > 150 and rejoined > 100
            report "2b: " & integer'image(branches) & " BRANCH entries, "
                & integer'image(rejoined) & " joined to the cycle before"
            severity error;

        -- 3. Heavy traffic, the reader often stalled: LOST entries, some grown in place
        for i in 1 to 4000 loop
            drive(0.5);
            uniform(s1, s2, r);
            m_ready <= '1' when r < 0.3 else '0';
            wait until falling_edge(aclk);
        end loop;
        assert unsigned(slots_dropped) /= 0 and losts > 10 and grown > 10
            report "3: no drops: " & integer'image(losts) & " LOST, " & integer'image(grown) & " grown"
            severity error;

        -- 4. Enable low: nothing taken, nothing counted
        m_ready <= '0';
        enable  <= '0';
        wait until falling_edge(aclk);
        before := to_integer(unsigned(slots_dropped));
        for i in 1 to 40 loop
            drive(0.8);
            wait until falling_edge(aclk);
        end loop;
        assert to_integer(unsigned(slots_dropped)) = before report "4: counted while disabled"
            severity error;
        enable <= '1';

        -- 5. Taken to empty: the LOST counts add up to the slots dropped
        idle;
        m_ready <= '1';
        for i in 1 to DEPTH + 4 loop
            wait until falling_edge(aclk);
        end loop;
        assert m_valid = '0' and held = 0 report "5: not empty" severity error;
        assert lost_seen = to_integer(unsigned(slots_dropped))
            report "5: LOST counts " & integer'image(lost_seen) & ", dropped "
                & integer'image(to_integer(unsigned(slots_dropped)))
            severity error;
        assert unsigned(queue_peak) = DEPTH report "5: peak" severity error;

        -- 6. Reset in the middle of traffic, then traffic again
        m_ready <= '0';
        for i in 1 to 10 loop
            drive(0.5);
            wait until falling_edge(aclk);
        end loop;
        aresetn <= '0';
        wait until falling_edge(aclk);
        aresetn <= '1';
        idle;
        wait until falling_edge(aclk);
        assert m_valid = '0' and unsigned(slots_dropped) = 0 and unsigned(queue_peak) = 0
            report "6: after reset" severity error;
        for i in 1 to 500 loop
            drive(0.3);
            uniform(s1, s2, r);
            m_ready <= '1' when r < 0.6 else '0';
            wait until falling_edge(aclk);
        end loop;
        idle;
        m_ready <= '1';
        for i in 1 to DEPTH + 4 loop
            wait until falling_edge(aclk);
        end loop;
        assert m_valid = '0' and lost_seen = to_integer(unsigned(slots_dropped))
            report "6: after traffic" severity error;

        report "compactor_queue_tb: done, " & integer'image(losts) & " LOST entries, "
            & integer'image(grown) & " grown in place, " & integer'image(branches) & " BRANCH, "
            & integer'image(rejoined) & " joined to the cycle before";
        done <= true;
        wait;
    end process;

end architecture;
