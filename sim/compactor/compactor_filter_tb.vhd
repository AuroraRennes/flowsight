library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Slot filter testbench
--
-- Directed cycles of 4 decoder slots, each checked a cycle later against the slots it should
-- keep, written one character a slot: A atom, X exception, D address, - none. The position
-- carries from one cycle to the next, so the cases run in order. Then the slots' fields and the
-- overflows going through, the counter, and a reset. Inputs change on the falling clock edge.

entity compactor_filter_tb is
end entity;

architecture sim of compactor_filter_tb is

    subtype word_t is std_logic_vector(63 downto 0);

    constant LOW    : word_t := x"0000AAAAAAAA0000";
    constant HIGH   : word_t := x"0000AAAAAABB4000";
    constant IN1    : word_t := x"0000AAAAAAAB3D48";
    constant IN2    : word_t := x"0000AAAAAAAB3D50";
    constant OUT1   : word_t := x"FFFF800080010C00";  -- the kernel
    constant OUT2   : word_t := x"0000FFFFB737F9D4";  -- a library
    constant BEFORE : word_t := x"0000AAAAAAA9FFFC";  -- the last instruction before LOW
    constant LAST   : word_t := x"0000AAAAAABB3FFC";  -- the last instruction before HIGH

    type slot_t is record
        atom, exc, addr : std_logic;
        reg             : word_t;
        elements        : std_logic_vector(23 downto 0);
        nb, typ         : std_logic_vector(4 downto 0);
    end record;
    type slots_t is array (0 to 3) of slot_t;

    constant NONE : slot_t := ('0', '0', '0', IN1, (others => '0'), "00000", "00000");

    -- Atoms, oldest first, decoded while the address was reg
    function atoms(s : string; reg : word_t) return slot_t is
        variable r : slot_t := NONE;
    begin
        for i in 0 to s'length - 1 loop
            if s(s'low + i) = 'E' then
                r.elements(i) := '1';
            end if;
        end loop;
        r.atom := '1';
        r.reg  := reg;
        r.nb   := std_logic_vector(to_unsigned(s'length, 5));
        return r;
    end function;

    function address(reg : word_t) return slot_t is
        variable r : slot_t := NONE;
    begin
        r.addr := '1';
        r.reg  := reg;
        return r;
    end function;

    function exception(t : natural; reg : word_t) return slot_t is
        variable r : slot_t := NONE;
    begin
        r.exc := '1';
        r.reg := reg;
        r.typ := std_logic_vector(to_unsigned(t, 5));
        return r;
    end function;

    -- A slot with no valid, the address register at reg (mid-packet)
    function nothing(reg : word_t) return slot_t is
        variable r : slot_t := NONE;
    begin
        r.reg := reg;
        return r;
    end function;

    -- Two valids in one slot
    function also(a, b : slot_t) return slot_t is
        variable r : slot_t := a;
    begin
        r.atom := a.atom or b.atom;
        r.exc  := a.exc or b.exc;
        r.addr := a.addr or b.addr;
        r.typ  := a.typ or b.typ;
        return r;
    end function;

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal enable   : std_logic := '1';
    signal ins      : slots_t   := (others => NONE);
    signal overflow : std_logic_vector(2 downto 0) := "000";

    signal outs         : slots_t;
    signal overflow_out : std_logic_vector(2 downto 0);
    signal filtered     : std_logic_vector(31 downto 0);

    -- The slots kept, one character each
    function kept(s : slots_t) return string is
        variable r : string(1 to 4);
    begin
        for n in 0 to 3 loop
            r(n + 1) := '-';
            if s(n).atom = '1' then
                r(n + 1) := 'A';
            end if;
            if s(n).exc = '1' then
                r(n + 1) := 'X';
            end if;
            if s(n).addr = '1' then
                r(n + 1) := 'D';
            end if;
            if (s(n).atom and s(n).exc) = '1' or (s(n).atom and s(n).addr) = '1' or
               (s(n).exc and s(n).addr) = '1' then
                r(n + 1) := '?';
            end if;
        end loop;
        return r;
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    dut : entity work.compactor_filter
        port map (
            aclk               => aclk,
            aresetn            => aresetn,
            i_enable           => enable,
            i_trace_low        => LOW,
            i_trace_high       => HIGH,
            i_atom_valid0      => ins(0).atom,
            i_exception_valid0 => ins(0).exc,
            i_address_valid0   => ins(0).addr,
            i_address_reg_0_0  => ins(0).reg,
            i_atom_elements0   => ins(0).elements,
            i_atom_nb0         => ins(0).nb,
            i_exception_type0  => ins(0).typ,
            i_atom_valid1      => ins(1).atom,
            i_exception_valid1 => ins(1).exc,
            i_address_valid1   => ins(1).addr,
            i_address_reg_0_1  => ins(1).reg,
            i_atom_elements1   => ins(1).elements,
            i_atom_nb1         => ins(1).nb,
            i_exception_type1  => ins(1).typ,
            i_atom_valid2      => ins(2).atom,
            i_exception_valid2 => ins(2).exc,
            i_address_valid2   => ins(2).addr,
            i_address_reg_0_2  => ins(2).reg,
            i_atom_elements2   => ins(2).elements,
            i_atom_nb2         => ins(2).nb,
            i_exception_type2  => ins(2).typ,
            i_atom_valid3      => ins(3).atom,
            i_exception_valid3 => ins(3).exc,
            i_address_valid3   => ins(3).addr,
            i_address_reg_0_3  => ins(3).reg,
            i_atom_elements3   => ins(3).elements,
            i_atom_nb3         => ins(3).nb,
            i_exception_type3  => ins(3).typ,
            i_overflow_count   => overflow,
            o_atom_valid0      => outs(0).atom,
            o_exception_valid0 => outs(0).exc,
            o_address_valid0   => outs(0).addr,
            o_address_reg_0_0  => outs(0).reg,
            o_atom_elements0   => outs(0).elements,
            o_atom_nb0         => outs(0).nb,
            o_exception_type0  => outs(0).typ,
            o_atom_valid1      => outs(1).atom,
            o_exception_valid1 => outs(1).exc,
            o_address_valid1   => outs(1).addr,
            o_address_reg_0_1  => outs(1).reg,
            o_atom_elements1   => outs(1).elements,
            o_atom_nb1         => outs(1).nb,
            o_exception_type1  => outs(1).typ,
            o_atom_valid2      => outs(2).atom,
            o_exception_valid2 => outs(2).exc,
            o_address_valid2   => outs(2).addr,
            o_address_reg_0_2  => outs(2).reg,
            o_atom_elements2   => outs(2).elements,
            o_atom_nb2         => outs(2).nb,
            o_exception_type2  => outs(2).typ,
            o_atom_valid3      => outs(3).atom,
            o_exception_valid3 => outs(3).exc,
            o_address_valid3   => outs(3).addr,
            o_address_reg_0_3  => outs(3).reg,
            o_atom_elements3   => outs(3).elements,
            o_atom_nb3         => outs(3).nb,
            o_exception_type3  => outs(3).typ,
            o_overflow_count   => overflow_out,
            o_atoms_filtered   => filtered
        );

    stimulus : process
        variable want : natural := 0;  -- atoms the filter should have dropped
    begin
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);
        aresetn <= '1';

        -- 1: after reset the position is outside, whatever the address register says
        ins <= (atoms("EE", IN1), atoms("N", IN1), NONE, NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "----" report "1: kept " & kept(outs) severity error;
        want := want + 3;

        -- 2: entering the range, then atoms kept
        ins <= (address(IN1), atoms("NE", IN1), NONE, NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "DA--" report "2: kept " & kept(outs) severity error;

        -- 3: inside, everything kept, and the fields go through
        ins <= (atoms("E", IN1), address(IN2), atoms("NNNNE", IN2), address(IN1));
        wait until falling_edge(aclk);
        assert kept(outs) = "ADAD" report "3: kept " & kept(outs) severity error;
        assert outs(1).reg = IN2 and outs(2).elements = x"000010" and outs(2).nb = "00101"
            report "3: fields" severity error;

        -- 4: leaving: its address kept, then atoms and addresses outside dropped
        ins <= (atoms("E", IN1), address(OUT1), atoms("EE", OUT1), address(OUT2));
        wait until falling_edge(aclk);
        assert kept(outs) = "AD--" report "4: kept " & kept(outs) severity error;
        want := want + 2;

        -- 5: the position carries to the next cycle: still outside, then back in at slot 3,
        -- then inside from slot 0
        ins <= (atoms("N", OUT2), address(OUT1), NONE, address(IN1));
        wait until falling_edge(aclk);
        assert kept(outs) = "---D" report "5: kept " & kept(outs) severity error;
        want := want + 1;
        ins <= (atoms("E", IN1), NONE, NONE, NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "A---" report "5: inside after kept " & kept(outs) severity error;

        -- 6: the range's ends: HIGH and BEFORE are outside, LOW and LAST inside
        ins <= (address(HIGH), atoms("E", HIGH), address(LOW), atoms("N", LOW));
        wait until falling_edge(aclk);
        assert kept(outs) = "D-DA" report "6: HIGH, LOW kept " & kept(outs) severity error;
        want := want + 1;
        ins <= (address(BEFORE), atoms("E", BEFORE), address(LAST), atoms("N", LAST));
        wait until falling_edge(aclk);
        assert kept(outs) = "D-DA" report "6: BEFORE, LAST kept " & kept(outs) severity error;
        want := want + 1;

        -- 7: an exception from inside: its address kept, then the kernel's atoms and addresses
        -- dropped although the address was inside; the return kept
        ins <= (exception(14, IN1), address(IN1), atoms("E", IN1), address(OUT1));
        wait until falling_edge(aclk);
        assert kept(outs) = "XD--" report "7: kept " & kept(outs) severity error;
        assert outs(0).typ = "01110" report "7: type" severity error;
        want := want + 1;
        ins <= (address(IN2), atoms("E", IN2), NONE, NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "DA--" report "7: return kept " & kept(outs) severity error;

        -- 8: an exception from outside: its address kept, the next one dropped
        ins <= (address(OUT1), exception(3, OUT1), address(OUT2), address(OUT1));
        wait until falling_edge(aclk);
        assert kept(outs) = "DXD-" report "8: kept " & kept(outs) severity error;

        -- 9: an exception at slot 3 waits for its address in the next cycle
        ins <= (NONE, NONE, NONE, exception(14, OUT1));
        wait until falling_edge(aclk);
        assert kept(outs) = "---X" report "9: kept " & kept(outs) severity error;
        ins <= (address(OUT2), address(OUT1), NONE, NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "D---" report "9: address kept " & kept(outs) severity error;

        -- 10: an address packet split over two cycles: the register holds a mix of the old and
        -- new addresses (outside) on the bytes before the last; only the whole address counts
        ins <= (address(IN1), atoms("E", IN1), nothing(BEFORE), nothing(OUT2));
        wait until falling_edge(aclk);
        assert kept(outs) = "DA--" report "10: kept " & kept(outs) severity error;
        ins <= (address(OUT1), NONE, NONE, NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "D---" report "10: leaving kept " & kept(outs) severity error;

        -- 11: an overflow goes before its cycle's slots: outside, nothing waits
        ins <= (address(IN1), NONE, NONE, exception(14, IN1));
        wait until falling_edge(aclk);
        assert kept(outs) = "D--X" report "11: kept " & kept(outs) severity error;
        ins      <= (atoms("E", IN1), address(OUT1), NONE, NONE);
        overflow <= "010";
        wait until falling_edge(aclk);
        assert kept(outs) = "----" report "11: after overflow kept " & kept(outs) severity error;
        assert overflow_out = "010" report "11: overflow count" severity error;
        want := want + 1;
        overflow <= "000";

        -- 12: a slot is what the queue sees in it: an atom, then an exception, then an address
        ins <= (address(IN1), also(atoms("E", IN1), address(OUT1)), atoms("N", IN1), NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "DAA-" report "12: atom first kept " & kept(outs) severity error;
        ins <= (address(OUT1), also(atoms("N", OUT1), address(IN1)), atoms("N", OUT1), NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "D---" report "12: atom first dropped " & kept(outs) severity error;
        want := want + 2;
        ins <= (also(exception(14, OUT1), address(IN1)), address(OUT2), NONE, NONE);
        wait until falling_edge(aclk);
        assert kept(outs) = "XD--" report "12: exception first " & kept(outs) severity error;

        -- 13: enable low drops nothing and forgets the position
        ins    <= (address(IN1), NONE, NONE, NONE);
        wait until falling_edge(aclk);
        ins    <= (atoms("E", OUT1), address(OUT1), atoms("E", OUT1), address(IN2));
        enable <= '0';
        wait until falling_edge(aclk);
        assert kept(outs) = "ADAD" report "13: enable low kept " & kept(outs) severity error;
        ins    <= (atoms("E", IN1), NONE, NONE, NONE);
        enable <= '1';
        wait until falling_edge(aclk);
        assert kept(outs) = "----" report "13: after enable kept " & kept(outs) severity error;
        want := want + 1;

        -- 14: the counter, then a reset forgets the position and clears it
        ins <= (NONE, NONE, NONE, NONE);
        wait until falling_edge(aclk);
        assert to_integer(unsigned(filtered)) = want
            report "14: filtered " & integer'image(to_integer(unsigned(filtered))) & ", expected "
                   & integer'image(want) severity error;
        aresetn  <= '0';
        ins      <= (address(IN1), NONE, NONE, NONE);
        overflow <= "001";
        wait until falling_edge(aclk);
        assert kept(outs) = "----" and unsigned(filtered) = 0 and overflow_out = "000"
            report "14: in reset" severity error;
        aresetn  <= '1';
        ins      <= (atoms("E", IN1), NONE, NONE, NONE);
        overflow <= "000";
        wait until falling_edge(aclk);
        assert kept(outs) = "----" report "14: after reset kept " & kept(outs) severity error;
        ins <= (NONE, NONE, NONE, NONE);
        wait until falling_edge(aclk);
        assert unsigned(filtered) = 1 report "14: counted after reset" severity error;

        report "compactor_filter_tb: done";
        done <= true;
        wait;
    end process;

end architecture;
