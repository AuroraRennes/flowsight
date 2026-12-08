library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Drain package: the compactor's events, the block table's layout and the drain's report codes

package drain_pkg is

    -- Events: one 64-bit AXI-Stream beat each. Bits 63:61 hold the kind, 60:56 a count or a code,
    -- 55:32 atom bits (bit 32 the oldest, E = 1) or a number, 31:0 an address.

    -- Atoms, the last one E, then the target. Without atoms: execution is now at the address
    -- (back from the kernel, or a sync).
    constant KIND_BRANCH    : std_logic_vector(2 downto 0) := "000";
    -- Atoms, all N
    constant KIND_ATOMS     : std_logic_vector(2 downto 0) := "001";
    -- The exception type, and the address execution would have resumed at
    constant KIND_EXCEPTION : std_logic_vector(2 downto 0) := "010";
    -- The others lose the position until the next target: the ETM lost trace, the compactor
    -- dropped events, a new context ID, the trace broke an assumption of the compactor
    constant KIND_OVERFLOW  : std_logic_vector(2 downto 0) := "011";
    constant KIND_LOST      : std_logic_vector(2 downto 0) := "100";
    constant KIND_CONTEXT   : std_logic_vector(2 downto 0) := "101";
    constant KIND_ERROR     : std_logic_vector(2 downto 0) := "110";

    -- The target of a branch that left the traced range
    constant OUTSIDE : std_logic_vector(31 downto 0) := x"FFFFFFFF";

    -- Table entry (.hbngbbt), little-endian, 4-aligned:
    --   +0  block address
    --   +4  annotation address
    --   +8  bits 14:0 the instruction count, bit 15 set when the block ends in a waypoint (branch,
    --       call, return or isb), bits 31:16 the send count
    --   +12 the number of annotation words, 16 bits
    --   +14 each send's instruction index, 16 bits, in instruction order, padded to 4 bytes
    -- Index (.hbngidx): 8-byte records sorted by address, the block's address then its entry's
    -- offset in the table.
    constant ENTRY_HEADER : natural := 14;  -- bytes before the send indices

    -- Reports: the trace and the table disagree, the position is lost
    constant REPORT_NOT_A_BLOCK : std_logic_vector(3 downto 0) := x"1";  -- a target neither the start of a block nor untracked
    constant REPORT_LEFT_RANGE  : std_logic_vector(3 downto 0) := x"2";  -- a branch left the traced range
    constant REPORT_PAST_BLOCK  : std_logic_vector(3 downto 0) := x"3";  -- an exception past a waypoint without its atom
    constant REPORT_OFF_TABLE   : std_logic_vector(3 downto 0) := x"4";  -- execution continued after the last entry
    constant REPORT_NO_TARGET   : std_logic_vector(3 downto 0) := x"5";  -- an E atom without a target
    constant REPORT_STACK_FULL  : std_logic_vector(3 downto 0) := x"6";  -- a signal nested deeper than the stack
    -- drain_pipe: the kernel returned elsewhere than where it cut a block, which then never ends
    constant REPORT_RETURNED    : std_logic_vector(3 downto 0) := x"7";

    -- Where execution is: an entry and the next of its instructions to run, or untracked code
    type position_t is record
        valid   : std_logic;                  -- the position is known
        tracked : std_logic;                  -- in an entry; else untracked code at addr
        offset  : unsigned(31 downto 0);      -- the entry's offset in the table
        addr    : unsigned(31 downto 0);      -- the block's address (untracked: where execution is)
        count   : unsigned(14 downto 0);      -- the block's instructions
        wp      : std_logic;                  -- the block ends in a waypoint
        nsends  : unsigned(15 downto 0);      -- the block's sends
        si      : unsigned(15 downto 0);      -- its next send to take
        pos     : unsigned(14 downto 0);      -- its next instruction to run
    end record;

    constant POSITION_NONE : position_t := (
        valid   => '0',
        tracked => '0',
        offset  => (others => '0'),
        addr    => (others => '0'),
        count   => (others => '0'),
        wp      => '0',
        nsends  => (others => '0'),
        si      => (others => '0'),
        pos     => (others => '0')
    );

    -- The offset of the entry after the one at offset with nsends sends
    function next_offset(offset : unsigned(31 downto 0); nsends : unsigned(15 downto 0)) return unsigned;

    -- Where send si's index is in its entry: the byte offset, whose bits 17:2 select the word and
    -- bit 1 the half
    function send_byte(si : unsigned(15 downto 0)) return unsigned;

    -- The pipelined drain's tables (.hbngrank, .hbngruns), written by the PS:
    --   rank bits: one bit per instruction from the rank's base, set where a block starts, 64 to a
    --     group;
    --   rank counts: for each group, the block starts before it;
    --   runs: for each entry, the entries after it up to the end of its run (the next entry
    --     ending in a waypoint) in bits 5:0, and the sends of those entries, its own included, in
    --     bits 16:6.
    constant TABLE_RANK_BITS   : std_logic_vector(1 downto 0) := "00";
    constant TABLE_RANK_COUNTS : std_logic_vector(1 downto 0) := "01";
    constant TABLE_RUNS        : std_logic_vector(1 downto 0) := "10";

    -- A run record as drain_runs answers it: the record, and from it and the entry read
    type run_t is record
        length : unsigned(5 downto 0);   -- the entries after this one in its run
        sends  : unsigned(10 downto 0);  -- the run's sends
        last   : unsigned(31 downto 0);  -- the run's last entry
        next_k : unsigned(31 downto 0);  -- the entry after it
        off    : std_logic;              -- the entry after it is past the table
    end record;

    -- The record read ports of drain_runs, each answer tagged with its walker
    type run_array_t is array (natural range <>) of run_t;
    type tag_array_t is array (natural range <>) of natural;
    type entry_array_t is array (natural range <>) of unsigned(31 downto 0);

    -- c + 1, held at its maximum
    function sat_inc(c : unsigned) return unsigned;

    -- The bits needed to number n things
    function clog2(n : positive) return natural;

end package;

package body drain_pkg is

    function next_offset(offset : unsigned(31 downto 0); nsends : unsigned(15 downto 0)) return unsigned is
        variable past : unsigned(31 downto 0);
    begin
        past := offset + send_byte(nsends) + 3;
        return past(31 downto 2) & "00";
    end function;

    function send_byte(si : unsigned(15 downto 0)) return unsigned is
    begin
        return to_unsigned(ENTRY_HEADER, 18) + shift_left(resize(si, 18), 1);
    end function;

    function sat_inc(c : unsigned) return unsigned is
        variable all_ones : unsigned(c'range) := (others => '1');
    begin
        if c = all_ones then
            return c;
        end if;
        return c + 1;
    end function;

    function clog2(n : positive) return natural is
        variable bits : natural := 0;
    begin
        while 2 ** bits < n loop
            bits := bits + 1;
        end loop;
        return bits;
    end function;

end package body;
