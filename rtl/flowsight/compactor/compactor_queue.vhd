library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;
use work.compactor_pkg.all;

-- Compactor: the slot queue
--
-- Keeps the decoder slots the compactor needs (atoms, exceptions, whole addresses) and the
-- cycles with an overflow, up to 4 entries a cycle, and gives them one at a time, in order.
-- An overflow goes before its cycle's slots.
--
-- One entry stays free for a LOST entry: when a cycle's slots do not fit, they are dropped and
-- counted in a LOST entry, written in the free one, whose count grows with each cycle dropped
-- after it. The next cycle that fits is written after it.
--
-- Ports:
--   i_enable               slots are taken while high
--   i_*N                   the decoder's slot N, in trace order
--   i_overflow_count       the decoder's overflows this cycle
--   m_*                    the entries (compactor_pkg), first-word fall-through
--   o_slots_dropped ...    counters, saturating, cleared on reset
--
-- Generics:
--   DEPTH                  entries, a power of 2, at least 8

entity compactor_queue is
    generic (
        DEPTH : positive := 64
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_enable : in std_logic;

        i_atom_valid0      : in std_logic;
        i_exception_valid0 : in std_logic;
        i_address_valid0   : in std_logic;
        i_address_reg_0_0  : in std_logic_vector(63 downto 0);
        i_atom_elements0   : in std_logic_vector(23 downto 0);
        i_atom_nb0         : in std_logic_vector(4 downto 0);
        i_exception_type0  : in std_logic_vector(4 downto 0);

        i_atom_valid1      : in std_logic;
        i_exception_valid1 : in std_logic;
        i_address_valid1   : in std_logic;
        i_address_reg_0_1  : in std_logic_vector(63 downto 0);
        i_atom_elements1   : in std_logic_vector(23 downto 0);
        i_atom_nb1         : in std_logic_vector(4 downto 0);
        i_exception_type1  : in std_logic_vector(4 downto 0);

        i_atom_valid2      : in std_logic;
        i_exception_valid2 : in std_logic;
        i_address_valid2   : in std_logic;
        i_address_reg_0_2  : in std_logic_vector(63 downto 0);
        i_atom_elements2   : in std_logic_vector(23 downto 0);
        i_atom_nb2         : in std_logic_vector(4 downto 0);
        i_exception_type2  : in std_logic_vector(4 downto 0);

        i_atom_valid3      : in std_logic;
        i_exception_valid3 : in std_logic;
        i_address_valid3   : in std_logic;
        i_address_reg_0_3  : in std_logic_vector(63 downto 0);
        i_atom_elements3   : in std_logic_vector(23 downto 0);
        i_atom_nb3         : in std_logic_vector(4 downto 0);
        i_exception_type3  : in std_logic_vector(4 downto 0);

        i_overflow_count : in std_logic_vector(2 downto 0);

        m_valid : out std_logic;
        m_entry : out std_logic_vector(ENTRY_WIDTH - 1 downto 0);
        m_ready : in  std_logic;

        o_slots_dropped : out std_logic_vector(31 downto 0);
        o_queue_peak    : out std_logic_vector(15 downto 0)   -- most entries held at once
    );
end entity;

architecture rtl of compactor_queue is

    constant ROWS : positive := DEPTH / 4;

    subtype entry_t is std_logic_vector(ENTRY_WIDTH - 1 downto 0);
    type entries_t is array (0 to 3) of entry_t;
    type rows_t is array (0 to 3) of natural range 0 to ROWS - 1;
    type places_t is array (0 to 3) of natural range 0 to 4;

    -- The slot of a cycle as an entry, and whether the queue keeps it
    function slot_entry(atom_valid, exception_valid : std_logic;
                        address  : std_logic_vector(63 downto 0);
                        elements : std_logic_vector(23 downto 0);
                        nb, exc  : std_logic_vector(4 downto 0)) return entry_t is
        variable e : entry_t := (others => '0');
    begin
        if atom_valid = '1' then
            e(66 downto 64) := ENTRY_ATOMS;
            e(28 downto 24) := nb;
            e(23 downto 0)  := elements;
        elsif exception_valid = '1' then
            e(66 downto 64) := ENTRY_EXCEPTION;
            e(4 downto 0)   := exc;
        else
            e(66 downto 64) := ENTRY_ADDRESS;
            e(63 downto 0)  := address;
        end if;
        return e;
    end function;

    -- Whether the queue keeps a slot, as 1 or 0
    function kept(atom_valid, exception_valid, address_valid : std_logic) return natural is
    begin
        if atom_valid = '1' or exception_valid = '1' or address_valid = '1' then
            return 1;
        end if;
        return 0;
    end function;

    -- A cycle's entry j: the overflow, or the kept slot placed at j
    function pick(j : natural; ovf : natural; keep, pos : places_t; slots : entries_t)
        return entry_t is
        variable e : entry_t := (others => '0');
    begin
        if ovf = 1 and j = 0 then
            e(66 downto 64) := ENTRY_OVERFLOW;
        elsif keep(0) = 1 and pos(0) = j then
            e := slots(0);
        elsif keep(1) = 1 and pos(1) = j then
            e := slots(1);
        elsif keep(2) = 1 and pos(2) = j then
            e := slots(2);
        elsif keep(3) = 1 and pos(3) = j then
            e := slots(3);
        end if;
        return e;
    end function;

    function lost_entry(n : unsigned(23 downto 0)) return entry_t is
        variable e : entry_t := (others => '0');
    begin
        e(66 downto 64) := ENTRY_LOST;
        e(23 downto 0)  := std_logic_vector(n);
        return e;
    end function;

    -- A cycle's entries, compacted
    signal c_entries : entries_t;
    signal c_n       : natural range 0 to 4;

    signal wr_ptr, rd_ptr : natural range 0 to DEPTH - 1;
    signal count          : natural range 0 to DEPTH;
    signal dropping       : std_logic;                     -- the last write was a LOST entry
    signal lost_at        : natural range 0 to DEPTH - 1;  -- where it is
    signal lost_n         : unsigned(23 downto 0);         -- and its count
    signal lost_next      : unsigned(23 downto 0);         -- the count this cycle, saturating

    -- The banks' write ports, and their read data at rd_ptr's row
    signal we    : std_logic_vector(3 downto 0);
    signal waddr : rows_t;
    signal wdata : entries_t;
    signal rdata : entries_t;

    signal fits    : std_logic;  -- the cycle's entries fit, leaving one free
    signal written : natural range 0 to 4;
    signal pop     : std_logic;

    signal dropped : unsigned(31 downto 0);
    signal peak    : unsigned(15 downto 0);

begin

    assert DEPTH >= 8 and 2 ** clog2(DEPTH) = DEPTH
        report "compactor_queue: DEPTH must be a power of 2, at least 8" severity failure;

    -- 1. Compact the cycle's slots, the overflow first
    compact : process(aclk)
        variable slots : entries_t;
        variable keep  : places_t;  -- 1 when the slot is kept
        variable ovf   : natural range 0 to 1;
        variable pos   : places_t;  -- each slot's place among the cycle's entries
        variable n     : natural range 0 to 5;
    begin
        if rising_edge(aclk) then
            slots(0) := slot_entry(i_atom_valid0, i_exception_valid0, i_address_reg_0_0,
                                   i_atom_elements0, i_atom_nb0, i_exception_type0);
            slots(1) := slot_entry(i_atom_valid1, i_exception_valid1, i_address_reg_0_1,
                                   i_atom_elements1, i_atom_nb1, i_exception_type1);
            slots(2) := slot_entry(i_atom_valid2, i_exception_valid2, i_address_reg_0_2,
                                   i_atom_elements2, i_atom_nb2, i_exception_type2);
            slots(3) := slot_entry(i_atom_valid3, i_exception_valid3, i_address_reg_0_3,
                                   i_atom_elements3, i_atom_nb3, i_exception_type3);
            keep(0) := kept(i_atom_valid0, i_exception_valid0, i_address_valid0);
            keep(1) := kept(i_atom_valid1, i_exception_valid1, i_address_valid1);
            keep(2) := kept(i_atom_valid2, i_exception_valid2, i_address_valid2);
            keep(3) := kept(i_atom_valid3, i_exception_valid3, i_address_valid3);
            ovf := 0;
            if i_overflow_count /= "000" then
                ovf := 1;
            end if;

            -- After the overflow and the slots kept before it
            pos(0) := ovf;
            pos(1) := ovf + keep(0);
            pos(2) := ovf + keep(0) + keep(1);
            pos(3) := ovf + keep(0) + keep(1) + keep(2);

            c_entries(0) <= pick(0, ovf, keep, pos, slots);
            c_entries(1) <= pick(1, ovf, keep, pos, slots);
            c_entries(2) <= pick(2, ovf, keep, pos, slots);
            c_entries(3) <= pick(3, ovf, keep, pos, slots);

            -- The overflow packet takes a byte, so a cycle has at most 4 entries
            n := pos(3) + keep(3);
            if n > 4 then
                n := 4;
            end if;
            if i_enable = '0' then
                n := 0;
            end if;
            c_n <= n;

            if aresetn = '0' then
                c_n <= 0;
            end if;
        end if;
    end process;

    -- 2. Write them, or count them in the LOST entry
    fits    <= '1' when count + c_n + 1 <= DEPTH else '0';
    written <= c_n when fits = '1' else 1 when dropping = '0' else 0;
    pop     <= '1' when m_ready = '1' and count /= 0 else '0';

    lost_next <= to_unsigned(c_n, 24) when dropping = '0' else
                 (others => '1') when lost_n + c_n < lost_n else
                 lost_n + c_n;

    ports : process(fits, dropping, c_n, c_entries, wr_ptr, lost_at, lost_next)
        variable j   : natural range 0 to 3;
        variable at  : natural range 0 to DEPTH - 1;
    begin
        we    <= (others => '0');
        waddr <= (others => 0);
        wdata <= (others => (others => '0'));
        if fits = '1' then
            for b in 0 to 3 loop
                j  := (b - wr_ptr mod 4) mod 4;
                at := (wr_ptr + j) mod DEPTH;
                waddr(b) <= at / 4;
                wdata(b) <= c_entries(j);
                if j < c_n then
                    we(b) <= '1';
                end if;
            end loop;
        else
            -- A new LOST entry at wr_ptr, or the last one grown
            if dropping = '1' then
                at := lost_at;
            else
                at := wr_ptr;
            end if;
            we(at mod 4)    <= '1';
            waddr(at mod 4) <= at / 4;
            wdata(at mod 4) <= lost_entry(lost_next);
        end if;
    end process;

    banks : for b in 0 to 3 generate
        type mem_t is array (0 to ROWS - 1) of entry_t;
        signal mem : mem_t;
    begin
        process(aclk)
        begin
            if rising_edge(aclk) then
                if we(b) = '1' then
                    mem(waddr(b)) <= wdata(b);
                end if;
            end if;
        end process;
        rdata(b) <= mem(rd_ptr / 4);
    end generate;

    m_valid <= '1' when count /= 0 else '0';
    m_entry <= rdata(rd_ptr mod 4);

    o_slots_dropped <= std_logic_vector(dropped);
    o_queue_peak    <= std_logic_vector(peak);

    state : process(aclk)
        variable next_count : natural range 0 to DEPTH;
    begin
        if rising_edge(aclk) then
            next_count := count + written;
            if pop = '1' then
                next_count := next_count - 1;
                rd_ptr     <= (rd_ptr + 1) mod DEPTH;
            end if;
            count  <= next_count;
            wr_ptr <= (wr_ptr + written) mod DEPTH;
            if to_unsigned(next_count, 16) > peak then
                peak <= to_unsigned(next_count, 16);
            end if;

            if fits = '1' then
                dropping <= '0';
            else
                if dropping = '0' then
                    lost_at <= wr_ptr;
                end if;
                lost_n   <= lost_next;
                dropping <= '1';
                if dropped + c_n < dropped then
                    dropped <= (others => '1');
                else
                    dropped <= dropped + c_n;
                end if;
            end if;

            if aresetn = '0' then
                wr_ptr   <= 0;
                rd_ptr   <= 0;
                count    <= 0;
                dropping <= '0';
                lost_at  <= 0;
                lost_n   <= (others => '0');
                dropped  <= (others => '0');
                peak     <= (others => '0');
            end if;
        end if;
    end process;

end architecture;
