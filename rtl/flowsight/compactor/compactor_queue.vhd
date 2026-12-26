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
-- Atoms whose only E is the last and the address right after them, their target, make one
-- BRANCH entry: in the same cycle, or in the next one by rewriting the last entry written while
-- it has not been taken. A cycle with enable low, an overflow or a LOST entry in between keeps
-- them apart.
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

    -- The slot of a cycle as an entry
    function slot_entry(atom_valid, exception_valid : std_logic;
                        address  : std_logic_vector(63 downto 0);
                        elements : std_logic_vector(23 downto 0);
                        nb, exc  : std_logic_vector(4 downto 0)) return entry_t is
        variable e : entry_t := (others => '0');
    begin
        if atom_valid = '1' then
            e(95 downto 93) := ENTRY_ATOMS;
            e(28 downto 24) := nb;
            e(23 downto 0)  := elements;
        elsif exception_valid = '1' then
            e(95 downto 93) := ENTRY_EXCEPTION;
            e(4 downto 0)   := exc;
        else
            e(95 downto 93) := ENTRY_ADDRESS;
            e(63 downto 0)  := address;
        end if;
        return e;
    end function;

    -- Whether atoms have one E, the last
    function last_e(nb : std_logic_vector(4 downto 0); elements : std_logic_vector(23 downto 0))
        return boolean is
        variable n : natural range 0 to 31;
        variable e : boolean := false;
    begin
        n := to_integer(unsigned(nb));
        for i in 0 to 23 loop
            if i < n - 1 and elements(i) = '1' then
                return false;
            end if;
            if i = n - 1 then
                e := elements(i) = '1';
            end if;
        end loop;
        return e;
    end function;

    -- Atoms (count and atoms, as an ATOMS entry's 28:0) and their target as a BRANCH entry
    function branch_entry(atoms : std_logic_vector(28 downto 0);
                          address : std_logic_vector(63 downto 0)) return entry_t is
    begin
        return ENTRY_BRANCH & atoms & address;
    end function;

    function lost_entry(n : unsigned(23 downto 0)) return entry_t is
        variable e : entry_t := (others => '0');
    begin
        e(95 downto 93) := ENTRY_LOST;
        e(23 downto 0)  := std_logic_vector(n);
        return e;
    end function;

    -- A cycle's entries, compacted and paired
    signal c_entries : entries_t;
    signal c_n       : natural range 0 to 4;
    signal c_slots   : natural range 0 to 4;              -- the slots in them, for the drop count
    signal c_last_e  : std_logic;                         -- the last entry is atoms ending in E
    signal c_atoms   : std_logic_vector(28 downto 0);     -- its count and atoms
    signal c_off     : std_logic;                         -- enable was low

    -- The last entry written: atoms ending in E, waiting for their target
    signal tail_e     : std_logic;
    signal tail_atoms : std_logic_vector(28 downto 0);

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

    signal pairs   : std_logic;  -- the cycle's first entry is the target of the last written
    signal new_n   : natural range 0 to 4;  -- the cycle's entries written after the pairing
    signal fits    : std_logic;  -- they fit, leaving one free
    signal written : natural range 0 to 4;
    signal pop     : std_logic;

    signal dropped : unsigned(31 downto 0);
    signal peak    : unsigned(15 downto 0);

begin

    assert DEPTH >= 8 and 2 ** clog2(DEPTH) = DEPTH
        report "compactor_queue: DEPTH must be a power of 2, at least 8" severity failure;

    -- 1. Compact the cycle's slots, the overflow first, an address joining the atoms before it
    compact : process(aclk)
        type v4 is array (0 to 3) of std_logic;
        type a64 is array (0 to 3) of std_logic_vector(63 downto 0);
        type a24 is array (0 to 3) of std_logic_vector(23 downto 0);
        type a5 is array (0 to 3) of std_logic_vector(4 downto 0);
        variable av, xv, dv : v4;
        variable addr       : a64;
        variable elems      : a24;
        variable nbs, excs  : a5;
        variable e          : entries_t;
        variable n, slots   : natural range 0 to 4;
        variable waits      : boolean;  -- the last entry is atoms ending in E
        variable atoms      : std_logic_vector(28 downto 0);
    begin
        if rising_edge(aclk) then
            av    := (i_atom_valid0, i_atom_valid1, i_atom_valid2, i_atom_valid3);
            xv    := (i_exception_valid0, i_exception_valid1, i_exception_valid2,
                      i_exception_valid3);
            dv    := (i_address_valid0, i_address_valid1, i_address_valid2, i_address_valid3);
            addr  := (i_address_reg_0_0, i_address_reg_0_1, i_address_reg_0_2,
                      i_address_reg_0_3);
            elems := (i_atom_elements0, i_atom_elements1, i_atom_elements2, i_atom_elements3);
            nbs   := (i_atom_nb0, i_atom_nb1, i_atom_nb2, i_atom_nb3);
            excs  := (i_exception_type0, i_exception_type1, i_exception_type2,
                      i_exception_type3);

            e     := (others => (others => '0'));
            n     := 0;
            slots := 0;
            waits := false;
            atoms := (others => '0');
            if i_overflow_count /= "000" then
                e(0)(95 downto 93) := ENTRY_OVERFLOW;
                n     := 1;
                slots := 1;
            end if;
            -- The overflow packet takes a byte, so a cycle has at most 4 entries
            for k in 0 to 3 loop
                if (av(k) = '1' or xv(k) = '1' or dv(k) = '1') and slots < 4 then
                    slots := slots + 1;
                    if av(k) = '0' and xv(k) = '0' and waits then
                        e(n - 1) := branch_entry(atoms, addr(k));
                        waits := false;
                    else
                        e(n)  := slot_entry(av(k), xv(k), addr(k), elems(k), nbs(k), excs(k));
                        n     := n + 1;
                        waits := av(k) = '1' and last_e(nbs(k), elems(k));
                        atoms := nbs(k) & elems(k);
                    end if;
                end if;
            end loop;

            c_entries <= e;
            c_n       <= n;
            c_slots   <= slots;
            c_last_e  <= '0';
            if waits then
                c_last_e <= '1';
            end if;
            c_atoms <= atoms;
            c_off   <= not i_enable;
            if i_enable = '0' then
                c_n     <= 0;
                c_slots <= 0;
            end if;

            if aresetn = '0' then
                c_n     <= 0;
                c_slots <= 0;
            end if;
        end if;
    end process;

    -- 2. Write them, the first joining the last entry written if it is its target, or count
    --    them in the LOST entry
    pop   <= '1' when m_ready = '1' and count /= 0 else '0';
    pairs <= '1' when tail_e = '1' and c_n /= 0 and c_entries(0)(95 downto 93) = ENTRY_ADDRESS
                      and count /= 0 and not (count = 1 and pop = '1') else '0';
    new_n <= c_n - 1 when pairs = '1' else c_n;

    fits    <= '1' when count + new_n + 1 <= DEPTH else '0';
    written <= new_n when fits = '1' else 1 when dropping = '0' else 0;

    lost_next <= to_unsigned(c_slots, 24) when dropping = '0' else
                 (others => '1') when lost_n + c_slots < lost_n else
                 lost_n + c_slots;

    ports : process(fits, pairs, dropping, c_n, c_entries, wr_ptr, lost_at, lost_next,
                    tail_atoms)
        variable j  : natural range 0 to 3;
        variable at : natural range 0 to DEPTH - 1;
    begin
        we    <= (others => '0');
        waddr <= (others => 0);
        wdata <= (others => (others => '0'));
        if fits = '1' then
            for b in 0 to 3 loop
                j  := (b - wr_ptr mod 4) mod 4;
                at := (wr_ptr + j) mod DEPTH;
                if pairs = '1' then
                    -- The bank of wr_ptr - 1 gets no new entry: one fewer is written
                    if j = 3 then
                        at       := (wr_ptr + DEPTH - 1) mod DEPTH;
                        we(b)    <= '1';
                        waddr(b) <= at / 4;
                        wdata(b) <= branch_entry(tail_atoms, c_entries(0)(63 downto 0));
                    else
                        waddr(b) <= at / 4;
                        wdata(b) <= c_entries(j + 1);
                        if j + 1 < c_n then
                            we(b) <= '1';
                        end if;
                    end if;
                else
                    waddr(b) <= at / 4;
                    wdata(b) <= c_entries(j);
                    if j < c_n then
                        we(b) <= '1';
                    end if;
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

            -- The last entry written, if atoms waiting for their target
            if fits = '0' or c_off = '1' then
                tail_e <= '0';
            elsif new_n /= 0 then
                tail_e     <= c_last_e;
                tail_atoms <= c_atoms;
            elsif pairs = '1' then
                tail_e <= '0';
            end if;

            if fits = '1' then
                dropping <= '0';
            else
                if dropping = '0' then
                    lost_at <= wr_ptr;
                end if;
                lost_n   <= lost_next;
                dropping <= '1';
                if dropped + c_slots < dropped then
                    dropped <= (others => '1');
                else
                    dropped <= dropped + c_slots;
                end if;
            end if;

            if aresetn = '0' then
                wr_ptr   <= 0;
                rd_ptr   <= 0;
                count    <= 0;
                tail_e   <= '0';
                dropping <= '0';
                lost_at  <= 0;
                lost_n   <= (others => '0');
                dropped  <= (others => '0');
                peak     <= (others => '0');
            end if;
        end if;
    end process;

end architecture;
