library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;

-- Pipelined drain: rank
--
-- Holds .hbngrank, written by the PS: one bit per instruction from the base,
-- set where a block starts, and per group of 64 bits the block starts before
-- it.
--
-- Takes one read a cycle, of an address given as its offset from the rank's
-- base; each is answered LATENCY cycles after it, with its tag. A read is one
-- of:
--   lookup  whether a block starts at the address, and its entry;
--   split   where an exception falls: the entry containing the address, and
--           whether the address is that entry's start (the rank's end counts
--           as the start of entry i_entries).
-- An address outside the rank, past the MAX_GROUPS groups held, or not on an
-- instruction, answers not ok.

entity drain_rank is
    generic (
        MAX_GROUPS  : positive := 2 ** 14;  -- groups of 64 instructions
        MAX_ENTRIES : positive := 2 ** 17;  -- the entries an answer can number
        TAGS        : positive := 8;        -- at least 2
        LATENCY     : positive := 3         -- cycles from a request to its answer, at least 3
    );
    port (
        aclk : in std_logic;

        -- Configuration, held while running
        i_rank_size : in std_logic_vector(31 downto 0);  -- the instructions
        i_entries   : in std_logic_vector(31 downto 0);

        -- The table, one word at a time (TABLE_RANK_BITS, TABLE_RANK_COUNTS)
        i_we   : in std_logic;
        i_sel  : in std_logic_vector(1 downto 0);
        i_addr : in std_logic_vector(31 downto 0);
        i_data : in std_logic_vector(63 downto 0);

        s_valid  : in std_logic;
        s_tag    : in std_logic_vector(clog2(TAGS) - 1 downto 0);
        s_offset : in std_logic_vector(31 downto 0);  -- the address less the rank's base
        s_split  : in std_logic;

        m_valid : out std_logic;
        m_tag   : out std_logic_vector(clog2(TAGS) - 1 downto 0);
        m_ok    : out std_logic;              -- lookup: a block starts there; split: in the rank
        m_entry : out std_logic_vector(31 downto 0);
        m_start : out std_logic               -- split: the address starts the entry
    );
end entity;

architecture rtl of drain_rank is

    -- Entry numbers, 0 to MAX_ENTRIES
    constant ENTRY_BITS : positive := clog2(MAX_ENTRIES + 1);

    type bits_array_t is array (natural range <>) of std_logic_vector(63 downto 0);
    type count_array_t is array (natural range <>) of unsigned(31 downto 0);
    signal bits_mem  : bits_array_t(0 to MAX_GROUPS - 1);
    signal count_mem : count_array_t(0 to MAX_GROUPS - 1);

    -- Side by side, not chained: a chain of BRAMs is too slow to read in a cycle
    attribute cascade_height : integer;
    attribute cascade_height of bits_mem  : signal is 1;
    attribute cascade_height of count_mem : signal is 1;

    -- Where the address falls: outside, at the rank's end, or in a group
    type place_t is (OUTSIDE_RANK, AT_END, IN_GROUP);

    type stage_t is record
        valid : std_logic;
        tag   : natural range 0 to TAGS - 1;
        split : std_logic;
        place : place_t;
        below : std_logic_vector(63 downto 0);  -- the bits counted: below the instruction, or to it
        at    : std_logic_vector(63 downto 0);  -- the instruction's bit
        bits  : std_logic_vector(63 downto 0);
        count : unsigned(31 downto 0);
    end record;

    constant STAGE_EMPTY : stage_t := ('0', 0, '0', OUTSIDE_RANK, (others => '0'), (others => '0'),
                                       (others => '0'), (others => '0'));

    -- The group read straight from the request, then held in the memories' output registers
    constant GROUP_BITS : natural := clog2(MAX_GROUPS);

    type stages_t is array (0 to LATENCY - 2) of stage_t;
    signal stages : stages_t := (others => STAGE_EMPTY);

    -- Flip-flops, not shift registers
    attribute shreg_extract : string;
    attribute shreg_extract of stages : signal is "no";

    -- The bits set, counted a byte at a time
    function popcount(bits : std_logic_vector(63 downto 0)) return unsigned is
        variable byte : unsigned(3 downto 0);
        variable n    : unsigned(6 downto 0) := (others => '0');
    begin
        for y in 0 to 7 loop
            byte := (others => '0');
            for b in 8 * y to 8 * y + 7 loop
                if bits(b) = '1' then
                    byte := byte + 1;
                end if;
            end loop;
            n := n + byte;
        end loop;
        return n;
    end function;

    -- The answer, registered
    type answer_t is record
        valid : std_logic;
        tag   : natural range 0 to TAGS - 1;
        ok    : std_logic;
        entry : unsigned(31 downto 0);
        start : std_logic;
    end record;

    signal ans : answer_t := ('0', 0, '0', (others => '0'), '0');

    signal rank_size : unsigned(31 downto 0);

begin

    assert LATENCY >= 3 report "drain_rank: LATENCY is at least 3" severity failure;

    rank_size <= unsigned(i_rank_size);
    assert 2 ** GROUP_BITS = MAX_GROUPS
        report "drain_rank: MAX_GROUPS is a power of two" severity failure;

    tables : process(aclk)
    begin
        if rising_edge(aclk) then
            if i_we = '1' and unsigned(i_addr) < MAX_GROUPS then
                if i_sel = TABLE_RANK_BITS then
                    bits_mem(to_integer(unsigned(i_addr))) <= i_data;
                elsif i_sel = TABLE_RANK_COUNTS then
                    count_mem(to_integer(unsigned(i_addr))) <= unsigned(i_data(31 downto 0));
                end if;
            end if;
        end if;
    end process;

    -- The group read with the request, then LATENCY - 2 stages, the first in the memories, and the
    -- answer
    read : process(aclk)
        variable diff : unsigned(31 downto 0);
        variable i    : unsigned(29 downto 0);
    begin
        if rising_edge(aclk) then
            diff := unsigned(s_offset);
            i    := diff(31 downto 2);
            stages(0).valid <= s_valid;
            stages(0).tag   <= to_integer(unsigned(s_tag));
            stages(0).split <= s_split;
            -- a split counts the instruction's own bit: the entry containing it is that count - 1
            for b in 0 to 63 loop
                stages(0).below(b) <= '0';
                stages(0).at(b)    <= '0';
                if b < to_integer(i(5 downto 0))
                   or (b = to_integer(i(5 downto 0)) and s_split = '1') then
                    stages(0).below(b) <= '1';
                end if;
                if b = to_integer(i(5 downto 0)) then
                    stages(0).at(b) <= '1';
                end if;
            end loop;
            if diff(1 downto 0) /= "00" or i > rank_size or (s_split = '0' and i = rank_size)
               or (i < rank_size and i(29 downto 6) >= MAX_GROUPS) then
                stages(0).place <= OUTSIDE_RANK;
            elsif i = rank_size then
                stages(0).place <= AT_END;
            else
                stages(0).place <= IN_GROUP;
            end if;
            -- past MAX_GROUPS the group read is any: the answer is not ok
            stages(0).bits  <= bits_mem(to_integer(i(GROUP_BITS + 5 downto 6)));
            stages(0).count <= count_mem(to_integer(i(GROUP_BITS + 5 downto 6)));
            for s in 1 to LATENCY - 2 loop
                stages(s) <= stages(s - 1);
            end loop;
        end if;
    end process;

    -- The answer, from the last stage
    answer : process(aclk)
        variable last   : stage_t;
        variable starts : std_logic;
        variable n      : unsigned(6 downto 0);  -- the bits counted
        variable lo     : signed(8 downto 0);    -- the count's low 7 bits plus n, less a split's 1
        variable hi     : unsigned(ENTRY_BITS - 8 downto 0);
    begin
        if rising_edge(aclk) then
            last   := stages(LATENCY - 2);
            if (last.bits and last.at) /= (63 downto 0 => '0') then
                starts := '1';
            else
                starts := '0';
            end if;
            n := popcount(last.bits and last.below);
            ans.valid <= last.valid;
            ans.tag   <= last.tag;
            case last.place is
                when OUTSIDE_RANK =>
                    ans.ok    <= '0';
                    ans.entry <= (others => '0');
                    ans.start <= '0';
                when AT_END =>
                    ans.ok    <= '1';
                    ans.entry <= unsigned(i_entries);
                    ans.start <= '1';
                when IN_GROUP =>
                    ans.start <= starts;
                    -- count + n: the high bits only step by one, ready while the bits are counted
                    lo := signed(resize(last.count(6 downto 0), 9)) + signed(resize(n, 9));
                    if last.split = '1' then
                        lo := lo - 1;
                    end if;
                    hi := last.count(ENTRY_BITS - 1 downto 7);
                    if lo < 0 then
                        hi := hi - 1;
                    elsif lo > 127 then
                        hi := hi + 1;
                    end if;
                    ans.entry <= resize(hi & unsigned(lo(6 downto 0)), 32);
                    if last.split = '1' then
                        ans.ok <= '1';
                    else
                        ans.ok <= starts;
                    end if;
            end case;
        end if;
    end process;

    m_valid <= ans.valid;
    m_tag   <= std_logic_vector(to_unsigned(ans.tag, clog2(TAGS)));
    m_ok    <= ans.ok;
    m_entry <= std_logic_vector(ans.entry);
    m_start <= ans.start;

end architecture;
