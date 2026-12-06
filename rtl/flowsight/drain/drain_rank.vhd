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
-- Takes one read a cycle; each is answered LATENCY cycles after it, with its
-- tag. A read is one of:
--   lookup  whether a block starts at the address, and its entry;
--   split   where an exception falls: the entry containing the address, and
--           whether the address is that entry's start (the rank's end counts
--           as the start of entry i_entries).
-- An address outside the rank, past the MAX_GROUPS groups held, or not on an
-- instruction, answers not ok.

entity drain_rank is
    generic (
        MAX_GROUPS : positive := 2 ** 14;  -- groups of 64 instructions
        TAGS       : positive := 8;
        LATENCY    : positive := 3         -- cycles from a request to its answer
    );
    port (
        aclk : in std_logic;

        -- Configuration, held while running
        i_rank_base : in unsigned(31 downto 0);  -- the first instruction
        i_rank_size : in unsigned(31 downto 0);  -- the instructions
        i_entries   : in unsigned(31 downto 0);

        -- The table, one word at a time (TABLE_RANK_BITS, TABLE_RANK_COUNTS)
        i_we   : in std_logic;
        i_sel  : in std_logic_vector(1 downto 0);
        i_addr : in unsigned(31 downto 0);
        i_data : in std_logic_vector(63 downto 0);

        s_valid : in std_logic;
        s_tag   : in natural range 0 to TAGS - 1;
        s_addr  : in unsigned(31 downto 0);
        s_split : in std_logic;

        m_valid : out std_logic;
        m_tag   : out natural range 0 to TAGS - 1;
        m_ok    : out std_logic;              -- lookup: a block starts there; split: in the rank
        m_entry : out unsigned(31 downto 0);
        m_start : out std_logic               -- split: the address starts the entry
    );
end entity;

architecture rtl of drain_rank is

    type bits_array_t is array (natural range <>) of std_logic_vector(63 downto 0);
    type count_array_t is array (natural range <>) of unsigned(31 downto 0);
    signal bits_mem  : bits_array_t(0 to MAX_GROUPS - 1);
    signal count_mem : count_array_t(0 to MAX_GROUPS - 1);

    -- Where the address falls: outside, at the rank's end, or in a group
    type place_t is (OUTSIDE_RANK, AT_END, IN_GROUP);

    type stage_t is record
        valid : std_logic;
        tag   : natural range 0 to TAGS - 1;
        split : std_logic;
        place : place_t;
        pos   : unsigned(5 downto 0);  -- the instruction in its group
        bits  : std_logic_vector(63 downto 0);
        count : unsigned(31 downto 0);
    end record;

    constant STAGE_EMPTY : stage_t := ('0', 0, '0', OUTSIDE_RANK, (others => '0'), (others => '0'),
                                       (others => '0'));

    type stages_t is array (0 to LATENCY - 1) of stage_t;
    signal stages : stages_t := (others => STAGE_EMPTY);

    -- The block starts before instruction pos of a group: its count plus its bits set below
    function starts_before(bits : std_logic_vector(63 downto 0); count : unsigned(31 downto 0);
                           pos : unsigned(5 downto 0)) return unsigned is
        variable n : unsigned(31 downto 0) := count;
    begin
        for b in 0 to 63 loop
            if b < to_integer(pos) and bits(b) = '1' then
                n := n + 1;
            end if;
        end loop;
        return n;
    end function;

    signal last : stage_t;

begin

    tables : process(aclk)
    begin
        if rising_edge(aclk) then
            if i_we = '1' and i_addr < MAX_GROUPS then
                if i_sel = TABLE_RANK_BITS then
                    bits_mem(to_integer(i_addr)) <= i_data;
                elsif i_sel = TABLE_RANK_COUNTS then
                    count_mem(to_integer(i_addr)) <= unsigned(i_data(31 downto 0));
                end if;
            end if;
        end if;
    end process;

    -- The group read, then LATENCY - 1 stages
    read : process(aclk)
        variable diff  : unsigned(31 downto 0);
        variable i     : unsigned(29 downto 0);
        variable g     : natural;
    begin
        if rising_edge(aclk) then
            diff := s_addr - i_rank_base;
            i    := diff(31 downto 2);
            stages(0).valid <= s_valid;
            stages(0).tag   <= s_tag;
            stages(0).split <= s_split;
            stages(0).pos   <= i(5 downto 0);
            if diff(1 downto 0) /= "00" or i > i_rank_size or (s_split = '0' and i = i_rank_size)
               or (i < i_rank_size and i(29 downto 6) >= MAX_GROUPS) then
                stages(0).place <= OUTSIDE_RANK;
            elsif i = i_rank_size then
                stages(0).place <= AT_END;
            else
                stages(0).place <= IN_GROUP;
            end if;
            if i(29 downto 6) < MAX_GROUPS then
                g := to_integer(i(29 downto 6));
                stages(0).bits  <= bits_mem(g);
                stages(0).count <= count_mem(g);
            else
                stages(0).bits  <= (others => '0');
                stages(0).count <= (others => '0');
            end if;
            for s in 1 to LATENCY - 1 loop
                stages(s) <= stages(s - 1);
            end loop;
        end if;
    end process;

    -- The answer, from the last stage
    last <= stages(LATENCY - 1);

    answer : process(last, i_entries)
        variable before : unsigned(31 downto 0);
        variable starts : std_logic;
    begin
        before  := starts_before(last.bits, last.count, last.pos);
        starts  := last.bits(to_integer(last.pos));
        m_valid <= last.valid;
        m_tag   <= last.tag;
        case last.place is
            when OUTSIDE_RANK =>
                m_ok    <= '0';
                m_entry <= (others => '0');
                m_start <= '0';
            when AT_END =>
                m_ok    <= '1';
                m_entry <= i_entries;
                m_start <= '1';
            when IN_GROUP =>
                m_start <= starts;
                if last.split = '1' then
                    m_ok <= '1';
                    if starts = '1' then
                        m_entry <= before;
                    else
                        m_entry <= before - 1;
                    end if;
                else
                    m_ok    <= starts;
                    m_entry <= before;
                end if;
        end case;
    end process;

end architecture;
