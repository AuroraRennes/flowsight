library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.finish;

use work.drain_pkg.all;

-- Rank testbench
--
-- Directed tests of drain_rank on a rank of 364 instructions over MAX_GROUPS
-- groups, its block starts given by is_start. The stimulus drives the requests;
-- the checker takes each request at the rising edge that the rank takes it and
-- checks its answer LATENCY - 1 rising edges later against the starts: a lookup
-- is ok on a start, with the starts before it; a split is ok in the rank, with
-- the entry containing the address and whether it starts there. Inputs change
-- and outputs are checked on the falling clock edge.

entity drain_rank_tb is
    generic (
        LATENCY : positive := 3
    );
end entity;

architecture sim of drain_rank_tb is

    constant MAX_GROUPS  : positive := 8;
    constant MAX_ENTRIES : positive := 1024;
    constant TAGS        : positive := 3;
    constant TAG_BITS    : positive := clog2(TAGS);
    constant SIZE        : natural  := 364;

    -- Groups 0 and 3 full, 1 and 4 all but their last instruction: group 2 counts 127 starts
    -- before it and group 5 256, so the answers carry into and borrow from the count's high bits
    function is_start(i : natural) return boolean is
    begin
        return i < 127 or i = 129 or i = 140 or (i >= 192 and i < 319) or i = 330 or i = 360;
    end function;

    function starts_below(i : natural) return natural is
        variable n : natural := 0;
    begin
        for j in 0 to i - 1 loop
            if j < SIZE and is_start(j) then
                n := n + 1;
            end if;
        end loop;
        return n;
    end function;

    constant ENTRIES : natural := starts_below(SIZE);

    signal aclk : std_logic := '0';
    signal done : boolean   := false;

    signal rank_size : unsigned(31 downto 0) := to_unsigned(SIZE, 32);
    signal entries_v : unsigned(31 downto 0) := to_unsigned(ENTRIES, 32);
    signal we        : std_logic := '0';
    signal sel       : std_logic_vector(1 downto 0) := (others => '0');
    signal addr      : unsigned(31 downto 0) := (others => '0');
    signal data      : std_logic_vector(63 downto 0) := (others => '0');

    signal s_valid  : std_logic := '0';
    signal s_tag    : natural range 0 to TAGS - 1 := 0;
    signal s_offset : unsigned(31 downto 0) := (others => '0');
    signal s_split  : std_logic := '0';
    signal m_valid  : std_logic;
    signal m_tag    : std_logic_vector(TAG_BITS - 1 downto 0);
    signal m_ok     : std_logic;
    signal m_entry  : unsigned(31 downto 0);
    signal m_start  : std_logic;

    signal answers : natural := 0;  -- answers the checker has seen

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 100 us;
        assert done report "drain_rank_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.drain_rank
        generic map (MAX_GROUPS => MAX_GROUPS, MAX_ENTRIES => MAX_ENTRIES, TAGS => TAGS,
                     LATENCY => LATENCY)
        port map (
            aclk => aclk,
            i_rank_size => std_logic_vector(rank_size), i_entries => std_logic_vector(entries_v),
            i_we => we, i_sel => sel, i_addr => std_logic_vector(addr), i_data => data,
            s_valid => s_valid, s_tag => std_logic_vector(to_unsigned(s_tag, TAG_BITS)),
            s_offset => std_logic_vector(s_offset), s_split => s_split,
            m_valid => m_valid, m_tag => m_tag, m_ok => m_ok, unsigned(m_entry) => m_entry,
            m_start => m_start
        );

    -- Each request against its answer, LATENCY - 1 rising edges after the rank takes it
    checker : process
        type request_t is record
            valid  : std_logic;
            tag    : natural;
            offset : unsigned(31 downto 0);
            split  : std_logic;
        end record;
        type history_t is array (0 to LATENCY - 1) of request_t;
        variable hist : history_t := (others => ('0', 0, (others => '0'), '0'));
        variable r    : request_t;
        variable i    : natural;
        variable ok   : std_logic;
        variable ent  : natural;
        variable st   : std_logic;
    begin
        wait until rising_edge(aclk);
        for k in LATENCY - 1 downto 1 loop
            hist(k) := hist(k - 1);
        end loop;
        hist(0) := (s_valid, s_tag, s_offset, s_split);
        wait until falling_edge(aclk);
        r := hist(LATENCY - 1);
        assert m_valid = r.valid report "checker: m_valid " & std_logic'image(m_valid) severity error;
        if r.valid = '1' then
            -- the expected answer
            ok  := '0';
            ent := 0;
            st  := '0';
            if r.offset(1 downto 0) = "00" and r.offset(31 downto 2) <= rank_size then
                i := to_integer(r.offset(31 downto 2));
                if i = to_integer(rank_size) then
                    ok  := r.split;
                    ent := to_integer(entries_v);
                    st  := '1';
                elsif i < 64 * MAX_GROUPS then
                    ent := starts_below(i);
                    if is_start(i) then
                        st := '1';
                    end if;
                    if r.split = '1' then
                        ok := '1';
                        if st = '0' then
                            ent := ent - 1;
                        end if;
                    else
                        ok := st;
                    end if;
                end if;
            end if;
            assert to_integer(unsigned(m_tag)) = r.tag
                report "checker: tag " & to_hstring(m_tag) & " for offset " & to_hstring(r.offset)
                severity error;
            assert m_ok = ok
                report "checker: ok " & std_logic'image(m_ok) & " for split " & std_logic'image(r.split)
                       & " at " & to_hstring(r.offset) severity error;
            if ok = '1' then
                assert m_entry = ent
                    report "checker: entry " & integer'image(to_integer(m_entry)) & ", expected "
                           & integer'image(ent) & ", for split " & std_logic'image(r.split) & " at "
                           & to_hstring(r.offset) severity error;
            end if;
            if ok = '1' and r.split = '1' then
                assert m_start = st
                    report "checker: start " & std_logic'image(m_start) & " at " & to_hstring(r.offset)
                    severity error;
            end if;
            answers <= answers + 1;
        end if;
    end process;

    stimulus : process
        variable n0 : natural;

        -- Both tables, from is_start
        procedure write_rank is
            variable bits : std_logic_vector(63 downto 0);
        begin
            for g in 0 to MAX_GROUPS - 1 loop
                for b in 0 to 63 loop
                    bits(b) := '0';
                    if 64 * g + b < SIZE and is_start(64 * g + b) then
                        bits(b) := '1';
                    end if;
                end loop;
                we   <= '1';
                addr <= to_unsigned(g, 32);
                sel  <= TABLE_RANK_BITS;
                data <= bits;
                wait until falling_edge(aclk);
                sel  <= TABLE_RANK_COUNTS;
                data <= std_logic_vector(to_unsigned(starts_below(64 * g), 64));
                wait until falling_edge(aclk);
            end loop;
            we <= '0';
            wait until falling_edge(aclk);
        end procedure;

        -- Every instruction from first to last, one request a cycle, the tags in turn
        procedure sweep(split : std_logic; first, last : natural) is
        begin
            for i in first to last loop
                s_valid  <= '1';
                s_split  <= split;
                s_offset <= to_unsigned(4 * i, 32);
                s_tag    <= i mod TAGS;
                wait until falling_edge(aclk);
            end loop;
            s_valid <= '0';
        end procedure;

        procedure ask(split : std_logic; offset : unsigned(31 downto 0); tag : natural) is
        begin
            s_valid  <= '1';
            s_split  <= split;
            s_offset <= offset;
            s_tag    <= tag;
            wait until falling_edge(aclk);
            s_valid <= '0';
        end procedure;

        procedure drain is
        begin
            for i in 1 to LATENCY + 1 loop
                wait until falling_edge(aclk);
            end loop;
        end procedure;

    begin
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;
        assert ENTRIES = 258 report "is_start gives " & integer'image(ENTRIES) & " entries" severity failure;

        -- Test 1: nothing asked, nothing answered
        for i in 1 to LATENCY + 2 loop wait until falling_edge(aclk); end loop;
        assert answers = 0 and m_valid = '0' report "test1: an answer without a request" severity error;

        write_rank;

        -- Test 2: a lookup of every instruction, back to back, and of the rank's end
        n0 := answers;
        sweep('0', 0, SIZE);
        drain;
        assert answers - n0 = SIZE + 1
            report "test2: " & integer'image(answers - n0) & " answers" severity error;

        -- Test 3: a split of every instruction, back to back, and of the rank's end
        n0 := answers;
        sweep('1', 0, SIZE);
        drain;
        assert answers - n0 = SIZE + 1
            report "test3: " & integer'image(answers - n0) & " answers" severity error;

        -- Test 4: the count's carry and borrow, expected values written out
        ask('0', to_unsigned(4 * 140, 32), 1);
        for i in 1 to LATENCY - 1 loop wait until falling_edge(aclk); end loop;
        assert m_valid = '1' and m_ok = '1' and m_entry = 128
            report "test4: lookup of 140, entry " & integer'image(to_integer(m_entry)) severity error;
        ask('1', to_unsigned(4 * 320, 32), 2);
        for i in 1 to LATENCY - 1 loop wait until falling_edge(aclk); end loop;
        assert m_valid = '1' and m_ok = '1' and m_entry = 255 and m_start = '0'
            report "test4: split of 320, entry " & integer'image(to_integer(m_entry)) severity error;
        ask('1', to_unsigned(4 * SIZE, 32), 0);
        for i in 1 to LATENCY - 1 loop wait until falling_edge(aclk); end loop;
        assert m_valid = '1' and m_ok = '1' and m_entry = 258 and m_start = '1'
            report "test4: split of the rank's end" severity error;

        -- Test 5: lookups and splits mixed, with gaps, and addresses outside the rank: past its
        -- end, not on an instruction, below its base
        for i in 0 to 3 * SIZE loop
            s_valid  <= '0';
            if i mod 3 /= 2 then
                s_valid <= '1';
            end if;
            s_split  <= '0';
            if i mod 5 < 2 then
                s_split <= '1';
            end if;
            s_offset <= to_unsigned(4 * ((i * 7) mod (SIZE + 20)), 32);
            if i mod 11 = 0 then
                s_offset <= to_unsigned(4 * (i mod SIZE) + 1 + i mod 3, 32);
            elsif i mod 13 = 0 then
                s_offset <= x"FFFFFFFC";
            end if;
            s_tag <= i mod TAGS;
            wait until falling_edge(aclk);
        end loop;
        s_valid <= '0';
        drain;

        -- Test 6: a rank past the MAX_GROUPS groups held: an address in a group past them is not
        -- ok; the end still splits
        rank_size <= to_unsigned(64 * MAX_GROUPS + 40, 32);
        wait until falling_edge(aclk);
        ask('0', to_unsigned(4 * (64 * MAX_GROUPS + 3), 32), 0);
        ask('1', to_unsigned(4 * (64 * MAX_GROUPS + 3), 32), 1);
        ask('1', to_unsigned(4 * (64 * MAX_GROUPS + 40), 32), 2);
        sweep('1', 0, 30);
        drain;
        rank_size <= to_unsigned(SIZE, 32);

        -- Test 7: a write of the run table, and one past MAX_GROUPS, leave the rank as it was
        we   <= '1';
        sel  <= TABLE_RUNS;
        addr <= to_unsigned(0, 32);
        data <= (others => '1');
        wait until falling_edge(aclk);
        sel  <= TABLE_RANK_BITS;
        addr <= to_unsigned(MAX_GROUPS, 32);
        wait until falling_edge(aclk);
        sel  <= TABLE_RANK_COUNTS;
        wait until falling_edge(aclk);
        we <= '0';
        sweep('0', 0, 63);
        sweep('1', 0, 63);
        drain;

        report "drain_rank_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
