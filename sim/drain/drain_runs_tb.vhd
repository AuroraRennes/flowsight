library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.finish;

use work.drain_pkg.all;

-- Run records testbench
--
-- Directed tests of drain_runs holding up to 128 records, the table's first
-- i_entries of them written from rec. The stimulus drives the reads on PORTS
-- ports; the checker takes each read at the rising edge that drain_runs takes
-- it and checks its answer LATENCY - 1 rising edges later against the records
-- written: the run's sends, its last entry and the one after, and whether that
-- one is past the table; a record past the table reads as zero. Inputs change
-- and outputs are checked on the falling clock edge.

entity drain_runs_tb is
    generic (
        PORTS   : positive := 2;
        LATENCY : positive := 3
    );
end entity;

architecture sim of drain_runs_tb is

    constant MAX_ENTRIES : positive := 128;
    constant TAGS        : positive := 3;
    constant TAG_BITS    : positive := clog2(TAGS);

    -- Record k: the entries after it in its run (5:0), the run's sends (16:6)
    function rec(k : natural) return std_logic_vector is
        variable len, sends : natural;
    begin
        len   := (k * 13) mod 50;
        sends := (k * 151 + 7) mod 2048;
        case k is
            when 0      => len := 63;    -- the longest run, 64 entries left after it
            when 1      => sends := 2047;
            when 37     => len := 62;    -- next is entry 100, the table's end
            when 89     => len := 9;     -- next is entry 99, the last
            when 90     => len := 9;     -- next is entry 100
            when others => null;
        end case;
        return std_logic_vector(to_unsigned(sends, 11)) & std_logic_vector(to_unsigned(len, 6));
    end function;

    signal aclk : std_logic := '0';
    signal done : boolean   := false;

    signal entries : natural range 0 to MAX_ENTRIES := 100;
    signal we      : std_logic := '0';
    signal sel     : std_logic_vector(1 downto 0) := TABLE_RUNS;
    signal addr    : unsigned(31 downto 0) := (others => '0');
    signal data    : std_logic_vector(16 downto 0) := (others => '0');

    type tag_array is array (0 to PORTS - 1) of natural range 0 to TAGS - 1;
    type entry_array is array (0 to PORTS - 1) of natural;

    signal s_valid : std_logic_vector(PORTS - 1 downto 0) := (others => '0');
    signal s_tag   : tag_array   := (others => 0);
    signal s_entry : entry_array := (others => 0);
    signal s_tag_v   : std_logic_vector(PORTS * TAG_BITS - 1 downto 0);
    signal s_entry_v : std_logic_vector(PORTS * 32 - 1 downto 0);

    signal m_valid  : std_logic_vector(PORTS - 1 downto 0);
    signal m_tag    : std_logic_vector(PORTS * TAG_BITS - 1 downto 0);
    signal m_hit    : std_logic_vector(PORTS * TAGS - 1 downto 0);
    signal m_length : std_logic_vector(PORTS * 6 - 1 downto 0);
    signal m_sends  : std_logic_vector(PORTS * 11 - 1 downto 0);
    signal m_last   : std_logic_vector(PORTS * 32 - 1 downto 0);
    signal m_next   : std_logic_vector(PORTS * 32 - 1 downto 0);
    signal m_off    : std_logic_vector(PORTS - 1 downto 0);

    -- The records written, as the testbench knows them
    type recs_t is array (0 to MAX_ENTRIES - 1) of std_logic_vector(16 downto 0);
    signal recs : recs_t := (others => (others => '0'));

    signal answers : natural := 0;  -- answers the checker has seen

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 100 us;
        assert done report "drain_runs_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    requests : for p in 0 to PORTS - 1 generate
        s_tag_v((p + 1) * TAG_BITS - 1 downto p * TAG_BITS) <= std_logic_vector(to_unsigned(s_tag(p), TAG_BITS));
        s_entry_v((p + 1) * 32 - 1 downto p * 32)            <= std_logic_vector(to_unsigned(s_entry(p), 32));
    end generate;

    dut : entity work.drain_runs
        generic map (MAX_ENTRIES => MAX_ENTRIES, PORTS => PORTS, TAGS => TAGS, LATENCY => LATENCY)
        port map (
            aclk => aclk, i_entries => std_logic_vector(to_unsigned(entries, 32)),
            i_we => we, i_sel => sel, i_addr => std_logic_vector(addr), i_data => data,
            s_valid => s_valid, s_tag => s_tag_v, s_entry => s_entry_v,
            m_valid => m_valid, m_tag => m_tag, m_hit => m_hit, m_length => m_length,
            m_sends => m_sends, m_last => m_last, m_next => m_next, m_off => m_off
        );

    -- Each read against its answer, LATENCY - 1 rising edges after drain_runs takes it
    checker : process
        type request_t is record
            valid : std_logic;
            tag   : natural;
            entry : natural;
        end record;
        type history_t is array (0 to LATENCY - 1) of request_t;
        type histories_t is array (0 to PORTS - 1) of history_t;
        variable hist : histories_t := (others => (others => ('0', 0, 0)));
        variable r    : request_t;
        variable word : std_logic_vector(16 downto 0);
        variable len  : natural;
        variable room : natural;
        variable hit  : std_logic_vector(TAGS - 1 downto 0);
        variable off  : std_logic;
        variable n    : natural;
    begin
        wait until rising_edge(aclk);
        for p in 0 to PORTS - 1 loop
            for k in LATENCY - 1 downto 1 loop
                hist(p)(k) := hist(p)(k - 1);
            end loop;
            hist(p)(0) := (s_valid(p), s_tag(p), s_entry(p));
        end loop;
        wait until falling_edge(aclk);
        n := 0;
        for p in 0 to PORTS - 1 loop
            r := hist(p)(LATENCY - 1);
            hit := (others => '0');
            if r.valid = '1' then
                hit(r.tag) := '1';
            end if;
            assert m_valid(p) = r.valid
                report "checker: port " & integer'image(p) & " m_valid " & std_logic'image(m_valid(p))
                severity error;
            assert m_hit((p + 1) * TAGS - 1 downto p * TAGS) = hit
                report "checker: port " & integer'image(p) & " m_hit " & to_hstring(m_hit) severity error;
            if r.valid = '1' then
                -- the expected answer
                word := (others => '0');
                room := 0;
                if r.entry < entries then
                    word := recs(r.entry);
                    room := minimum(64, entries - r.entry - 1);
                end if;
                len := to_integer(unsigned(word(5 downto 0)));
                off := '0';
                if len >= room then
                    off := '1';
                end if;
                assert to_integer(unsigned(m_tag((p + 1) * TAG_BITS - 1 downto p * TAG_BITS))) = r.tag
                    report "checker: port " & integer'image(p) & " tag for entry "
                           & integer'image(r.entry) severity error;
                assert m_length((p + 1) * 6 - 1 downto p * 6) = word(5 downto 0)
                       and m_sends((p + 1) * 11 - 1 downto p * 11) = word(16 downto 6)
                    report "checker: port " & integer'image(p) & " record of entry "
                           & integer'image(r.entry) severity error;
                assert unsigned(m_last((p + 1) * 32 - 1 downto p * 32)) = r.entry + len
                       and unsigned(m_next((p + 1) * 32 - 1 downto p * 32)) = r.entry + 1 + len
                    report "checker: port " & integer'image(p) & " last/next of entry "
                           & integer'image(r.entry) severity error;
                assert m_off(p) = off
                    report "checker: port " & integer'image(p) & " off " & std_logic'image(m_off(p))
                           & " for entry " & integer'image(r.entry) severity error;
                n := n + 1;
            end if;
        end loop;
        answers <= answers + n;
    end process;

    stimulus : process
        variable n0 : natural;

        procedure write_rec(k : natural; w : std_logic_vector(16 downto 0)) is
        begin
            we   <= '1';
            addr <= to_unsigned(k, 32);
            data <= w;
            recs(k) <= w;
            wait until falling_edge(aclk);
            we <= '0';
        end procedure;

        -- Entries first to last on port 0 alone, one a cycle, the tags in turn
        procedure sweep(first, last : natural) is
        begin
            for e in first to last loop
                s_valid    <= (0 => '1', others => '0');
                s_entry(0) <= e;
                s_tag(0)   <= e mod TAGS;
                wait until falling_edge(aclk);
            end loop;
            s_valid <= (others => '0');
        end procedure;

        procedure ask(e : natural) is
        begin
            s_valid    <= (0 => '1', others => '0');
            s_entry(0) <= e;
            s_tag(0)   <= 1;
            wait until falling_edge(aclk);
            s_valid <= (others => '0');
            for i in 1 to LATENCY - 1 loop wait until falling_edge(aclk); end loop;
        end procedure;

        procedure drain is
        begin
            for i in 1 to LATENCY + 2 loop
                wait until falling_edge(aclk);
            end loop;
        end procedure;

    begin
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;

        -- Test 1: nothing asked, nothing answered
        for i in 1 to LATENCY + 2 loop wait until falling_edge(aclk); end loop;
        assert answers = 0 and m_valid = (m_valid'range => '0')
            report "test1: an answer without a read" severity error;

        for k in 0 to MAX_ENTRIES - 1 loop
            write_rec(k, rec(k));
        end loop;

        -- Test 2: every entry on port 0, back to back, past the table's 100 to the 128 held
        n0 := answers;
        sweep(0, MAX_ENTRIES - 1);
        drain;
        assert answers - n0 = MAX_ENTRIES
            report "test2: " & integer'image(answers - n0) & " answers" severity error;

        -- Test 3: the ends of runs, expected values written out
        ask(0);
        assert m_last(31 downto 0) = x"0000003F" and m_next(31 downto 0) = x"00000040" and m_off(0) = '0'
            report "test3: entry 0, a run of 64" severity error;
        ask(1);
        assert m_sends(10 downto 0) = "11111111111" report "test3: entry 1, 2047 sends" severity error;
        ask(37);
        assert m_next(31 downto 0) = x"00000064" and m_off(0) = '1'
            report "test3: entry 37, next at the table's end" severity error;
        ask(89);
        assert m_next(31 downto 0) = x"00000063" and m_off(0) = '0'
            report "test3: entry 89, next is the last" severity error;
        ask(99);
        assert m_off(0) = '1' report "test3: entry 99, the last" severity error;
        ask(100);
        assert m_length(5 downto 0) = "000000" and m_sends(10 downto 0) = "00000000000"
               and m_next(31 downto 0) = x"00000065" and m_off(0) = '1'
            report "test3: entry 100, past the table" severity error;

        -- Test 4: every port each cycle, each with its own tag, entries past the 128 held
        n0 := answers;
        for i in 0 to 3 * MAX_ENTRIES loop
            for p in 0 to PORTS - 1 loop
                s_valid(p) <= '1';
                if (i + p) mod 4 = 3 then
                    s_valid(p) <= '0';
                end if;
                s_entry(p) <= (i * PORTS + p * 37) mod (MAX_ENTRIES + 20);
                s_tag(p)   <= (i + p) mod TAGS;
            end loop;
            wait until falling_edge(aclk);
        end loop;
        s_valid <= (others => '0');
        drain;
        assert answers > n0 report "test4: no answers" severity error;

        -- Test 5: a smaller table: the records past it read as zero
        entries <= 50;
        wait until falling_edge(aclk);
        sweep(0, 70);
        drain;
        entries <= 100;
        wait until falling_edge(aclk);

        -- Test 6: writes of the rank's tables, and one past MAX_ENTRIES, leave the records as they were
        we   <= '1';
        data <= (others => '1');
        sel  <= TABLE_RANK_BITS;
        addr <= to_unsigned(3, 32);
        wait until falling_edge(aclk);
        sel <= TABLE_RANK_COUNTS;
        wait until falling_edge(aclk);
        sel  <= TABLE_RUNS;
        addr <= to_unsigned(MAX_ENTRIES, 32);
        wait until falling_edge(aclk);
        we <= '0';
        sweep(0, 10);
        drain;

        report "drain_runs_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
