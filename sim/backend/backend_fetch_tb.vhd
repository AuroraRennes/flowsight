library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.finish;

use work.backend_pkg.all;
use work.axi_mem_pkg.all;

-- Fetch testbench
--
-- Directed tests of backend_fetch with a 2-line cache and 8 entries, the
-- testbench standing in for the annotation memory (reads answered from axi_mem's
-- store, 3 cycles after the address by default) and for the word queue (every
-- slot pushed is logged; full when a test asks). Annotation word w holds
-- 0xC0DE0000 + w. Inputs change and outputs are checked on the falling clock
-- edge.
--
-- Entries (send count, first word; the last one ends at i_annot_words = 70):
--   0: 2, 0     1: 1, 3 (no word)   2: 0, 3      3: 0, 20
--   4: 32, 40   5: 5, 41            6: 0, 60     7: 3, 64
-- Cache line k holds words 16k to 16k + 15, at index k mod 2.

entity backend_fetch_tb is
end entity;

architecture sim of backend_fetch_tb is

    constant BASE  : unsigned(39 downto 0) := x"0040000000";
    constant WORDS : natural := 70;

    subtype slot_t is std_logic_vector(SLOT_BITS - 1 downto 0);
    type slots_t is array (natural range <>) of slot_t;

    type nat_v is array (natural range <>) of natural;
    constant REC_SENDS : nat_v(0 to 7) := (2, 1, 0, 0, 32, 5, 0, 3);
    constant REC_FIRST : nat_v(0 to 7) := (0, 3, 3, 20, 40, 41, 60, 64);

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal annot_words : unsigned(25 downto 0) := to_unsigned(WORDS, 26);
    signal entries     : unsigned(31 downto 0) := to_unsigned(8, 32);
    signal record_we   : std_logic := '0';
    signal record_addr : unsigned(31 downto 0) := (others => '0');
    signal record_data : std_logic_vector(31 downto 0) := (others => '0');
    signal reset_cmd, reset_done : std_logic := '0';

    signal item_tdata  : std_logic_vector(127 downto 0) := (others => '0');
    signal item_tvalid : std_logic := '0';
    signal item_tready : std_logic;

    signal araddr  : unsigned(39 downto 0);
    signal arvalid, rready : std_logic;
    signal arready, rvalid : std_logic := '0';
    signal rdata   : std_logic_vector(511 downto 0) := (others => '0');
    signal rresp   : std_logic_vector(1 downto 0) := "00";

    signal slot_push : std_logic;
    signal slot_data : slot_t;
    signal slot_full : std_logic := '0';
    signal misses    : unsigned(63 downto 0);

    -- Test controls
    signal rd_latency : positive := 3;      -- cycles from the address to the data
    signal rd_fail    : boolean  := false;  -- answer reads with SLVERR
    signal ar_gaps    : boolean  := false;  -- arready low 2 cycles in 3
    signal full_on    : boolean  := false;  -- the queue full 3 cycles in 7

    -- The log since the last log_reset
    signal log_reset  : std_logic := '0';
    signal log        : slots_t(0 to 255);
    signal log_n      : natural := 0;
    signal failed     : boolean := false;    -- a failure slot was pushed
    signal ar_count   : natural := 0;
    signal ar_last    : unsigned(39 downto 0) := (others => '0');
    signal push_full  : natural := 0;        -- pushes while full, never reset

    function word_of(w : natural) return std_logic_vector is
    begin
        return x"C0DE" & std_logic_vector(to_unsigned(w, 16));
    end function;

    function H(e, s, n : natural) return slots_t is
    begin
        return (0 => SLOT_HEADER & std_logic_vector(to_unsigned(e, 32))
                     & std_logic_vector(to_unsigned(s, 6)) & std_logic_vector(to_unsigned(n, 26)));
    end function;

    function W(first, last : natural) return slots_t is
        variable r : slots_t(0 to last - first);
    begin
        for i in r'range loop
            r(i) := SLOT_WORD & x"00000000" & word_of(first + i);
        end loop;
        return r;
    end function;

    function F(e : natural; code : std_logic_vector(3 downto 0)) return slots_t is
    begin
        return (0 => SLOT_FAILURE & std_logic_vector(to_unsigned(e, 32)) & x"0000000" & code);
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 1 ms;
        assert done report "backend_fetch_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.backend_fetch
        generic map (
            MAX_ENTRIES => 16,
            ANNOT_LINES => 2
        )
        port map (
            aclk => aclk, aresetn => aresetn,
            i_annot_base => std_logic_vector(BASE), i_annot_words => std_logic_vector(annot_words),
            i_entries => std_logic_vector(entries),
            i_record_we => record_we, i_record_addr => std_logic_vector(record_addr),
            i_record_data => record_data,
            i_reset_cmd => reset_cmd, o_reset_done => reset_done,
            s_item_tdata => item_tdata, s_item_tvalid => item_tvalid, s_item_tready => item_tready,
            unsigned(m_annot_araddr) => araddr, m_annot_arvalid => arvalid, m_annot_arready => arready,
            m_annot_rdata => rdata, m_annot_rresp => rresp, m_annot_rvalid => rvalid,
            m_annot_rready => rready,
            o_slot_push => slot_push, o_slot_data => slot_data, i_slot_full => slot_full,
            unsigned(o_annot_misses) => misses
        );

    -- The annotation memory: one read at a time, from axi_mem's store
    memory : process(aclk)
        variable cyc, left : natural := 0;
        variable addr      : unsigned(39 downto 0);
    begin
        if rising_edge(aclk) then
            cyc := cyc + 1;
            if rvalid = '1' and rready = '1' then
                rvalid <= '0';
            end if;
            if arvalid = '1' and arready = '1' then
                addr     := araddr;
                ar_last  <= araddr;
                ar_count <= ar_count + 1;
                left     := rd_latency;
            elsif left > 1 then
                left := left - 1;
            elsif left = 1 then
                left   := 0;
                rvalid <= '1';
                rdata  <= axi_mem_store.read(addr);
                rresp  <= "10" when rd_fail else "00";
            end if;
            arready <= '0' when ar_gaps and cyc mod 3 /= 0 else '1';
            if log_reset = '1' then
                ar_count <= 0;
            end if;
        end if;
    end process;

    -- The word queue: logs every slot, full when full_on asks
    queue : process(aclk)
        variable cyc : natural := 0;
    begin
        if rising_edge(aclk) then
            cyc := cyc + 1;
            if slot_push = '1' then
                if slot_full = '1' then
                    push_full <= push_full + 1;
                    report "backend_fetch_tb: a slot pushed while full" severity error;
                end if;
                if log_n <= log'high then
                    log(log_n) <= slot_data;
                end if;
                log_n <= log_n + 1;
                if slot_data(65 downto 64) = SLOT_FAILURE then
                    failed <= true;
                end if;
            end if;
            slot_full <= '1' when full_on and (cyc mod 7 = 1 or cyc mod 7 = 2 or cyc mod 7 = 4)
                         else '0';
            if log_reset = '1' then
                log_n  <= 0;
                failed <= false;
            end if;
        end if;
    end process;

    stimulus : process
        variable saved  : slots_t(0 to 255);
        variable saved_n, before, k : natural;

        procedure new_log is
        begin
            log_reset <= '1';
            wait until falling_edge(aclk);
            log_reset <= '0';
        end procedure;

        procedure write_record(e, s, first : natural) is
        begin
            record_we   <= '1';
            record_addr <= to_unsigned(e, 32);
            record_data <= std_logic_vector(to_unsigned(s, 6)) & std_logic_vector(to_unsigned(first, 26));
            wait until falling_edge(aclk);
            record_we <= '0';
        end procedure;

        -- One item, until fetch is idle again or has pushed a failure
        procedure run_item(first, last : natural; resumed : std_logic := '0') is
        begin
            new_log;
            item_tdata  <= std_logic_vector(to_unsigned(first, 32)) & std_logic_vector(to_unsigned(last, 32))
                           & (63 downto 1 => '0') & resumed;
            item_tvalid <= '1';
            while item_tready /= '1' loop
                wait until falling_edge(aclk);
            end loop;
            wait until falling_edge(aclk);
            item_tvalid <= '0';
            while item_tready /= '1' and not failed loop
                wait until falling_edge(aclk);
            end loop;
            wait until falling_edge(aclk);
        end procedure;

        procedure reset_command is
            variable t : natural := 0;
        begin
            reset_cmd <= '1';
            wait until falling_edge(aclk);
            reset_cmd <= '0';
            while reset_done /= '1' and t < 1000 loop
                wait until falling_edge(aclk);
                t := t + 1;
            end loop;
            assert reset_done = '1' report "the reset command never ends" severity error;
        end procedure;

        procedure check_slots(t : string; expected : slots_t) is
        begin
            assert log_n = expected'length
                report t & ": " & integer'image(log_n) & " slots, expected " & integer'image(expected'length)
                severity error;
            for i in 0 to minimum(log_n, expected'length) - 1 loop
                if log(i) /= expected(expected'low + i) then
                    report t & ": slot " & integer'image(i) & " is " & to_hstring(log(i)) & ", expected "
                           & to_hstring(expected(expected'low + i)) severity error;
                    exit;
                end if;
            end loop;
        end procedure;

        procedure check_reads(t : string; n : natural; last : unsigned(39 downto 0) := BASE) is
        begin
            assert ar_count = n
                report t & ": " & integer'image(ar_count) & " reads, expected " & integer'image(n)
                severity error;
            if n > 0 then
                assert ar_last = last
                    report t & ": last read at " & to_hstring(ar_last) & ", expected " & to_hstring(last)
                    severity error;
            end if;
        end procedure;

    begin
        -- The annotation words and the records, under reset
        axi_mem_store.clear;
        for i in 0 to WORDS - 1 loop
            axi_mem_store.write_word(BASE + 4 * i, word_of(i));
        end loop;
        wait until falling_edge(aclk);
        for e in 0 to 7 loop
            write_record(e, REC_SENDS(e), REC_FIRST(e));
        end loop;
        for i in 1 to 2 loop wait until falling_edge(aclk); end loop;
        aresetn <= '1';
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;

        -- Test 1: the reset command is answered, nothing pushed, no read
        new_log;
        reset_command;
        check_slots("test1", (1 to 0 => (others => '0')));
        check_reads("test1", 0);

        -- Test 2: entry 0, 3 words: the header, then the words after a miss on line 0
        run_item(0, 0);
        check_slots("test2", H(0, 2, 3) & W(0, 2));
        check_reads("test2", 1, BASE);
        assert misses = 1 report "test2: misses " & integer'image(to_integer(misses)) severity error;

        -- Test 3: entry 0 again: the same slots, hits only
        run_item(0, 0);
        check_slots("test3", H(0, 2, 3) & W(0, 2));
        check_reads("test3", 0);

        -- Test 4: entries 1 and 2: a header without words, then 17 words across lines 0 and 1
        run_item(1, 2);
        check_slots("test4", H(1, 1, 0) & H(2, 0, 17) & W(3, 19));
        check_reads("test4", 1, BASE + 64);

        -- Test 5: a resumed item from entry 2 runs entry 3 only; line 2 takes line 0's place
        run_item(2, 3, '1');
        check_slots("test5", H(3, 0, 20) & W(20, 39));
        check_reads("test5", 1, BASE + 128);

        -- Test 6: a resumed item of one entry runs nothing and is taken
        run_item(4, 4, '1');
        check_slots("test6", (1 to 0 => (others => '0')));
        check_reads("test6", 0);

        -- Test 7: entry 0 again: line 0 was evicted, read again
        run_item(0, 0);
        check_slots("test7", H(0, 2, 3) & W(0, 2));
        check_reads("test7", 1, BASE);

        -- Test 8: the last entry ends at i_annot_words
        run_item(7, 7);
        check_slots("test8", H(7, 3, 6) & W(64, 69));
        check_reads("test8", 1, BASE + 256);

        -- Test 9: entry 4 with MAX_SENDS sends, then entry 5: a miss on each line
        run_item(4, 5);
        check_slots("test9", H(4, 32, 1) & W(40, 40) & H(5, 5, 19) & W(41, 59));
        check_reads("test9", 2, BASE + 192);

        -- Test 10: all entries, then again from an empty cache with the queue often full, the
        -- read address often not ready and a longer latency: the same slots and misses
        reset_command;
        before := to_integer(misses);
        run_item(0, 7);
        check_slots("test10", H(0, 2, 3) & W(0, 2) & H(1, 1, 0) & H(2, 0, 17) & W(3, 19)
                              & H(3, 0, 20) & W(20, 39) & H(4, 32, 1) & W(40, 40)
                              & H(5, 5, 19) & W(41, 59) & H(6, 0, 4) & W(60, 63) & H(7, 3, 6) & W(64, 69));
        saved   := log;
        saved_n := log_n;
        k       := to_integer(misses) - before;
        assert k = 5 report "test10: " & integer'image(k) & " misses, expected 5" severity error;
        reset_command;
        full_on    <= true;
        ar_gaps    <= true;
        rd_latency <= 9;
        before := to_integer(misses);
        run_item(0, 7);
        check_slots("test10b", saved(0 to saved_n - 1));
        assert to_integer(misses) - before = k report "test10b: misses differ" severity error;
        assert push_full = 0 report "test10b: pushes while full" severity error;
        full_on    <= false;
        ar_gaps    <= false;
        rd_latency <= 3;

        -- Test 11: an entry at i_entries: a failure slot after entry 7; fetch then takes no
        -- item until a reset command
        run_item(6, 8);
        check_slots("test11", H(6, 0, 4) & W(60, 63) & H(7, 3, 6) & W(64, 69) & F(8, FAIL_UNKNOWN));
        item_tvalid <= '1';
        for i in 1 to 20 loop wait until falling_edge(aclk); end loop;
        assert item_tready = '0' report "test11: an item taken after the failure" severity error;
        item_tvalid <= '0';
        reset_command;
        wait until falling_edge(aclk);
        assert item_tready = '1' report "test11: not ready after the reset command" severity error;

        -- Test 12: a record ending before its start (entry 5 moved to word 10): a failure,
        -- no header
        write_record(5, 5, 10);
        run_item(4, 4);
        check_slots("test12", F(4, FAIL_RECORD));
        write_record(5, 5, 41);
        reset_command;

        -- Test 13: a record ending past i_annot_words (62): entry 6 ends at 64
        annot_words <= to_unsigned(62, 26);
        run_item(5, 6);
        check_slots("test13", H(5, 5, 19) & W(41, 59) & F(6, FAIL_RECORD));
        annot_words <= to_unsigned(WORDS, 26);
        reset_command;

        -- Test 14: a record with MAX_SENDS + 1 sends
        write_record(0, MAX_SENDS + 1, 0);
        run_item(0, 0);
        check_slots("test14", F(0, FAIL_RECORD));
        write_record(0, 2, 0);
        reset_command;

        -- Test 15: a read answered with an error: entry 2's header, then the failure, and
        -- the miss not counted
        rd_fail <= true;
        before := to_integer(misses);
        run_item(1, 2);
        check_slots("test15", H(1, 1, 0) & H(2, 0, 17) & F(2, FAIL_BUS));
        assert to_integer(misses) = before report "test15: the failed read counted as a miss" severity error;
        rd_fail <= false;
        reset_command;

        -- Test 16: with 3 entries, entry 2 is the last and ends at i_annot_words; entry 3 fails
        entries <= to_unsigned(3, 32);
        run_item(2, 3);
        check_slots("test16", H(2, 0, 67) & W(3, 69) & F(3, FAIL_UNKNOWN));
        reset_command;

        -- Test 17: an entry at MAX_ENTRIES (16) fails even below i_entries
        entries <= to_unsigned(32, 32);
        run_item(16, 16);
        check_slots("test17", F(16, FAIL_UNKNOWN));
        entries <= to_unsigned(8, 32);
        reset_command;

        -- Test 18: a reset command during an item is served once the item is done, and
        -- empties the cache: entry 7's line, the last one read, is read again
        new_log;
        rd_latency  <= 20;
        item_tdata  <= std_logic_vector(to_unsigned(0, 32)) & std_logic_vector(to_unsigned(7, 32))
                       & (63 downto 0 => '0');
        item_tvalid <= '1';
        while item_tready /= '1' loop
            wait until falling_edge(aclk);
        end loop;
        wait until falling_edge(aclk);
        item_tvalid <= '0';
        for i in 1 to 5 loop wait until falling_edge(aclk); end loop;
        reset_command;
        assert log_n = 78
            report "test18: " & integer'image(log_n) & " slots when the reset is done, expected 78"
            severity error;
        rd_latency <= 3;
        run_item(7, 7);
        check_reads("test18", 1, BASE + 256);

        -- Test 19: a record written at MAX_ENTRIES + 7 is dropped, entry 7 unchanged
        write_record(16 + 7, 1, 0);
        run_item(7, 7);
        check_slots("test19", H(7, 3, 6) & W(64, 69));

        report "backend_fetch_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
