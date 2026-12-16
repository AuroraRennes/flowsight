library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.finish;

use work.backend_pkg.all;
use work.axi_mem_pkg.all;

-- Translation unit testbench
--
-- Directed tests of backend_xlat, the testbench standing in for the memory port:
-- it takes every write into axi_mem's store, answers each read 3 cycles later,
-- and logs both, so each test checks the walk and the allocation write by write.
-- Inputs change and outputs are checked on the falling clock edge.
--
-- With the base at 0x40100000: level 1 is 1 MB at the base, the first level-2
-- table takes the next 1 MB (pointer 0x800), the first page follows (0x1000).

entity backend_xlat_tb is
end entity;

architecture sim of backend_xlat_tb is

    constant BASE : unsigned(39 downto 0) := x"0040100000";
    constant MB   : natural := 2 ** 20;

    subtype line_t is std_logic_vector(511 downto 0);
    constant ONES : std_logic_vector(63 downto 0) := (others => '1');

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;
    signal limit   : unsigned(39 downto 0) := BASE + 256 * MB;

    signal req, alloc, xdone, is_new, clear, clear_done : std_logic := '0';
    signal page : unsigned(35 downto 0) := (others => '0');
    signal ptr  : unsigned(22 downto 0);
    signal code : std_logic_vector(3 downto 0);

    signal wr_valid, rd_req : std_logic;
    signal wr_addr, rd_addr : unsigned(39 downto 0);
    signal wr_data : line_t;
    signal wr_strb : std_logic_vector(63 downto 0);
    signal rd_done, rd_err : std_logic := '0';
    signal rd_data : line_t := (others => '0');
    signal xlat_misses, walks, allocations : unsigned(63 downto 0);

    -- The memory side's log since the last log_reset
    type nat_v is array (0 to 3) of natural;
    signal log_reset : std_logic := '0';
    signal rd_fail   : boolean := false;               -- answer reads with an error
    signal reads, zeros, entries : natural := 0;
    signal rd_last   : unsigned(39 downto 0) := (others => '0');
    signal zero_lo, zero_hi : unsigned(39 downto 0) := (others => '0');
    type addr_v is array (0 to 3) of unsigned(39 downto 0);
    type word_v is array (0 to 3) of std_logic_vector(31 downto 0);
    signal e_addr : addr_v;                            -- entries written, in order
    signal e_val  : word_v;

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 20 ms;
        assert done report "backend_xlat_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.backend_xlat
        generic map (
            XLAT_ENTRIES => 4
        )
        port map (
            aclk => aclk, aresetn => aresetn,
            i_shadow_base => std_logic_vector(BASE), i_shadow_limit => std_logic_vector(limit),
            i_req => req, i_page => std_logic_vector(page), i_alloc => alloc,
            o_done => xdone, unsigned(o_ptr) => ptr, o_new => is_new, o_code => code,
            i_clear => clear, o_clear_done => clear_done,
            o_wr_valid => wr_valid, i_wr_ready => '1', unsigned(o_wr_addr) => wr_addr,
            o_wr_data => wr_data, o_wr_strb => wr_strb,
            o_rd_req => rd_req, unsigned(o_rd_addr) => rd_addr,
            i_rd_done => rd_done, i_rd_data => rd_data, i_rd_err => rd_err,
            unsigned(o_xlat_misses) => xlat_misses, unsigned(o_walks) => walks,
            unsigned(o_allocations) => allocations
        );

    -- The memory port: writes taken at once, reads answered 3 cycles after the request
    memory : process(aclk)
        variable wait_rd : natural := 0;
        variable aligned : unsigned(39 downto 0);
        variable w       : natural;
    begin
        if rising_edge(aclk) then
            rd_done <= '0';
            rd_err  <= '0';
            if wr_valid = '1' then
                aligned := wr_addr(39 downto 6) & "000000";
                axi_mem_store.write(aligned, wr_data, wr_strb);
                if wr_strb = ONES then
                    if wr_data /= (line_t'range => '0') then
                        report "backend_xlat_tb: a full-line write of non-zero data" severity error;
                    end if;
                    if zeros = 0 then
                        zero_lo <= aligned;
                    end if;
                    zero_hi <= aligned;
                    zeros   <= zeros + 1;
                else
                    w := 0;
                    for i in 0 to 15 loop
                        if wr_strb(4 * i) = '1' then
                            w := i;
                        end if;
                    end loop;
                    if entries < 4 then
                        e_addr(entries) <= aligned + 4 * w;
                        e_val(entries)  <= wr_data(32 * w + 31 downto 32 * w);
                    end if;
                    entries <= entries + 1;
                end if;
            end if;
            if rd_req = '1' then
                rd_last <= rd_addr;
                reads   <= reads + 1;
                wait_rd := 3;
            elsif wait_rd > 1 then
                wait_rd := wait_rd - 1;
            elsif wait_rd = 1 then
                wait_rd := 0;
                rd_done <= '1';
                rd_data <= axi_mem_store.read(rd_addr(39 downto 6) & "000000");
                rd_err  <= '1' when rd_fail else '0';
            end if;
            if log_reset = '1' then
                reads   <= 0;
                zeros   <= 0;
                entries <= 0;
            end if;
        end if;
    end process;

    stimulus : process
        procedure new_log is
        begin
            log_reset <= '1';
            wait until falling_edge(aclk);
            log_reset <= '0';
        end procedure;

        -- Translate a page (region i1, page i2 in it); the answer is in ptr, is_new and code
        procedure translate(i1, i2 : natural; a : std_logic) is
        begin
            new_log;
            page  <= to_unsigned(i1, 18) & to_unsigned(i2, 18);
            alloc <= a;
            req   <= '1';
            wait until falling_edge(aclk);
            req <= '0';
            while xdone /= '1' loop
                wait until falling_edge(aclk);
            end loop;
        end procedure;

        procedure check_answer(t : string; p : natural; n : std_logic;
                               c : std_logic_vector(3 downto 0) := FAIL_NONE) is
        begin
            assert ptr = p
                report t & ": pointer " & to_hstring(ptr) & ", expected " & to_hstring(to_unsigned(p, 23))
                severity error;
            assert is_new = n report t & ": new " & std_logic'image(is_new) severity error;
            assert code = c
                report t & ": code " & to_hstring(code) & ", expected " & to_hstring(c) severity error;
        end procedure;

        procedure check_log(t : string; r, z, e : natural) is
        begin
            assert reads = r
                report t & ": " & integer'image(reads) & " reads, expected " & integer'image(r)
                severity error;
            assert zeros = z
                report t & ": " & integer'image(zeros) & " zero lines, expected " & integer'image(z)
                severity error;
            assert entries = e
                report t & ": " & integer'image(entries) & " entries written, expected " & integer'image(e)
                severity error;
        end procedure;

        procedure check_entry(t : string; k : natural; addr : unsigned(39 downto 0);
                              val : std_logic_vector(31 downto 0)) is
        begin
            assert e_addr(k) = addr
                report t & ": entry " & integer'image(k) & " at " & to_hstring(e_addr(k)) & ", expected "
                       & to_hstring(addr) severity error;
            assert e_val(k) = val
                report t & ": entry " & integer'image(k) & " = " & to_hstring(e_val(k)) & ", expected "
                       & to_hstring(val) severity error;
        end procedure;

    begin
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;
        aresetn <= '1';
        wait until falling_edge(aclk);

        -- Test 1: the clear zeroes level 1, 16k lines from the base
        new_log;
        clear <= '1';
        wait until falling_edge(aclk);
        clear <= '0';
        while clear_done /= '1' loop
            wait until falling_edge(aclk);
        end loop;
        check_log("test1", 0, 2 ** 14, 0);
        assert zero_lo = BASE and zero_hi = BASE + MB - 64
            report "test1: zeroed " & to_hstring(zero_lo) & " to " & to_hstring(zero_hi) severity error;

        -- Test 2: a clean page, no allocation: one level-1 read, answered clean
        translate(1, 16#20#, '0');
        check_answer("test2", 0, '0');
        check_log("test2", 1, 0, 0);
        assert rd_last = BASE + 4
            report "test2: read " & to_hstring(rd_last) & ", expected the level-1 entry" severity error;
        assert xlat_misses = 1 and walks = 1 report "test2: counters" severity error;

        -- Test 3: the same page again: a translation cache hit, no read
        translate(1, 16#20#, '0');
        check_answer("test3", 0, '0');
        check_log("test3", 0, 0, 0);
        assert xlat_misses = 1 report "test3: counted as a miss" severity error;

        -- Test 4: another page of the region: the level-1 register says no level 2, no read
        translate(1, 16#21#, '0');
        check_answer("test4", 0, '0');
        check_log("test4", 0, 0, 0);
        assert xlat_misses = 2 and walks = 1 report "test4: counters" severity error;

        -- Test 5: a 1 written into page 0x20: level-2 table, level-1 entry, page, level-2 entry
        translate(1, 16#20#, '1');
        check_answer("test5", 16#1000#, '1');
        check_log("test5", 0, 2 ** 14 + 8, 2);
        assert zero_lo = BASE + MB and zero_hi = BASE + 2 * MB + 7 * 64
            report "test5: zeroed " & to_hstring(zero_lo) & " to " & to_hstring(zero_hi) severity error;
        check_entry("test5", 0, BASE + 4, x"80000800");
        check_entry("test5", 1, BASE + MB + 4 * 16#20#, x"80001000");
        assert allocations = 2
            report "test5: allocations " & integer'image(to_integer(allocations)) severity error;

        -- Test 6: the page again, no allocation: its pointer from the translation cache
        translate(1, 16#20#, '0');
        check_answer("test6", 16#1000#, '0');
        check_log("test6", 0, 0, 0);

        -- Test 7: a 1 into page 0x21 of the same region: the page only
        translate(1, 16#21#, '1');
        check_answer("test7", 16#1001#, '1');
        check_log("test7", 0, 8, 1);
        check_entry("test7", 0, BASE + MB + 4 * 16#21#, x"80001001");

        -- Test 8: page 0x24 takes page 0x20's translation cache entry; 0x20 is read back
        translate(1, 16#24#, '0');
        check_answer("test8", 0, '0');
        check_log("test8", 1, 0, 0);
        assert rd_last = BASE + MB + 4 * 16#24# report "test8: read " & to_hstring(rd_last) severity error;
        translate(1, 16#20#, '0');
        check_answer("test8b", 16#1000#, '0');
        check_log("test8b", 1, 0, 0);
        assert rd_last = BASE + MB + 4 * 16#20# report "test8b: read " & to_hstring(rd_last) severity error;

        -- Test 9: a 1 into a new region: its level-1 entry read, then both allocated
        -- (first page 0x22 of region 1 is found clean, for test 10)
        translate(1, 16#22#, '0');
        check_answer("test9a", 0, '0');
        translate(2, 0, '1');
        check_answer("test9", 16#1802#, '1');
        check_log("test9", 1, 2 ** 14 + 8, 2);
        check_entry("test9", 0, BASE + 8, x"80001002");
        check_entry("test9", 1, BASE + 2 * MB + 1024, x"80001802");

        -- Test 10: page 0x22 of region 1, clean in the cache while the register holds region 2:
        -- level 1 and level 2 read again before the page is allocated
        translate(1, 16#22#, '1');
        check_answer("test10", 16#1803#, '1');
        check_log("test10", 2, 8, 1);
        check_entry("test10", 0, BASE + MB + 4 * 16#22#, x"80001803");

        -- Test 11: the limit: a page that does not fit fails after its level-2 read, nothing
        -- written; one that fits exactly is allocated
        limit <= BASE + 3 * MB + 2048;
        translate(1, 16#23#, '1');
        check_answer("test11", 0, '0', FAIL_SHADOW);
        check_log("test11", 1, 0, 0);
        limit <= BASE + 3 * MB + 2560;
        translate(1, 16#23#, '1');
        check_answer("test11b", 16#1804#, '1');
        limit <= BASE + 256 * MB;

        -- Test 12: a read answered with an error fails the translation
        rd_fail <= true;
        translate(3, 0, '0');
        check_answer("test12", 0, '0', FAIL_BUS);
        rd_fail <= false;

        -- Test 13: the clear empties the translation cache: region 2's page, cached just before,
        -- is read again and found clean
        translate(2, 0, '0');
        check_answer("test13a", 16#1802#, '0');
        clear <= '1';
        wait until falling_edge(aclk);
        clear <= '0';
        while clear_done /= '1' loop
            wait until falling_edge(aclk);
        end loop;
        translate(2, 0, '0');
        check_answer("test13", 0, '0');
        check_log("test13", 1, 0, 0);
        assert rd_last = BASE + 8 report "test13: read " & to_hstring(rd_last) severity error;

        report "backend_xlat_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
