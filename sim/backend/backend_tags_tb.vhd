library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.finish;

use work.backend_pkg.all;
use work.axi_mem_pkg.all;

-- Tag cache testbench
--
-- Directed tests of backend_tags with 4 lines, the testbench standing in for the
-- translation unit (answers 2 cycles after a request, with the pointer, new bit
-- and code a test sets) and for the memory port (writes stored in axi_mem's store
-- and answered 5 cycles later, reads answered after 3). Both are logged with a
-- sequence number, so a test can check what was asked and in which order.
-- Inputs change and outputs are checked on the falling clock edge.

entity backend_tags_tb is
end entity;

architecture sim of backend_tags_tb is

    constant BASE : unsigned(39 downto 0) := x"0040100000";

    subtype line_t is std_logic_vector(511 downto 0);
    constant ZERO_LINE : line_t := (others => '0');
    constant ALL_BYTES : line_t := (others => '1');
    constant ONES      : std_logic_vector(63 downto 0) := (others => '1');

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal reset_cmd, reset_done, flush_cmd, flush_done : std_logic := '0';
    signal req_valid, req_ready, req_write : std_logic := '0';
    signal req_line : unsigned(38 downto 0) := (others => '0');
    signal req_mask, req_data : line_t := (others => '0');
    signal resp_valid, resp_any : std_logic;
    signal resp_first : unsigned(8 downto 0);
    signal fail : std_logic_vector(3 downto 0);

    signal x_req, x_alloc, x_done, x_new, x_clear, x_clear_done : std_logic := '0';
    signal x_page : unsigned(35 downto 0);
    signal x_ptr  : unsigned(22 downto 0) := (others => '0');
    signal x_code : std_logic_vector(3 downto 0) := FAIL_NONE;

    signal wr_valid, rd_req : std_logic;
    signal wr_addr, rd_addr : unsigned(39 downto 0);
    signal wr_data : line_t;
    signal rd_done, rd_err, wr_err, idle : std_logic := '0';
    signal rd_data : line_t := (others => '0');
    signal tag_misses, mem_wait : unsigned(63 downto 0);

    -- What the stand-ins answer, set by the tests
    signal ans_ptr  : unsigned(22 downto 0) := (others => '0');
    signal ans_new  : std_logic := '0';
    signal ans_code : std_logic_vector(3 downto 0) := FAIL_NONE;
    signal rd_fail  : boolean := false;
    signal err_now  : std_logic := '0';                  -- report a write error next cycle

    -- The log since the last log_reset; seq numbers order the requests
    signal log_reset : std_logic := '0';
    signal x_count, wr_count, rd_count : natural := 0;
    signal x_last_alloc : std_logic := '0';
    signal x_last_page  : unsigned(35 downto 0) := (others => '0');
    signal wr_last_addr, rd_last_addr : unsigned(39 downto 0) := (others => '0');
    signal wr_last_data : line_t := (others => '0');
    signal wr_seq, rd_seq : natural := 0;

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 1 ms;
        assert done report "backend_tags_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.backend_tags
        generic map (
            TAG_LINES => 4
        )
        port map (
            aclk => aclk, aresetn => aresetn,
            i_shadow_base => std_logic_vector(BASE),
            i_reset_cmd => reset_cmd, o_reset_done => reset_done,
            i_flush_cmd => flush_cmd, o_flush_done => flush_done,
            i_req_valid => req_valid, o_req_ready => req_ready, i_req_write => req_write,
            i_req_line => std_logic_vector(req_line), i_req_mask => req_mask, i_req_data => req_data,
            o_resp_valid => resp_valid, o_resp_any => resp_any, unsigned(o_resp_first) => resp_first,
            o_fail => fail,
            o_x_req => x_req, unsigned(o_x_page) => x_page, o_x_alloc => x_alloc,
            i_x_done => x_done, i_x_ptr => std_logic_vector(x_ptr), i_x_new => x_new, i_x_code => x_code,
            o_x_clear => x_clear, i_x_clear_done => x_clear_done,
            o_wr_valid => wr_valid, i_wr_ready => '1', unsigned(o_wr_addr) => wr_addr, o_wr_data => wr_data,
            o_rd_req => rd_req, unsigned(o_rd_addr) => rd_addr,
            i_rd_done => rd_done, i_rd_data => rd_data, i_rd_err => rd_err,
            i_wr_err => wr_err, i_idle => idle,
            unsigned(o_tag_misses) => tag_misses, unsigned(o_mem_wait) => mem_wait
        );

    -- The translation unit and the memory port
    neighbours : process(aclk)
        variable x_wait, clr_wait, rd_wait : natural := 0;
        variable cycle_n, last_wr : natural := 0;
        variable seq : natural := 0;
    begin
        if rising_edge(aclk) then
            cycle_n := cycle_n + 1;
            x_done       <= '0';
            x_clear_done <= '0';
            rd_done      <= '0';
            rd_err       <= '0';
            wr_err       <= err_now;

            if x_req = '1' then
                x_count      <= x_count + 1;
                x_last_page  <= x_page;
                x_last_alloc <= x_alloc;
                x_wait := 2;
            elsif x_wait > 1 then
                x_wait := x_wait - 1;
            elsif x_wait = 1 then
                x_wait := 0;
                x_done <= '1';
                x_ptr  <= ans_ptr;
                x_new  <= ans_new;
                x_code <= ans_code;
            end if;

            if x_clear = '1' then
                clr_wait := 3;
            elsif clr_wait > 1 then
                clr_wait := clr_wait - 1;
            elsif clr_wait = 1 then
                clr_wait := 0;
                x_clear_done <= '1';
            end if;

            if wr_valid = '1' then
                axi_mem_store.write(wr_addr(39 downto 6) & "000000", wr_data, ONES);
                seq := seq + 1;
                wr_seq       <= seq;
                wr_count     <= wr_count + 1;
                wr_last_addr <= wr_addr;
                wr_last_data <= wr_data;
                last_wr := cycle_n;
            end if;
            if cycle_n > last_wr + 5 then
                idle <= '1';
            else
                idle <= '0';
            end if;
            if wr_valid = '1' then
                idle <= '0';
            end if;

            if rd_req = '1' then
                seq := seq + 1;
                rd_seq       <= seq;
                rd_count     <= rd_count + 1;
                rd_last_addr <= rd_addr;
                rd_wait := 3;
            elsif rd_wait > 1 then
                rd_wait := rd_wait - 1;
            elsif rd_wait = 1 then
                rd_wait := 0;
                rd_done <= '1';
                rd_data <= axi_mem_store.read(rd_addr(39 downto 6) & "000000");
                rd_err  <= '1' when rd_fail else '0';
            end if;

            if log_reset = '1' then
                x_count  <= 0;
                wr_count <= 0;
                rd_count <= 0;
            end if;
        end if;
    end process;

    stimulus : process
        variable lat : natural;

        -- Program line (region i1, page i2, line ln of the page)
        function line_of(i1, i2, ln : natural) return unsigned is
        begin
            return to_unsigned(i1, 18) & to_unsigned(i2, 18) & to_unsigned(ln, 3);
        end function;

        -- The shadow address of line ln of the page at pointer p
        function shadow_of(p, ln : natural) return unsigned is
        begin
            return BASE + to_unsigned(p * 512 + ln * 64, 40);
        end function;

        -- A mask of bytes lo to hi
        function bytes(lo, hi : natural) return line_t is
            variable m : line_t := (others => '0');
        begin
            m(hi downto lo) := (others => '1');
            return m;
        end function;

        procedure new_log is
        begin
            log_reset <= '1';
            wait until falling_edge(aclk);
            log_reset <= '0';
        end procedure;

        -- One operation, the translation unit set to answer (p, n, c) if asked;
        -- lat is the cycles from the operation taken to its answer
        procedure op(w : std_logic; ln : unsigned(38 downto 0); mask, data : line_t;
                     p : natural := 0; n : std_logic := '0';
                     c : std_logic_vector(3 downto 0) := FAIL_NONE) is
            variable k : natural := 0;
        begin
            new_log;
            ans_ptr   <= to_unsigned(p, 23);
            ans_new   <= n;
            ans_code  <= c;
            req_valid <= '1';
            req_write <= w;
            req_line  <= ln;
            req_mask  <= mask;
            req_data  <= data;
            while req_ready /= '1' loop
                wait until falling_edge(aclk);
            end loop;
            wait until falling_edge(aclk);
            req_valid <= '0';
            loop
                k := k + 1;
                exit when resp_valid = '1';
                wait until falling_edge(aclk);
            end loop;
            lat := k;
        end procedure;

        procedure command(signal cmd : out std_logic; signal fin : in std_logic) is
        begin
            new_log;
            cmd <= '1';
            wait until falling_edge(aclk);
            cmd <= '0';
            while fin /= '1' loop
                wait until falling_edge(aclk);
            end loop;
        end procedure;

        procedure check_answer(t : string; any : std_logic; first : natural := 0) is
        begin
            assert resp_any = any report t & ": any " & std_logic'image(resp_any) severity error;
            if any = '1' then
                assert resp_first = first
                    report t & ": first " & integer'image(to_integer(resp_first)) & ", expected "
                           & integer'image(first) severity error;
            end if;
        end procedure;

        procedure check_log(t : string; x, wr, rd : natural) is
        begin
            assert x_count = x
                report t & ": " & integer'image(x_count) & " translations, expected " & integer'image(x)
                severity error;
            assert wr_count = wr
                report t & ": " & integer'image(wr_count) & " writes, expected " & integer'image(wr)
                severity error;
            assert rd_count = rd
                report t & ": " & integer'image(rd_count) & " reads, expected " & integer'image(rd)
                severity error;
        end procedure;

        variable pattern : line_t;
    begin
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;
        aresetn <= '1';
        wait until falling_edge(aclk);

        -- Test 1: the reset command: the translation unit cleared, then ready
        command(reset_cmd, reset_done);
        assert req_ready = '1' and fail = FAIL_NONE report "test1: not ready after the reset" severity error;

        -- Test 2: a read in a clean page: one translation without allocation, answered clean,
        -- nothing cached (the same read asks again)
        op('0', line_of(1, 16#20#, 0), ALL_BYTES, ZERO_LINE);
        check_answer("test2", '0');
        check_log("test2", 1, 0, 0);
        assert x_last_alloc = '0' and x_last_page = to_unsigned(1, 18) & to_unsigned(16#20#, 18)
            report "test2: translation asked for " & to_hstring(x_last_page) severity error;
        op('0', line_of(1, 16#20#, 0), ALL_BYTES, ZERO_LINE);
        check_log("test2b", 1, 0, 0);

        -- Test 3: zeros written into a clean page: no allocation asked
        op('1', line_of(1, 16#20#, 0), ALL_BYTES, ZERO_LINE);
        check_answer("test3", '0');
        check_log("test3", 1, 0, 0);
        assert x_last_alloc = '0' report "test3: allocation asked for zeros" severity error;

        -- Test 4: bytes 8-15 set in a page just allocated: no read, the line installed as zeros
        op('1', line_of(1, 16#20#, 0), bytes(8, 15), ALL_BYTES, 16#1000#, '1');
        check_answer("test4", '0');
        check_log("test4", 1, 0, 0);
        assert x_last_alloc = '1' report "test4: allocation not asked" severity error;

        -- Test 5: the line read back: a hit, 2 cycles, first tagged byte 8, no translation
        op('0', line_of(1, 16#20#, 0), ALL_BYTES, ZERO_LINE);
        check_answer("test5", '1', 8);
        check_log("test5", 0, 0, 0);
        assert lat = 2 report "test5: hit answered in " & integer'image(lat) & " cycles" severity error;
        op('0', line_of(1, 16#20#, 0), bytes(12, 40), ZERO_LINE);
        check_answer("test5b", '1', 12);
        op('0', line_of(1, 16#20#, 0), bytes(16, 40), ZERO_LINE);
        check_answer("test5c", '0');

        -- Test 6: a miss on a page in memory: the line read from its shadow address
        pattern := (others => '0');
        pattern(100) := '1';
        pattern(300) := '1';
        axi_mem_store.write(shadow_of(16#2000#, 1), pattern, ONES);
        op('0', line_of(1, 16#21#, 1), bytes(200, 511), ZERO_LINE, 16#2000#);
        check_answer("test6", '1', 300);
        check_log("test6", 1, 0, 1);
        assert rd_last_addr = shadow_of(16#2000#, 1)
            report "test6: read " & to_hstring(rd_last_addr) severity error;

        -- Test 7: a dirty line evicted: written back to its shadow address before the new line
        -- is read (line 4 of page 0x20 takes line 0's slot)
        axi_mem_store.write(shadow_of(16#1000#, 4), ZERO_LINE, ONES);
        op('0', line_of(1, 16#20#, 4), ALL_BYTES, ZERO_LINE, 16#1000#);
        check_answer("test7", '0');
        check_log("test7", 1, 1, 1);
        assert wr_last_addr = shadow_of(16#1000#, 0)
            report "test7: written back to " & to_hstring(wr_last_addr) severity error;
        assert wr_last_data = bytes(8, 15) report "test7: written back data" severity error;
        assert wr_seq < rd_seq report "test7: the line read before the victim was written" severity error;

        -- Test 8: a clean line evicted: no write (line 0 takes line 4's slot back)
        op('0', line_of(1, 16#20#, 0), ALL_BYTES, ZERO_LINE, 16#1000#);
        check_answer("test8", '1', 8);
        check_log("test8", 1, 0, 1);

        -- Test 9: the flush writes the dirty lines and keeps them; a second flush writes nothing
        op('1', line_of(1, 16#20#, 0), bytes(20, 20), ALL_BYTES, 16#1000#);
        op('1', line_of(1, 16#21#, 1), bytes(0, 0), ALL_BYTES, 16#2000#);
        command(flush_cmd, flush_done);
        check_log("test9", 0, 2, 0);
        assert idle = '1' report "test9: done before every write is answered" severity error;
        pattern := bytes(8, 15);
        pattern(20) := '1';
        assert axi_mem_store.read(shadow_of(16#1000#, 0)) = pattern
            report "test9: line 0 in memory" severity error;
        command(flush_cmd, flush_done);
        check_log("test9b", 0, 0, 0);
        op('0', line_of(1, 16#21#, 1), ALL_BYTES, ZERO_LINE);
        check_answer("test9c", '1', 0);
        check_log("test9c", 0, 0, 0);

        -- Test 10: the translation unit fails: the failure answered and latched, the cache
        -- stopped; a flush still runs; the reset clears it
        op('1', line_of(2, 0, 0), ALL_BYTES, ALL_BYTES, 0, '0', FAIL_SHADOW);
        assert fail = FAIL_SHADOW report "test10: status " & to_hstring(fail) severity error;
        assert req_ready = '0' report "test10: ready after the failure" severity error;
        command(flush_cmd, flush_done);
        assert req_ready = '0' report "test10: ready after the flush" severity error;
        command(reset_cmd, reset_done);
        assert req_ready = '1' and fail = FAIL_NONE
            report "test10: not recovered by the reset" severity error;

        -- Test 11: the reset emptied the cache: line 0 of page 0x20 is read again
        op('0', line_of(1, 16#20#, 0), ALL_BYTES, ZERO_LINE, 16#1000#);
        check_answer("test11", '1', 8);
        check_log("test11", 1, 0, 1);

        -- Test 12: a fill answered with an error: FAIL_BUS
        rd_fail <= true;
        op('0', line_of(1, 16#22#, 0), ALL_BYTES, ZERO_LINE, 16#3000#);
        rd_fail <= false;
        assert fail = FAIL_BUS report "test12: status " & to_hstring(fail) severity error;
        command(reset_cmd, reset_done);

        -- Test 13: a write answered with an error while idle: FAIL_BUS, stopped
        err_now <= '1';
        wait until falling_edge(aclk);
        err_now <= '0';
        for i in 1 to 2 loop wait until falling_edge(aclk); end loop;
        assert fail = FAIL_BUS report "test13: status " & to_hstring(fail) severity error;
        assert req_ready = '0' report "test13: ready after the failure" severity error;
        command(reset_cmd, reset_done);
        assert req_ready = '1' report "test13: not recovered by the reset" severity error;

        -- Test 14: flush and reset asked together: the reset wins, the flush is dropped
        op('1', line_of(1, 16#20#, 0), bytes(0, 0), ALL_BYTES, 16#1000#);
        new_log;
        flush_cmd <= '1';
        reset_cmd <= '1';
        wait until falling_edge(aclk);
        flush_cmd <= '0';
        reset_cmd <= '0';
        while reset_done /= '1' loop
            assert flush_done = '0' report "test14: the flush done" severity error;
            wait until falling_edge(aclk);
        end loop;
        check_log("test14", 0, 0, 0);
        for i in 1 to 20 loop wait until falling_edge(aclk); end loop;
        assert flush_done = '0' report "test14: the flush done after the reset" severity error;

        report "backend_tags_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
