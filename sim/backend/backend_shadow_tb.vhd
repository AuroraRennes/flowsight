library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.env.finish;

use work.backend_pkg.all;
use work.axi_mem_pkg.all;

-- Shadow unit testbench
--
-- Random reads and writes of backend_shadow, behind axi_mem, against a model of
-- the tag lines: a pool of 3 regions x 6 pages x 8 lines that collide in both
-- caches. Random flushes are checked by walking the tables in memory, and a
-- second flush must write nothing; random resets clear the model. Then directed
-- tests of the limit and of a write answered with an error. A monitor checks that
-- no read is issued while a write is outstanding. Inputs change and outputs are
-- checked on the falling clock edge.

entity backend_shadow_tb is
    generic (
        TAG_LINES    : positive := 4;
        XLAT_ENTRIES : positive := 4;
        MAX_WRITES   : positive := 4;
        LATENCY      : positive := 40;
        JITTER       : natural  := 0;
        READY_GAPS   : boolean  := false;
        SEED         : positive := 1;
        OPS          : positive := 4000
    );
end entity;

architecture sim of backend_shadow_tb is

    constant BASE  : mem_addr_t := x"0040100000";
    constant BYTES : natural    := 256 * 2 ** 20;
    constant MB    : natural    := 2 ** 20;

    subtype line_t is std_logic_vector(511 downto 0);
    constant ZERO_LINE : line_t := (others => '0');

    type nat_v is array (natural range <>) of natural;
    constant REGIONS : nat_v := (1, 2, 16#3FFFF#);
    constant PAGES   : nat_v := (0, 1, 2, 3, 16#100#, 16#104#);
    constant NLINES  : natural := REGIONS'length * PAGES'length * 8;

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal limit   : unsigned(39 downto 0) := BASE + BYTES;
    signal area    : mem_addr_t := to_unsigned(BYTES, 40);     -- what axi_mem accepts

    signal reset_cmd, reset_done, flush_cmd, flush_done : std_logic := '0';
    signal req_valid, req_ready, req_write : std_logic := '0';
    signal req_line : unsigned(38 downto 0) := (others => '0');
    signal req_mask, req_data : line_t := (others => '0');
    signal resp_valid, resp_any : std_logic;
    signal resp_first : unsigned(8 downto 0);
    signal fail : std_logic_vector(3 downto 0);

    signal awaddr, araddr : mem_addr_t;
    signal awvalid, awready, wvalid, wready, bvalid, bready : std_logic;
    signal arvalid, arready, rvalid, rready, rlast : std_logic;
    signal wdata, rdata : line_t;
    signal wstrb : std_logic_vector(63 downto 0);
    signal bresp, rresp : std_logic_vector(1 downto 0);
    signal annot_arready, annot_rvalid, annot_rlast : std_logic;
    signal annot_rdata : line_t;
    signal annot_rresp : std_logic_vector(1 downto 0);
    signal annot_rejects, shadow_rejects : natural;

    signal xlat_misses, tag_misses, walks, allocations, mem_wait : unsigned(63 downto 0);

    signal aw_count    : natural := 0;    -- writes taken
    signal done : boolean := false;

    function line_of(n : natural) return unsigned is
        constant r : natural := n / (PAGES'length * 8);
        constant p : natural := (n / 8) mod PAGES'length;
    begin
        return to_unsigned(REGIONS(r), 18) & to_unsigned(PAGES(p), 18) & to_unsigned(n mod 8, 3);
    end function;

    function first_set(v : line_t) return natural is
    begin
        for i in 0 to 511 loop
            if v(i) = '1' then
                return i;
            end if;
        end loop;
        return 0;
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 100 ms;
        assert done report "backend_shadow_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.backend_shadow
        generic map (
            TAG_LINES    => TAG_LINES,
            XLAT_ENTRIES => XLAT_ENTRIES,
            MAX_WRITES   => MAX_WRITES
        )
        port map (
            aclk => aclk, aresetn => aresetn,
            i_shadow_base => std_logic_vector(BASE), i_shadow_limit => std_logic_vector(limit),
            i_reset_cmd => reset_cmd, o_reset_done => reset_done,
            i_flush_cmd => flush_cmd, o_flush_done => flush_done,
            i_req_valid => req_valid, o_req_ready => req_ready, i_req_write => req_write,
            i_req_line => std_logic_vector(req_line), i_req_mask => req_mask, i_req_data => req_data,
            o_resp_valid => resp_valid, o_resp_any => resp_any, unsigned(o_resp_first) => resp_first,
            o_fail => fail,
            unsigned(m_shadow_awaddr) => awaddr, m_shadow_awvalid => awvalid, m_shadow_awready => awready,
            m_shadow_wdata => wdata, m_shadow_wstrb => wstrb, m_shadow_wvalid => wvalid,
            m_shadow_wready => wready, m_shadow_bresp => bresp, m_shadow_bvalid => bvalid,
            m_shadow_bready => bready, unsigned(m_shadow_araddr) => araddr, m_shadow_arvalid => arvalid,
            m_shadow_arready => arready, m_shadow_rdata => rdata, m_shadow_rresp => rresp,
            m_shadow_rvalid => rvalid, m_shadow_rready => rready,
            unsigned(o_xlat_misses) => xlat_misses, unsigned(o_tag_misses) => tag_misses,
            unsigned(o_walks) => walks, unsigned(o_allocations) => allocations,
            unsigned(o_mem_wait) => mem_wait
        );

    mem : entity work.axi_mem
        generic map (
            SHADOW_LATENCY => LATENCY, SHADOW_JITTER => JITTER,
            SHADOW_READY_GAPS => READY_GAPS, SHADOW_WRITES => 16, SEED => SEED, FATAL => false
        )
        port map (
            aclk => aclk,
            i_annot_base => x"0000000000", i_annot_bytes => x"0000000040",
            o_annot_rejects => annot_rejects,
            s_annot_araddr => (others => '0'), s_annot_arlen => (others => '0'),
            s_annot_arsize => "110", s_annot_arvalid => '0', s_annot_arready => annot_arready,
            s_annot_rdata => annot_rdata, s_annot_rresp => annot_rresp, s_annot_rlast => annot_rlast,
            s_annot_rvalid => annot_rvalid, s_annot_rready => '1',
            i_shadow_base => BASE, i_shadow_bytes => area,
            o_shadow_rejects => shadow_rejects,
            s_shadow_awaddr => awaddr, s_shadow_awlen => (others => '0'), s_shadow_awsize => "110",
            s_shadow_awvalid => awvalid, s_shadow_awready => awready,
            s_shadow_wdata => wdata, s_shadow_wstrb => wstrb, s_shadow_wlast => '1',
            s_shadow_wvalid => wvalid, s_shadow_wready => wready,
            s_shadow_bresp => bresp, s_shadow_bvalid => bvalid, s_shadow_bready => bready,
            s_shadow_araddr => araddr, s_shadow_arlen => (others => '0'), s_shadow_arsize => "110",
            s_shadow_arvalid => arvalid, s_shadow_arready => arready,
            s_shadow_rdata => rdata, s_shadow_rresp => rresp, s_shadow_rlast => rlast,
            s_shadow_rvalid => rvalid, s_shadow_rready => rready
        );

    -- No read while a write is outstanding (AW taken, B not yet)
    monitor : process(aclk)
        variable outstanding : integer := 0;
        variable most : natural := 0;
    begin
        if rising_edge(aclk) then
            if arvalid = '1' and arready = '1' and outstanding /= 0 then
                report "backend_shadow_tb: a read issued with " & integer'image(outstanding)
                       & " writes outstanding" severity error;
            end if;
            if awvalid = '1' and awready = '1' then
                outstanding := outstanding + 1;
                aw_count    <= aw_count + 1;
            end if;
            if bvalid = '1' and bready = '1' then
                outstanding := outstanding - 1;
            end if;
            assert outstanding <= MAX_WRITES
                report "backend_shadow_tb: more than MAX_WRITES writes outstanding" severity error;
        end if;
    end process;

    stimulus : process
        type model_t is array (0 to NLINES - 1) of line_t;
        variable model : model_t := (others => ZERO_LINE);
        variable s1 : positive := SEED;
        variable s2 : positive := 77;
        variable r  : real;
        variable allocs : natural := 0;          -- expected o_allocations
        type bool_v is array (natural range <>) of boolean;
        variable region_used : bool_v(REGIONS'range);
        variable page_used   : bool_v(0 to REGIONS'length * PAGES'length - 1);
        variable n, a, len, k : natural;
        variable mask, data, m : line_t;
        variable write : boolean;
        variable flushes, resets, reads, writes : natural := 0;

        impure function rnd(count : positive) return natural is
        begin
            uniform(s1, s2, r);
            return integer(floor(r * real(count))) mod count;
        end function;

        -- One operation; returns the answer
        procedure op(w : boolean; ln : unsigned(38 downto 0); mk, dt : line_t;
                     any : out std_logic; first : out natural; code : out std_logic_vector(3 downto 0)) is
        begin
            req_valid <= '1';
            req_write <= '1' when w else '0';
            req_line  <= ln;
            req_mask  <= mk;
            req_data  <= dt;
            while req_ready /= '1' loop
                wait until falling_edge(aclk);
            end loop;
            wait until falling_edge(aclk);
            req_valid <= '0';
            while resp_valid /= '1' loop
                wait until falling_edge(aclk);
            end loop;
            any   := resp_any;
            first := to_integer(resp_first);
            code  := fail;
        end procedure;

        procedure command(signal cmd : out std_logic; signal done_s : in std_logic) is
        begin
            cmd <= '1';
            wait until falling_edge(aclk);
            cmd <= '0';
            while done_s /= '1' loop
                wait until falling_edge(aclk);
            end loop;
        end procedure;

        -- Walk the tables in memory for every pool line and compare with the model
        procedure check_memory(tag : string) is
            variable e1, e2 : std_logic_vector(31 downto 0);
            variable l2, pg : mem_addr_t;
            variable got    : line_t;
            variable ln     : unsigned(38 downto 0);
        begin
            for i in 0 to NLINES - 1 loop
                ln := line_of(i);
                e1 := axi_mem_store.read_word(BASE + (ln(38 downto 21) & "00"));
                if e1(31) /= '1' then
                    assert e1 = x"00000000" report tag & ": level-1 entry " & to_hstring(e1) severity error;
                    assert model(i) = ZERO_LINE
                        report tag & ": line " & to_hstring(ln) & " tagged, no level-2 table" severity error;
                    next;
                end if;
                l2 := BASE + (unsigned(e1(22 downto 0)) & "000000000");
                e2 := axi_mem_store.read_word(l2 + (ln(20 downto 3) & "00"));
                if e2(31) /= '1' then
                    assert e2 = x"00000000" report tag & ": level-2 entry " & to_hstring(e2) severity error;
                    assert model(i) = ZERO_LINE
                        report tag & ": line " & to_hstring(ln) & " tagged, clean page" severity error;
                    next;
                end if;
                pg  := BASE + (unsigned(e2(22 downto 0)) & "000000000");
                got := axi_mem_store.read(pg + (ln(2 downto 0) & "000000"));
                assert got = model(i)
                    report tag & ": line " & to_hstring(ln) & " in memory differs" severity error;
            end loop;
        end procedure;

        procedure do_reset is
        begin
            command(reset_cmd, reset_done);
            model       := (others => ZERO_LINE);
            region_used := (others => false);
            page_used   := (others => false);
            resets      := resets + 1;
        end procedure;

        variable any   : std_logic;
        variable first : natural;
        variable code  : std_logic_vector(3 downto 0);
        variable before : natural;
    begin
        aresetn <= '0';
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;
        aresetn <= '1';
        wait until falling_edge(aclk);
        region_used := (others => false);
        page_used   := (others => false);
        do_reset;
        resets := 0;

        -- Random operations
        for i in 1 to OPS loop
            n := rnd(NLINES);
            case rnd(4) is
                when 0 => mask := (others => '1');
                when 1 => a := rnd(512); mask := (others => '0'); mask(a) := '1';
                when others =>
                    a := rnd(512); len := 1 + rnd(512 - a);
                    mask := (others => '0');
                    for b in a to a + len - 1 loop mask(b) := '1'; end loop;
            end case;
            case rnd(4) is
                when 0 | 1 => data := (others => '1');
                when 2     => data := (others => '0');
                when others =>
                    for b in 0 to 511 loop data(b) := '1' when rnd(2) = 1 else '0'; end loop;
            end case;
            write := rnd(2) = 1;
            op(write, line_of(n), mask, data, any, first, code);
            assert code = FAIL_NONE
                report "op " & integer'image(i) & ": failure " & to_hstring(code) severity error;
            exit when code /= FAIL_NONE;
            m := model(n) and mask;
            if not write then
                reads := reads + 1;
                assert any = (or m) and (any = '0' or first = first_set(m))
                    report "op " & integer'image(i) & ": read of line " & to_hstring(line_of(n))
                           & " gave " & std_logic'image(any) & " " & integer'image(first)
                           & ", expected " & std_logic'image(or m) & " " & integer'image(first_set(m))
                    severity error;
            else
                writes := writes + 1;
                if (data and mask) /= ZERO_LINE then
                    k := n / (PAGES'length * 8);
                    if not region_used(k) then
                        region_used(k) := true;
                        allocs := allocs + 1;
                    end if;
                    if not page_used(n / 8) then
                        page_used(n / 8) := true;
                        allocs := allocs + 1;
                    end if;
                end if;
                model(n) := (model(n) and not mask) or (data and mask);
            end if;
            if rnd(300) = 0 then
                command(flush_cmd, flush_done);
                check_memory("flush after op " & integer'image(i));
                before := aw_count;
                command(flush_cmd, flush_done);
                assert aw_count = before
                    report "a second flush wrote " & integer'image(aw_count - before) & " lines"
                    severity error;
                flushes := flushes + 1;
            end if;
            if rnd(1500) = 0 then
                do_reset;
            end if;
        end loop;
        command(flush_cmd, flush_done);
        check_memory("final flush");
        assert allocations = allocs
            report "allocations " & integer'image(to_integer(allocations)) & ", expected "
                   & integer'image(allocs)
            severity error;
        report "backend_shadow_tb: " & integer'image(reads) & " reads, " & integer'image(writes) & " writes, "
               & integer'image(flushes + 1) & " flushes, " & integer'image(resets) & " resets; "
               & integer'image(to_integer(tag_misses)) & " tag misses, "
               & integer'image(to_integer(xlat_misses)) & " xlat misses, "
               & integer'image(to_integer(walks)) & " walks, "
               & integer'image(to_integer(allocations)) & " allocations";

        -- The limit: a level-2 table and two pages fit, the third page does not
        do_reset;
        limit <= BASE + MB + MB + 2 * 512;
        wait until falling_edge(aclk);
        mask := (others => '1');
        data := (others => '1');
        before := to_integer(allocations);
        op(true, line_of(0), mask, data, any, first, code);
        assert code = FAIL_NONE report "limit: first page failed" severity error;
        op(true, line_of(8), mask, data, any, first, code);
        assert code = FAIL_NONE report "limit: second page failed" severity error;
        op(true, line_of(16), mask, data, any, first, code);
        assert code = FAIL_SHADOW report "limit: third page gave " & to_hstring(code) severity error;
        assert to_integer(allocations) - before = 3
            report "limit: allocations " & integer'image(to_integer(allocations) - before) severity error;
        assert req_ready = '0' report "limit: ready after the failure" severity error;
        -- a flush still works, the tables stay consistent: the third page has no entry
        model(0) := (others => '1');
        model(8) := (others => '1');
        command(flush_cmd, flush_done);
        check_memory("limit");
        -- a new region does not fit either
        limit <= BASE + MB + MB + 3 * 512;
        do_reset;
        op(true, line_of(0), mask, data, any, first, code);
        assert code = FAIL_NONE report "limit 2: first page failed" severity error;
        op(true, line_of(PAGES'length * 8), mask, data, any, first, code);
        assert code = FAIL_SHADOW report "limit 2: new region gave " & to_hstring(code) severity error;
        -- the reset recovers
        limit <= BASE + BYTES;
        do_reset;
        assert fail = FAIL_NONE and req_ready = '1' report "reset: still failed" severity error;
        op(false, line_of(0), mask, data, any, first, code);
        assert code = FAIL_NONE and any = '0' report "reset: line 0 still tagged" severity error;

        -- A write answered with an error: FAIL_BUS, stopped, then the reset recovers
        do_reset;
        area <= to_unsigned(2 * MB + 512, 40);
        op(true, line_of(0), mask, data, any, first, code);
        assert code = FAIL_NONE report "bus: first page gave " & to_hstring(code) severity error;
        op(true, line_of(8), mask, data, any, first, code);
        for t in 1 to 200 loop wait until falling_edge(aclk); end loop;
        assert fail = FAIL_BUS report "bus: status " & to_hstring(fail) severity error;
        assert req_ready = '0' report "bus: ready after the failure" severity error;
        area <= to_unsigned(BYTES, 40);
        do_reset;
        assert fail = FAIL_NONE and req_ready = '1' report "bus: reset did not recover" severity error;
        assert shadow_rejects /= 0 report "bus: nothing rejected" severity error;

        report "backend_shadow_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
