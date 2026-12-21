library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.axi_lite_pkg.all;

-- Control block testbench (VHDL-2008)
--
-- Drives flowsight_ctrl's AXI-Lite slave and plays the drain and the back end: a copy of the
-- drain's skip list (cleared by the core reset) and a command answer DONE_DELAY cycles late.
-- Tests:
--   1. after reset: ID, zero registers, no interrupt
--   2. configuration read back and on the ports, under every handshake order
--   3. table windows: the right write for each, rank bits sent by the hi write
--   4. skips: read back, sent by the hi write, past MAX_SKIPS ignored
--   5. RESET and FLUSH: core reset, skips written again before the back-end reset, done,
--      configuration kept, commands while running ignored
--   6. interrupt: first report and failure, W1C, IRQ_ENABLE, FAIL_ADDR hi latched
--   7. unmapped addresses read 0, writes ignored, every response OKAY

entity flowsight_ctrl_tb is
    generic (
        DONE_DELAY : natural := 5
    );
end entity;

architecture sim of flowsight_ctrl_tb is

    constant MAX_SKIPS : positive := 4;

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal m       : axil_m_t := AXIL_M_IDLE;
    signal s       : axil_s_t;

    signal o_irq, o_core_aresetn, o_enable : std_logic;
    signal o_rank_base, o_rank_size, o_entries : std_logic_vector(31 downto 0);
    signal o_table_we   : std_logic;
    signal o_table_sel  : std_logic_vector(1 downto 0);
    signal o_table_addr : std_logic_vector(31 downto 0);
    signal o_table_data : std_logic_vector(63 downto 0);
    signal o_skip_we    : std_logic;
    signal o_skip_sel   : std_logic_vector(7 downto 0);
    signal o_skip_lo, o_skip_hi : std_logic_vector(31 downto 0);
    signal o_skip_count : std_logic_vector(7 downto 0);
    signal i_report_valid : std_logic := '0';
    signal i_report_code  : std_logic_vector(3 downto 0) := x"0";
    signal i_report_addr  : std_logic_vector(31 downto 0) := (others => '0');
    signal i_idle, i_too_large : std_logic := '0';
    signal o_annot_base, o_shadow_base, o_shadow_limit : std_logic_vector(39 downto 0);
    signal o_annot_words : std_logic_vector(25 downto 0);
    signal o_trace_low, o_trace_high, o_trace_bias : std_logic_vector(63 downto 0);
    signal o_record_we   : std_logic;
    signal o_record_addr, o_record_data : std_logic_vector(31 downto 0);
    signal o_reset_cmd, o_flush_cmd : std_logic;
    signal i_cmd_done     : std_logic := '0';
    signal i_status_code  : std_logic_vector(3 downto 0) := x"0";
    signal i_status_entry : std_logic_vector(31 downto 0) := (others => '0');
    signal i_status_word  : std_logic_vector(31 downto 0) := (others => '0');
    signal i_status_addr  : std_logic_vector(63 downto 0) := (others => '0');
    signal o_reg_sel      : std_logic_vector(5 downto 0);
    signal i_reg_tags     : std_logic_vector(31 downto 0) := x"C0FFEE00";

    -- What the tb's drain and back end saw
    type word_array_t is array (natural range <>) of std_logic_vector(31 downto 0);
    signal drain_lo, drain_hi : word_array_t(0 to MAX_SKIPS - 1);
    signal table_writes, record_writes, skip_writes : natural := 0;
    signal resets, flushes, core_reset_cycles : natural := 0;
    signal skips_at_reset : boolean := false;  -- the drain had every skip back at o_reset_cmd

    type nat_array_t is array (natural range <>) of natural;
    constant WINDOWS : nat_array_t := (16#100000#, 16#200000#, 16#300000#, 16#380000#);

    signal expect_lo, expect_hi : word_array_t(0 to MAX_SKIPS - 1) := (others => (others => '0'));

    function u32(n : natural) return std_logic_vector is
    begin
        return std_logic_vector(to_unsigned(n, 32));
    end function;

begin

    aclk <= not aclk after 2 ns;

    dut : entity work.flowsight_ctrl
        generic map (MAX_SKIPS => MAX_SKIPS)
        port map (
            aclk => aclk, aresetn => aresetn,
            s_axi_awaddr  => m.awaddr(21 downto 0), s_axi_awvalid => m.awvalid,
            s_axi_awready => s.awready,
            s_axi_wdata   => m.wdata, s_axi_wstrb => m.wstrb, s_axi_wvalid => m.wvalid,
            s_axi_wready  => s.wready,
            s_axi_bresp   => s.bresp, s_axi_bvalid => s.bvalid, s_axi_bready => m.bready,
            s_axi_araddr  => m.araddr(21 downto 0), s_axi_arvalid => m.arvalid,
            s_axi_arready => s.arready,
            s_axi_rdata   => s.rdata, s_axi_rresp => s.rresp, s_axi_rvalid => s.rvalid,
            s_axi_rready  => m.rready,
            o_irq => o_irq, o_core_aresetn => o_core_aresetn, o_enable => o_enable,
            o_trace_low => o_trace_low, o_trace_high => o_trace_high, o_trace_bias => o_trace_bias,
            o_rank_base => o_rank_base, o_rank_size => o_rank_size, o_entries => o_entries,
            o_table_we => o_table_we, o_table_sel => o_table_sel,
            o_table_addr => o_table_addr, o_table_data => o_table_data,
            o_skip_we => o_skip_we, o_skip_sel => o_skip_sel,
            o_skip_lo => o_skip_lo, o_skip_hi => o_skip_hi, o_skip_count => o_skip_count,
            i_report_valid => i_report_valid, i_report_code => i_report_code,
            i_report_addr => i_report_addr, i_idle => i_idle, i_too_large => i_too_large,
            o_annot_base => o_annot_base, o_annot_words => o_annot_words,
            o_shadow_base => o_shadow_base, o_shadow_limit => o_shadow_limit,
            o_record_we => o_record_we, o_record_addr => o_record_addr,
            o_record_data => o_record_data,
            o_reset_cmd => o_reset_cmd, o_flush_cmd => o_flush_cmd, i_cmd_done => i_cmd_done,
            i_status_code => i_status_code, i_status_entry => i_status_entry,
            i_status_word => i_status_word, i_status_addr => i_status_addr,
            o_reg_sel => o_reg_sel, i_reg_tags => i_reg_tags);

    -- The drain's skip list and the write counts
    drain : process(aclk)
    begin
        if rising_edge(aclk) then
            if o_table_we = '1' then
                table_writes <= table_writes + 1;
            end if;
            if o_record_we = '1' then
                record_writes <= record_writes + 1;
            end if;
            if o_core_aresetn = '0' then
                drain_lo <= (others => (others => '0'));
                drain_hi <= (others => (others => '0'));
                core_reset_cycles <= core_reset_cycles + 1;
            elsif o_skip_we = '1' then
                assert to_integer(unsigned(o_skip_sel)) < MAX_SKIPS
                    report "skip write past MAX_SKIPS" severity error;
                drain_lo(to_integer(unsigned(o_skip_sel))) <= o_skip_lo;
                drain_hi(to_integer(unsigned(o_skip_sel))) <= o_skip_hi;
                skip_writes <= skip_writes + 1;
            end if;
        end if;
    end process;

    -- The back end's commands
    backend : process
    begin
        wait until rising_edge(aclk);
        if o_reset_cmd = '1' or o_flush_cmd = '1' then
            assert not (o_reset_cmd = '1' and o_flush_cmd = '1')
                report "both commands at once" severity error;
            if o_reset_cmd = '1' then
                resets <= resets + 1;
                skips_at_reset <= drain_lo = expect_lo and drain_hi = expect_hi
                                  and o_core_aresetn = '1';
            else
                flushes <= flushes + 1;
            end if;
            for i in 1 to DONE_DELAY loop
                wait until rising_edge(aclk);
            end loop;
            i_cmd_done <= '1';
            wait until rising_edge(aclk);
            i_cmd_done <= '0';
        end if;
    end process;

    stim : process
        variable d    : std_logic_vector(31 downto 0);
        variable r    : std_logic_vector(1 downto 0);
        variable n    : natural;
        variable seen : boolean;

        procedure wr(addr : natural; data : std_logic_vector(31 downto 0)) is
        begin
            axil_write(aclk, m, s, addr, data, r);
        end procedure;

        procedure rd(addr : natural) is
        begin
            axil_read(aclk, m, s, addr, d, r);
        end procedure;

        procedure wait_idle is  -- until STATUS says no command runs
        begin
            for i in 1 to 200 loop
                rd(16#00C#);
                exit when d(0) = '0';
            end loop;
            assert d(0) = '0' report "command never ended" severity error;
        end procedure;

    begin
        for i in 1 to 4 loop
            wait until falling_edge(aclk);
        end loop;
        aresetn <= '1';
        wait until falling_edge(aclk);
        wait until falling_edge(aclk);

        -- 1. After reset
        rd(16#000#);
        assert d = x"46534302" report "1: ID" severity error;
        for a in 0 to 16#64# / 4 loop
            if a /= 0 then
                rd(4 * a);
                assert d = x"00000000" report "1: register not 0 at " & integer'image(4 * a)
                    severity error;
            end if;
        end loop;
        assert o_irq = '0' and o_core_aresetn = '1' and o_enable = '0'
            report "1: outputs" severity error;

        -- 2. Configuration, every handshake order
        n := 0;
        for aw in 0 to 2 loop
            for w in 0 to 2 loop
                for b in 0 to 1 loop
                    n := n + 1;
                    axil_write(aclk, m, s, 16#020#, u32(1000 + n), r,
                               aw_wait => aw, w_wait => w, b_wait => b);
                    assert r = AXIL_OKAY report "2: write response" severity error;
                    axil_read(aclk, m, s, 16#020#, d, r, ar_wait => aw, r_wait => w);
                    assert r = AXIL_OKAY and d = u32(1000 + n)
                        report "2: ENTRIES read back" severity error;
                end loop;
            end loop;
        end loop;
        wr(16#004#, x"FFFFFFFF");
        wr(16#020#, x"00012345");
        wr(16#024#, x"00400000");
        wr(16#028#, x"00010000");
        wr(16#030#, x"80000040");
        wr(16#034#, x"FFFFFF04");
        wr(16#038#, x"FFFFFFFF");
        wr(16#040#, x"00000000");
        wr(16#044#, x"00000005");
        wr(16#048#, x"40000000");
        wr(16#04C#, x"00000005");
        wr(16#050#, x"00400000");
        wr(16#054#, x"0000AAAA");
        wr(16#058#, x"00800000");
        wr(16#05C#, x"0000BBBB");
        wr(16#060#, x"12345678");
        wr(16#064#, x"9ABCDEF0");
        wr(16#0C0#, x"FFFFFFC9");
        wr(16#100#, x"00000102");
        rd(16#004#); assert d = x"00000001" report "2: CTRL" severity error;
        rd(16#020#); assert d = x"00012345" report "2: ENTRIES" severity error;
        rd(16#024#); assert d = x"00400000" report "2: RANK_BASE" severity error;
        rd(16#028#); assert d = x"00010000" report "2: RANK_SIZE" severity error;
        rd(16#030#); assert d = x"80000040" report "2: ANNOT_BASE lo" severity error;
        rd(16#034#); assert d = x"00000004" report "2: ANNOT_BASE hi" severity error;
        rd(16#038#); assert d = x"03FFFFFF" report "2: ANNOT_WORDS" severity error;
        rd(16#044#); assert d = x"00000005" report "2: SHADOW_BASE hi" severity error;
        rd(16#048#); assert d = x"40000000" report "2: SHADOW_LIMIT lo" severity error;
        rd(16#050#); assert d = x"00400000" report "2: TRACE_LOW lo" severity error;
        rd(16#054#); assert d = x"0000AAAA" report "2: TRACE_LOW hi" severity error;
        rd(16#058#); assert d = x"00800000" report "2: TRACE_HIGH lo" severity error;
        rd(16#05C#); assert d = x"0000BBBB" report "2: TRACE_HIGH hi" severity error;
        rd(16#060#); assert d = x"12345678" report "2: TRACE_BIAS lo" severity error;
        rd(16#064#); assert d = x"9ABCDEF0" report "2: TRACE_BIAS hi" severity error;
        rd(16#0C0#); assert d = x"00000009" report "2: REG_SEL" severity error;
        rd(16#0C4#); assert d = x"C0FFEE00" report "2: REG_TAGS" severity error;
        rd(16#100#); assert d = x"00000002" report "2: SKIP_COUNT" severity error;
        assert o_enable = '1' and o_entries = x"00012345" and o_rank_base = x"00400000"
               and o_rank_size = x"00010000" and o_annot_base = x"0480000040"
               and o_annot_words = "11" & x"FFFFFF" and o_shadow_base = x"0500000000"
               and o_shadow_limit = x"0540000000" and o_reg_sel = "001001"
               and o_skip_count = x"02"
            report "2: ports" severity error;
        assert o_trace_low = x"0000AAAA00400000" and o_trace_high = x"0000BBBB00800000"
               and o_trace_bias = x"9ABCDEF012345678"
            report "2: trace ports" severity error;
        wr(16#004#, x"00000000");
        assert o_enable = '0' report "2: ENABLE cleared" severity error;

        -- 3. Table windows
        n := table_writes;
        wr(16#100000# + 4 * 5, x"0C000123");
        assert record_writes = 1 and o_record_addr = u32(5) and o_record_data = x"0C000123"
            report "3: record 5" severity error;
        wr(16#100000# + 4 * (2 ** 18 - 1), x"00000007");
        assert record_writes = 2 and o_record_addr = u32(2 ** 18 - 1)
            report "3: last record" severity error;
        wr(16#200000# + 4 * 3, x"0001ABCD");
        assert table_writes = n + 1 and o_table_sel = "10" and o_table_addr = u32(3)
               and o_table_data = x"000000000001ABCD"
            report "3: run 3" severity error;
        wr(16#300000# + 8 * 7, x"89ABCDEF");
        assert table_writes = n + 1 report "3: rank bits lo sent alone" severity error;
        wr(16#300000# + 8 * 7 + 4, x"01234567");
        assert table_writes = n + 2 and o_table_sel = "00" and o_table_addr = u32(7)
               and o_table_data = x"0123456789ABCDEF"
            report "3: rank bits 7" severity error;
        wr(16#380000# + 4 * 9, x"00000042");
        assert table_writes = n + 3 and o_table_sel = "01" and o_table_addr = u32(9)
               and o_table_data = x"0000000000000042"
            report "3: rank count 9" severity error;
        for a in WINDOWS'range loop  -- at offset 0x20, which holds ENTRIES in the registers
            rd(WINDOWS(a) + 16#020#);
            assert d = x"00000000" and r = AXIL_OKAY report "3: window read" severity error;
        end loop;
        assert record_writes = 2 and table_writes = n + 3 report "3: extra writes" severity error;

        -- 4. Skips
        n := skip_writes;
        wr(16#118#, x"00401000");
        assert skip_writes = n report "4: skip sent by its lo" severity error;
        wr(16#11C#, x"00402000");
        expect_lo(1) <= x"00401000";
        expect_hi(1) <= x"00402000";
        wait until falling_edge(aclk);
        assert skip_writes = n + 1 and drain_lo(1) = x"00401000" and drain_hi(1) = x"00402000"
            report "4: skip 1" severity error;
        wr(16#138#, x"00500000");
        wr(16#13C#, x"00600000");
        expect_lo(3) <= x"00500000";
        expect_hi(3) <= x"00600000";
        wr(16#148#, x"11111111");  -- skip 4, past MAX_SKIPS
        wr(16#14C#, x"22222222");
        wr(16#120#, x"33333333");  -- between skip 1 and skip 2
        wait until falling_edge(aclk);
        assert skip_writes = n + 2 and drain_lo = expect_lo and drain_hi = expect_hi
            report "4: skips in the drain" severity error;
        rd(16#118#); assert d = x"00401000" report "4: skip 1 lo" severity error;
        rd(16#13C#); assert d = x"00600000" report "4: skip 3 hi" severity error;
        rd(16#148#); assert d = x"00000000" report "4: skip 4" severity error;
        rd(16#120#); assert d = x"00000000" report "4: gap" severity error;

        -- 5. RESET and FLUSH
        i_report_valid <= '1';
        i_report_code  <= x"2";
        i_report_addr  <= x"DEAD0000";
        wait until falling_edge(aclk);
        i_report_valid <= '0';
        n := core_reset_cycles;
        wr(16#008#, x"00000001");
        rd(16#00C#);
        assert d(0) = '1' report "5: busy after RESET" severity error;
        wr(16#008#, x"00000002");  -- ignored while busy
        wait_idle;
        assert resets = 1 and flushes = 0 report "5: one back-end reset" severity error;
        assert core_reset_cycles - n >= 8 report "5: core reset too short" severity error;
        assert skips_at_reset report "5: skips not back before the back-end reset"
            severity error;
        rd(16#010#); assert d = x"00000004" report "5: only done after RESET" severity error;
        rd(16#080#); assert d = x"00000000" report "5: report cleared" severity error;
        rd(16#020#); assert d = x"00012345" report "5: ENTRIES kept" severity error;
        rd(16#13C#); assert d = x"00600000" report "5: skip kept" severity error;
        wr(16#010#, x"00000004");
        wr(16#008#, x"00000002");
        wait_idle;
        assert resets = 1 and flushes = 1 report "5: one flush" severity error;
        rd(16#010#); assert d = x"00000004" report "5: done after FLUSH" severity error;
        wr(16#010#, x"00000004");
        wr(16#008#, x"00000003");  -- RESET wins
        wait_idle;
        assert resets = 2 and flushes = 1 report "5: RESET wins" severity error;
        wr(16#010#, x"00000004");

        -- 6. Interrupt and first failures
        wr(16#014#, x"00000007");
        assert o_irq = '0' report "6: irq with nothing set" severity error;
        i_report_valid <= '1';
        i_report_code  <= x"4";
        i_report_addr  <= x"00000063";
        wait until falling_edge(aclk);
        i_report_code  <= x"1";
        i_report_addr  <= x"00000099";
        wait until falling_edge(aclk);
        i_report_valid <= '0';
        wait until falling_edge(aclk);
        assert o_irq = '1' report "6: irq on a report" severity error;
        rd(16#080#); assert d = x"00000004" report "6: REPORT_CODE first" severity error;
        rd(16#084#); assert d = x"00000063" report "6: REPORT_ADDR first" severity error;
        i_status_code  <= x"3";
        i_status_entry <= x"00000011";
        i_status_word  <= x"00000022";
        i_status_addr  <= x"0000123480000000";
        wait until falling_edge(aclk);
        rd(16#010#); assert d = x"00000003" report "6: report and failure" severity error;
        wr(16#010#, x"00000001");
        rd(16#010#); assert d = x"00000002" report "6: W1C one bit" severity error;
        wr(16#014#, x"00000001");
        wait until falling_edge(aclk);
        assert o_irq = '0' report "6: irq with its bit disabled" severity error;
        wr(16#014#, x"00000002");
        wait until falling_edge(aclk);
        assert o_irq = '1' report "6: irq with its bit enabled" severity error;
        wr(16#010#, x"00000002");
        wait until falling_edge(aclk);
        rd(16#010#); assert d = x"00000000" report "6: failure not set again" severity error;
        assert o_irq = '0' report "6: irq after W1C" severity error;
        rd(16#090#); assert d = x"00000003" report "6: FAIL_CODE" severity error;
        rd(16#094#); assert d = x"00000011" report "6: FAIL_ENTRY" severity error;
        rd(16#098#); assert d = x"00000022" report "6: FAIL_WORD" severity error;
        rd(16#0A0#); assert d = x"80000000" report "6: FAIL_ADDR lo" severity error;
        i_status_addr <= x"0000567800000000";
        wait until falling_edge(aclk);
        rd(16#0A4#); assert d = x"00001234" report "6: FAIL_ADDR hi latched" severity error;
        rd(16#0A0#);
        rd(16#0A4#); assert d = x"00005678" report "6: FAIL_ADDR hi again" severity error;
        i_status_code <= x"0";
        wr(16#008#, x"00000001");
        wait_idle;
        rd(16#010#); assert d = x"00000004" report "6: after RESET" severity error;
        wr(16#010#, x"00000004");
        i_report_valid <= '1';
        i_report_code  <= x"7";
        wait until falling_edge(aclk);
        i_report_valid <= '0';
        rd(16#080#); assert d = x"00000007" report "6: new report after RESET" severity error;
        i_status_code <= x"5";
        wait until falling_edge(aclk);
        rd(16#010#); assert d = x"00000003" report "6: new failure after RESET" severity error;
        i_status_code <= x"0";

        -- 7. Unmapped addresses, responses
        n := table_writes;
        for a in 0 to 5 loop
            axil_write(aclk, m, s, 16#0F0# + 16#1000# * a, x"FFFFFFFF", r);
            assert r = AXIL_OKAY report "7: write response" severity error;
            axil_read(aclk, m, s, 16#0F0# + 16#1000# * a, d, r);
            assert r = AXIL_OKAY and d = x"00000000" report "7: unmapped read" severity error;
        end loop;
        wr(16#068#, x"FFFFFFFF");
        rd(16#068#); assert d = x"00000000" report "7: past TRACE_BIAS reads 0" severity error;
        rd(16#008#); assert d = x"00000000" report "7: CMD reads 0" severity error;
        rd(16#000#); assert d = x"46534302" report "7: ID" severity error;
        rd(16#020#); assert d = x"00012345" report "7: ENTRIES untouched" severity error;
        assert table_writes = n and record_writes = 2 report "7: tables untouched"
            severity error;

        report "flowsight_ctrl_tb: done";
        std.env.stop;
    end process;

end architecture;
