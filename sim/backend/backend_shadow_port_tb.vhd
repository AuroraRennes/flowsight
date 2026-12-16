library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.finish;

-- Shadow memory port testbench
--
-- Directed tests of backend_shadow_port, the AXI side driven by hand: writes and
-- their responses, the translation unit's priority, the cap on posted writes,
-- reads held until every write is answered, and error responses. Inputs change
-- and outputs are checked on the falling clock edge; outputs that follow an input
-- combinationally are checked 1 ns after it changes.

entity backend_shadow_port_tb is
end entity;

architecture sim of backend_shadow_port_tb is

    constant MAX_WRITES : positive := 4;

    subtype line_t is std_logic_vector(511 downto 0);
    constant ONES : std_logic_vector(63 downto 0) := (others => '1');

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal t_wr_valid, t_wr_ready, t_rd_req : std_logic := '0';
    signal t_wr_addr, t_rd_addr : unsigned(39 downto 0) := (others => '0');
    signal t_wr_data : line_t := (others => '0');
    signal x_wr_valid, x_wr_ready, x_rd_req : std_logic := '0';
    signal x_wr_addr, x_rd_addr : unsigned(39 downto 0) := (others => '0');
    signal x_wr_data : line_t := (others => '0');
    signal x_wr_strb : std_logic_vector(63 downto 0) := (others => '0');

    signal rd_done, rd_err, wr_err, idle : std_logic;
    signal rd_data : line_t;

    signal awaddr, araddr : unsigned(39 downto 0);
    signal awvalid, wvalid, bready, arvalid, rready : std_logic;
    signal awready, wready, bvalid, arready, rvalid : std_logic := '0';
    signal wdata : line_t;
    signal rdata : line_t := (others => '0');
    signal wstrb : std_logic_vector(63 downto 0);
    signal bresp, rresp : std_logic_vector(1 downto 0) := "00";

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 100 us;
        assert done report "backend_shadow_port_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.backend_shadow_port
        generic map (
            MAX_WRITES => MAX_WRITES
        )
        port map (
            aclk => aclk, aresetn => aresetn,
            i_t_wr_valid => t_wr_valid, o_t_wr_ready => t_wr_ready,
            i_t_wr_addr => std_logic_vector(t_wr_addr),
            i_t_wr_data => t_wr_data, i_t_wr_strb => ONES,
            i_t_rd_req => t_rd_req, i_t_rd_addr => std_logic_vector(t_rd_addr),
            i_x_wr_valid => x_wr_valid, o_x_wr_ready => x_wr_ready,
            i_x_wr_addr => std_logic_vector(x_wr_addr),
            i_x_wr_data => x_wr_data, i_x_wr_strb => x_wr_strb,
            i_x_rd_req => x_rd_req, i_x_rd_addr => std_logic_vector(x_rd_addr),
            o_rd_done => rd_done, o_rd_data => rd_data, o_rd_err => rd_err,
            o_wr_err => wr_err, o_idle => idle,
            unsigned(m_shadow_awaddr) => awaddr, m_shadow_awvalid => awvalid, m_shadow_awready => awready,
            m_shadow_wdata => wdata, m_shadow_wstrb => wstrb, m_shadow_wvalid => wvalid,
            m_shadow_wready => wready, m_shadow_bresp => bresp, m_shadow_bvalid => bvalid,
            m_shadow_bready => bready, unsigned(m_shadow_araddr) => araddr, m_shadow_arvalid => arvalid,
            m_shadow_arready => arready, m_shadow_rdata => rdata, m_shadow_rresp => rresp,
            m_shadow_rvalid => rvalid, m_shadow_rready => rready
        );

    stimulus : process
        -- The tag cache posts one write; the cycle it is taken
        procedure tags_write(addr : unsigned(39 downto 0); data : line_t) is
        begin
            t_wr_valid <= '1';
            t_wr_addr  <= addr;
            t_wr_data  <= data;
            loop
                wait for 1 ns;
                exit when t_wr_ready = '1';
                wait until falling_edge(aclk);
            end loop;
            wait until falling_edge(aclk);
            t_wr_valid <= '0';
        end procedure;

        -- Take the AW and W beats offered, both at once
        procedure take_write is
        begin
            awready <= '1';
            wready  <= '1';
            wait until falling_edge(aclk);
            awready <= '0';
            wready  <= '0';
        end procedure;

        -- Answer the oldest write
        procedure answer_write(resp : std_logic_vector(1 downto 0) := "00") is
        begin
            bvalid <= '1';
            bresp  <= resp;
            wait until falling_edge(aclk);
            bvalid <= '0';
            bresp  <= "00";
        end procedure;

        variable n : natural;
    begin
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;
        aresetn <= '1';
        wait until falling_edge(aclk);

        -- Test 1: after reset, nothing offered and the port idle
        assert awvalid = '0' and wvalid = '0' and arvalid = '0'
            report "test1: a beat offered after reset" severity error;
        assert idle = '1' report "test1: not idle after reset" severity error;
        assert bready = '1' report "test1: bready low" severity error;

        -- Test 2: a write of the tag cache, its address aligned, idle again once answered
        tags_write(x"0040100047", (511 downto 8 => '0') & x"A5");
        assert awvalid = '1' and wvalid = '1' report "test2: AW and W not offered" severity error;
        assert awaddr = x"0040100040"
            report "test2: awaddr " & to_hstring(awaddr) & ", expected 0040100040" severity error;
        assert wdata(7 downto 0) = x"A5"
            report "test2: wdata " & to_hstring(wdata(7 downto 0)) severity error;
        assert wstrb = ONES report "test2: wstrb " & to_hstring(wstrb) severity error;
        assert idle = '0' report "test2: idle with a write posted" severity error;
        take_write;
        assert awvalid = '0' and wvalid = '0' report "test2: beats still offered once taken" severity error;
        assert idle = '0' report "test2: idle before the response" severity error;
        answer_write;
        assert idle = '1' report "test2: not idle after the response" severity error;

        -- Test 3: both write at once: the translation unit's write is taken, the tag cache waits
        t_wr_valid <= '1';
        t_wr_addr  <= x"0040200000";
        x_wr_valid <= '1';
        x_wr_addr  <= x"0040300004";
        x_wr_strb  <= x"00000000000000F0";
        wait for 1 ns;
        assert x_wr_ready = '1' report "test3: translation unit not ready" severity error;
        assert t_wr_ready = '0'
            report "test3: tag cache ready while the translation unit writes" severity error;
        wait until falling_edge(aclk);
        x_wr_valid <= '0';
        assert awaddr = x"0040300000"
            report "test3: awaddr " & to_hstring(awaddr) & ", expected 0040300000" severity error;
        assert wstrb = x"00000000000000F0" report "test3: wstrb " & to_hstring(wstrb) severity error;
        take_write;
        t_wr_valid <= '0';
        assert awaddr = x"0040200000" report "test3: the tag cache's write not taken next" severity error;
        take_write;
        answer_write;
        answer_write;
        assert idle = '1' report "test3: not idle after both responses" severity error;

        -- Test 4: MAX_WRITES writes posted without responses, then no more
        awready <= '1';
        wready  <= '1';
        t_wr_valid <= '1';
        n := 0;
        for i in 1 to MAX_WRITES + 3 loop
            wait for 1 ns;
            if t_wr_ready = '1' then
                n := n + 1;
            end if;
            wait until falling_edge(aclk);
        end loop;
        assert n = MAX_WRITES
            report "test4: " & integer'image(n) & " writes taken, expected " & integer'image(MAX_WRITES)
            severity error;
        assert t_wr_ready = '0' report "test4: ready with MAX_WRITES writes outstanding" severity error;
        answer_write;
        wait for 1 ns;
        assert t_wr_ready = '1' report "test4: not ready after one response" severity error;
        wait until falling_edge(aclk);
        t_wr_valid <= '0';
        wait until falling_edge(aclk);
        awready <= '0';
        wready  <= '0';
        assert awvalid = '0' and wvalid = '0' report "test4: beats still offered" severity error;
        for i in 1 to MAX_WRITES loop
            answer_write;
        end loop;
        assert idle = '1' report "test4: not idle after every response" severity error;

        -- Test 5: a read requested with a write outstanding waits for its response
        tags_write(x"0040100000", (others => '0'));
        take_write;
        t_rd_req  <= '1';
        t_rd_addr <= x"0040100088";
        wait until falling_edge(aclk);
        t_rd_req <= '0';
        for i in 1 to 3 loop wait until falling_edge(aclk); end loop;
        assert arvalid = '0' report "test5: read issued with a write outstanding" severity error;
        answer_write;
        assert arvalid = '1' report "test5: read not issued once the write is answered" severity error;
        assert araddr = x"0040100080"
            report "test5: araddr " & to_hstring(araddr) & ", expected 0040100080" severity error;
        arready <= '1';
        wait until falling_edge(aclk);
        arready <= '0';
        assert arvalid = '0' report "test5: read still offered once taken" severity error;
        assert rready = '1' report "test5: rready low while the read waits" severity error;
        rdata  <= (511 downto 16 => '0') & x"BEEF";
        rvalid <= '1';
        wait for 1 ns;
        assert rd_done = '1' report "test5: no answer with the data" severity error;
        assert rd_data(15 downto 0) = x"BEEF"
            report "test5: data " & to_hstring(rd_data(15 downto 0)) severity error;
        assert rd_err = '0' report "test5: error on an OKAY read" severity error;
        wait until falling_edge(aclk);
        rvalid <= '0';
        wait for 1 ns;
        assert rd_done = '0' and rready = '0' report "test5: still waiting after the answer" severity error;

        -- Test 6: a read of the translation unit with an error response
        x_rd_req  <= '1';
        x_rd_addr <= x"0040000004";
        wait until falling_edge(aclk);
        x_rd_req <= '0';
        assert arvalid = '1' and araddr = x"0040000000"
            report "test6: read not issued at 0040000000" severity error;
        arready <= '1';
        wait until falling_edge(aclk);
        arready <= '0';
        rresp  <= "10";
        rvalid <= '1';
        wait for 1 ns;
        assert rd_done = '1' and rd_err = '1' report "test6: SLVERR not reported" severity error;
        wait until falling_edge(aclk);
        rvalid <= '0';
        rresp  <= "00";

        -- Test 7: a write answered with an error, reported for one cycle
        tags_write(x"0040100000", (others => '0'));
        take_write;
        bvalid <= '1';
        bresp  <= "10";
        wait for 1 ns;
        assert wr_err = '1' report "test7: SLVERR on B not reported" severity error;
        wait until falling_edge(aclk);
        bvalid <= '0';
        bresp  <= "00";
        wait for 1 ns;
        assert wr_err = '0' report "test7: error reported after the response" severity error;
        assert idle = '1' report "test7: not idle after the error response" severity error;

        -- Test 8: AW taken before W: the next write waits for W
        t_wr_valid <= '1';
        t_wr_addr  <= x"0040100000";
        wait until falling_edge(aclk);
        awready <= '1';
        wait until falling_edge(aclk);
        awready <= '0';
        assert awvalid = '0' and wvalid = '1' report "test8: AW not taken alone" severity error;
        assert t_wr_ready = '0' report "test8: ready with W still offered" severity error;
        wready <= '1';
        wait for 1 ns;
        assert t_wr_ready = '1' report "test8: not ready the cycle W is taken" severity error;
        wait until falling_edge(aclk);
        t_wr_valid <= '0';
        wready <= '0';
        awready <= '1';
        wready  <= '1';
        wait until falling_edge(aclk);
        awready <= '0';
        wready  <= '0';
        answer_write;
        answer_write;
        assert idle = '1' report "test8: not idle after both responses" severity error;

        report "backend_shadow_port_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
