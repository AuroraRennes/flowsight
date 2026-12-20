library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- AXI-Lite master procedures (VHDL-2008)
--
-- Drive a 32-bit AXI-Lite slave from a testbench process, one access at a time. Each channel's
-- valid or ready rises its own number of cycles into the access, so a testbench can order them.
--
-- Procedures:
--   axil_write          write one word, give back the response
--   axil_read           read one word, give back the data and the response
--
-- Both are called right after a falling edge and return right after one. They drive on falling
-- edges and see the handshakes at rising edges. The *_wait arguments count falling edges from the
-- call before each valid or ready rises. A response before its address and data is reported.

package axi_lite_pkg is

    constant AXIL_OKAY   : std_logic_vector(1 downto 0) := "00";
    constant AXIL_SLVERR : std_logic_vector(1 downto 0) := "10";

    type axil_m_t is record  -- master to slave
        awaddr  : std_logic_vector(31 downto 0);
        awvalid : std_logic;
        wdata   : std_logic_vector(31 downto 0);
        wstrb   : std_logic_vector(3 downto 0);
        wvalid  : std_logic;
        bready  : std_logic;
        araddr  : std_logic_vector(31 downto 0);
        arvalid : std_logic;
        rready  : std_logic;
    end record;

    type axil_s_t is record  -- slave to master
        awready : std_logic;
        wready  : std_logic;
        bvalid  : std_logic;
        bresp   : std_logic_vector(1 downto 0);
        arready : std_logic;
        rvalid  : std_logic;
        rdata   : std_logic_vector(31 downto 0);
        rresp   : std_logic_vector(1 downto 0);
    end record;

    constant AXIL_M_IDLE : axil_m_t := (
        awaddr => (others => '0'), awvalid => '0', wdata => (others => '0'),
        wstrb  => (others => '0'), wvalid  => '0', bready => '0',
        araddr => (others => '0'), arvalid => '0', rready => '0');

    procedure axil_write(
        signal aclk   : in    std_logic;
        signal m      : inout axil_m_t;
        signal s      : in    axil_s_t;
        addr          : in    natural;
        data          : in    std_logic_vector(31 downto 0);
        variable resp : out   std_logic_vector(1 downto 0);
        strb          : in    std_logic_vector(3 downto 0) := "1111";
        aw_wait       : in    natural := 0;
        w_wait        : in    natural := 0;
        b_wait        : in    natural := 0);

    procedure axil_read(
        signal aclk   : in    std_logic;
        signal m      : inout axil_m_t;
        signal s      : in    axil_s_t;
        addr          : in    natural;
        variable data : out   std_logic_vector(31 downto 0);
        variable resp : out   std_logic_vector(1 downto 0);
        ar_wait       : in    natural := 0;
        r_wait        : in    natural := 0);

end package;

package body axi_lite_pkg is

    procedure axil_write(
        signal aclk   : in    std_logic;
        signal m      : inout axil_m_t;
        signal s      : in    axil_s_t;
        addr          : in    natural;
        data          : in    std_logic_vector(31 downto 0);
        variable resp : out   std_logic_vector(1 downto 0);
        strb          : in    std_logic_vector(3 downto 0) := "1111";
        aw_wait       : in    natural := 0;
        w_wait        : in    natural := 0;
        b_wait        : in    natural := 0) is
        variable aw_done, w_done, b_done : boolean := false;
        variable edges : natural := 0;
    begin
        m.awaddr <= std_logic_vector(to_unsigned(addr, 32));
        m.wdata  <= data;
        m.wstrb  <= strb;
        loop
            if edges = aw_wait then
                m.awvalid <= '1';
            end if;
            if edges = w_wait then
                m.wvalid <= '1';
            end if;
            if edges = b_wait then
                m.bready <= '1';
            end if;

            wait until rising_edge(aclk);
            assert s.bvalid = '0' or (aw_done and w_done)
                report "axil_write: response before the address and data" severity error;
            if m.bready = '1' and s.bvalid = '1' then
                resp := s.bresp;
                b_done := true;
            end if;
            if m.awvalid = '1' and s.awready = '1' then
                aw_done := true;
            end if;
            if m.wvalid = '1' and s.wready = '1' then
                w_done := true;
            end if;

            wait until falling_edge(aclk);
            edges := edges + 1;
            if aw_done then
                m.awvalid <= '0';
            end if;
            if w_done then
                m.wvalid <= '0';
            end if;
            if b_done then
                m.bready <= '0';
            end if;
            exit when b_done;
        end loop;
    end procedure;

    procedure axil_read(
        signal aclk   : in    std_logic;
        signal m      : inout axil_m_t;
        signal s      : in    axil_s_t;
        addr          : in    natural;
        variable data : out   std_logic_vector(31 downto 0);
        variable resp : out   std_logic_vector(1 downto 0);
        ar_wait       : in    natural := 0;
        r_wait        : in    natural := 0) is
        variable ar_done, r_done : boolean := false;
        variable edges : natural := 0;
    begin
        m.araddr <= std_logic_vector(to_unsigned(addr, 32));
        loop
            if edges = ar_wait then
                m.arvalid <= '1';
            end if;
            if edges = r_wait then
                m.rready <= '1';
            end if;

            wait until rising_edge(aclk);
            assert s.rvalid = '0' or ar_done
                report "axil_read: data before the address" severity error;
            if m.rready = '1' and s.rvalid = '1' then
                data := s.rdata;
                resp := s.rresp;
                r_done := true;
            end if;
            if m.arvalid = '1' and s.arready = '1' then
                ar_done := true;
            end if;

            wait until falling_edge(aclk);
            edges := edges + 1;
            if ar_done then
                m.arvalid <= '0';
            end if;
            if r_done then
                m.rready <= '0';
            end if;
            exit when r_done;
        end loop;
    end procedure;

end package body;
