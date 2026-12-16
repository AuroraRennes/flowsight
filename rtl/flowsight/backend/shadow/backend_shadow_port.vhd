library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Back end shadow memory port
--
-- The shadow master shared by the tag cache and the translation unit: posted
-- writes, and one read at a time, issued once every write is answered.
--
--   tag cache   ──┐  writes: the translation unit first   ┌── AW, W ──> posted, up to MAX_WRITES
--                 ├────────────────────────────────────────┤     B  <── pending count, errors
--   translation ──┘  reads: one request, one answer        └── AR ──> when no write is pending
--                                                                R  <── answer to the requester
--
-- The two never use the port at once: the tag cache waits for the translation.
--
-- Ports:
--   *_wr_*             a write: address, data, byte strobe, taken when ready
--   *_rd_req           a read of the line at *_rd_addr, a one-cycle pulse
--   o_rd_*             its answer, one cycle: the line and an error bit
--   o_wr_err           a write answered with an error, one cycle
--   o_idle             no write waits for its response
--   m_shadow_*         AXI4 master, one 64-byte beat per transaction
--
-- Generics:
--   MAX_WRITES         write responses outstanding at most

entity backend_shadow_port is
    generic (
        MAX_WRITES : positive := 16
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_t_wr_valid : in  std_logic;
        o_t_wr_ready : out std_logic;
        i_t_wr_addr  : in  std_logic_vector(39 downto 0);
        i_t_wr_data  : in  std_logic_vector(511 downto 0);
        i_t_wr_strb  : in  std_logic_vector(63 downto 0);
        i_t_rd_req   : in  std_logic;
        i_t_rd_addr  : in  std_logic_vector(39 downto 0);

        i_x_wr_valid : in  std_logic;
        o_x_wr_ready : out std_logic;
        i_x_wr_addr  : in  std_logic_vector(39 downto 0);
        i_x_wr_data  : in  std_logic_vector(511 downto 0);
        i_x_wr_strb  : in  std_logic_vector(63 downto 0);
        i_x_rd_req   : in  std_logic;
        i_x_rd_addr  : in  std_logic_vector(39 downto 0);

        o_rd_done : out std_logic;
        o_rd_data : out std_logic_vector(511 downto 0);
        o_rd_err  : out std_logic;
        o_wr_err  : out std_logic;
        o_idle    : out std_logic;

        m_shadow_awaddr  : out std_logic_vector(39 downto 0);
        m_shadow_awlen   : out std_logic_vector(7 downto 0);
        m_shadow_awsize  : out std_logic_vector(2 downto 0);
        m_shadow_awvalid : out std_logic;
        m_shadow_awready : in  std_logic;
        m_shadow_wdata   : out std_logic_vector(511 downto 0);
        m_shadow_wstrb   : out std_logic_vector(63 downto 0);
        m_shadow_wlast   : out std_logic;
        m_shadow_wvalid  : out std_logic;
        m_shadow_wready  : in  std_logic;
        m_shadow_bresp   : in  std_logic_vector(1 downto 0);
        m_shadow_bvalid  : in  std_logic;
        m_shadow_bready  : out std_logic;
        m_shadow_araddr  : out std_logic_vector(39 downto 0);
        m_shadow_arlen   : out std_logic_vector(7 downto 0);
        m_shadow_arsize  : out std_logic_vector(2 downto 0);
        m_shadow_arvalid : out std_logic;
        m_shadow_arready : in  std_logic;
        m_shadow_rdata   : in  std_logic_vector(511 downto 0);
        m_shadow_rresp   : in  std_logic_vector(1 downto 0);
        m_shadow_rvalid  : in  std_logic;
        m_shadow_rready  : out std_logic
    );
end entity;

architecture rtl of backend_shadow_port is

    signal aw_pend, w_pend : std_logic;                   -- the AW and W beats wait to be taken
    signal pending : natural range 0 to MAX_WRITES;       -- writes waiting for their response
    signal free    : std_logic;                           -- a write can be taken this cycle
    signal take    : std_logic;
    signal x_sel   : std_logic;                           -- the write taken is the translation's

    signal rd_want : std_logic;                           -- a read waits to be issued
    signal ar_sent : std_logic;
    signal arvalid : std_logic;
    signal rd_addr : std_logic_vector(39 downto 0);
    signal answer  : std_logic;
    signal b_take  : std_logic;

begin

    free  <= '1' when (aw_pend = '0' or m_shadow_awready = '1')
                      and (w_pend = '0' or m_shadow_wready = '1') and pending < MAX_WRITES
             else '0';
    x_sel <= i_x_wr_valid;
    take  <= free and (i_x_wr_valid or i_t_wr_valid);

    o_x_wr_ready <= free;
    o_t_wr_ready <= free and not i_x_wr_valid;

    answer <= ar_sent and m_shadow_rvalid;
    b_take <= m_shadow_bvalid;

    o_rd_done <= answer;
    o_rd_data <= m_shadow_rdata;
    o_rd_err  <= m_shadow_rresp(1);
    o_wr_err  <= '1' when b_take = '1' and m_shadow_bresp(1) = '1' else '0';
    o_idle    <= '1' when pending = 0 else '0';

    -- One 64-byte beat per transaction
    m_shadow_awlen   <= (others => '0');
    m_shadow_awsize  <= "110";
    m_shadow_wlast   <= '1';
    m_shadow_arlen   <= (others => '0');
    m_shadow_arsize  <= "110";

    m_shadow_awvalid <= aw_pend;
    m_shadow_wvalid  <= w_pend;
    m_shadow_bready  <= '1';
    m_shadow_araddr  <= rd_addr(39 downto 6) & "000000";
    arvalid          <= '1' when rd_want = '1' and ar_sent = '0' and pending = 0 else '0';
    m_shadow_arvalid <= arvalid;
    m_shadow_rready  <= ar_sent;

    channels : process(aclk)
    begin
        if rising_edge(aclk) then
            if take = '1' then
                if x_sel = '1' then
                    m_shadow_awaddr <= i_x_wr_addr(39 downto 6) & "000000";
                    m_shadow_wdata  <= i_x_wr_data;
                    m_shadow_wstrb  <= i_x_wr_strb;
                else
                    m_shadow_awaddr <= i_t_wr_addr(39 downto 6) & "000000";
                    m_shadow_wdata  <= i_t_wr_data;
                    m_shadow_wstrb  <= i_t_wr_strb;
                end if;
                aw_pend <= '1';
                w_pend  <= '1';
            else
                if m_shadow_awready = '1' then
                    aw_pend <= '0';
                end if;
                if m_shadow_wready = '1' then
                    w_pend <= '0';
                end if;
            end if;
            if take = '1' and b_take = '0' then
                pending <= pending + 1;
            elsif take = '0' and b_take = '1' then
                pending <= pending - 1;
            end if;

            if i_t_rd_req = '1' or i_x_rd_req = '1' then
                rd_want <= '1';
                if i_x_rd_req = '1' then
                    rd_addr <= i_x_rd_addr;
                else
                    rd_addr <= i_t_rd_addr;
                end if;
            end if;
            if arvalid = '1' and m_shadow_arready = '1' then
                ar_sent <= '1';
            end if;
            if answer = '1' then
                rd_want <= '0';
                ar_sent <= '0';
            end if;

            if aresetn = '0' then
                aw_pend <= '0';
                w_pend  <= '0';
                pending <= 0;
                rd_want <= '0';
                ar_sent <= '0';
            end if;
        end if;
    end process;

end architecture;
