library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end shadow unit
--
-- The tags of memory, one bit per program byte, for execute: the tag cache, the
-- translation unit and the shadow memory port they share.
--
--   execute ──> backend_tags ──── page ────> backend_xlat
--                    │        <── pointer ──     │
--                    │                           │
--                    └──> backend_shadow_port <──┘
--                                 │
--                             m_shadow_*
--
-- Ports:
--   i_shadow_base      start of the shadow area, 64-byte aligned
--   i_shadow_limit     end of the shadow area
--   i_reset_cmd        clear both caches and zero level 1
--   i_flush_cmd        write the dirty lines back
--   i_req_*            an operation: the line, the byte mask, the new tags of a write
--   o_resp_*           its answer: whether a masked byte is tagged, and the first one
--   o_fail             the first failure (FAIL_SHADOW, FAIL_BUS)
--   m_shadow_*         AXI4 master, one 64-byte beat per transaction
--
-- Generics:
--   TAG_LINES          tag cache size in lines
--   XLAT_ENTRIES       translation cache size in pages
--   MAX_WRITES         write responses outstanding at most

entity backend_shadow is
    generic (
        TAG_LINES    : positive := 512;
        XLAT_ENTRIES : positive := 256;
        MAX_WRITES   : positive := 16
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_shadow_base  : in std_logic_vector(39 downto 0);
        i_shadow_limit : in std_logic_vector(39 downto 0);

        i_reset_cmd  : in  std_logic;
        o_reset_done : out std_logic;
        i_flush_cmd  : in  std_logic;
        o_flush_done : out std_logic;

        i_req_valid : in  std_logic;
        o_req_ready : out std_logic;
        i_req_write : in  std_logic;
        i_req_line  : in  std_logic_vector(38 downto 0);
        i_req_mask  : in  std_logic_vector(511 downto 0);
        i_req_data  : in  std_logic_vector(511 downto 0);

        o_resp_valid : out std_logic;
        o_resp_any   : out std_logic;
        o_resp_first : out std_logic_vector(8 downto 0);
        o_fail       : out std_logic_vector(3 downto 0);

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
        m_shadow_rready  : out std_logic;

        o_xlat_misses : out std_logic_vector(63 downto 0);
        o_tag_misses  : out std_logic_vector(63 downto 0);
        o_walks       : out std_logic_vector(63 downto 0);  -- translations reading the table
        o_allocations : out std_logic_vector(63 downto 0);  -- level-2 tables and pages
        o_mem_wait    : out std_logic_vector(63 downto 0)   -- cycles an operation waits for memory
    );
end entity;

architecture rtl of backend_shadow is

    -- Tag cache and translation unit
    signal x_req, x_alloc, x_done, x_new, x_clear, x_clear_done : std_logic;
    signal x_page : std_logic_vector(35 downto 0);
    signal x_ptr  : std_logic_vector(22 downto 0);
    signal x_code : std_logic_vector(3 downto 0);

    -- Memory port
    signal t_wr_valid, t_wr_ready, t_rd_req : std_logic;
    signal t_wr_addr, t_rd_addr             : std_logic_vector(39 downto 0);
    signal t_wr_data                        : std_logic_vector(511 downto 0);
    signal x_wr_valid, x_wr_ready, x_rd_req : std_logic;
    signal x_wr_addr, x_rd_addr             : std_logic_vector(39 downto 0);
    signal x_wr_data                        : std_logic_vector(511 downto 0);
    signal x_wr_strb                        : std_logic_vector(63 downto 0);
    signal rd_done, rd_err, wr_err, idle    : std_logic;
    signal rd_data                          : std_logic_vector(511 downto 0);

begin

    tags : entity work.backend_tags
        generic map (
            TAG_LINES => TAG_LINES
        )
        port map (
            aclk           => aclk,
            aresetn        => aresetn,
            i_shadow_base  => i_shadow_base,
            i_reset_cmd    => i_reset_cmd,
            o_reset_done   => o_reset_done,
            i_flush_cmd    => i_flush_cmd,
            o_flush_done   => o_flush_done,
            i_req_valid    => i_req_valid,
            o_req_ready    => o_req_ready,
            i_req_write    => i_req_write,
            i_req_line     => i_req_line,
            i_req_mask     => i_req_mask,
            i_req_data     => i_req_data,
            o_resp_valid   => o_resp_valid,
            o_resp_any     => o_resp_any,
            o_resp_first   => o_resp_first,
            o_fail         => o_fail,
            o_x_req        => x_req,
            o_x_page       => x_page,
            o_x_alloc      => x_alloc,
            i_x_done       => x_done,
            i_x_ptr        => x_ptr,
            i_x_new        => x_new,
            i_x_code       => x_code,
            o_x_clear      => x_clear,
            i_x_clear_done => x_clear_done,
            o_wr_valid     => t_wr_valid,
            i_wr_ready     => t_wr_ready,
            o_wr_addr      => t_wr_addr,
            o_wr_data      => t_wr_data,
            o_rd_req       => t_rd_req,
            o_rd_addr      => t_rd_addr,
            i_rd_done      => rd_done,
            i_rd_data      => rd_data,
            i_rd_err       => rd_err,
            i_wr_err       => wr_err,
            i_idle         => idle,
            o_tag_misses   => o_tag_misses,
            o_mem_wait     => o_mem_wait
        );

    xlat : entity work.backend_xlat
        generic map (
            XLAT_ENTRIES => XLAT_ENTRIES
        )
        port map (
            aclk           => aclk,
            aresetn        => aresetn,
            i_shadow_base  => i_shadow_base,
            i_shadow_limit => i_shadow_limit,
            i_req          => x_req,
            i_page         => x_page,
            i_alloc        => x_alloc,
            o_done         => x_done,
            o_ptr          => x_ptr,
            o_new          => x_new,
            o_code         => x_code,
            i_clear        => x_clear,
            o_clear_done   => x_clear_done,
            o_wr_valid     => x_wr_valid,
            i_wr_ready     => x_wr_ready,
            o_wr_addr      => x_wr_addr,
            o_wr_data      => x_wr_data,
            o_wr_strb      => x_wr_strb,
            o_rd_req       => x_rd_req,
            o_rd_addr      => x_rd_addr,
            i_rd_done      => rd_done,
            i_rd_data      => rd_data,
            i_rd_err       => rd_err,
            o_xlat_misses  => o_xlat_misses,
            o_walks        => o_walks,
            o_allocations  => o_allocations
        );

    port_mem : entity work.backend_shadow_port
        generic map (
            MAX_WRITES => MAX_WRITES
        )
        port map (
            aclk             => aclk,
            aresetn          => aresetn,
            i_t_wr_valid     => t_wr_valid,
            o_t_wr_ready     => t_wr_ready,
            i_t_wr_addr      => t_wr_addr,
            i_t_wr_data      => t_wr_data,
            i_t_wr_strb      => (others => '1'),
            i_t_rd_req       => t_rd_req,
            i_t_rd_addr      => t_rd_addr,
            i_x_wr_valid     => x_wr_valid,
            o_x_wr_ready     => x_wr_ready,
            i_x_wr_addr      => x_wr_addr,
            i_x_wr_data      => x_wr_data,
            i_x_wr_strb      => x_wr_strb,
            i_x_rd_req       => x_rd_req,
            i_x_rd_addr      => x_rd_addr,
            o_rd_done        => rd_done,
            o_rd_data        => rd_data,
            o_rd_err         => rd_err,
            o_wr_err         => wr_err,
            o_idle           => idle,
            m_shadow_awaddr  => m_shadow_awaddr,
            m_shadow_awlen   => m_shadow_awlen,
            m_shadow_awsize  => m_shadow_awsize,
            m_shadow_awvalid => m_shadow_awvalid,
            m_shadow_awready => m_shadow_awready,
            m_shadow_wdata   => m_shadow_wdata,
            m_shadow_wstrb   => m_shadow_wstrb,
            m_shadow_wlast   => m_shadow_wlast,
            m_shadow_wvalid  => m_shadow_wvalid,
            m_shadow_wready  => m_shadow_wready,
            m_shadow_bresp   => m_shadow_bresp,
            m_shadow_bvalid  => m_shadow_bvalid,
            m_shadow_bready  => m_shadow_bready,
            m_shadow_araddr  => m_shadow_araddr,
            m_shadow_arlen   => m_shadow_arlen,
            m_shadow_arsize  => m_shadow_arsize,
            m_shadow_arvalid => m_shadow_arvalid,
            m_shadow_arready => m_shadow_arready,
            m_shadow_rdata   => m_shadow_rdata,
            m_shadow_rresp   => m_shadow_rresp,
            m_shadow_rvalid  => m_shadow_rvalid,
            m_shadow_rready  => m_shadow_rready
        );

end architecture;
