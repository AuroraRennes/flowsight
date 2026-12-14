library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end
--
-- Runs each block's annotation words on the tags of the registers and of
-- memory, from the drain's items, the sends and the syscall records.
--
-- Ports:
--   i_annot_base           address of the annotation words
--   i_shadow_base          start of the shadow area (level 1 table first)
--   i_shadow_limit         end of the shadow area
--   i_entries              number of entries in the block table
--   i_record_*             write port of the per-entry records
--   i_reset_cmd            clear the shadow table and the caches
--   i_flush_cmd            write the tag cache's dirty lines back
--   o_cmd_done             end of a reset or flush command
--   s_item_*               drain items: first entry, last entry, sends, resumed bit
--   s_send_*               send values
--   s_event_*              syscall records
--   m_reply_*              syscall replies: kind (bits 65:64), first tagged address
--   m_annot_*              AXI4 read master of the annotation cache
--   m_shadow_*             AXI4 master of the tag cache and the table walker
--   o_status_*             first failure: code, entry, word index, address
--   o_blocks ...           counters
--   i_reg_sel, o_reg_tags  debug read of the register tags (line 0: X, 1 + n: V(n))
--   o_ckpt_*               register tags at each block start, with CHECKPOINTS
--
-- Generics:
--   MAX_ENTRIES            size of the record memory
--   ANNOT_LINES            annotation cache size in 64-byte lines
--   XLAT_ENTRIES           translation cache size in entries
--   TAG_LINES              tag cache size in 64-byte lines
--   CHECKPOINTS            enable the o_ckpt_* debug stream

entity backend is
    generic (
        MAX_ENTRIES  : positive := 2 ** 17;
        ANNOT_LINES  : positive := 1024;     -- 64 KB
        XLAT_ENTRIES : positive := 256;
        TAG_LINES    : positive := 512;      -- 32 KB
        CHECKPOINTS  : boolean  := false
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        -- Configuration, held while running
        i_annot_base   : in unsigned(39 downto 0);
        i_shadow_base  : in unsigned(39 downto 0);
        i_shadow_limit : in unsigned(39 downto 0);
        i_entries      : in unsigned(31 downto 0);

        i_record_we   : in std_logic;
        i_record_addr : in unsigned(31 downto 0);
        i_record_data : in std_logic_vector(31 downto 0);  -- send count (31:26), word offset (25:0)

        i_reset_cmd : in  std_logic;
        i_flush_cmd : in  std_logic;
        o_cmd_done  : out std_logic;

        -- Inputs and replies
        s_item_tdata   : in  std_logic_vector(127 downto 0);
        s_item_tvalid  : in  std_logic;
        s_item_tready  : out std_logic;
        s_send_tdata   : in  std_logic_vector(63 downto 0);
        s_send_tvalid  : in  std_logic;
        s_send_tready  : out std_logic;
        s_event_tdata  : in  std_logic_vector(63 downto 0);
        s_event_tvalid : in  std_logic;
        s_event_tready : out std_logic;
        m_reply_tdata  : out std_logic_vector(71 downto 0);
        m_reply_tvalid : out std_logic;
        m_reply_tready : in  std_logic;

        -- Annotation cache master
        m_annot_araddr  : out unsigned(39 downto 0);
        m_annot_arlen   : out std_logic_vector(7 downto 0);
        m_annot_arsize  : out std_logic_vector(2 downto 0);
        m_annot_arvalid : out std_logic;
        m_annot_arready : in  std_logic;
        m_annot_rdata   : in  std_logic_vector(511 downto 0);
        m_annot_rresp   : in  std_logic_vector(1 downto 0);
        m_annot_rlast   : in  std_logic;
        m_annot_rvalid  : in  std_logic;
        m_annot_rready  : out std_logic;

        -- Tag cache and walker master
        m_shadow_awaddr  : out unsigned(39 downto 0);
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
        m_shadow_araddr  : out unsigned(39 downto 0);
        m_shadow_arlen   : out std_logic_vector(7 downto 0);
        m_shadow_arsize  : out std_logic_vector(2 downto 0);
        m_shadow_arvalid : out std_logic;
        m_shadow_arready : in  std_logic;
        m_shadow_rdata   : in  std_logic_vector(511 downto 0);
        m_shadow_rresp   : in  std_logic_vector(1 downto 0);
        m_shadow_rlast   : in  std_logic;
        m_shadow_rvalid  : in  std_logic;
        m_shadow_rready  : out std_logic;

        -- Status and counters
        o_status_code  : out std_logic_vector(3 downto 0);
        o_status_entry : out unsigned(31 downto 0);
        o_status_word  : out unsigned(31 downto 0);
        o_status_addr  : out unsigned(63 downto 0);
        o_blocks       : out unsigned(63 downto 0);  -- blocks finished
        o_words        : out unsigned(63 downto 0);
        o_syscalls     : out unsigned(63 downto 0);
        o_annot_misses : out unsigned(63 downto 0);
        o_xlat_misses  : out unsigned(63 downto 0);
        o_tag_misses   : out unsigned(63 downto 0);
        o_walks        : out unsigned(63 downto 0);
        o_allocations  : out unsigned(63 downto 0);
        o_mem_wait     : out unsigned(63 downto 0);  -- cycles waiting for memory

        -- Debug
        i_reg_sel    : in  natural range 0 to REG_LINES - 1;
        o_reg_tags   : out std_logic_vector(31 downto 0);
        o_ckpt_valid : out std_logic;
        o_ckpt_block : out unsigned(63 downto 0);
        o_ckpt_x     : out std_logic_vector(X_REGS - 1 downto 0);
        o_ckpt_v     : out std_logic_vector(V_REGS * V_BYTES - 1 downto 0)
    );
end entity;

architecture rtl of backend is
begin

    o_cmd_done <= '0';

    s_item_tready  <= '0';
    s_send_tready  <= '0';
    s_event_tready <= '0';
    m_reply_tdata  <= (others => '0');
    m_reply_tvalid <= '0';

    m_annot_araddr  <= (others => '0');
    m_annot_arlen   <= (others => '0');
    m_annot_arsize  <= "110";
    m_annot_arvalid <= '0';
    m_annot_rready  <= '0';

    m_shadow_awaddr  <= (others => '0');
    m_shadow_awlen   <= (others => '0');
    m_shadow_awsize  <= "110";
    m_shadow_awvalid <= '0';
    m_shadow_wdata   <= (others => '0');
    m_shadow_wstrb   <= (others => '0');
    m_shadow_wlast   <= '1';
    m_shadow_wvalid  <= '0';
    m_shadow_bready  <= '0';
    m_shadow_araddr  <= (others => '0');
    m_shadow_arlen   <= (others => '0');
    m_shadow_arsize  <= "110";
    m_shadow_arvalid <= '0';
    m_shadow_rready  <= '0';

    o_status_code  <= FAIL_NONE;
    o_status_entry <= (others => '0');
    o_status_word  <= (others => '0');
    o_status_addr  <= (others => '0');
    o_blocks       <= (others => '0');
    o_words        <= (others => '0');
    o_syscalls     <= (others => '0');
    o_annot_misses <= (others => '0');
    o_xlat_misses  <= (others => '0');
    o_tag_misses   <= (others => '0');
    o_walks        <= (others => '0');
    o_allocations  <= (others => '0');
    o_mem_wait     <= (others => '0');

    o_reg_tags   <= (others => '0');
    o_ckpt_valid <= '0';
    o_ckpt_block <= (others => '0');
    o_ckpt_x     <= (others => '0');
    o_ckpt_v     <= (others => '0');

end architecture;
