library ieee;
use ieee.std_logic_1164.all;

use work.backend_pkg.all;

-- Back end
--
-- Runs each block's annotation words on the tags of the registers and of
-- memory, from the drain's items, the sends and the syscall records.
--
-- Fetch (backend_fetch) pushes each block's header and words into the word
-- queue (backend_fifo); execute (backend_execute) pops them. The send unit
-- (backend_sends) takes SP and FP, then each block's sends when execute pops its
-- header. The shadow unit (backend_shadow) holds the tags of memory for execute.
--
-- Ports:
--   i_annot_base           address of the annotation words, 64-byte aligned
--   i_annot_words          number of annotation words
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
--   o_sp, o_fp             SP and FP, the program's first two sends
--   o_blocks ...           counters
--   i_reg_sel, o_reg_tags  debug read of the register tags (line 0: X, 1 + n: V(n))
--   o_ckpt_*               register tags at each block start, with CHECKPOINTS
--   o_pop_*                the word queue's slot execute takes, each cycle it takes one
--   o_sread_*              the send execute reads, index and value, each cycle it reads one
--
-- Generics:
--   MAX_ENTRIES            size of the record memory
--   ANNOT_LINES            annotation cache size in 64-byte lines
--   XLAT_ENTRIES           translation cache size in entries
--   TAG_LINES              tag cache size in 64-byte lines
--   WORD_QUEUE             word queue size in slots
--   CHECKPOINTS            enable the o_ckpt_* debug stream

entity backend is
    generic (
        MAX_ENTRIES  : positive := 2 ** 17;
        ANNOT_LINES  : positive := 1024;     -- 64 KB
        XLAT_ENTRIES : positive := 256;
        TAG_LINES    : positive := 512;      -- 32 KB
        WORD_QUEUE   : positive := 512;
        CHECKPOINTS  : boolean  := false
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        -- Configuration, held while running
        i_annot_base   : in std_logic_vector(39 downto 0);
        i_annot_words  : in std_logic_vector(25 downto 0);
        i_shadow_base  : in std_logic_vector(39 downto 0);
        i_shadow_limit : in std_logic_vector(39 downto 0);
        i_entries      : in std_logic_vector(31 downto 0);

        i_record_we   : in std_logic;
        i_record_addr : in std_logic_vector(31 downto 0);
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
        m_annot_araddr  : out std_logic_vector(39 downto 0);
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
        m_shadow_rlast   : in  std_logic;
        m_shadow_rvalid  : in  std_logic;
        m_shadow_rready  : out std_logic;

        -- Status and counters
        o_status_code  : out std_logic_vector(3 downto 0);
        o_status_entry : out std_logic_vector(31 downto 0);
        o_status_word  : out std_logic_vector(31 downto 0);
        o_status_addr  : out std_logic_vector(63 downto 0);
        o_sp           : out std_logic_vector(63 downto 0);
        o_fp           : out std_logic_vector(63 downto 0);
        o_blocks       : out std_logic_vector(63 downto 0);  -- blocks finished
        o_words        : out std_logic_vector(63 downto 0);
        o_syscalls     : out std_logic_vector(63 downto 0);
        o_annot_misses : out std_logic_vector(63 downto 0);
        o_xlat_misses  : out std_logic_vector(63 downto 0);
        o_tag_misses   : out std_logic_vector(63 downto 0);
        o_walks        : out std_logic_vector(63 downto 0);
        o_allocations  : out std_logic_vector(63 downto 0);
        o_mem_wait     : out std_logic_vector(63 downto 0);  -- cycles waiting for memory
        o_sends        : out std_logic_vector(63 downto 0);  -- SP and FP included
        o_send_wait    : out std_logic_vector(63 downto 0);  -- cycles waiting for a block's sends

        -- Debug
        i_reg_sel     : in  std_logic_vector(5 downto 0);
        o_reg_tags    : out std_logic_vector(31 downto 0);
        o_ckpt_valid  : out std_logic;
        o_ckpt_block  : out std_logic_vector(63 downto 0);
        o_ckpt_x      : out std_logic_vector(X_REGS - 1 downto 0);
        o_ckpt_v      : out std_logic_vector(V_REGS * V_BYTES - 1 downto 0);
        o_pop_valid   : out std_logic;
        o_pop_data    : out std_logic_vector(SLOT_BITS - 1 downto 0);
        o_sread_valid : out std_logic;
        o_sread_index : out std_logic_vector(4 downto 0);
        o_sread_value : out std_logic_vector(63 downto 0)
    );
end entity;

architecture rtl of backend is

    signal fetch_reset_done  : std_logic;
    signal shadow_reset_done : std_logic;
    signal shadow_flush_done : std_logic;

    -- Word queue
    signal slot_push  : std_logic;
    signal slot_data  : std_logic_vector(SLOT_BITS - 1 downto 0);
    signal slot_full  : std_logic;
    signal slot_valid : std_logic;
    signal slot_head  : std_logic_vector(SLOT_BITS - 1 downto 0);
    signal slot_pop   : std_logic;

    -- Sends
    signal fill       : std_logic;
    signal fill_n     : std_logic_vector(5 downto 0);
    signal filled     : std_logic;
    signal send_sel   : std_logic_vector(4 downto 0);
    signal send_value : std_logic_vector(63 downto 0);

    -- Shadow unit
    signal req_valid   : std_logic;
    signal req_write   : std_logic;
    signal req_line    : std_logic_vector(38 downto 0);
    signal req_mask    : std_logic_vector(511 downto 0);
    signal req_data    : std_logic_vector(511 downto 0);
    signal shadow_fail : std_logic_vector(3 downto 0);

begin

    fetch : entity work.backend_fetch
        generic map (
            MAX_ENTRIES => MAX_ENTRIES,
            ANNOT_LINES => ANNOT_LINES
        )
        port map (
            aclk            => aclk,
            aresetn         => aresetn,
            i_annot_base    => i_annot_base,
            i_annot_words   => i_annot_words,
            i_entries       => i_entries,
            i_record_we     => i_record_we,
            i_record_addr   => i_record_addr,
            i_record_data   => i_record_data,
            i_reset_cmd     => i_reset_cmd,
            o_reset_done    => fetch_reset_done,
            s_item_tdata    => s_item_tdata,
            s_item_tvalid   => s_item_tvalid,
            s_item_tready   => s_item_tready,
            m_annot_araddr  => m_annot_araddr,
            m_annot_arlen   => m_annot_arlen,
            m_annot_arsize  => m_annot_arsize,
            m_annot_arvalid => m_annot_arvalid,
            m_annot_arready => m_annot_arready,
            m_annot_rdata   => m_annot_rdata,
            m_annot_rresp   => m_annot_rresp,
            m_annot_rvalid  => m_annot_rvalid,
            m_annot_rready  => m_annot_rready,
            o_slot_push     => slot_push,
            o_slot_data     => slot_data,
            i_slot_full     => slot_full,
            o_annot_misses  => o_annot_misses
        );

    queue : entity work.backend_fifo
        generic map (
            WIDTH => SLOT_BITS,
            DEPTH => WORD_QUEUE
        )
        port map (
            aclk    => aclk,
            aresetn => aresetn,
            i_clear => '0',
            i_push  => slot_push,
            i_data  => slot_data,
            o_full  => slot_full,
            o_valid => slot_valid,
            o_data  => slot_head,
            i_pop   => slot_pop
        );

    sends : entity work.backend_sends
        port map (
            aclk          => aclk,
            aresetn       => aresetn,
            s_send_tdata  => s_send_tdata,
            s_send_tvalid => s_send_tvalid,
            s_send_tready => s_send_tready,
            i_reset_cmd   => i_reset_cmd,
            i_fill        => fill,
            i_fill_n      => fill_n,
            o_filled      => filled,
            i_send_sel    => send_sel,
            o_send_value  => send_value,
            o_sp          => o_sp,
            o_fp          => o_fp,
            o_sends       => o_sends,
            o_send_wait   => o_send_wait
        );

    shadow : entity work.backend_shadow
        generic map (
            TAG_LINES    => TAG_LINES,
            XLAT_ENTRIES => XLAT_ENTRIES
        )
        port map (
            aclk             => aclk,
            aresetn          => aresetn,
            i_shadow_base    => i_shadow_base,
            i_shadow_limit   => i_shadow_limit,
            i_reset_cmd      => i_reset_cmd,
            o_reset_done     => shadow_reset_done,
            i_flush_cmd      => i_flush_cmd,
            o_flush_done     => shadow_flush_done,
            i_req_valid      => req_valid,
            o_req_ready      => open,
            i_req_write      => req_write,
            i_req_line       => req_line,
            i_req_mask       => req_mask,
            i_req_data       => req_data,
            o_resp_valid     => open,
            o_resp_any       => open,
            o_resp_first     => open,
            o_fail           => shadow_fail,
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
            m_shadow_rready  => m_shadow_rready,
            o_xlat_misses    => o_xlat_misses,
            o_tag_misses     => o_tag_misses,
            o_walks          => o_walks,
            o_allocations    => o_allocations,
            o_mem_wait       => o_mem_wait
        );

    execute : entity work.backend_execute
        port map (
            aclk                => aclk,
            aresetn             => aresetn,
            i_reset_cmd         => i_reset_cmd,
            i_fetch_reset_done  => fetch_reset_done,
            i_shadow_reset_done => shadow_reset_done,
            i_shadow_flush_done => shadow_flush_done,
            o_cmd_done          => o_cmd_done,
            i_slot_valid        => slot_valid,
            i_slot_data         => slot_head,
            o_slot_pop          => slot_pop,
            o_fill              => fill,
            o_fill_n            => fill_n,
            i_filled            => filled,
            o_send_sel          => send_sel,
            i_send_value        => send_value,
            o_req_valid         => req_valid,
            o_req_write         => req_write,
            o_req_line          => req_line,
            o_req_mask          => req_mask,
            o_req_data          => req_data,
            i_shadow_fail       => shadow_fail,
            s_event_tready      => s_event_tready,
            m_reply_tdata       => m_reply_tdata,
            m_reply_tvalid      => m_reply_tvalid,
            o_status_code       => o_status_code,
            o_status_entry      => o_status_entry,
            o_status_word       => o_status_word,
            o_status_addr       => o_status_addr,
            o_blocks            => o_blocks,
            o_words             => o_words,
            o_syscalls          => o_syscalls,
            i_reg_sel           => i_reg_sel,
            o_reg_tags          => o_reg_tags,
            o_ckpt_valid        => o_ckpt_valid,
            o_ckpt_block        => o_ckpt_block,
            o_ckpt_x            => o_ckpt_x,
            o_ckpt_v            => o_ckpt_v,
            o_pop_valid         => o_pop_valid,
            o_pop_data          => o_pop_data,
            o_sread_valid       => o_sread_valid,
            o_sread_index       => o_sread_index,
            o_sread_value       => o_sread_value
        );

end architecture;
