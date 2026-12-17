library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end
--
-- Runs each block's annotation words on the tags of the registers and of
-- memory, from the drain's items, the sends and the syscall records.
--
-- Fetch (backend_fetch) pushes each block's header and words into the word
-- queue; execute pops them. The send unit (backend_sends) takes SP and FP, then
-- each block's sends when execute pops its header. For now execute only waits
-- for the sends and reads them back, counts the blocks and the words, and
-- latches the first failure.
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
        i_annot_base   : in unsigned(39 downto 0);
        i_annot_words  : in unsigned(25 downto 0);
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
        o_sp           : out std_logic_vector(63 downto 0);
        o_fp           : out std_logic_vector(63 downto 0);
        o_blocks       : out unsigned(63 downto 0);  -- blocks finished
        o_words        : out unsigned(63 downto 0);
        o_syscalls     : out unsigned(63 downto 0);
        o_annot_misses : out unsigned(63 downto 0);
        o_xlat_misses  : out unsigned(63 downto 0);
        o_tag_misses   : out unsigned(63 downto 0);
        o_walks        : out unsigned(63 downto 0);
        o_allocations  : out unsigned(63 downto 0);
        o_mem_wait     : out unsigned(63 downto 0);  -- cycles waiting for memory
        o_sends        : out unsigned(63 downto 0);  -- SP and FP included
        o_send_wait    : out unsigned(63 downto 0);  -- cycles waiting for a block's sends

        -- Debug
        i_reg_sel     : in  natural range 0 to REG_LINES - 1;
        o_reg_tags    : out std_logic_vector(31 downto 0);
        o_ckpt_valid  : out std_logic;
        o_ckpt_block  : out unsigned(63 downto 0);
        o_ckpt_x      : out std_logic_vector(X_REGS - 1 downto 0);
        o_ckpt_v      : out std_logic_vector(V_REGS * V_BYTES - 1 downto 0);
        o_pop_valid   : out std_logic;
        o_pop_data    : out std_logic_vector(SLOT_BITS - 1 downto 0);
        o_sread_valid : out std_logic;
        o_sread_index : out unsigned(4 downto 0);
        o_sread_value : out std_logic_vector(63 downto 0)
    );
end entity;

architecture rtl of backend is

    signal reset_done  : std_logic;
    signal flush_done  : std_logic;

    -- Word queue
    signal slot_push   : std_logic;
    signal slot_data   : std_logic_vector(SLOT_BITS - 1 downto 0);
    signal slot_full   : std_logic;
    signal pop_valid   : std_logic;
    signal pop_data    : std_logic_vector(SLOT_BITS - 1 downto 0);
    signal pop         : std_logic;
    signal pop_kind    : std_logic_vector(1 downto 0);

    -- Sends
    signal fill        : std_logic;
    signal filled      : std_logic;
    signal send_value  : std_logic_vector(63 downto 0);

    -- Execute: pops slots (E_SLOT), after a header waits for its sends (E_FILL) and reads
    -- them back, the last first (E_READ)
    type exec_t is (E_SLOT, E_FILL, E_READ);
    signal estate      : exec_t;
    signal nsends      : unsigned(5 downto 0);          -- the block's sends
    signal sread       : unsigned(4 downto 0);          -- the send read
    signal left        : unsigned(25 downto 0);         -- words left in the block
    signal blocks      : unsigned(63 downto 0);
    signal words       : unsigned(63 downto 0);
    signal fail_code   : std_logic_vector(3 downto 0);
    signal fail_entry  : unsigned(31 downto 0);

begin

    -- Fetch and the word queue
    fetch : entity work.backend_fetch
        generic map (
            MAX_ENTRIES => MAX_ENTRIES,
            ANNOT_LINES => ANNOT_LINES
        )
        port map (
            aclk            => aclk,
            aresetn         => aresetn,
            i_annot_base    => std_logic_vector(i_annot_base),
            i_annot_words   => std_logic_vector(i_annot_words),
            i_entries       => std_logic_vector(i_entries),
            i_record_we     => i_record_we,
            i_record_addr   => std_logic_vector(i_record_addr),
            i_record_data   => i_record_data,
            i_reset_cmd     => i_reset_cmd,
            o_reset_done    => reset_done,
            s_item_tdata    => s_item_tdata,
            s_item_tvalid   => s_item_tvalid,
            s_item_tready   => s_item_tready,
            unsigned(m_annot_araddr) => m_annot_araddr,
            m_annot_arvalid => m_annot_arvalid,
            m_annot_arready => m_annot_arready,
            m_annot_rdata   => m_annot_rdata,
            m_annot_rresp   => m_annot_rresp,
            m_annot_rvalid  => m_annot_rvalid,
            m_annot_rready  => m_annot_rready,
            o_slot_push     => slot_push,
            o_slot_data     => slot_data,
            i_slot_full     => slot_full,
            unsigned(o_annot_misses) => o_annot_misses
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
            o_valid => pop_valid,
            o_data  => pop_data,
            i_pop   => pop
        );

    m_annot_arlen  <= (others => '0');
    m_annot_arsize <= "110";

    sends : entity work.backend_sends
        port map (
            aclk          => aclk,
            aresetn       => aresetn,
            s_send_tdata  => s_send_tdata,
            s_send_tvalid => s_send_tvalid,
            s_send_tready => s_send_tready,
            i_reset_cmd   => i_reset_cmd,
            i_fill        => fill,
            i_fill_n      => pop_data(31 downto 26),
            o_filled      => filled,
            i_send_sel    => std_logic_vector(sread),
            o_send_value  => send_value,
            o_sp          => o_sp,
            o_fp          => o_fp,
            unsigned(o_sends) => o_sends,
            unsigned(o_send_wait) => o_send_wait
        );

    -- Execute, a placeholder: takes a slot each cycle, and after a header its sends
    pop           <= pop_valid when estate = E_SLOT else '0';
    pop_kind      <= pop_data(65 downto 64);
    fill          <= '1' when pop = '1' and pop_kind = SLOT_HEADER else '0';
    o_pop_valid   <= pop;
    o_pop_data    <= pop_data;
    o_sread_valid <= '1' when estate = E_READ else '0';
    o_sread_index <= sread;
    o_sread_value <= send_value;

    execute : process(aclk)
        -- The header's sends are read: the block ends here if it has no words
        procedure end_sends is
        begin
            estate <= E_SLOT;
            if left = 0 then
                blocks <= blocks + 1;
            end if;
        end procedure;
    begin
        if rising_edge(aclk) then
            case estate is
                when E_SLOT =>
                    if pop = '1' then
                        case pop_kind is
                            when SLOT_HEADER =>
                                left   <= unsigned(pop_data(25 downto 0));
                                nsends <= unsigned(pop_data(31 downto 26));
                                estate <= E_FILL;
                            when SLOT_WORD =>
                                left  <= left - 1;
                                words <= words + 1;
                                if left = 1 then
                                    blocks <= blocks + 1;
                                end if;
                            when others =>
                                if fail_code = FAIL_NONE then
                                    fail_code  <= pop_data(3 downto 0);
                                    fail_entry <= unsigned(pop_data(63 downto 32));
                                end if;
                        end case;
                    end if;

                when E_FILL =>
                    if filled = '1' then
                        if nsends = 0 then
                            end_sends;
                        else
                            sread  <= resize(nsends - 1, 5);
                            estate <= E_READ;
                        end if;
                    end if;

                when E_READ =>
                    if sread = 0 then
                        end_sends;
                    else
                        sread <= sread - 1;
                    end if;
            end case;
            flush_done <= i_flush_cmd;
            if aresetn = '0' or i_reset_cmd = '1' then
                estate <= E_SLOT;
            end if;
            if aresetn = '0' then
                sread      <= (others => '0');
                left       <= (others => '0');
                blocks     <= (others => '0');
                words      <= (others => '0');
                fail_code  <= FAIL_NONE;
                fail_entry <= (others => '0');
                flush_done <= '0';
            end if;
        end if;
    end process;

    o_cmd_done <= reset_done or flush_done;

    s_event_tready <= '0';
    m_reply_tdata  <= (others => '0');
    m_reply_tvalid <= '0';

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

    o_status_code  <= fail_code;
    o_status_entry <= fail_entry;
    o_status_word  <= (others => '0');
    o_status_addr  <= (others => '0');
    o_blocks       <= blocks;
    o_words        <= words;
    o_syscalls     <= (others => '0');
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
