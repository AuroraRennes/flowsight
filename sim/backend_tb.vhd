library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

use work.axi_mem_pkg.all;
use work.backend_pkg.all;

-- Back end testbench (VHDL-2008)
--
-- Runs the back end on the cases listed in CASES, with axi_mem as its memory.
-- For now it loads each case and checks its files against each other.
--
-- Files, <prefix>.<name>.hex:
--   bconfig      number of records, annotation words, syscall words, sends,
--                blocks, checkpoints and shadow pages
--   records      per-entry records (send count, word offset)
--   annot        annotation words, loaded at ANNOT_BASE
--   bitems       drain items for the blocks run
--   values       send values
--   syscalls     syscall records: a header, then each operation (op_words)
--   replies      expected replies, one per syscall
--   status       expected failure: code, entry, syscalls before it
--   regs         expected register tags: X, then each V
--   checkpoints  register tags at the block starts where they change
--   shadow       expected shadow pages: page number, then 64 lines of 64 bits
--
-- The shadow area starts at the first 1 MB boundary after the annotation
-- words and holds SHADOW_BYTES.
--
-- Generics:
--   CASES          list of case prefixes
--   SHADOW_BYTES   size of the shadow area
--   MEM_*          memory latency, jitter, ready gaps and seed (see axi_mem)
--   MAX_ENTRIES .. back end sizes (see backend)

entity backend_tb is
    generic (
        CASES          : string   := "backend_cases.txt";
        SHADOW_BYTES   : positive := 2 ** 28;
        MEM_LATENCY    : positive := 40;
        MEM_JITTER     : natural  := 0;
        MEM_READY_GAPS : boolean  := false;
        MEM_SEED       : positive := 1;
        MAX_ENTRIES    : positive := 2 ** 17;
        ANNOT_LINES    : positive := 1024;
        XLAT_ENTRIES   : positive := 256;
        TAG_LINES      : positive := 512
    );
end entity;

architecture Simulation of backend_tb is

    constant CLK_PERIOD : time := 4 ns;
    constant ANNOT_BASE : mem_addr_t := x"0040000000";
    constant MB         : natural := 2 ** 20;

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean := false;

    signal annot_bytes  : mem_addr_t := (others => '0');
    signal shadow_base  : mem_addr_t := (others => '0');
    signal shadow_limit : mem_addr_t := (others => '0');
    signal entries      : unsigned(31 downto 0) := (others => '0');

    signal record_we   : std_logic := '0';
    signal record_addr : unsigned(31 downto 0) := (others => '0');
    signal record_data : std_logic_vector(31 downto 0) := (others => '0');
    signal reset_cmd   : std_logic := '0';
    signal flush_cmd   : std_logic := '0';
    signal cmd_done    : std_logic;

    signal item_tdata   : std_logic_vector(127 downto 0) := (others => '0');
    signal item_tvalid  : std_logic := '0';
    signal item_tready  : std_logic;
    signal send_tdata   : std_logic_vector(63 downto 0) := (others => '0');
    signal send_tvalid  : std_logic := '0';
    signal send_tready  : std_logic;
    signal event_tdata  : std_logic_vector(63 downto 0) := (others => '0');
    signal event_tvalid : std_logic := '0';
    signal event_tready : std_logic;
    signal reply_tdata  : std_logic_vector(71 downto 0);
    signal reply_tvalid : std_logic;
    signal reply_tready : std_logic := '1';

    signal annot_araddr  : mem_addr_t;
    signal annot_arlen   : std_logic_vector(7 downto 0);
    signal annot_arsize  : std_logic_vector(2 downto 0);
    signal annot_arvalid : std_logic;
    signal annot_arready : std_logic;
    signal annot_rdata   : mem_line_t;
    signal annot_rresp   : std_logic_vector(1 downto 0);
    signal annot_rlast   : std_logic;
    signal annot_rvalid  : std_logic;
    signal annot_rready  : std_logic;

    signal shadow_awaddr  : mem_addr_t;
    signal shadow_awlen   : std_logic_vector(7 downto 0);
    signal shadow_awsize  : std_logic_vector(2 downto 0);
    signal shadow_awvalid : std_logic;
    signal shadow_awready : std_logic;
    signal shadow_wdata   : mem_line_t;
    signal shadow_wstrb   : std_logic_vector(63 downto 0);
    signal shadow_wlast   : std_logic;
    signal shadow_wvalid  : std_logic;
    signal shadow_wready  : std_logic;
    signal shadow_bresp   : std_logic_vector(1 downto 0);
    signal shadow_bvalid  : std_logic;
    signal shadow_bready  : std_logic;
    signal shadow_araddr  : mem_addr_t;
    signal shadow_arlen   : std_logic_vector(7 downto 0);
    signal shadow_arsize  : std_logic_vector(2 downto 0);
    signal shadow_arvalid : std_logic;
    signal shadow_arready : std_logic;
    signal shadow_rdata   : mem_line_t;
    signal shadow_rresp   : std_logic_vector(1 downto 0);
    signal shadow_rlast   : std_logic;
    signal shadow_rvalid  : std_logic;
    signal shadow_rready  : std_logic;

    signal annot_rejects, shadow_rejects : natural;

    signal status_code  : std_logic_vector(3 downto 0);
    signal status_entry : unsigned(31 downto 0);
    signal status_word  : unsigned(31 downto 0);
    signal status_addr  : unsigned(63 downto 0);
    signal blocks, words, syscalls, annot_misses, xlat_misses : unsigned(63 downto 0);
    signal tag_misses, walks, allocations, mem_wait           : unsigned(63 downto 0);

    signal reg_sel    : natural range 0 to REG_LINES - 1 := 0;
    signal reg_tags   : std_logic_vector(31 downto 0);
    signal ckpt_valid : std_logic;
    signal ckpt_block : unsigned(63 downto 0);
    signal ckpt_x     : std_logic_vector(X_REGS - 1 downto 0);
    signal ckpt_v     : std_logic_vector(V_REGS * V_BYTES - 1 downto 0);

    -- The next case's prefix, or null at the end of the list
    procedure next_case(file f : text; prefix : out line) is
        variable l : line;
    begin
        prefix := null;
        while not endfile(f) loop
            readline(f, l);
            for i in l'range loop
                if l(i) = '#' then
                    l := new string'(l(l'left to i - 1));
                    exit;
                end if;
            end loop;
            for i in l'range loop
                if l(i) /= ' ' and l(i) /= HT and l(i) /= CR then
                    prefix := new string'(l(i to l'right));
                    for j in prefix'range loop
                        if prefix(j) = ' ' or prefix(j) = HT or prefix(j) = CR then
                            prefix := new string'(prefix(prefix'left to j - 1));
                            exit;
                        end if;
                    end loop;
                    return;
                end if;
            end loop;
        end loop;
    end procedure;

    procedure read_word(file f : text; v : out std_logic_vector) is
        variable l : line;
    begin
        readline(f, l);
        hread(l, v);
    end procedure;

    impure function count_lines(path : string) return natural is
        file f     : text open read_mode is path;
        variable l : line;
        variable n : natural := 0;
    begin
        while not endfile(f) loop
            readline(f, l);
            n := n + 1;
        end loop;
        return n;
    end function;

begin

    aclk <= not aclk after CLK_PERIOD / 2 when not done;

    dut : entity work.backend
        generic map (
            MAX_ENTRIES  => MAX_ENTRIES,
            ANNOT_LINES  => ANNOT_LINES,
            XLAT_ENTRIES => XLAT_ENTRIES,
            TAG_LINES    => TAG_LINES,
            CHECKPOINTS  => true
        )
        port map (
            aclk             => aclk,
            aresetn          => aresetn,
            i_annot_base     => ANNOT_BASE,
            i_shadow_base    => shadow_base,
            i_shadow_limit   => shadow_limit,
            i_entries        => entries,
            i_record_we      => record_we,
            i_record_addr    => record_addr,
            i_record_data    => record_data,
            i_reset_cmd      => reset_cmd,
            i_flush_cmd      => flush_cmd,
            o_cmd_done       => cmd_done,
            s_item_tdata     => item_tdata,
            s_item_tvalid    => item_tvalid,
            s_item_tready    => item_tready,
            s_send_tdata     => send_tdata,
            s_send_tvalid    => send_tvalid,
            s_send_tready    => send_tready,
            s_event_tdata    => event_tdata,
            s_event_tvalid   => event_tvalid,
            s_event_tready   => event_tready,
            m_reply_tdata    => reply_tdata,
            m_reply_tvalid   => reply_tvalid,
            m_reply_tready   => reply_tready,
            m_annot_araddr   => annot_araddr,
            m_annot_arlen    => annot_arlen,
            m_annot_arsize   => annot_arsize,
            m_annot_arvalid  => annot_arvalid,
            m_annot_arready  => annot_arready,
            m_annot_rdata    => annot_rdata,
            m_annot_rresp    => annot_rresp,
            m_annot_rlast    => annot_rlast,
            m_annot_rvalid   => annot_rvalid,
            m_annot_rready   => annot_rready,
            m_shadow_awaddr  => shadow_awaddr,
            m_shadow_awlen   => shadow_awlen,
            m_shadow_awsize  => shadow_awsize,
            m_shadow_awvalid => shadow_awvalid,
            m_shadow_awready => shadow_awready,
            m_shadow_wdata   => shadow_wdata,
            m_shadow_wstrb   => shadow_wstrb,
            m_shadow_wlast   => shadow_wlast,
            m_shadow_wvalid  => shadow_wvalid,
            m_shadow_wready  => shadow_wready,
            m_shadow_bresp   => shadow_bresp,
            m_shadow_bvalid  => shadow_bvalid,
            m_shadow_bready  => shadow_bready,
            m_shadow_araddr  => shadow_araddr,
            m_shadow_arlen   => shadow_arlen,
            m_shadow_arsize  => shadow_arsize,
            m_shadow_arvalid => shadow_arvalid,
            m_shadow_arready => shadow_arready,
            m_shadow_rdata   => shadow_rdata,
            m_shadow_rresp   => shadow_rresp,
            m_shadow_rlast   => shadow_rlast,
            m_shadow_rvalid  => shadow_rvalid,
            m_shadow_rready  => shadow_rready,
            o_status_code    => status_code,
            o_status_entry   => status_entry,
            o_status_word    => status_word,
            o_status_addr    => status_addr,
            o_blocks         => blocks,
            o_words          => words,
            o_syscalls       => syscalls,
            o_annot_misses   => annot_misses,
            o_xlat_misses    => xlat_misses,
            o_tag_misses     => tag_misses,
            o_walks          => walks,
            o_allocations    => allocations,
            o_mem_wait       => mem_wait,
            i_reg_sel        => reg_sel,
            o_reg_tags       => reg_tags,
            o_ckpt_valid     => ckpt_valid,
            o_ckpt_block     => ckpt_block,
            o_ckpt_x         => ckpt_x,
            o_ckpt_v         => ckpt_v
        );

    memory : entity work.axi_mem
        generic map (
            ANNOT_LATENCY     => MEM_LATENCY,
            ANNOT_JITTER      => MEM_JITTER,
            ANNOT_READY_GAPS  => MEM_READY_GAPS,
            SHADOW_LATENCY    => MEM_LATENCY,
            SHADOW_JITTER     => MEM_JITTER,
            SHADOW_READY_GAPS => MEM_READY_GAPS,
            SEED              => MEM_SEED
        )
        port map (
            aclk             => aclk,
            i_annot_base     => ANNOT_BASE,
            i_annot_bytes    => annot_bytes,
            o_annot_rejects  => annot_rejects,
            s_annot_araddr   => annot_araddr,
            s_annot_arlen    => annot_arlen,
            s_annot_arsize   => annot_arsize,
            s_annot_arvalid  => annot_arvalid,
            s_annot_arready  => annot_arready,
            s_annot_rdata    => annot_rdata,
            s_annot_rresp    => annot_rresp,
            s_annot_rlast    => annot_rlast,
            s_annot_rvalid   => annot_rvalid,
            s_annot_rready   => annot_rready,
            i_shadow_base    => shadow_base,
            i_shadow_bytes   => to_unsigned(SHADOW_BYTES, 40),
            o_shadow_rejects => shadow_rejects,
            s_shadow_awaddr  => shadow_awaddr,
            s_shadow_awlen   => shadow_awlen,
            s_shadow_awsize  => shadow_awsize,
            s_shadow_awvalid => shadow_awvalid,
            s_shadow_awready => shadow_awready,
            s_shadow_wdata   => shadow_wdata,
            s_shadow_wstrb   => shadow_wstrb,
            s_shadow_wlast   => shadow_wlast,
            s_shadow_wvalid  => shadow_wvalid,
            s_shadow_wready  => shadow_wready,
            s_shadow_bresp   => shadow_bresp,
            s_shadow_bvalid  => shadow_bvalid,
            s_shadow_bready  => shadow_bready,
            s_shadow_araddr  => shadow_araddr,
            s_shadow_arlen   => shadow_arlen,
            s_shadow_arsize  => shadow_arsize,
            s_shadow_arvalid => shadow_arvalid,
            s_shadow_arready => shadow_arready,
            s_shadow_rdata   => shadow_rdata,
            s_shadow_rresp   => shadow_rresp,
            s_shadow_rlast   => shadow_rlast,
            s_shadow_rvalid  => shadow_rvalid,
            s_shadow_rready  => shadow_rready
        );

    stimulus : process
        file cases_file : text;
        file f          : text;
        variable prefix : line;
        variable errors : natural := 0;
        variable w32    : std_logic_vector(31 downto 0);
        variable w64    : std_logic_vector(63 downto 0);
        variable w128   : std_logic_vector(127 downto 0);
        variable n, k   : natural;
        variable last   : integer;
        -- bconfig
        variable nrecords, nannot, nsyscall_words, nsends : natural;
        variable nblocks, ncheckpoints, npages            : natural;
        variable nsyscalls : natural;
        variable base      : mem_addr_t;

        procedure fail(message : string) is
        begin
            report "backend_tb: " & prefix.all & ": " & message severity error;
            errors := errors + 1;
        end procedure;

        procedure check_lines(name : string; expected : natural) is
            constant GOT : natural := count_lines(prefix.all & "." & name & ".hex");
        begin
            if GOT /= expected then
                fail(name & " has " & integer'image(GOT) & " lines, not "
                     & integer'image(expected));
            end if;
        end procedure;

        procedure read_count(file f : text; v : out natural) is
            variable w : std_logic_vector(31 downto 0);
        begin
            read_word(f, w);
            v := to_integer(unsigned(w));
        end procedure;
    begin
        file_open(cases_file, CASES, read_mode);
        loop
            next_case(cases_file, prefix);
            exit when prefix = null;

            file_open(f, prefix.all & ".bconfig.hex", read_mode);
            read_count(f, nrecords);
            read_count(f, nannot);
            read_count(f, nsyscall_words);
            read_count(f, nsends);
            read_count(f, nblocks);
            read_count(f, ncheckpoints);
            read_count(f, npages);
            file_close(f);
            assert nrecords <= MAX_ENTRIES
                report "backend_tb: " & prefix.all & ": more entries than MAX_ENTRIES"
                severity failure;

            -- Configuration, records and memory, under reset
            aresetn <= '0';
            axi_mem_store.clear;
            axi_mem_load(prefix.all & ".annot.hex", ANNOT_BASE, n);
            if n /= nannot then
                fail("annot has " & integer'image(n) & " words, not " & integer'image(nannot));
            end if;
            annot_bytes <= to_unsigned((4 * n + 63) / 64 * 64, 40);
            base := ANNOT_BASE + to_unsigned((4 * n + MB - 1) / MB * MB, 40);
            shadow_base  <= base;
            shadow_limit <= base + to_unsigned(SHADOW_BYTES, 40);
            entries      <= to_unsigned(nrecords, 32);

            file_open(f, prefix.all & ".records.hex", read_mode);
            n := 0;
            record_we <= '1';
            while not endfile(f) loop
                read_word(f, w32);
                record_addr <= to_unsigned(n, 32);
                record_data <= w32;
                wait until rising_edge(aclk);
                n := n + 1;
            end loop;
            record_we <= '0';
            file_close(f);
            if n /= nrecords then
                fail("records has " & integer'image(n) & " lines, not " & integer'image(nrecords));
            end if;

            -- The items cover the blocks run
            file_open(f, prefix.all & ".bitems.hex", read_mode);
            n := 0;
            while not endfile(f) loop
                read_word(f, w128);
                k := to_integer(unsigned(w128(127 downto 96)))      -- first entry run
                     + to_integer(unsigned(w128(31 downto 0)));
                last := to_integer(unsigned(w128(95 downto 64)));
                if last >= nrecords then
                    fail("an item ends at entry " & integer'image(last) & ", past the records");
                end if;
                n := n + maximum(last - k + 1, 0);
            end loop;
            file_close(f);
            if n /= nblocks then
                fail("the items cover " & integer'image(n) & " blocks, not "
                     & integer'image(nblocks));
            end if;

            -- The syscall records parse to their word count, with one reply each
            file_open(f, prefix.all & ".syscalls.hex", read_mode);
            n := 0;
            nsyscalls := 0;
            while not endfile(f) loop
                read_word(f, w64);
                k := to_integer(unsigned(w64(31 downto 16)));   -- operations
                n := n + 1;
                for op in 1 to k loop
                    exit when endfile(f);
                    read_word(f, w64);
                    n := n + 1;
                    for i in 1 to op_words(to_integer(unsigned(w64(7 downto 0)))) loop
                        exit when endfile(f);
                        read_word(f, w64);
                        n := n + 1;
                    end loop;
                end loop;
                nsyscalls := nsyscalls + 1;
            end loop;
            file_close(f);
            if n /= nsyscall_words then
                fail("syscalls has " & integer'image(n) & " words, not "
                     & integer'image(nsyscall_words));
            end if;
            check_lines("replies", nsyscalls);

            -- Checkpoints in block order, inside the run
            file_open(f, prefix.all & ".checkpoints.hex", read_mode);
            n := 0;
            last := -1;
            while not endfile(f) loop
                read_word(f, w32);
                k := to_integer(unsigned(w32));
                if k <= last or k >= nblocks then
                    fail("checkpoint " & integer'image(n) & " at block " & integer'image(k));
                end if;
                last := k;
                for i in 1 to REG_LINES loop
                    exit when endfile(f);
                    read_word(f, w32);
                end loop;
                n := n + 1;
            end loop;
            file_close(f);
            if n /= ncheckpoints then
                fail("checkpoints has " & integer'image(n) & " checkpoints, not "
                     & integer'image(ncheckpoints));
            end if;

            check_lines("values", nsends);
            check_lines("status", 3);
            check_lines("regs", REG_LINES);
            check_lines("shadow", 65 * npages);

            for i in 1 to 4 loop
                wait until rising_edge(aclk);
            end loop;
            aresetn <= '1';
            wait until rising_edge(aclk);

            report "backend_tb: " & prefix.all & ": " & integer'image(nrecords) & " entries, "
                & integer'image(nannot) & " annotation words, "
                & integer'image(nblocks) & " blocks, "
                & integer'image(nsends) & " sends, " & integer'image(nsyscalls) & " syscalls, "
                & integer'image(ncheckpoints) & " checkpoints, " & integer'image(npages)
                & " shadow pages";
        end loop;
        file_close(cases_file);

        wait until rising_edge(aclk);
        if errors = 0 then
            report "backend_tb: PASSED";
        else
            report "backend_tb: FAILED, " & integer'image(errors) & " errors" severity failure;
        end if;
        done <= true;
        std.env.finish;
    end process;

end architecture;
