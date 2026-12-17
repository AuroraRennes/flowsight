library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;

use work.axi_mem_pkg.all;
use work.backend_pkg.all;

-- Back end testbench (VHDL-2008)
--
-- Runs the back end on the cases listed in CASES, with axi_mem as its memory.
-- Loads each case, checks its files against each other, then feeds the items
-- and the sends and compares every slot execute takes with the stream built
-- from the items, the records and the annotation words, until the last block or
-- a failure, and the annotation misses with a model of the cache. Execute reads
-- each block's sends back, the last first: each is compared with the values,
-- and SP and FP with the first two.
--
-- Files, <prefix>.<name>.hex:
--   bconfig      number of records, annotation words, syscall words, sends,
--                blocks, checkpoints and shadow pages
--   records      per-entry records (send count, word offset)
--   annot        annotation words, loaded at ANNOT_BASE
--   bitems       drain items for the blocks run
--   values       send values: SP, FP, then each block's sends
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
-- CORRUPT alters each case after loading: "entry" extends the middle item past
-- the last entry, "record" moves the record after the middle block's (or its
-- own, on the last entry) past the words, "sends" gives the middle block one send
-- more than MAX_SENDS,
-- "bus" cuts the annotation area at the line boundary at or after the middle
-- word (axi_mem answers SLVERR past it). The stream then ends with the
-- failure it gives.
--
-- Generics:
--   CASES          list of case prefixes
--   CORRUPT        none, entry, record, sends or bus
--   SEND_GAPS      leave random cycles without a send offered (seeded by MEM_SEED),
--                  and none until 200 cycles after the first slot is taken
--   STUCK_CYCLES   cycles without a slot before the case is given up
--   SHADOW_BYTES   size of the shadow area
--   MEM_*          memory latency, jitter, ready gaps and seed (see axi_mem)
--   MAX_ENTRIES .. back end sizes (see backend)

entity backend_tb is
    generic (
        CASES          : string   := "backend_cases.txt";
        CORRUPT        : string   := "none";
        SEND_GAPS      : boolean  := false;
        STUCK_CYCLES   : positive := 100_000;
        SHADOW_BYTES   : positive := 2 ** 28;
        MEM_LATENCY    : positive := 40;
        MEM_JITTER     : natural  := 0;
        MEM_READY_GAPS : boolean  := false;
        MEM_SEED       : positive := 1;
        MAX_ENTRIES    : positive := 2 ** 17;
        ANNOT_LINES    : positive := 1024;
        XLAT_ENTRIES   : positive := 256;
        TAG_LINES      : positive := 512;
        WORD_QUEUE     : positive := 512
    );
end entity;

architecture Simulation of backend_tb is

    constant CLK_PERIOD  : time := 4 ns;
    constant ANNOT_BASE  : mem_addr_t := x"0040000000";
    constant MB          : natural := 2 ** 20;
    constant START_DELAY : natural := 200;   -- with SEND_GAPS, cycles from the first slot to SP

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean := false;

    signal annot_bytes  : mem_addr_t := (others => '0');
    signal annot_words  : unsigned(25 downto 0) := (others => '0');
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

    signal reg_sel     : natural range 0 to REG_LINES - 1 := 0;
    signal reg_tags    : std_logic_vector(31 downto 0);
    signal ckpt_valid  : std_logic;
    signal ckpt_block  : unsigned(63 downto 0);
    signal ckpt_x      : std_logic_vector(X_REGS - 1 downto 0);
    signal ckpt_v      : std_logic_vector(V_REGS * V_BYTES - 1 downto 0);
    signal pop_valid   : std_logic;
    signal pop_data    : std_logic_vector(SLOT_BITS - 1 downto 0);
    signal sp, fp      : std_logic_vector(63 downto 0);
    signal sends       : unsigned(63 downto 0);
    signal send_wait   : unsigned(63 downto 0);
    signal sread_valid : std_logic;
    signal sread_index : unsigned(4 downto 0);
    signal sread_value : std_logic_vector(63 downto 0);

    -- The case's tables, indexed through .all (xsim 2024.2 crashes on a slice of an element
    -- of an implicitly dereferenced array)
    type word_array is array (natural range <>) of std_logic_vector(31 downto 0);
    type word_ptr is access word_array;
    type item_array is array (natural range <>) of std_logic_vector(127 downto 0);
    type item_ptr is access item_array;
    type slot_array is array (natural range <>) of std_logic_vector(SLOT_BITS - 1 downto 0);
    type slot_ptr is access slot_array;
    type value_array is array (natural range <>) of std_logic_vector(63 downto 0);
    type value_ptr is access value_array;
    type sread_array is array (natural range <>) of std_logic_vector(68 downto 0);  -- index, value
    type sread_ptr is access sread_array;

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
            WORD_QUEUE   => WORD_QUEUE,
            CHECKPOINTS  => true
        )
        port map (
            aclk                      => aclk,
            aresetn                   => aresetn,
            i_annot_base              => std_logic_vector(ANNOT_BASE),
            i_annot_words             => std_logic_vector(annot_words),
            i_shadow_base             => std_logic_vector(shadow_base),
            i_shadow_limit            => std_logic_vector(shadow_limit),
            i_entries                 => std_logic_vector(entries),
            i_record_we               => record_we,
            i_record_addr             => std_logic_vector(record_addr),
            i_record_data             => record_data,
            i_reset_cmd               => reset_cmd,
            i_flush_cmd               => flush_cmd,
            o_cmd_done                => cmd_done,
            s_item_tdata              => item_tdata,
            s_item_tvalid             => item_tvalid,
            s_item_tready             => item_tready,
            s_send_tdata              => send_tdata,
            s_send_tvalid             => send_tvalid,
            s_send_tready             => send_tready,
            s_event_tdata             => event_tdata,
            s_event_tvalid            => event_tvalid,
            s_event_tready            => event_tready,
            m_reply_tdata             => reply_tdata,
            m_reply_tvalid            => reply_tvalid,
            m_reply_tready            => reply_tready,
            unsigned(m_annot_araddr)  => annot_araddr,
            m_annot_arlen             => annot_arlen,
            m_annot_arsize            => annot_arsize,
            m_annot_arvalid           => annot_arvalid,
            m_annot_arready           => annot_arready,
            m_annot_rdata             => annot_rdata,
            m_annot_rresp             => annot_rresp,
            m_annot_rlast             => annot_rlast,
            m_annot_rvalid            => annot_rvalid,
            m_annot_rready            => annot_rready,
            unsigned(m_shadow_awaddr) => shadow_awaddr,
            m_shadow_awlen            => shadow_awlen,
            m_shadow_awsize           => shadow_awsize,
            m_shadow_awvalid          => shadow_awvalid,
            m_shadow_awready          => shadow_awready,
            m_shadow_wdata            => shadow_wdata,
            m_shadow_wstrb            => shadow_wstrb,
            m_shadow_wlast            => shadow_wlast,
            m_shadow_wvalid           => shadow_wvalid,
            m_shadow_wready           => shadow_wready,
            m_shadow_bresp            => shadow_bresp,
            m_shadow_bvalid           => shadow_bvalid,
            m_shadow_bready           => shadow_bready,
            unsigned(m_shadow_araddr) => shadow_araddr,
            m_shadow_arlen            => shadow_arlen,
            m_shadow_arsize           => shadow_arsize,
            m_shadow_arvalid          => shadow_arvalid,
            m_shadow_arready          => shadow_arready,
            m_shadow_rdata            => shadow_rdata,
            m_shadow_rresp            => shadow_rresp,
            m_shadow_rlast            => shadow_rlast,
            m_shadow_rvalid           => shadow_rvalid,
            m_shadow_rready           => shadow_rready,
            o_status_code             => status_code,
            unsigned(o_status_entry)  => status_entry,
            unsigned(o_status_word)   => status_word,
            unsigned(o_status_addr)   => status_addr,
            o_sp                      => sp,
            o_fp                      => fp,
            unsigned(o_blocks)        => blocks,
            unsigned(o_words)         => words,
            unsigned(o_syscalls)      => syscalls,
            unsigned(o_annot_misses)  => annot_misses,
            unsigned(o_xlat_misses)   => xlat_misses,
            unsigned(o_tag_misses)    => tag_misses,
            unsigned(o_walks)         => walks,
            unsigned(o_allocations)   => allocations,
            unsigned(o_mem_wait)      => mem_wait,
            unsigned(o_sends)         => sends,
            unsigned(o_send_wait)     => send_wait,
            i_reg_sel                 => std_logic_vector(to_unsigned(reg_sel, 6)),
            o_reg_tags                => reg_tags,
            o_ckpt_valid              => ckpt_valid,
            unsigned(o_ckpt_block)    => ckpt_block,
            o_ckpt_x                  => ckpt_x,
            o_ckpt_v                  => ckpt_v,
            o_pop_valid               => pop_valid,
            o_pop_data                => pop_data,
            o_sread_valid             => sread_valid,
            unsigned(o_sread_index)   => sread_index,
            o_sread_value             => sread_value
        );

    memory : entity work.axi_mem
        generic map (
            ANNOT_LATENCY     => MEM_LATENCY,
            ANNOT_JITTER      => MEM_JITTER,
            ANNOT_READY_GAPS  => MEM_READY_GAPS,
            SHADOW_LATENCY    => MEM_LATENCY,
            SHADOW_JITTER     => MEM_JITTER,
            SHADOW_READY_GAPS => MEM_READY_GAPS,
            SEED              => MEM_SEED,
            FATAL             => CORRUPT /= "bus"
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
        -- The case's tables and the expected stream
        variable records : word_ptr;
        variable annot   : word_ptr;
        variable items   : item_ptr;
        variable nitems  : natural;
        variable slots   : slot_ptr;
        variable nslots  : natural;
        variable values  : value_ptr;
        variable sreads  : sread_ptr;            -- the sends execute should read back
        variable nsreads : natural;
        variable xsends  : natural;              -- sends of the headers in the stream
        variable xblocks, xwords : natural;      -- blocks and words the stream finishes
        variable xcode   : std_logic_vector(3 downto 0);
        variable xmisses : natural;              -- annotation lines read
        variable xentry  : natural;
        variable mid_entry, mid_word : integer;
        variable max_word : integer;             -- the highest word offset in the stream
        variable half    : natural;              -- half the words, from the pass before
        variable stream_done : boolean;          -- the stream ended on a failure
        type cache_t is array (0 to ANNOT_LINES - 1) of integer;
        variable cache : cache_t;                -- the line each cache line holds, or -1
        variable cut     : integer;              -- first annotation line answering SLVERR, or -1
        -- The run
        variable taken, popped, idle, cycles, mismatches : natural;
        variable fed, nread, smismatches : natural;
        variable send_cycle   : natural;      -- cycles sends were offered in
        variable first_pop    : integer;      -- the one the first slot was taken in, or -1
        variable seed1, seed2 : positive;
        variable r            : real;
        variable stop_kind : string(1 to 7);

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

        procedure check_count(name : string; got : unsigned; expected : natural) is
        begin
            if got /= expected then
                fail(name & " is " & integer'image(to_integer(got)) & ", not "
                     & integer'image(expected));
            end if;
        end procedure;

        procedure read_count(file f : text; v : out natural) is
            variable w : std_logic_vector(31 downto 0);
        begin
            read_word(f, w);
            v := to_integer(unsigned(w));
        end procedure;

        procedure emit(slot : std_logic_vector(SLOT_BITS - 1 downto 0)) is
        begin
            if slots /= null then
                slots.all(nslots) := slot;
            end if;
            nslots := nslots + 1;
        end procedure;

        procedure emit_sread(i : natural) is
        begin
            if sreads /= null and 2 + xsends + i < nsends then
                sreads.all(nsreads) := std_logic_vector(to_unsigned(i, 5))
                                       & values.all(2 + xsends + i);
            end if;
            nsreads := nsreads + 1;
        end procedure;

        procedure failure(code : std_logic_vector(3 downto 0); entry : natural) is
        begin
            emit(SLOT_FAILURE & std_logic_vector(to_unsigned(entry, 32)) & x"0000000" & code);
            xcode       := code;
            xentry      := entry;
            stream_done := true;
        end procedure;

        -- The slots fetch should give, as backend_fetch walks: counts them, and writes them
        -- when slots is allocated. Also gives the middle block's entry and the middle word's
        -- offset, which CORRUPT picks.
        procedure build_stream is
            variable j, first, last_e, start, stop : natural;
            variable nsend                         : natural;
            variable nh, nw                        : natural;
        begin
            stream_done := false;
            cache := (others => -1);
            xmisses := 0;
            max_word := -1;
            nslots := 0;
            nsreads := 0;
            xsends := 0;
            xblocks := 0;
            xwords := 0;
            xcode := FAIL_NONE;
            xentry := 0;
            nh := 0;
            nw := 0;
            for i in 0 to nitems - 1 loop
                first  := to_integer(unsigned(items.all(i)(127 downto 96)))
                          + to_integer(unsigned(items.all(i)(0 downto 0)));
                last_e := to_integer(unsigned(items.all(i)(95 downto 64)));
                j := first;
                while j <= last_e and not stream_done loop
                    if j >= nrecords then
                        failure(FAIL_UNKNOWN, j);
                        exit;
                    end if;
                    start := to_integer(unsigned(records.all(j)(25 downto 0)));
                    if j + 1 >= nrecords then
                        stop := nannot;
                    else
                        stop := to_integer(unsigned(records.all(j + 1)(25 downto 0)));
                    end if;
                    if stop < start or stop > nannot
                       or to_integer(unsigned(records.all(j)(31 downto 26))) > MAX_SENDS then
                        failure(FAIL_RECORD, j);
                        exit;
                    end if;
                    emit(SLOT_HEADER & std_logic_vector(to_unsigned(j, 32))
                         & records.all(j)(31 downto 26)
                         & std_logic_vector(to_unsigned(stop - start, 26)));
                    nsend := to_integer(unsigned(records.all(j)(31 downto 26)));
                    for i in nsend - 1 downto 0 loop
                        emit_sread(i);
                    end loop;
                    xsends := xsends + nsend;
                    if nh = nblocks / 2 then
                        mid_entry := j;
                    end if;
                    nh := nh + 1;
                    for w in start to stop - 1 loop
                        if cache(w / 16 mod ANNOT_LINES) /= w / 16 then
                            if cut >= 0 and w / 16 >= cut then
                                failure(FAIL_BUS, j);
                                exit;
                            end if;
                            cache(w / 16 mod ANNOT_LINES) := w / 16;
                            xmisses := xmisses + 1;
                        end if;
                        emit(SLOT_WORD & x"00000000" & annot.all(w));
                        if nw = half then
                            mid_word := w;
                        end if;
                        max_word := maximum(max_word, w);
                        nw := nw + 1;
                        xwords := xwords + 1;
                    end loop;
                    exit when stream_done;
                    xblocks := xblocks + 1;
                    j := j + 1;
                end loop;
                exit when stream_done;
            end loop;
        end procedure;

        procedure build_slots is
        begin
            slots := null;
            sreads := null;
            build_stream;
            half := xwords / 2;
            slots := new slot_array(0 to maximum(nslots, 1) - 1);
            sreads := new sread_array(0 to maximum(nsreads, 1) - 1);
            build_stream;
        end procedure;

        procedure read_words(name : string; count : natural; p : inout word_ptr) is
            file f : text;
        begin
            p := new word_array(0 to maximum(count, 1) - 1);
            file_open(f, prefix.all & "." & name & ".hex", read_mode);
            for i in 0 to count - 1 loop
                exit when endfile(f);
                read_word(f, p.all(i));
            end loop;
            file_close(f);
        end procedure;

        -- Offers the next send, before a clock edge. A send offered stays until taken; a gap
        -- only comes before one. With SEND_GAPS, SP and FP come START_DELAY cycles after the
        -- first slot is taken, once the block's words are in the queue, so execute waits for
        -- them.
        procedure offer_send is
        begin
            send_cycle := send_cycle + 1;
            if popped > 0 and first_pop < 0 then
                first_pop := send_cycle;
            end if;
            if send_tvalid = '0' or send_tready = '1' then
                r := 0.0;
                if SEND_GAPS then
                    uniform(seed1, seed2, r);
                    if first_pop < 0 or send_cycle < first_pop + START_DELAY then
                        r := 1.0;
                    end if;
                end if;
                if fed < nsends and r < 0.6 then
                    send_tvalid <= '1';
                    send_tdata  <= values.all(fed);
                else
                    send_tvalid <= '0';
                end if;
            end if;
        end procedure;

        procedure free_case is
        begin
            deallocate(records);
            deallocate(annot);
            deallocate(items);
            deallocate(slots);
            deallocate(values);
            deallocate(sreads);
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

            -- Configuration and memory, under reset
            aresetn     <= '0';
            item_tvalid <= '0';
            send_tvalid <= '0';
            reset_cmd   <= '0';
            axi_mem_store.clear;
            axi_mem_load(prefix.all & ".annot.hex", ANNOT_BASE, n);
            if n /= nannot then
                fail("annot has " & integer'image(n) & " words, not " & integer'image(nannot));
            end if;
            annot_bytes  <= to_unsigned((4 * n + 63) / 64 * 64, 40);
            annot_words  <= to_unsigned(nannot, 26);
            base := ANNOT_BASE + to_unsigned((4 * n + MB - 1) / MB * MB, 40);
            shadow_base  <= base;
            shadow_limit <= base + to_unsigned(SHADOW_BYTES, 40);
            entries      <= to_unsigned(nrecords, 32);

            read_words("records", nrecords, records);
            read_words("annot", nannot, annot);
            check_lines("records", nrecords);
            values := new value_array(0 to maximum(nsends, 1) - 1);
            file_open(f, prefix.all & ".values.hex", read_mode);
            for i in 0 to nsends - 1 loop
                exit when endfile(f);
                read_word(f, values.all(i));
            end loop;
            file_close(f);

            -- The items cover the blocks run
            nitems := count_lines(prefix.all & ".bitems.hex");
            items := new item_array(0 to maximum(nitems, 1) - 1);
            file_open(f, prefix.all & ".bitems.hex", read_mode);
            n := 0;
            for i in 0 to nitems - 1 loop
                read_word(f, items.all(i));
                k := to_integer(unsigned(items.all(i)(127 downto 96)))      -- first entry run
                     + to_integer(unsigned(items.all(i)(0 downto 0)));
                last := to_integer(unsigned(items.all(i)(95 downto 64)));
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

            -- The expected stream, then the corruption and the stream it gives
            cut := -1;
            mid_entry := 0;
            mid_word := -1;
            build_slots;
            if nslots /= nblocks + xwords or xblocks /= nblocks or xcode /= FAIL_NONE then
                fail("the stream has " & integer'image(nslots) & " slots for "
                     & integer'image(xblocks) & " blocks");
            end if;
            if 2 + xsends /= nsends then
                fail("the blocks take " & integer'image(xsends) & " sends, not "
                     & integer'image(nsends) & " - 2 (SP and FP)");
            end if;
            if CORRUPT = "entry" then
                items.all(nitems / 2)(95 downto 64) := std_logic_vector(to_unsigned(nrecords, 32));
            elsif CORRUPT = "record" then
                k := minimum(mid_entry + 1, nrecords - 1);
                records.all(k)(25 downto 0) := std_logic_vector(to_unsigned(nannot + 1, 26));
            elsif CORRUPT = "sends" then
                records.all(mid_entry)(31 downto 26) :=
                    std_logic_vector(to_unsigned(MAX_SENDS + 1, 6));
            elsif CORRUPT = "bus" then
                assert mid_word >= 0
                    report "backend_tb: " & prefix.all & ": no word to cut at" severity failure;
                cut := (mid_word + 15) / 16;
                if cut > max_word / 16 then
                    cut := mid_word / 16;
                end if;
                annot_bytes <= to_unsigned(64 * cut, 40);
            else
                assert CORRUPT = "none"
                    report "backend_tb: unknown CORRUPT " & CORRUPT severity failure;
            end if;
            if CORRUPT /= "none" then
                deallocate(slots);
                deallocate(sreads);
                build_slots;
                if xcode = FAIL_NONE then
                    fail("CORRUPT=" & CORRUPT & " gives no failure");
                end if;
            end if;

            -- The records, still under reset
            for i in 0 to nrecords - 1 loop
                record_we   <= '1';
                record_addr <= to_unsigned(i, 32);
                record_data <= records.all(i);
                wait until rising_edge(aclk);
            end loop;
            record_we <= '0';

            for i in 1 to 4 loop
                wait until rising_edge(aclk);
            end loop;
            aresetn <= '1';
            wait until rising_edge(aclk);

            -- The reset command
            reset_cmd <= '1';
            wait until rising_edge(aclk);
            reset_cmd <= '0';
            n := 0;
            while cmd_done /= '1' and n < STUCK_CYCLES loop
                wait until rising_edge(aclk);
                n := n + 1;
            end loop;
            if cmd_done /= '1' then
                fail("the reset command never ends");
            end if;

            -- The run: items and sends fed, each slot taken and each send read compared, until
            -- the last block or a failure
            taken := 0;
            popped := 0;
            idle := 0;
            cycles := 0;
            mismatches := 0;
            fed := 0;
            send_cycle := 0;
            first_pop := -1;
            nread := 0;
            smismatches := 0;
            seed1 := MEM_SEED;
            seed2 := 13;
            stop_kind := "stuck  ";
            loop
                if taken < nitems then
                    item_tvalid <= '1';
                    item_tdata  <= items.all(taken);
                else
                    item_tvalid <= '0';
                end if;
                offer_send;
                wait until rising_edge(aclk);
                cycles := cycles + 1;
                if item_tvalid = '1' and item_tready = '1' then
                    taken := taken + 1;
                end if;
                if send_tvalid = '1' and send_tready = '1' then
                    fed := fed + 1;
                end if;
                if sread_valid = '1' then
                    idle := 0;
                    if nread >= nsreads then
                        fail("send read " & integer'image(nread) & " is past the stream: S"
                             & integer'image(to_integer(sread_index)));
                    elsif std_logic_vector(sread_index) & sread_value /= sreads.all(nread)
                        and smismatches < 5
                    then
                        fail("send read " & integer'image(nread) & " is S"
                             & integer'image(to_integer(sread_index)) & " = "
                             & to_hstring(sread_value) & ", not S"
                             & integer'image(to_integer(unsigned(sreads.all(nread)(68 downto 64))))
                             & " = " & to_hstring(sreads.all(nread)(63 downto 0)));
                        smismatches := smismatches + 1;
                    end if;
                    nread := nread + 1;
                end if;
                if pop_valid = '1' then
                    idle := 0;
                    if pop_data(65 downto 64) = SLOT_WORD and sends < 2 then
                        fail("slot " & integer'image(popped) & ", a word, before SP and FP");
                    end if;
                    if popped >= nslots then
                        fail("slot " & integer'image(popped) & " is past the stream: "
                             & to_hstring(pop_data));
                    elsif pop_data /= slots.all(popped) and mismatches < 5 then
                        fail("slot " & integer'image(popped) & " is " & to_hstring(pop_data)
                             & ", not " & to_hstring(slots.all(popped)));
                        mismatches := mismatches + 1;
                    end if;
                    popped := popped + 1;
                else
                    idle := idle + 1;
                end if;
                if status_code /= FAIL_NONE then
                    stop_kind := "failure";
                    exit;
                elsif blocks = nblocks and xcode = FAIL_NONE then
                    stop_kind := "blocks ";
                    exit;
                elsif idle >= STUCK_CYCLES then
                    fail("no slot for " & integer'image(STUCK_CYCLES) & " cycles");
                    exit;
                end if;
            end loop;
            item_tvalid <= '0';

            -- Nothing more comes out, and no more sends are taken than the stream's
            for i in 1 to START_DELAY + 100 loop
                offer_send;
                wait until rising_edge(aclk);
                if send_tvalid = '1' and send_tready = '1' then
                    fed := fed + 1;
                end if;
                if pop_valid = '1' then
                    fail("slot " & integer'image(popped) & " after the stop: "
                         & to_hstring(pop_data));
                    popped := popped + 1;
                end if;
                if sread_valid = '1' then
                    fail("send read " & integer'image(nread) & " after the stop");
                    nread := nread + 1;
                end if;
            end loop;
            send_tvalid <= '0';

            check_count("the slot count", to_unsigned(popped, 32), nslots);
            check_count("o_blocks", blocks, xblocks);
            check_count("o_words", words, xwords);
            check_count("o_annot_misses", annot_misses, xmisses);
            check_count("the send read count", to_unsigned(nread, 32), nsreads);
            check_count("o_sends", sends, fed);
            check_count("the sends taken", to_unsigned(fed, 32), 2 + xsends);
            if fed >= 2 and (sp /= values.all(0) or fp /= values.all(1)) then
                fail("SP, FP are " & to_hstring(sp) & ", " & to_hstring(fp) & ", not "
                     & to_hstring(values.all(0)) & ", " & to_hstring(values.all(1)));
            end if;
            if status_code /= xcode then
                fail("the status is " & to_hstring(status_code) & ", not " & to_hstring(xcode));
            elsif xcode /= FAIL_NONE then
                check_count("the status entry", status_entry, xentry);
            end if;
            if xcode = FAIL_NONE then
                check_count("the items taken", to_unsigned(taken, 32), nitems);
            end if;
            if CORRUPT = "bus" then
                if annot_rejects = 0 then
                    fail("no annotation read rejected");
                end if;
            else
                check_count("the annotation rejects", to_unsigned(annot_rejects, 32), 0);
            end if;

            report "backend_tb: " & prefix.all & ": " & integer'image(nrecords) & " entries, "
                & integer'image(nannot) & " annotation words, "
                & integer'image(nblocks) & " blocks, "
                & integer'image(nsends) & " sends, " & integer'image(nsyscalls) & " syscalls, "
                & integer'image(ncheckpoints) & " checkpoints, " & integer'image(npages)
                & " shadow pages; stopped on " & stop_kind & " after "
                & integer'image(cycles) & " cycles, " & integer'image(popped) & " slots, "
                & integer'image(to_integer(annot_misses)) & " annotation misses, "
                & integer'image(fed) & " sends taken, " & integer'image(to_integer(send_wait))
                & " cycles waiting for sends";
            free_case;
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
