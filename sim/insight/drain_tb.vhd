library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

use work.drain_pkg.all;

-- drain testbench (VHDL-2008)
--
-- Runs drain_seq (DUT "seq") or drain_pipe (DUT "pipe") on the cases listed
-- in CASES, each a set of <prefix>.<name>.hex files:
--   config, events          the table's layout and the events, for both
--   mem, visits, sends,     seq: the table image, the blocks entered, the
--   expect                  sends taken, the expected counters
--   pipe, rank, counts,     pipe: the counts, the two tables, the items and
--   runs, items, reports    reports
--
-- Checks the walk (seq: blocks and sends; pipe: items and reports) and the
-- counters against the expected ones, and that the drain never stalls
-- STUCK_CYCLES cycles. Prints the cycles per event of each case.
--
-- SEND_GAPS, EVENT_GAPS and ITEM_GAPS hold back the sends, the events and the
-- item ready on some cycles, to cover the drain's waits.

entity drain_tb is
    generic (
        DUT          : string   := "seq";     -- "seq" or "pipe"
        CASES        : string   := "drain_cases.txt";
        MEM_WORDS    : positive := 2 ** 19;   -- 2 MB of table and index
        MEM_LATENCY  : positive := 4;
        WORK_CYCLES  : natural  := 0;
        CACHE_LINES  : positive := 256;
        SEND_GAPS    : boolean  := false;
        EVENT_GAPS   : boolean  := false;   -- 0, 4, 8 or 12 idle cycles after each event
        ITEM_GAPS    : boolean  := false;   -- pipe: item ready low one cycle in three
        STUCK_CYCLES : positive := 100000;
        -- pipe
        MAX_GROUPS     : positive := 2 ** 12;
        MAX_ENTRIES    : positive := 2 ** 14;
        WALKERS        : positive := 8;
        RECORD_PORTS   : positive := 2;
        RANK_LATENCY   : positive := 3;
        RECORD_LATENCY : positive := 3
    );
end entity;

architecture Simulation of drain_tb is

    constant CLK_PERIOD : time := 10 ns;
    constant MAX_SKIPS  : positive := 8;

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean := false;

    signal table_size  : unsigned(31 downto 0) := (others => '0');
    signal index_base  : unsigned(31 downto 0) := (others => '0');
    signal index_count : unsigned(31 downto 0) := (others => '0');
    signal skip_we     : std_logic := '0';
    signal skip_sel    : natural range 0 to MAX_SKIPS - 1 := 0;
    signal skip_lo     : unsigned(31 downto 0) := (others => '0');
    signal skip_hi     : unsigned(31 downto 0) := (others => '0');
    signal skip_count  : natural range 0 to MAX_SKIPS := 0;

    signal event_tdata  : std_logic_vector(63 downto 0) := (others => '0');
    signal event_tvalid : std_logic := '0';
    signal event_tready : std_logic;

    signal send_tdata  : std_logic_vector(63 downto 0) := (others => '0');
    signal send_tvalid : std_logic := '0';
    signal send_tready : std_logic;

    signal mem_araddr  : unsigned(31 downto 0);
    signal mem_arvalid : std_logic;
    signal mem_arready : std_logic := '0';
    signal mem_rdata   : std_logic_vector(31 downto 0) := (others => '0');
    signal mem_rvalid  : std_logic := '0';

    signal visit_valid  : std_logic;
    signal visit_addr   : unsigned(31 downto 0);
    signal send_valid   : std_logic;
    signal send_addr    : unsigned(31 downto 0);
    signal send_data    : std_logic_vector(63 downto 0);
    signal report_valid : std_logic;
    signal report_code  : std_logic_vector(3 downto 0);
    signal report_addr  : unsigned(31 downto 0);
    signal idle         : std_logic;

    signal events, blocks, sends, lookups, cache_hits, mem_reads, mem_wait : unsigned(31 downto 0);
    signal send_stall, busy, reports, signals, untracked_atoms             : unsigned(31 downto 0);

    -- pipe
    signal rank_base   : unsigned(31 downto 0) := (others => '0');
    signal rank_size   : unsigned(31 downto 0) := (others => '0');
    signal entries     : unsigned(31 downto 0) := (others => '0');
    signal table_we    : std_logic := '0';
    signal table_sel   : std_logic_vector(1 downto 0) := (others => '0');
    signal table_addr  : unsigned(31 downto 0) := (others => '0');
    signal table_data  : std_logic_vector(63 downto 0) := (others => '0');
    signal item_tdata  : std_logic_vector(127 downto 0);
    signal item_tvalid : std_logic;
    signal item_tready : std_logic := '1';
    signal items, records, item_stall : unsigned(31 downto 0);

    type mem_t is array (0 to MEM_WORDS - 1) of std_logic_vector(31 downto 0);
    signal mem : mem_t := (others => (others => '0'));

    -- The stimulus starts a case, the monitor checks its outputs, the stimulus ends it
    signal case_start : boolean := false;
    signal case_end   : boolean := false;
    signal case_ack   : boolean := false;

    signal mon_errors  : natural := 0;
    signal index_reads : natural := 0;  -- memory reads of the index, by the binary searches

    function hex(v : unsigned) return string is
    begin
        return to_hstring(v);
    end function;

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

begin

    aclk <= not aclk after CLK_PERIOD / 2 when not done;

    assert DUT = "seq" or DUT = "pipe" report "drain_tb: DUT is seq or pipe" severity failure;

    seq_dut : if DUT = "seq" generate
        dut : entity work.drain_seq
            generic map (
                CACHE_LINES => CACHE_LINES,
                STACK_DEPTH => 4,
                MAX_SKIPS   => MAX_SKIPS
            )
            port map (
                aclk                        => aclk,
                aresetn                     => aresetn,
                i_table_base                => (others => '0'),
                i_table_size                => std_logic_vector(table_size),
                i_index_base                => std_logic_vector(index_base),
                i_index_count               => std_logic_vector(index_count),
                i_work_cycles               => std_logic_vector(to_unsigned(WORK_CYCLES, 8)),
                i_skip_we                   => skip_we,
                i_skip_sel                  => std_logic_vector(to_unsigned(skip_sel, 8)),
                i_skip_lo                   => std_logic_vector(skip_lo),
                i_skip_hi                   => std_logic_vector(skip_hi),
                i_skip_count                => std_logic_vector(to_unsigned(skip_count, 8)),
                s_event_tdata               => event_tdata,
                s_event_tvalid              => event_tvalid,
                s_event_tready              => event_tready,
                s_send_tdata                => send_tdata,
                s_send_tvalid               => send_tvalid,
                s_send_tready               => send_tready,
                unsigned(m_mem_araddr)      => mem_araddr,
                m_mem_arvalid               => mem_arvalid,
                m_mem_arready               => mem_arready,
                m_mem_rdata                 => mem_rdata,
                m_mem_rvalid                => mem_rvalid,
                o_visit_valid               => visit_valid,
                unsigned(o_visit_addr)      => visit_addr,
                o_send_valid                => send_valid,
                unsigned(o_send_addr)       => send_addr,
                o_send_data                 => send_data,
                o_report_valid              => report_valid,
                o_report_code               => report_code,
                unsigned(o_report_addr)     => report_addr,
                o_idle                      => idle,
                unsigned(o_events)          => events,
                unsigned(o_blocks)          => blocks,
                unsigned(o_sends)           => sends,
                unsigned(o_lookups)         => lookups,
                unsigned(o_cache_hits)      => cache_hits,
                unsigned(o_mem_reads)       => mem_reads,
                unsigned(o_mem_wait_cycles) => mem_wait,
                unsigned(o_send_stall)      => send_stall,
                unsigned(o_busy_cycles)     => busy,
                unsigned(o_reports)         => reports,
                unsigned(o_signals)         => signals,
                unsigned(o_untracked_atoms) => untracked_atoms
            );
    end generate;

    pipe_dut : if DUT = "pipe" generate
        dut : entity work.drain_pipe
            generic map (
                MAX_GROUPS     => MAX_GROUPS,
                MAX_ENTRIES    => MAX_ENTRIES,
                MAX_SKIPS      => MAX_SKIPS,
                WALKERS        => WALKERS,
                RECORD_PORTS   => RECORD_PORTS,
                RANK_LATENCY   => RANK_LATENCY,
                RECORD_LATENCY => RECORD_LATENCY
            )
            port map (
                aclk                        => aclk,
                aresetn                     => aresetn,
                i_rank_base                 => std_logic_vector(rank_base),
                i_rank_size                 => std_logic_vector(rank_size),
                i_entries                   => std_logic_vector(entries),
                i_table_we                  => table_we,
                i_table_sel                 => table_sel,
                i_table_addr                => std_logic_vector(table_addr),
                i_table_data                => table_data,
                i_skip_we                   => skip_we,
                i_skip_sel                  => std_logic_vector(to_unsigned(skip_sel, 8)),
                i_skip_lo                   => std_logic_vector(skip_lo),
                i_skip_hi                   => std_logic_vector(skip_hi),
                i_skip_count                => std_logic_vector(to_unsigned(skip_count, 8)),
                s_event_tdata               => event_tdata,
                s_event_tvalid              => event_tvalid,
                s_event_tready              => event_tready,
                m_item_tdata                => item_tdata,
                m_item_tvalid               => item_tvalid,
                m_item_tready               => item_tready,
                o_report_valid              => report_valid,
                o_report_code               => report_code,
                unsigned(o_report_addr)     => report_addr,
                o_idle                      => idle,
                unsigned(o_events)          => events,
                unsigned(o_items)           => items,
                unsigned(o_lookups)         => lookups,
                unsigned(o_records)         => records,
                unsigned(o_item_stall)      => item_stall,
                unsigned(o_busy_cycles)     => busy,
                unsigned(o_reports)         => reports,
                unsigned(o_untracked_atoms) => untracked_atoms
            );
    end generate;

    -- Table memory: one read at a time, answered MEM_LATENCY cycles after it is taken
    memory : process
        variable word : natural;
    begin
        index_reads <= 0;
        mem_arready <= '0';
        mem_rvalid  <= '0';
        loop
            wait until rising_edge(aclk);
            mem_rvalid  <= '0';
            mem_arready <= '1';
            if aresetn = '0' then
                index_reads <= 0;
            elsif mem_arvalid = '1' and mem_arready = '1' then
                mem_arready <= '0';
                word := to_integer(mem_araddr(31 downto 2));
                if mem_araddr >= index_base then
                    index_reads <= index_reads + 1;
                end if;
                for i in 1 to MEM_LATENCY - 1 loop
                    wait until rising_edge(aclk);
                end loop;
                if word < MEM_WORDS then
                    mem_rdata <= mem(word);
                else
                    mem_rdata <= (others => 'X');
                end if;
                mem_rvalid <= '1';
            end if;
        end loop;
    end process;

    -- Send FIFO: send k carries k
    send_source : process
        variable k     : natural := 0;
        variable cycle : natural := 0;
    begin
        wait until rising_edge(aclk);
        if aresetn = '0' then
            k := 0;
        elsif send_tvalid = '1' and send_tready = '1' then
            k := k + 1;
        end if;
        cycle := cycle + 1;
        send_tdata <= std_logic_vector(to_unsigned(k, 64));
        if SEND_GAPS and cycle mod 3 = 0 then
            send_tvalid <= '0';
        else
            send_tvalid <= aresetn;
        end if;
    end process;

    -- Item ready, low one cycle in three with ITEM_GAPS
    item_ready : process
        variable cycle : natural := 0;
    begin
        wait until rising_edge(aclk);
        cycle := cycle + 1;
        if ITEM_GAPS and cycle mod 3 = 0 then
            item_tready <= '0';
        else
            item_tready <= '1';
        end if;
    end process;

    stimulus : process
        file cases_file : text;
        file f          : text;
        variable prefix : line;
        variable w32    : std_logic_vector(31 downto 0);
        variable w64    : std_logic_vector(63 downto 0);
        variable n      : natural;
        variable errors : natural := 0;
        variable cycles : natural;
        variable waited : natural;
        variable expect : std_logic_vector(31 downto 0);
        variable nevents : natural;
        variable nskips  : natural;
        variable ngroups, nitems, nreports : natural;
        type addrs_t is array (0 to MAX_SKIPS - 1) of unsigned(31 downto 0);
        variable los, his : addrs_t;

        procedure check(name : string; got : unsigned(31 downto 0); expected : std_logic_vector(31 downto 0)) is
        begin
            if got /= unsigned(expected) then
                report "drain_tb: " & prefix.all & ": " & name & " " & integer'image(to_integer(got))
                    & ", the model has " & integer'image(to_integer(unsigned(expected))) severity error;
                errors := errors + 1;
            end if;
        end procedure;
    begin
        file_open(cases_file, CASES, read_mode);
        loop
            next_case(cases_file, prefix);
            exit when prefix = null;

            -- Configuration and memory, under reset
            aresetn <= '0';
            file_open(f, prefix.all & ".config.hex", read_mode);
            read_word(f, w32); table_size  <= unsigned(w32);
            read_word(f, w32); index_base  <= unsigned(w32);
            read_word(f, w32); index_count <= unsigned(w32);
            read_word(f, w32); nskips := to_integer(unsigned(w32));
            assert nskips <= MAX_SKIPS report "drain_tb: more untracked ranges than MAX_SKIPS" severity failure;
            for i in 0 to nskips - 1 loop
                read_word(f, w32); los(i) := unsigned(w32);
                read_word(f, w32); his(i) := unsigned(w32);
            end loop;
            file_close(f);
            skip_count <= nskips;
            if DUT = "seq" then
                file_open(f, prefix.all & ".mem.hex", read_mode);
                n := 0;
                while not endfile(f) loop
                    read_word(f, w32);
                    assert n < MEM_WORDS report "drain_tb: the table does not fit in MEM_WORDS" severity failure;
                    mem(n) <= w32;
                    n := n + 1;
                end loop;
                file_close(f);
            else
                file_open(f, prefix.all & ".pipe.hex", read_mode);
                read_word(f, w32); rank_base <= unsigned(w32);
                read_word(f, w32); rank_size <= unsigned(w32);
                read_word(f, w32); ngroups := to_integer(unsigned(w32));
                read_word(f, w32); entries  <= unsigned(w32);
                read_word(f, w32); nitems   := to_integer(unsigned(w32));
                read_word(f, w32); nreports := to_integer(unsigned(w32));
                file_close(f);
                assert ngroups <= MAX_GROUPS report "drain_tb: more rank groups than MAX_GROUPS" severity failure;
                -- The tables, one word per cycle
                table_we <= '1';
                table_sel <= TABLE_RANK_BITS;
                file_open(f, prefix.all & ".rank.hex", read_mode);
                n := 0;
                while not endfile(f) loop
                    read_word(f, w64);
                    table_addr <= to_unsigned(n, 32);
                    table_data <= w64;
                    wait until rising_edge(aclk);
                    n := n + 1;
                end loop;
                file_close(f);
                table_sel <= TABLE_RANK_COUNTS;
                file_open(f, prefix.all & ".counts.hex", read_mode);
                n := 0;
                while not endfile(f) loop
                    read_word(f, w32);
                    table_addr <= to_unsigned(n, 32);
                    table_data <= x"00000000" & w32;
                    wait until rising_edge(aclk);
                    n := n + 1;
                end loop;
                file_close(f);
                table_sel <= TABLE_RUNS;
                file_open(f, prefix.all & ".runs.hex", read_mode);
                n := 0;
                while not endfile(f) loop
                    read_word(f, w32);
                    assert n < MAX_ENTRIES report "drain_tb: more entries than MAX_ENTRIES" severity failure;
                    table_addr <= to_unsigned(n, 32);
                    table_data <= x"00000000" & w32;
                    wait until rising_edge(aclk);
                    n := n + 1;
                end loop;
                file_close(f);
                table_we <= '0';
            end if;
            for i in 1 to 4 loop
                wait until rising_edge(aclk);
            end loop;
            aresetn <= '1';
            wait until rising_edge(aclk);

            -- Untracked ranges, one per cycle
            for i in 0 to nskips - 1 loop
                skip_lo  <= los(i);
                skip_hi  <= his(i);
                skip_sel <= i;
                skip_we  <= '1';
                wait until rising_edge(aclk);
            end loop;
            skip_we <= '0';
            case_start <= not case_start;
            wait until rising_edge(aclk);

            -- Events, as fast as the drain takes them
            cycles  := 0;
            nevents := 0;
            file_open(f, prefix.all & ".events.hex", read_mode);
            while not endfile(f) loop
                read_word(f, w64);
                event_tdata  <= w64;
                event_tvalid <= '1';
                waited := 0;
                loop
                    wait until rising_edge(aclk);
                    cycles := cycles + 1;
                    exit when event_tready = '1';
                    waited := waited + 1;
                    if waited = STUCK_CYCLES then
                        report "drain_tb: " & prefix.all & ": stuck before event "
                            & integer'image(nevents) severity error;
                        errors := errors + 1;
                        exit;
                    end if;
                end loop;
                nevents := nevents + 1;
                exit when waited = STUCK_CYCLES;
                if EVENT_GAPS then
                    event_tvalid <= '0';
                    for i in 1 to 4 * (nevents mod 4) loop
                        wait until rising_edge(aclk);
                        cycles := cycles + 1;
                    end loop;
                end if;
            end loop;
            file_close(f);
            event_tvalid <= '0';

            -- Done once the drain waits for an event
            waited := 0;
            loop
                wait until rising_edge(aclk);
                cycles := cycles + 1;
                exit when idle = '1' and event_tvalid = '0';
                waited := waited + 1;
                exit when waited = STUCK_CYCLES;
            end loop;
            wait until rising_edge(aclk);

            if DUT = "seq" then
                file_open(f, prefix.all & ".expect.hex", read_mode);
                read_word(f, expect); check("reports", reports, expect);
                read_word(f, expect); check("lookups", lookups, expect);
                read_word(f, expect); check("signals", signals, expect);
                read_word(f, expect); check("untracked atoms", untracked_atoms, expect);
                file_close(f);

                report "drain_tb: " & prefix.all & ": " & integer'image(nevents) & " events in "
                    & integer'image(cycles) & " cycles ("
                    & integer'image(cycles / maximum(nevents, 1)) & "."
                    & integer'image((cycles mod maximum(nevents, 1)) * 10 / maximum(nevents, 1)) & " per event), "
                    & integer'image(to_integer(blocks)) & " blocks, "
                    & integer'image(to_integer(sends)) & " sends, "
                    & integer'image(to_integer(lookups)) & " lookups, "
                    & integer'image(to_integer(cache_hits)) & " cache hits, "
                    & integer'image(to_integer(mem_reads)) & " memory reads ("
                    & integer'image(index_reads) & " in the index), "
                    & integer'image(to_integer(mem_wait)) & " cycles waiting for memory, "
                    & integer'image(to_integer(send_stall)) & " for sends, "
                    & integer'image(to_integer(reports)) & " reports";
            else
                check("items", items, std_logic_vector(to_unsigned(nitems, 32)));
                check("reports", reports, std_logic_vector(to_unsigned(nreports, 32)));

                report "drain_tb: " & prefix.all & ": " & integer'image(nevents) & " events in "
                    & integer'image(cycles) & " cycles ("
                    & integer'image(cycles / maximum(nevents, 1)) & "."
                    & integer'image((cycles mod maximum(nevents, 1)) * 10 / maximum(nevents, 1)) & " per event), "
                    & integer'image(to_integer(items)) & " items, "
                    & integer'image(to_integer(lookups)) & " rank reads, "
                    & integer'image(to_integer(records)) & " record reads, "
                    & integer'image(to_integer(untracked_atoms)) & " untracked atoms, "
                    & integer'image(to_integer(reports)) & " reports";
            end if;

            case_end <= not case_end;
            wait on case_ack;
        end loop;
        file_close(cases_file);

        wait until rising_edge(aclk);
        if errors + mon_errors = 0 then
            report "drain_tb: PASSED";
        else
            report "drain_tb: FAILED, " & integer'image(errors + mon_errors) & " errors" severity failure;
        end if;
        done <= true;
        std.env.finish;
    end process;

    -- seq: checks the walk against the model's, as it comes out
    seq_monitor : if DUT = "seq" generate
        monitor : process
            file cases_file : text;
            file visits_f   : text;
            file sends_f    : text;
            variable prefix : line;
            variable w32    : std_logic_vector(31 downto 0);
            variable nvisit : natural;
            variable nsend  : natural;
            variable errors : natural := 0;

            procedure fail(message : string) is
            begin
                if errors < 20 then
                    report "drain_tb: " & prefix.all & ": " & message severity error;
                end if;
                errors := errors + 1;
            end procedure;
        begin
            file_open(cases_file, CASES, read_mode);
            loop
                next_case(cases_file, prefix);
                exit when prefix = null;
                wait on case_start;
                file_open(visits_f, prefix.all & ".visits.hex", read_mode);
                file_open(sends_f, prefix.all & ".sends.hex", read_mode);
                nvisit := 0;
                nsend  := 0;
                loop
                    wait until rising_edge(aclk) or case_end'event;
                    exit when case_end'event;
                    if visit_valid = '1' then
                        if endfile(visits_f) then
                            fail("an extra visit, to " & hex(visit_addr));
                        else
                            read_word(visits_f, w32);
                            if visit_addr /= unsigned(w32) then
                                fail("visit " & integer'image(nvisit) & " to " & hex(visit_addr)
                                     & ", the model's to " & to_hstring(w32));
                            end if;
                        end if;
                        nvisit := nvisit + 1;
                    end if;
                    if send_valid = '1' then
                        if endfile(sends_f) then
                            fail("an extra send, at " & hex(send_addr));
                        else
                            read_word(sends_f, w32);
                            if send_addr /= unsigned(w32) then
                                fail("send " & integer'image(nsend) & " at " & hex(send_addr)
                                     & ", the model's at " & to_hstring(w32));
                            end if;
                        end if;
                        if unsigned(send_data) /= nsend then
                            fail("send " & integer'image(nsend) & " popped the FIFO's "
                                 & integer'image(to_integer(unsigned(send_data))));
                        end if;
                        nsend := nsend + 1;
                    end if;
                    if report_valid = '1' then
                        report "drain_tb: " & prefix.all & ": report " & to_hstring(report_code)
                            & " at " & hex(report_addr);
                    end if;
                end loop;
                if not endfile(visits_f) then
                    fail("the walk stopped after " & integer'image(nvisit) & " visits, the model has more");
                end if;
                if not endfile(sends_f) then
                    fail("the walk stopped after " & integer'image(nsend) & " sends, the model has more");
                end if;
                file_close(visits_f);
                file_close(sends_f);
                mon_errors <= errors;
                case_ack <= not case_ack;
            end loop;
            file_close(cases_file);
            wait;
        end process;
    end generate;

    -- pipe: checks the items against the model's, as they come out
    pipe_monitor : if DUT = "pipe" generate
        monitor : process
            file cases_file : text;
            file items_f    : text;
            file reports_f  : text;
            variable prefix : line;
            variable w128   : std_logic_vector(127 downto 0);
            variable w64    : std_logic_vector(63 downto 0);
            variable nitem  : natural;
            variable nrep   : natural;
            variable errors : natural := 0;

            procedure fail(message : string) is
            begin
                if errors < 20 then
                    report "drain_tb: " & prefix.all & ": " & message severity error;
                end if;
                errors := errors + 1;
            end procedure;
        begin
            file_open(cases_file, CASES, read_mode);
            loop
                next_case(cases_file, prefix);
                exit when prefix = null;
                wait on case_start;
                file_open(items_f, prefix.all & ".items.hex", read_mode);
                file_open(reports_f, prefix.all & ".reports.hex", read_mode);
                nitem := 0;
                nrep  := 0;
                loop
                    wait until rising_edge(aclk) or case_end'event;
                    exit when case_end'event;
                    if item_tvalid = '1' and item_tready = '1' then
                        if endfile(items_f) then
                            fail("an extra item, " & to_hstring(item_tdata));
                        else
                            read_word(items_f, w128);
                            if item_tdata /= w128 then
                                fail("item " & integer'image(nitem) & " " & to_hstring(item_tdata)
                                     & ", the model's " & to_hstring(w128));
                            end if;
                        end if;
                        nitem := nitem + 1;
                    end if;
                    if report_valid = '1' then
                        if endfile(reports_f) then
                            fail("an extra report, " & to_hstring(report_code) & " at " & hex(report_addr));
                        else
                            read_word(reports_f, w64);
                            if report_code /= w64(35 downto 32) or report_addr /= unsigned(w64(31 downto 0)) then
                                fail("report " & integer'image(nrep) & " " & to_hstring(report_code) & " at "
                                     & hex(report_addr) & ", the model's " & to_hstring(w64(35 downto 32))
                                     & " at " & to_hstring(w64(31 downto 0)));
                            end if;
                        end if;
                        nrep := nrep + 1;
                    end if;
                end loop;
                if not endfile(items_f) then
                    fail("the walk stopped after " & integer'image(nitem) & " items, the model has more");
                end if;
                if not endfile(reports_f) then
                    fail("the walk stopped after " & integer'image(nrep) & " reports, the model has more");
                end if;
                file_close(items_f);
                file_close(reports_f);
                mon_errors <= errors;
                case_ack <= not case_ack;
            end loop;
            file_close(cases_file);
            wait;
        end process;
    end generate;

end architecture;
