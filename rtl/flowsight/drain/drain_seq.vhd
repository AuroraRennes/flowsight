library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;

-- Sequential drain
--
-- Follows the compactor's events block by block through the HBNG block table
-- and takes each block's sends from the send FIFO, without doing anything with
-- them: the front end of the coprocessor alone, to measure how fast it can go
-- and where it falls behind. It does what InSight's model of it does
-- (insight/drain/sequential.py), one step per state, and its testbench checks
-- that the two agree. It is the baseline the pipelined drain (drain_pipe) is
-- measured against.
--
-- Table memory: 32-bit words on byte addresses, through an AXI4 read channel
-- cut down to one beat. One read is in flight at a time: entering a block
-- reads two words of its entry, a pair of send indices costs a read, and a
-- target cache miss a binary search of the index.
--
-- The work knob (i_work_cycles) spends that many more cycles on each block
-- entered, standing for the work of the coprocessor's back end.

entity drain_seq is
    generic (
        CACHE_LINES : positive := 256;  -- target cache lines, a power of two
        STACK_DEPTH : positive := 4;    -- signal handlers nested
        MAX_SKIPS   : positive := 8     -- untracked ranges, at most 255
    );
    port (
        aclk    : in  std_logic;
        aresetn : in  std_logic;

        -- Configuration, held while running
        i_table_base  : in std_logic_vector(31 downto 0);  -- where .hbngbbt starts
        i_table_size  : in std_logic_vector(31 downto 0);  -- its size in bytes
        i_index_base  : in std_logic_vector(31 downto 0);  -- where .hbngidx starts
        i_index_count : in std_logic_vector(31 downto 0);  -- its records
        i_work_cycles : in std_logic_vector(7 downto 0);   -- extra cycles per block entered

        -- Untracked ranges [lo, hi), written one at a time after reset
        i_skip_we    : in std_logic;
        i_skip_sel   : in std_logic_vector(7 downto 0);
        i_skip_lo    : in std_logic_vector(31 downto 0);
        i_skip_hi    : in std_logic_vector(31 downto 0);
        i_skip_count : in std_logic_vector(7 downto 0);

        -- Events from the compactor
        s_event_tdata  : in  std_logic_vector(63 downto 0);
        s_event_tvalid : in  std_logic;
        s_event_tready : out std_logic;

        -- Send FIFO
        s_send_tdata  : in  std_logic_vector(63 downto 0);
        s_send_tvalid : in  std_logic;
        s_send_tready : out std_logic;

        -- Table memory
        m_mem_araddr  : out std_logic_vector(31 downto 0);
        m_mem_arvalid : out std_logic;
        m_mem_arready : in  std_logic;
        m_mem_rdata   : in  std_logic_vector(31 downto 0);
        m_mem_rvalid  : in  std_logic;

        -- The walk, for checking, one-cycle pulses: each block entered, each
        -- send taken with its instruction's address, each report
        o_visit_valid  : out std_logic;
        o_visit_addr   : out std_logic_vector(31 downto 0);
        o_send_valid   : out std_logic;
        o_send_addr    : out std_logic_vector(31 downto 0);
        o_send_data    : out std_logic_vector(63 downto 0);
        o_report_valid : out std_logic;
        o_report_code  : out std_logic_vector(3 downto 0);
        o_report_addr  : out std_logic_vector(31 downto 0);
        o_idle         : out std_logic;  -- waiting for an event

        -- Counters, saturating, cleared on reset
        o_events          : out std_logic_vector(31 downto 0);
        o_blocks          : out std_logic_vector(31 downto 0);  -- entered from their start
        o_sends           : out std_logic_vector(31 downto 0);
        o_lookups         : out std_logic_vector(31 downto 0);  -- branch targets, returns from the kernel
        o_cache_hits      : out std_logic_vector(31 downto 0);
        o_mem_reads       : out std_logic_vector(31 downto 0);
        o_mem_wait_cycles : out std_logic_vector(31 downto 0);  -- waiting for the table memory
        o_send_stall      : out std_logic_vector(31 downto 0);  -- cycles waiting for a send
        o_busy_cycles     : out std_logic_vector(31 downto 0);  -- not waiting for an event
        o_reports         : out std_logic_vector(31 downto 0);
        o_signals         : out std_logic_vector(31 downto 0);
        o_untracked_atoms : out std_logic_vector(31 downto 0)   -- atoms with no known block
    );
end entity;

architecture rtl of drain_seq is

    constant LINE_BITS : natural := clog2(CACHE_LINES);

    type state_t is (
        S_IDLE,
        -- atoms
        S_ATOM, S_ATOM_WP, S_ATOM_WP_NEXT, S_ATOM_END, S_ATOM_NEXT,
        -- exceptions and returns from the kernel
        S_EXC_LOOP, S_EXC_NEXT, S_EXC_SAVE, S_REENTER,
        -- subroutines, returning to ret_state
        S_RUN, S_RUN_IDX, S_RUN_POP,                           -- run_to(run_end)
        S_NEXT_ENTRY,                                          -- the next entry
        S_GO, S_CACHE, S_SEARCH, S_SEARCH_CMP, S_SEARCH_OFF, S_SKIP,  -- go(target) or find(target)
        S_ENTER, S_ENTER_W0, S_ENTER_W2, S_WORK,               -- enter(enter_off)
        -- one memory read, returning to mem_ret
        S_MEM_REQ, S_MEM_RESP
    );

    signal state     : state_t;
    signal ret_state : state_t;
    signal mem_ret   : state_t;

    -- The event being walked
    signal ev_kind  : std_logic_vector(2 downto 0);
    signal ev_count : unsigned(4 downto 0);
    signal ev_bits  : std_logic_vector(23 downto 0);
    signal ev_addr  : unsigned(31 downto 0);
    signal atom_i   : unsigned(4 downto 0);

    -- Where execution is
    signal cur : position_t;

    -- After an exception: its address and the position there
    signal resume_valid : std_logic;
    signal resume_addr  : unsigned(31 downto 0);
    signal resume_pos   : position_t;

    -- Signal handlers running: where each signal interrupted
    type addr_array_t is array (natural range <>) of unsigned(31 downto 0);
    type position_array_t is array (natural range <>) of position_t;
    signal stack_addr : addr_array_t(0 to STACK_DEPTH - 1);
    signal stack_pos  : position_array_t(0 to STACK_DEPTH - 1);
    signal sp         : natural range 0 to STACK_DEPTH;

    -- Subroutine arguments
    signal run_end   : unsigned(14 downto 0);
    signal go_target : unsigned(31 downto 0);
    signal go_find   : std_logic;  -- find: no lookup counted, no report
    signal enter_off : unsigned(31 downto 0);
    signal work_cnt  : unsigned(7 downto 0);

    -- The send index pair last read
    signal pair_word : std_logic_vector(31 downto 0);
    signal pair_sel  : unsigned(15 downto 0);  -- the word's number in the entry
    signal pair_ok   : std_logic;
    signal send_idx  : unsigned(15 downto 0);

    -- Binary search of the index
    signal lo, hi, mid : unsigned(31 downto 0);

    -- Memory read
    signal mem_data : std_logic_vector(31 downto 0);
    signal arvalid  : std_logic;

    -- Target cache, direct-mapped: target -> entry offset
    signal cache_tag   : addr_array_t(0 to CACHE_LINES - 1);
    signal cache_off   : addr_array_t(0 to CACHE_LINES - 1);
    signal cache_valid : std_logic_vector(CACHE_LINES - 1 downto 0);

    -- Untracked ranges (.hbngskip)
    signal skip_lo : addr_array_t(0 to MAX_SKIPS - 1);
    signal skip_hi : addr_array_t(0 to MAX_SKIPS - 1);

    -- Counters
    signal events, blocks, sends, lookups, cache_hits, mem_reads, mem_wait : unsigned(31 downto 0);
    signal send_stall, busy, reports, signals, untracked_atoms             : unsigned(31 downto 0);

    -- The configuration
    signal table_base, table_size, index_base, index_count : unsigned(31 downto 0);
    signal work_cycles                                     : unsigned(7 downto 0);

    function line_of(target : unsigned(31 downto 0)) return natural is
    begin
        if LINE_BITS = 0 then
            return 0;
        end if;
        return to_integer(target(LINE_BITS + 1 downto 2));
    end function;

begin
    assert MAX_SKIPS <= 255 report "drain_seq: MAX_SKIPS is at most 255" severity failure;

    table_base  <= unsigned(i_table_base);
    table_size  <= unsigned(i_table_size);
    index_base  <= unsigned(i_index_base);
    index_count <= unsigned(i_index_count);
    work_cycles <= unsigned(i_work_cycles);

    s_event_tready <= '1' when state = S_IDLE else '0';
    s_send_tready  <= '1' when state = S_RUN_POP else '0';
    m_mem_arvalid  <= arvalid;
    o_idle         <= '1' when state = S_IDLE else '0';

    o_events          <= std_logic_vector(events);
    o_blocks          <= std_logic_vector(blocks);
    o_sends           <= std_logic_vector(sends);
    o_lookups         <= std_logic_vector(lookups);
    o_cache_hits      <= std_logic_vector(cache_hits);
    o_mem_reads       <= std_logic_vector(mem_reads);
    o_mem_wait_cycles <= std_logic_vector(mem_wait);
    o_send_stall      <= std_logic_vector(send_stall);
    o_busy_cycles     <= std_logic_vector(busy);
    o_reports         <= std_logic_vector(reports);
    o_signals         <= std_logic_vector(signals);
    o_untracked_atoms <= std_logic_vector(untracked_atoms);

    walk : process(aclk)
        variable e          : std_logic;
        variable has_target : boolean;
        variable start, stop, diff : unsigned(31 downto 0);
        variable idx        : unsigned(15 downto 0);
        variable line       : natural range 0 to CACHE_LINES - 1;
        variable m          : unsigned(31 downto 0);
        variable sb         : unsigned(17 downto 0);
        variable skipped    : boolean;

        procedure report_lost(code : std_logic_vector(3 downto 0); addr : unsigned(31 downto 0)) is
        begin
            o_report_valid <= '1';
            o_report_code  <= code;
            o_report_addr  <= std_logic_vector(addr);
            reports        <= sat_inc(reports);
        end procedure;

        procedure read_word(addr : unsigned(31 downto 0); ret : state_t) is
        begin
            m_mem_araddr <= std_logic_vector(addr);
            arvalid      <= '1';
            mem_ret      <= ret;
            mem_reads    <= sat_inc(mem_reads);
            state        <= S_MEM_REQ;
        end procedure;

        procedure call_go(target : unsigned(31 downto 0); find : std_logic; ret : state_t) is
        begin
            go_target <= target;
            go_find   <= find;
            ret_state <= ret;
            state     <= S_GO;
        end procedure;
    begin
        if rising_edge(aclk) then
            o_visit_valid  <= '0';
            o_send_valid   <= '0';
            o_report_valid <= '0';

            if aresetn = '0' then
                state           <= S_IDLE;
                ret_state       <= S_IDLE;
                mem_ret         <= S_IDLE;
                cur             <= POSITION_NONE;
                resume_valid    <= '0';
                resume_pos      <= POSITION_NONE;
                sp              <= 0;
                arvalid         <= '0';
                pair_ok         <= '0';
                cache_valid     <= (others => '0');
                skip_lo         <= (others => (others => '0'));
                skip_hi         <= (others => (others => '0'));
                events          <= (others => '0');
                blocks          <= (others => '0');
                sends           <= (others => '0');
                lookups         <= (others => '0');
                cache_hits      <= (others => '0');
                mem_reads       <= (others => '0');
                mem_wait        <= (others => '0');
                send_stall      <= (others => '0');
                busy            <= (others => '0');
                reports         <= (others => '0');
                signals         <= (others => '0');
                untracked_atoms <= (others => '0');
            else
                if i_skip_we = '1' and unsigned(i_skip_sel) < MAX_SKIPS then
                    skip_lo(to_integer(unsigned(i_skip_sel))) <= unsigned(i_skip_lo);
                    skip_hi(to_integer(unsigned(i_skip_sel))) <= unsigned(i_skip_hi);
                end if;
                if state /= S_IDLE then
                    busy <= sat_inc(busy);
                end if;

                if atom_i < 24 then
                    e := ev_bits(to_integer(atom_i));
                else
                    e := '0';
                end if;
                has_target := ev_kind = KIND_BRANCH and atom_i = ev_count - 1;

                case state is

                    when S_IDLE =>
                        if s_event_tvalid = '1' then
                            events   <= sat_inc(events);
                            ev_kind  <= s_event_tdata(63 downto 61);
                            ev_count <= unsigned(s_event_tdata(60 downto 56));
                            ev_bits  <= s_event_tdata(55 downto 32);
                            ev_addr  <= unsigned(s_event_tdata(31 downto 0));
                            atom_i   <= (others => '0');
                            case s_event_tdata(63 downto 61) is
                                when KIND_BRANCH | KIND_ATOMS =>
                                    if unsigned(s_event_tdata(60 downto 56)) = 0 then
                                        if s_event_tdata(63 downto 61) = KIND_BRANCH then
                                            state <= S_REENTER;
                                        end if;
                                    else
                                        state <= S_ATOM;
                                    end if;
                                when KIND_EXCEPTION =>
                                    if cur.valid = '1' and cur.tracked = '0' then
                                        cur.addr <= unsigned(s_event_tdata(31 downto 0));
                                        state    <= S_EXC_SAVE;
                                    elsif cur.valid = '1' then
                                        state <= S_EXC_LOOP;
                                    else
                                        state <= S_EXC_SAVE;
                                    end if;
                                when others =>
                                    -- OVERFLOW, LOST, CONTEXT, ERROR: lost until the next target
                                    cur.valid    <= '0';
                                    resume_valid <= '0';
                            end case;
                        end if;

                    ----------------------------------------------------------------------------
                    -- Atoms. Each one ends a block whose last instruction is a waypoint; the
                    -- blocks before it without one run to their end and take no atom. N moves
                    -- to the next entry, E to the entry at the target.
                    ----------------------------------------------------------------------------

                    when S_ATOM =>
                        if cur.valid = '0' or cur.tracked = '0' then
                            untracked_atoms <= sat_inc(untracked_atoms);
                            if has_target then
                                call_go(ev_addr, '0', S_ATOM_NEXT);
                            else
                                state <= S_ATOM_NEXT;
                            end if;
                        else
                            state <= S_ATOM_WP;
                        end if;

                    -- Run the blocks without a waypoint, then the one with it
                    when S_ATOM_WP =>
                        if cur.valid = '0' then
                            state <= S_ATOM_NEXT;
                        else
                            run_end <= cur.count;
                            if cur.wp = '0' then
                                ret_state <= S_ATOM_WP_NEXT;
                            else
                                ret_state <= S_ATOM_END;
                            end if;
                            state <= S_RUN;
                        end if;

                    when S_ATOM_WP_NEXT =>
                        ret_state <= S_ATOM_WP;
                        state     <= S_NEXT_ENTRY;

                    when S_ATOM_END =>
                        if e = '0' then
                            ret_state <= S_ATOM_NEXT;
                            state     <= S_NEXT_ENTRY;
                        elsif has_target then
                            call_go(ev_addr, '0', S_ATOM_NEXT);
                        else
                            report_lost(REPORT_NO_TARGET, cur.addr);
                            cur.valid <= '0';
                            state     <= S_ATOM_NEXT;
                        end if;

                    when S_ATOM_NEXT =>
                        if atom_i = ev_count - 1 then
                            state <= S_IDLE;
                        else
                            atom_i <= atom_i + 1;
                            state  <= S_ATOM;
                        end if;

                    ----------------------------------------------------------------------------
                    -- Exceptions: run up to the address, keep the position for the return
                    ----------------------------------------------------------------------------

                    when S_EXC_LOOP =>
                        start := cur.addr + shift_left(resize(cur.pos, 32), 2);
                        stop  := cur.addr + shift_left(resize(cur.count, 32), 2);
                        diff  := ev_addr - cur.addr;
                        if cur.valid = '0' then
                            state <= S_EXC_SAVE;
                        elsif (start <= ev_addr and ev_addr < stop)
                              or (ev_addr = stop and cur.wp = '0') then
                            -- At the end of a block without a waypoint, the next one is entered
                            -- when execution continues
                            run_end   <= diff(16 downto 2);
                            ret_state <= S_EXC_SAVE;
                            state     <= S_RUN;
                        elsif cur.wp = '1' then
                            report_lost(REPORT_PAST_BLOCK, ev_addr);
                            cur.valid <= '0';
                            state     <= S_EXC_SAVE;
                        else
                            run_end   <= cur.count;
                            ret_state <= S_EXC_NEXT;
                            state     <= S_RUN;
                        end if;

                    when S_EXC_NEXT =>
                        ret_state <= S_EXC_LOOP;
                        state     <= S_NEXT_ENTRY;

                    when S_EXC_SAVE =>
                        resume_valid <= '1';
                        resume_addr  <= ev_addr;
                        resume_pos   <= cur;
                        cur.valid    <= '0';
                        state        <= S_IDLE;

                    -- Execution is at ev_addr without a traced branch. At the address the
                    -- exception would have resumed at, the position comes back; elsewhere, the
                    -- kernel started a signal handler, and the position waits on the stack
                    -- until execution comes back to that address.
                    when S_REENTER =>
                        pair_ok <= '0';
                        if sp > 0 and stack_addr(sp - 1) = ev_addr then
                            -- Back from a signal handler, where the signal interrupted
                            sp           <= sp - 1;
                            resume_valid <= '0';
                            if stack_pos(sp - 1).valid = '1' then
                                cur   <= stack_pos(sp - 1);
                                state <= S_IDLE;
                            else
                                call_go(ev_addr, '1', S_IDLE);
                            end if;
                        elsif resume_valid = '1' and resume_addr = ev_addr then
                            resume_valid <= '0';
                            if resume_pos.valid = '1' then
                                cur   <= resume_pos;
                                state <= S_IDLE;
                            else
                                call_go(ev_addr, '1', S_IDLE);
                            end if;
                        else
                            if resume_valid = '1' then
                                -- The kernel went somewhere else: a signal handler
                                resume_valid <= '0';
                                signals      <= sat_inc(signals);
                                if sp = STACK_DEPTH then
                                    report_lost(REPORT_STACK_FULL, ev_addr);
                                else
                                    stack_addr(sp) <= resume_addr;
                                    stack_pos(sp)  <= resume_pos;
                                    sp             <= sp + 1;
                                end if;
                            end if;
                            call_go(ev_addr, '0', S_IDLE);
                        end if;

                    ----------------------------------------------------------------------------
                    -- run_to(run_end): take the sends before instruction run_end, so a block
                    -- cut by an exception takes the rest when execution comes back
                    ----------------------------------------------------------------------------

                    when S_RUN =>
                        sb := send_byte(cur.si);
                        if cur.si < cur.nsends then
                            if pair_ok = '1' and pair_sel = sb(17 downto 2) then
                                if sb(1) = '0' then
                                    idx := unsigned(pair_word(15 downto 0));
                                else
                                    idx := unsigned(pair_word(31 downto 16));
                                end if;
                                if idx < resize(run_end, 16) then
                                    send_idx <= idx;
                                    state    <= S_RUN_POP;
                                else
                                    cur.pos <= run_end;
                                    state   <= ret_state;
                                end if;
                            else
                                m := table_base + cur.offset + shift_left(resize(sb(17 downto 2), 32), 2);
                                read_word(m, S_RUN_IDX);
                            end if;
                        else
                            cur.pos <= run_end;
                            state   <= ret_state;
                        end if;

                    when S_RUN_IDX =>
                        sb        := send_byte(cur.si);
                        pair_word <= mem_data;
                        pair_sel  <= sb(17 downto 2);
                        pair_ok   <= '1';
                        state     <= S_RUN;

                    when S_RUN_POP =>
                        if s_send_tvalid = '1' then
                            o_send_valid <= '1';
                            o_send_addr  <= std_logic_vector(cur.addr + shift_left(resize(send_idx, 32), 2));
                            o_send_data  <= s_send_tdata;
                            sends        <= sat_inc(sends);
                            cur.si       <= cur.si + 1;
                            state        <= S_RUN;
                        else
                            send_stall <= sat_inc(send_stall);
                        end if;

                    ----------------------------------------------------------------------------
                    -- The next entry, which the post-link step guarantees follows the block in
                    -- the code
                    ----------------------------------------------------------------------------

                    when S_NEXT_ENTRY =>
                        m := next_offset(cur.offset, cur.nsends);
                        if m >= table_size then
                            report_lost(REPORT_OFF_TABLE, cur.addr);
                            cur.valid <= '0';
                            state     <= ret_state;
                        else
                            enter_off <= m;
                            state     <= S_ENTER;
                        end if;

                    ----------------------------------------------------------------------------
                    -- go(target): a taken branch or a return from the kernel; find(target): the
                    -- same without counting a lookup or reporting. The cache first, then a
                    -- binary search of the index.
                    ----------------------------------------------------------------------------

                    when S_GO =>
                        if go_find = '0' then
                            lookups <= sat_inc(lookups);
                        end if;
                        if go_target = unsigned(OUTSIDE) then
                            if go_find = '0' then
                                report_lost(REPORT_LEFT_RANGE, go_target);
                            end if;
                            cur.valid <= '0';
                            state     <= ret_state;
                        else
                            state <= S_CACHE;
                        end if;

                    when S_CACHE =>
                        line := line_of(go_target);
                        if cache_valid(line) = '1' and cache_tag(line) = go_target then
                            cache_hits <= sat_inc(cache_hits);
                            enter_off  <= cache_off(line);
                            state      <= S_ENTER;
                        else
                            lo    <= (others => '0');
                            hi    <= index_count;
                            state <= S_SEARCH;
                        end if;

                    when S_SEARCH =>
                        if lo < hi then
                            m   := shift_right(lo + hi, 1);
                            mid <= m;
                            read_word(index_base + shift_left(m, 3), S_SEARCH_CMP);
                        else
                            state <= S_SKIP;
                        end if;

                    when S_SEARCH_CMP =>
                        if unsigned(mem_data) = go_target then
                            read_word(index_base + shift_left(mid, 3) + 4, S_SEARCH_OFF);
                        elsif unsigned(mem_data) < go_target then
                            lo    <= mid + 1;
                            state <= S_SEARCH;
                        else
                            hi    <= mid;
                            state <= S_SEARCH;
                        end if;

                    when S_SEARCH_OFF =>
                        line := line_of(go_target);
                        cache_tag(line)   <= go_target;
                        cache_off(line)   <= unsigned(mem_data);
                        cache_valid(line) <= '1';
                        enter_off         <= unsigned(mem_data);
                        state             <= S_ENTER;

                    -- In an untracked range, atoms are dropped until a branch reaches an entry
                    when S_SKIP =>
                        skipped := false;
                        for k in 0 to MAX_SKIPS - 1 loop
                            if k < unsigned(i_skip_count)
                               and skip_lo(k) <= go_target and go_target < skip_hi(k) then
                                skipped := true;
                            end if;
                        end loop;
                        if skipped then
                            cur         <= POSITION_NONE;
                            cur.valid   <= '1';
                            cur.addr    <= go_target;
                        else
                            if go_find = '0' then
                                report_lost(REPORT_NOT_A_BLOCK, go_target);
                            end if;
                            cur.valid <= '0';
                        end if;
                        state <= ret_state;

                    ----------------------------------------------------------------------------
                    -- enter(enter_off): read the entry's header (its address, then its counts),
                    -- start its block
                    ----------------------------------------------------------------------------

                    when S_ENTER =>
                        read_word(table_base + enter_off, S_ENTER_W0);

                    when S_ENTER_W0 =>
                        cur.addr <= unsigned(mem_data);
                        read_word(table_base + enter_off + 8, S_ENTER_W2);

                    when S_ENTER_W2 =>
                        cur.valid     <= '1';
                        cur.tracked   <= '1';
                        cur.offset    <= enter_off;
                        cur.count     <= unsigned(mem_data(14 downto 0));
                        cur.wp        <= mem_data(15);
                        cur.nsends    <= unsigned(mem_data(31 downto 16));
                        cur.si        <= (others => '0');
                        cur.pos       <= (others => '0');
                        pair_ok       <= '0';
                        o_visit_valid <= '1';
                        o_visit_addr  <= std_logic_vector(cur.addr);
                        blocks        <= sat_inc(blocks);
                        work_cnt      <= work_cycles;
                        state         <= S_WORK;

                    when S_WORK =>
                        if work_cnt = 0 then
                            state <= ret_state;
                        else
                            work_cnt <= work_cnt - 1;
                        end if;

                    ----------------------------------------------------------------------------
                    -- One memory read
                    ----------------------------------------------------------------------------

                    when S_MEM_REQ =>
                        mem_wait <= sat_inc(mem_wait);
                        if m_mem_arready = '1' then
                            arvalid <= '0';
                            state   <= S_MEM_RESP;
                        end if;

                    when S_MEM_RESP =>
                        if m_mem_rvalid = '1' then
                            mem_data <= m_mem_rdata;
                            state    <= mem_ret;
                        else
                            mem_wait <= sat_inc(mem_wait);
                        end if;

                end case;
            end if;
        end if;
    end process;

end architecture;
