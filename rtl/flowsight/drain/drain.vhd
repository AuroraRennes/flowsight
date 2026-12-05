library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;

-- Drain
--
-- Follows the compactor's events block by block through the HBNG block table
-- and takes each block's sends from the send FIFO, without doing anything with
-- them: the front end of the coprocessor alone, to measure how fast it can go
-- and where it falls behind. It does what InSight's model of it does
-- (insight/drain/drain.py), one step per state, and its testbench checks that
-- the two agree.
--
-- Table memory: 32-bit words on byte addresses, through an AXI4 read channel
-- cut down to one beat. One read is in flight at a time: entering a block
-- reads two words of its entry, a pair of send indices costs a read, and a
-- target cache miss a binary search of the index.

entity drain is
    generic (
        CACHE_LINES : positive := 256  -- target cache lines, a power of two
    );
    port (
        aclk    : in  std_logic;
        aresetn : in  std_logic;

        -- Configuration, held while running
        i_table_base  : in unsigned(31 downto 0);  -- where .hbngbbt starts
        i_table_size  : in unsigned(31 downto 0);  -- its size in bytes
        i_index_base  : in unsigned(31 downto 0);  -- where .hbngidx starts
        i_index_count : in unsigned(31 downto 0);  -- its records

        -- Events from the compactor
        s_event_tdata  : in  std_logic_vector(63 downto 0);
        s_event_tvalid : in  std_logic;
        s_event_tready : out std_logic;

        -- Send FIFO
        s_send_tdata  : in  std_logic_vector(63 downto 0);
        s_send_tvalid : in  std_logic;
        s_send_tready : out std_logic;

        -- Table memory
        m_mem_araddr  : out unsigned(31 downto 0);
        m_mem_arvalid : out std_logic;
        m_mem_arready : in  std_logic;
        m_mem_rdata   : in  std_logic_vector(31 downto 0);
        m_mem_rvalid  : in  std_logic;

        -- The walk, for checking, one-cycle pulses: each block entered, each
        -- send taken with its instruction's address, each report
        o_visit_valid  : out std_logic;
        o_visit_addr   : out unsigned(31 downto 0);
        o_send_valid   : out std_logic;
        o_send_addr    : out unsigned(31 downto 0);
        o_send_data    : out std_logic_vector(63 downto 0);
        o_report_valid : out std_logic;
        o_report_code  : out std_logic_vector(3 downto 0);
        o_report_addr  : out unsigned(31 downto 0);
        o_idle         : out std_logic;  -- waiting for an event

        -- Counters, saturating, cleared on reset
        o_events          : out unsigned(31 downto 0);
        o_blocks          : out unsigned(31 downto 0);  -- entered from their start
        o_sends           : out unsigned(31 downto 0);
        o_lookups         : out unsigned(31 downto 0);  -- branch targets
        o_cache_hits      : out unsigned(31 downto 0);
        o_mem_reads       : out unsigned(31 downto 0);
        o_mem_wait_cycles : out unsigned(31 downto 0);  -- waiting for the table memory
        o_send_stall      : out unsigned(31 downto 0);  -- cycles waiting for a send
        o_busy_cycles     : out unsigned(31 downto 0);  -- not waiting for an event
        o_reports         : out unsigned(31 downto 0);
        o_untracked_atoms : out unsigned(31 downto 0)   -- atoms with no known block
    );
end entity;

architecture rtl of drain is

    constant LINE_BITS : natural := clog2(CACHE_LINES);

    type state_t is (
        S_IDLE,
        -- atoms
        S_ATOM, S_ATOM_WP, S_ATOM_WP_NEXT, S_ATOM_END, S_ATOM_NEXT,
        -- execution at a target without a traced branch
        S_REENTER,
        -- subroutines, returning to ret_state
        S_RUN, S_RUN_IDX, S_RUN_POP,                           -- run_to(run_end)
        S_NEXT_ENTRY,                                          -- the next entry
        S_GO, S_CACHE, S_SEARCH, S_SEARCH_CMP, S_SEARCH_OFF,  -- go(target)
        S_ENTER, S_ENTER_W0, S_ENTER_W2,                       -- enter(enter_off)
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

    -- Subroutine arguments
    signal run_end   : unsigned(14 downto 0);
    signal go_target : unsigned(31 downto 0);
    signal enter_off : unsigned(31 downto 0);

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
    type addr_array_t is array (natural range <>) of unsigned(31 downto 0);
    signal cache_tag   : addr_array_t(0 to CACHE_LINES - 1);
    signal cache_off   : addr_array_t(0 to CACHE_LINES - 1);
    signal cache_valid : std_logic_vector(CACHE_LINES - 1 downto 0);

    -- Counters
    signal events, blocks, sends, lookups, cache_hits, mem_reads, mem_wait : unsigned(31 downto 0);
    signal send_stall, busy, reports, untracked_atoms                      : unsigned(31 downto 0);

    function line_of(target : unsigned(31 downto 0)) return natural is
    begin
        if LINE_BITS = 0 then
            return 0;
        end if;
        return to_integer(target(LINE_BITS + 1 downto 2));
    end function;

begin

    s_event_tready <= '1' when state = S_IDLE else '0';
    s_send_tready  <= '1' when state = S_RUN_POP else '0';
    m_mem_arvalid  <= arvalid;
    o_idle         <= '1' when state = S_IDLE else '0';

    o_events          <= events;
    o_blocks          <= blocks;
    o_sends           <= sends;
    o_lookups         <= lookups;
    o_cache_hits      <= cache_hits;
    o_mem_reads       <= mem_reads;
    o_mem_wait_cycles <= mem_wait;
    o_send_stall      <= send_stall;
    o_busy_cycles     <= busy;
    o_reports         <= reports;
    o_untracked_atoms <= untracked_atoms;

    walk : process(aclk)
        variable e          : std_logic;
        variable has_target : boolean;
        variable idx        : unsigned(15 downto 0);
        variable line       : natural range 0 to CACHE_LINES - 1;
        variable m          : unsigned(31 downto 0);
        variable sb         : unsigned(17 downto 0);

        procedure report_lost(code : std_logic_vector(3 downto 0); addr : unsigned(31 downto 0)) is
        begin
            o_report_valid <= '1';
            o_report_code  <= code;
            o_report_addr  <= addr;
            reports        <= sat_inc(reports);
        end procedure;

        procedure read_word(addr : unsigned(31 downto 0); ret : state_t) is
        begin
            m_mem_araddr <= addr;
            arvalid      <= '1';
            mem_ret      <= ret;
            mem_reads    <= sat_inc(mem_reads);
            state        <= S_MEM_REQ;
        end procedure;

        procedure call_go(target : unsigned(31 downto 0); ret : state_t) is
        begin
            go_target <= target;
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
                arvalid         <= '0';
                pair_ok         <= '0';
                cache_valid     <= (others => '0');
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
                untracked_atoms <= (others => '0');
            else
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
                                when others =>
                                    -- EXCEPTION, OVERFLOW, LOST, CONTEXT, ERROR: lost until the
                                    -- next target
                                    cur.valid <= '0';
                            end case;
                        end if;

                    ----------------------------------------------------------------------------
                    -- Atoms. Each one ends a block whose last instruction is a waypoint; the
                    -- blocks before it without one run to their end and take no atom. N moves
                    -- to the next entry, E to the entry at the target.
                    ----------------------------------------------------------------------------

                    when S_ATOM =>
                        if cur.valid = '0' then
                            untracked_atoms <= sat_inc(untracked_atoms);
                            if has_target then
                                call_go(ev_addr, S_ATOM_NEXT);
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
                            call_go(ev_addr, S_ATOM_NEXT);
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

                    -- Execution is at ev_addr without a traced branch
                    when S_REENTER =>
                        call_go(ev_addr, S_IDLE);

                    ----------------------------------------------------------------------------
                    -- run_to(run_end): take the sends before instruction run_end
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
                                m := i_table_base + cur.offset + shift_left(resize(sb(17 downto 2), 32), 2);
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
                            o_send_addr  <= cur.addr + shift_left(resize(send_idx, 32), 2);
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
                        if m >= i_table_size then
                            report_lost(REPORT_OFF_TABLE, cur.addr);
                            cur.valid <= '0';
                            state     <= ret_state;
                        else
                            enter_off <= m;
                            state     <= S_ENTER;
                        end if;

                    ----------------------------------------------------------------------------
                    -- go(target): a taken branch, or execution at a target. The cache first,
                    -- then a binary search of the index.
                    ----------------------------------------------------------------------------

                    when S_GO =>
                        lookups <= sat_inc(lookups);
                        if go_target = unsigned(OUTSIDE) then
                            report_lost(REPORT_LEFT_RANGE, go_target);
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
                            hi    <= i_index_count;
                            state <= S_SEARCH;
                        end if;

                    when S_SEARCH =>
                        if lo < hi then
                            m   := shift_right(lo + hi, 1);
                            mid <= m;
                            read_word(i_index_base + shift_left(m, 3), S_SEARCH_CMP);
                        else
                            report_lost(REPORT_NOT_A_BLOCK, go_target);
                            cur.valid <= '0';
                            state     <= ret_state;
                        end if;

                    when S_SEARCH_CMP =>
                        if unsigned(mem_data) = go_target then
                            read_word(i_index_base + shift_left(mid, 3) + 4, S_SEARCH_OFF);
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

                    ----------------------------------------------------------------------------
                    -- enter(enter_off): read the entry's header (its address, then its counts),
                    -- start its block
                    ----------------------------------------------------------------------------

                    when S_ENTER =>
                        read_word(i_table_base + enter_off, S_ENTER_W0);

                    when S_ENTER_W0 =>
                        cur.addr <= unsigned(mem_data);
                        read_word(i_table_base + enter_off + 8, S_ENTER_W2);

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
                        o_visit_addr  <= cur.addr;
                        blocks        <= sat_inc(blocks);
                        state         <= ret_state;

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
