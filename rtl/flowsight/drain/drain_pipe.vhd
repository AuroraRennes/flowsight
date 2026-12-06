library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;

-- Pipelined drain
--
-- Reads two tables the post-link step emits, written by the PS into the
-- drain's memories:
--   .hbngrank  one bit per instruction, set where a block starts, and per
--              group of 64 bits the block starts before it: an address's
--              entry is the count plus the bits set below it;
--   .hbngruns  per entry, the entries up to the end of its run (the next one
--              ending in a waypoint) and the run's sends.
--
-- Gives one item per event: the entries it ran, first to last, and their
-- sends. An atom reads one run record (N goes on after the run, E to the
-- target's entry). An exception takes the block it cuts whole; the kernel
-- must then come back to the exception's address (REPORT_RETURNED if not).
-- One walker for now, one state per step.

entity drain_pipe is
    generic (
        MAX_GROUPS     : positive := 2 ** 14;  -- rank groups of 64 instructions
        MAX_ENTRIES    : positive := 2 ** 17;  -- run records
        MAX_SKIPS      : positive := 8;        -- untracked ranges
        RANK_LATENCY   : positive := 3;        -- cycles from a rank read to its result
        RECORD_LATENCY : positive := 2         -- the same for a run record
    );
    port (
        aclk    : in  std_logic;
        aresetn : in  std_logic;

        -- Configuration, held while running
        i_rank_base : in unsigned(31 downto 0);  -- the first instruction the rank covers
        i_rank_size : in unsigned(31 downto 0);  -- its instructions
        i_entries   : in unsigned(31 downto 0);  -- the run records

        -- The tables, written one word at a time (TABLE_RANK_BITS, TABLE_RANK_COUNTS, TABLE_RUNS)
        i_table_we   : in std_logic;
        i_table_sel  : in std_logic_vector(1 downto 0);
        i_table_addr : in unsigned(31 downto 0);
        i_table_data : in std_logic_vector(63 downto 0);

        -- Untracked ranges [lo, hi), written one at a time after reset
        i_skip_we    : in std_logic;
        i_skip_sel   : in natural range 0 to MAX_SKIPS - 1;
        i_skip_lo    : in unsigned(31 downto 0);
        i_skip_hi    : in unsigned(31 downto 0);
        i_skip_count : in natural range 0 to MAX_SKIPS;

        -- Events from the compactor
        s_event_tdata  : in  std_logic_vector(63 downto 0);
        s_event_tvalid : in  std_logic;
        s_event_tready : out std_logic;

        -- Items: the first entry (127:96), the last (95:64), the sends (63:32), and bit 0 set when
        -- the first entry is the one an exception cut, whose visit and sends the item before took
        m_item_tdata  : out std_logic_vector(127 downto 0);
        m_item_tvalid : out std_logic;
        m_item_tready : in  std_logic;

        -- Reports, one-cycle pulses: the trace and the tables disagree, the position is lost
        o_report_valid : out std_logic;
        o_report_code  : out std_logic_vector(3 downto 0);
        o_report_addr  : out unsigned(31 downto 0);  -- an address, or an entry for REPORT_OFF_TABLE
        o_idle         : out std_logic;              -- waiting for an event

        -- Counters, saturating, cleared on reset
        o_events          : out unsigned(31 downto 0);
        o_items           : out unsigned(31 downto 0);
        o_lookups         : out unsigned(31 downto 0);  -- rank reads
        o_records         : out unsigned(31 downto 0);  -- run record reads
        o_item_stall      : out unsigned(31 downto 0);  -- cycles waiting to give an item
        o_busy_cycles     : out unsigned(31 downto 0);  -- not waiting for an event
        o_reports         : out unsigned(31 downto 0);
        o_untracked_atoms : out unsigned(31 downto 0)   -- atoms with no known block
    );
end entity;

architecture rtl of drain_pipe is

    type state_t is (
        S_IDLE,
        S_ATOM, S_ATOM_REC, S_ATOM_NEXT, S_ITEM,
        S_CUT_RANK, S_CUT_RUN, S_CUT_BOUNDARY, S_CUT_AFTER, S_CUT_OWN, S_CUT_OWN_REC, S_CUT_INSIDE,
        S_GO, S_GO_DONE, S_RANK, S_RANK_WAIT, S_RANK_DONE, S_REC_WAIT,
        S_EMIT
    );

    signal state    : state_t;
    signal go_ret   : state_t;
    signal rank_ret : state_t;
    signal rec_ret  : state_t;

    -- Where execution is: an entry, or untracked code at addr
    type spot_t is record
        valid   : std_logic;
        tracked : std_logic;
        k       : unsigned(31 downto 0);
        resumed : std_logic;              -- an exception cut the entry, the item before took it
        taken   : unsigned(15 downto 0);  -- the entry's own sends, when resumed
        addr    : unsigned(31 downto 0);
    end record;

    constant SPOT_NONE : spot_t := (
        valid   => '0',
        tracked => '0',
        k       => (others => '0'),
        resumed => '0',
        taken   => (others => '0'),
        addr    => (others => '0')
    );

    function spot_at(k : unsigned(31 downto 0)) return spot_t is
        variable s : spot_t := SPOT_NONE;
    begin
        s.valid   := '1';
        s.tracked := '1';
        s.k       := k;
        return s;
    end function;

    -- The block starts before instruction pos of a rank group: its count plus its bits set below
    function starts_before(bits : std_logic_vector(63 downto 0); count : unsigned(31 downto 0);
                           pos : unsigned(5 downto 0)) return unsigned is
        variable n : unsigned(31 downto 0) := count;
    begin
        for b in 0 to 63 loop
            if b < to_integer(pos) and bits(b) = '1' then
                n := n + 1;
            end if;
        end loop;
        return n;
    end function;

    function record_length(word : std_logic_vector(16 downto 0)) return unsigned is
    begin
        return unsigned(word(5 downto 0));
    end function;

    function record_sends(word : std_logic_vector(16 downto 0)) return unsigned is
    begin
        return unsigned(word(16 downto 6));
    end function;

    signal ev_kind  : std_logic_vector(2 downto 0);
    signal ev_count : unsigned(4 downto 0);
    signal ev_bits  : std_logic_vector(23 downto 0);
    signal ev_addr  : unsigned(31 downto 0);
    signal atom_i   : unsigned(4 downto 0);

    signal where : spot_t;
    signal cut   : spot_t;  -- where the exception being handled found execution

    -- After an exception: its address, where execution resumes, and whether it cut a block
    signal resume_valid  : std_logic;
    signal resume_addr   : unsigned(31 downto 0);
    signal resume_spot   : spot_t;
    signal resume_inside : std_logic;

    -- The item being built
    signal it_started : std_logic;
    signal it_first   : unsigned(31 downto 0);
    signal it_last    : unsigned(31 downto 0);
    signal it_sends   : unsigned(31 downto 0);
    signal it_resumed : std_logic;
    signal item_flags : std_logic_vector(31 downto 0);

    signal go_target : unsigned(31 downto 0);

    -- A rank read: split (where an exception falls) or lookup (the entry starting there)
    signal rank_addr  : unsigned(31 downto 0);
    signal rank_split : std_logic;
    signal rank_i     : unsigned(29 downto 0);  -- the instruction
    signal rank_bits  : std_logic_vector(63 downto 0);
    signal rank_count : unsigned(31 downto 0);
    signal rk_ok      : std_logic;              -- lookup: a block starts there; split: in range
    signal rk_j       : unsigned(31 downto 0);  -- the entry starting there, or containing it
    signal rk_edge    : std_logic;              -- split: on a block boundary

    signal rec_idx   : unsigned(31 downto 0);
    signal rec_word  : std_logic_vector(16 downto 0);
    signal rec_len   : unsigned(5 downto 0);
    signal rec_sends : unsigned(10 downto 0);

    -- The exception's run, from the cut entry
    signal run_end   : unsigned(31 downto 0);
    signal run_sends : unsigned(10 downto 0);
    signal cut_after : unsigned(10 downto 0);  -- the sends of the run after the cut block
    signal cut_own   : unsigned(10 downto 0);  -- the cut block's own sends

    signal wait_cnt : natural range 0 to 255;

    type bits_array_t is array (natural range <>) of std_logic_vector(63 downto 0);
    type count_array_t is array (natural range <>) of unsigned(31 downto 0);
    type run_array_t is array (natural range <>) of std_logic_vector(16 downto 0);
    signal rank_mem  : bits_array_t(0 to MAX_GROUPS - 1);
    signal count_mem : count_array_t(0 to MAX_GROUPS - 1);
    signal run_mem   : run_array_t(0 to MAX_ENTRIES - 1);

    -- Untracked ranges (.hbngskip)
    type addr_array_t is array (natural range <>) of unsigned(31 downto 0);
    signal skip_lo : addr_array_t(0 to MAX_SKIPS - 1);
    signal skip_hi : addr_array_t(0 to MAX_SKIPS - 1);

    function in_skips(addr : unsigned(31 downto 0); lo, hi : addr_array_t; count : natural)
        return boolean is
    begin
        for s in lo'range loop
            if s < count and lo(s) <= addr and addr < hi(s) then
                return true;
            end if;
        end loop;
        return false;
    end function;

    signal events, items, lookups, records, item_stall : unsigned(31 downto 0);
    signal busy, reports, untracked_atoms              : unsigned(31 downto 0);

begin

    s_event_tready <= '1' when state = S_IDLE else '0';
    m_item_tvalid  <= '1' when state = S_EMIT else '0';
    item_flags     <= (0 => it_resumed, others => '0');
    m_item_tdata   <= std_logic_vector(it_first) & std_logic_vector(it_last)
                      & std_logic_vector(it_sends) & item_flags;
    o_idle         <= '1' when state = S_IDLE else '0';

    o_events          <= events;
    o_items           <= items;
    o_lookups         <= lookups;
    o_records         <= records;
    o_item_stall      <= item_stall;
    o_busy_cycles     <= busy;
    o_reports         <= reports;
    o_untracked_atoms <= untracked_atoms;

    tables : process(aclk)
    begin
        if rising_edge(aclk) then
            if i_table_we = '1' then
                case i_table_sel is
                    when TABLE_RANK_BITS =>
                        if i_table_addr < MAX_GROUPS then
                            rank_mem(to_integer(i_table_addr)) <= i_table_data;
                        end if;
                    when TABLE_RANK_COUNTS =>
                        if i_table_addr < MAX_GROUPS then
                            count_mem(to_integer(i_table_addr)) <=
                                unsigned(i_table_data(31 downto 0));
                        end if;
                    when TABLE_RUNS =>
                        if i_table_addr < MAX_ENTRIES then
                            run_mem(to_integer(i_table_addr)) <= i_table_data(16 downto 0);
                        end if;
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

    walk : process(aclk)
        variable e          : std_logic;
        variable has_target : boolean;
        variable diff       : unsigned(31 downto 0);
        variable i          : unsigned(29 downto 0);
        variable before     : unsigned(31 downto 0);
        variable starts     : std_logic;
        variable last       : unsigned(31 downto 0);
        variable k, j       : unsigned(31 downto 0);
        variable addr       : unsigned(31 downto 0);

        procedure report_lost(code : std_logic_vector(3 downto 0); addr : unsigned(31 downto 0)) is
        begin
            o_report_valid <= '1';
            o_report_code  <= code;
            o_report_addr  <= addr;
            reports        <= sat_inc(reports);
        end procedure;

        procedure call_go(target : unsigned(31 downto 0); ret : state_t) is
        begin
            go_target <= target;
            go_ret    <= ret;
            state     <= S_GO;
        end procedure;

        procedure read_rank(addr : unsigned(31 downto 0); split : std_logic; ret : state_t) is
        begin
            rank_addr  <= addr;
            rank_split <= split;
            rank_ret   <= ret;
            lookups    <= sat_inc(lookups);
            state      <= S_RANK;
        end procedure;

        procedure read_record(idx : unsigned(31 downto 0); ret : state_t) is
        begin
            rec_idx  <= idx;
            rec_ret  <= ret;
            records  <= sat_inc(records);
            if idx < MAX_ENTRIES then
                rec_word <= run_mem(to_integer(idx));
            else
                rec_word <= (others => '0');
            end if;
            wait_cnt <= RECORD_LATENCY - 1;
            state    <= S_REC_WAIT;
        end procedure;

        procedure give_item(first, last : unsigned(31 downto 0); sends : unsigned;
                            resumed : std_logic) is
        begin
            it_first   <= first;
            it_last    <= last;
            it_sends   <= resize(sends, 32);
            it_resumed <= resumed;
            state      <= S_EMIT;
        end procedure;
    begin
        if rising_edge(aclk) then
            o_report_valid <= '0';

            if aresetn = '0' then
                state           <= S_IDLE;
                go_ret          <= S_IDLE;
                rank_ret        <= S_IDLE;
                rec_ret         <= S_IDLE;
                where           <= SPOT_NONE;
                cut             <= SPOT_NONE;
                resume_valid    <= '0';
                resume_spot     <= SPOT_NONE;
                resume_inside   <= '0';
                it_started      <= '0';
                skip_lo         <= (others => (others => '0'));
                skip_hi         <= (others => (others => '0'));
                events          <= (others => '0');
                items           <= (others => '0');
                lookups         <= (others => '0');
                records         <= (others => '0');
                item_stall      <= (others => '0');
                busy            <= (others => '0');
                reports         <= (others => '0');
                untracked_atoms <= (others => '0');
            else
                if i_skip_we = '1' then
                    skip_lo(i_skip_sel) <= i_skip_lo;
                    skip_hi(i_skip_sel) <= i_skip_hi;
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
                        addr := unsigned(s_event_tdata(31 downto 0));
                        if s_event_tvalid = '1' then
                            events     <= sat_inc(events);
                            ev_kind    <= s_event_tdata(63 downto 61);
                            ev_count   <= unsigned(s_event_tdata(60 downto 56));
                            ev_bits    <= s_event_tdata(55 downto 32);
                            ev_addr    <= addr;
                            atom_i     <= (others => '0');
                            it_started <= '0';
                            it_sends   <= (others => '0');
                            case s_event_tdata(63 downto 61) is
                                when KIND_BRANCH | KIND_ATOMS =>
                                    if unsigned(s_event_tdata(60 downto 56)) /= 0 then
                                        state <= S_ATOM;
                                    elsif s_event_tdata(63 downto 61) = KIND_BRANCH then
                                        resume_valid <= '0';
                                        if resume_valid = '1' and resume_addr = addr
                                           and resume_spot.valid = '1' then
                                            where <= resume_spot;
                                        else
                                            if resume_valid = '1' and resume_addr /= addr
                                               and resume_inside = '1' then
                                                report_lost(REPORT_RETURNED, addr);
                                            end if;
                                            call_go(addr, S_IDLE);
                                        end if;
                                    end if;
                                when KIND_EXCEPTION =>
                                    where         <= SPOT_NONE;
                                    resume_valid  <= '1';
                                    resume_addr   <= addr;
                                    resume_inside <= '0';
                                    if where.valid = '0' then
                                        resume_spot <= SPOT_NONE;
                                    elsif where.tracked = '0' then
                                        resume_spot       <= SPOT_NONE;
                                        resume_spot.valid <= '1';
                                        resume_spot.addr  <= addr;
                                    else
                                        cut <= where;
                                        read_rank(addr, '1', S_CUT_RANK);
                                    end if;
                                when others =>
                                    where        <= SPOT_NONE;
                                    resume_valid <= '0';
                            end case;
                        end if;

                    -- Atoms

                    when S_ATOM =>
                        if where.valid = '0' or where.tracked = '0' then
                            untracked_atoms <= sat_inc(untracked_atoms);
                            if has_target then
                                call_go(ev_addr, S_ATOM_NEXT);
                            else
                                state <= S_ATOM_NEXT;
                            end if;
                        else
                            read_record(where.k, S_ATOM_REC);
                        end if;

                    when S_ATOM_REC =>
                        if it_started = '0' then
                            it_started <= '1';
                            it_first   <= where.k;
                            it_resumed <= where.resumed;
                            it_sends   <= resize(rec_sends, 32) - resize(where.taken, 32);
                        else
                            it_sends <= it_sends + resize(rec_sends, 32) - resize(where.taken, 32);
                        end if;
                        last    := where.k + resize(rec_len, 32);
                        it_last <= last;
                        if e = '0' then
                            if last + 1 >= i_entries then
                                report_lost(REPORT_OFF_TABLE, last);
                                where <= SPOT_NONE;
                                state <= S_ITEM;
                            else
                                where <= spot_at(last + 1);
                                state <= S_ATOM_NEXT;
                            end if;
                        elsif has_target then
                            call_go(ev_addr, S_ATOM_NEXT);
                        else
                            report_lost(REPORT_NO_TARGET, last);
                            where <= SPOT_NONE;
                            state <= S_ITEM;
                        end if;

                    when S_ATOM_NEXT =>
                        if atom_i = ev_count - 1 then
                            state <= S_ITEM;
                        else
                            atom_i <= atom_i + 1;
                            state  <= S_ATOM;
                        end if;

                    when S_ITEM =>
                        if it_started = '1' then
                            state <= S_EMIT;
                        else
                            state <= S_IDLE;
                        end if;

                    -- Exceptions

                    when S_CUT_RANK =>
                        read_record(cut.k, S_CUT_RUN);

                    when S_CUT_RUN =>
                        k         := cut.k;
                        j         := rk_j;
                        last      := k + resize(rec_len, 32);
                        run_end   <= last;
                        run_sends <= rec_sends;
                        if rk_ok = '1' and rk_edge = '1'
                           and ((k < j and j <= last) or (j = k and cut.resumed = '0')) then
                            if j > k then
                                read_record(j, S_CUT_BOUNDARY);
                            else
                                resume_spot <= spot_at(j);
                                state       <= S_IDLE;
                            end if;
                        elsif rk_ok = '1' and rk_edge = '0' and k <= j and j <= last then
                            if j < last then
                                read_record(j + 1, S_CUT_AFTER);
                            else
                                cut_after <= (others => '0');
                                state     <= S_CUT_OWN;
                            end if;
                        else
                            report_lost(REPORT_PAST_BLOCK, ev_addr);
                            resume_valid <= '0';
                            state        <= S_IDLE;
                        end if;

                    when S_CUT_BOUNDARY =>
                        resume_spot <= spot_at(rk_j);
                        give_item(cut.k, rk_j - 1, run_sends - rec_sends - cut.taken(10 downto 0),
                                  cut.resumed);

                    when S_CUT_AFTER =>
                        cut_after <= rec_sends;
                        state     <= S_CUT_OWN;

                    when S_CUT_OWN =>
                        if rk_j > cut.k then
                            read_record(rk_j, S_CUT_OWN_REC);
                        else
                            cut_own <= run_sends - cut_after;
                            state   <= S_CUT_INSIDE;
                        end if;

                    when S_CUT_OWN_REC =>
                        cut_own <= rec_sends - cut_after;
                        state   <= S_CUT_INSIDE;

                    when S_CUT_INSIDE =>
                        resume_spot         <= spot_at(rk_j);
                        resume_spot.resumed <= '1';
                        resume_spot.taken   <= resize(cut_own, 16);
                        resume_inside       <= '1';
                        give_item(cut.k, rk_j, run_sends - cut_after - cut.taken(10 downto 0),
                                  cut.resumed);

                    -- go(go_target)

                    when S_GO =>
                        if go_target = unsigned(OUTSIDE) then
                            lookups <= sat_inc(lookups);
                            report_lost(REPORT_LEFT_RANGE, go_target);
                            where <= SPOT_NONE;
                            state <= go_ret;
                        else
                            read_rank(go_target, '0', S_GO_DONE);
                        end if;

                    when S_GO_DONE =>
                        if rk_ok = '1' then
                            where <= spot_at(rk_j);
                        elsif in_skips(go_target, skip_lo, skip_hi, i_skip_count) then
                            where       <= SPOT_NONE;
                            where.valid <= '1';
                            where.addr  <= go_target;
                        else
                            report_lost(REPORT_NOT_A_BLOCK, go_target);
                            where <= SPOT_NONE;
                        end if;
                        state <= go_ret;

                    -- Rank reads

                    when S_RANK =>
                        diff   := rank_addr - i_rank_base;
                        i      := diff(31 downto 2);
                        rank_i <= i;
                        rk_ok  <= '0';
                        if diff(1 downto 0) /= "00" or i > i_rank_size
                           or (rank_split = '0' and i = i_rank_size) then
                            state <= rank_ret;
                        elsif i = i_rank_size then
                            rk_ok   <= '1';
                            rk_j    <= i_entries;
                            rk_edge <= '1';
                            state   <= rank_ret;
                        else
                            if i(29 downto 6) < MAX_GROUPS then
                                rank_bits  <= rank_mem(to_integer(i(29 downto 6)));
                                rank_count <= count_mem(to_integer(i(29 downto 6)));
                            else
                                rank_bits  <= (others => '0');
                                rank_count <= (others => '0');
                            end if;
                            wait_cnt <= RANK_LATENCY - 1;
                            state    <= S_RANK_WAIT;
                        end if;

                    when S_RANK_WAIT =>
                        if wait_cnt = 0 then
                            state <= S_RANK_DONE;
                        else
                            wait_cnt <= wait_cnt - 1;
                        end if;

                    when S_RANK_DONE =>
                        before := starts_before(rank_bits, rank_count, rank_i(5 downto 0));
                        starts := rank_bits(to_integer(rank_i(5 downto 0)));
                        if rank_split = '1' then
                            rk_ok   <= '1';
                            rk_edge <= starts;
                            if starts = '1' then
                                rk_j <= before;
                            else
                                rk_j <= before - 1;
                            end if;
                        else
                            rk_ok <= starts;
                            rk_j  <= before;
                        end if;
                        state <= rank_ret;

                    when S_REC_WAIT =>
                        if wait_cnt = 0 then
                            rec_len   <= record_length(rec_word);
                            rec_sends <= record_sends(rec_word);
                            state     <= rec_ret;
                        else
                            wait_cnt <= wait_cnt - 1;
                        end if;

                    -- The item out

                    when S_EMIT =>
                        if m_item_tready = '1' then
                            items <= sat_inc(items);
                            state <= S_IDLE;
                        else
                            item_stall <= sat_inc(item_stall);
                        end if;

                end case;
            end if;
        end if;
    end process;

end architecture;
