library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;

-- Pipelined drain
--
-- Reads two tables the post-link step emits, written by the PS:
--   .hbngrank  where blocks start, held by drain_rank;
--   .hbngruns  per entry, the entries up to the end of its run (the next one
--              ending in a waypoint) and the run's sends, held by drain_runs.
--
-- Gives one item per event: the entries it ran, first to last, and their
-- sends. An atom reads one run record (N goes on after the run, E to the
-- target's entry). An exception takes the block it cuts whole; the kernel
-- must then come back to the exception's address (REPORT_RETURNED if not).
--
-- Processes:
--   take     events go to WALKERS walkers in rotation;
--   grant    one rank read and RECORD_PORTS record reads a cycle, oldest first;
--   walker   walks one event, then waits to give it;
--   give     holds the token: where execution is after the events given so
--            far; its walker gives its reports and item, then passes it on.
-- A walker waits for the token before starting, except after a branch's E:
-- it starts at once at that target, which the branch leaves for it to look
-- up. If the walk before stopped short of the target, it walks again.
--
-- Walker states, per event (S_GO when a target is still to look up; an event
-- taken from the token first looks up the one the branch before it left):
--   atoms      [S_GO] S_RUN per atom in a block, S_DONE
--   exception  [S_GO] S_CUT_SPLIT S_CUT_RUN [S_CUT_AFTER] [S_CUT_OWN] S_DONE
--   return     [S_GO] [S_GO] S_DONE (the second for the return's own target)

entity drain_pipe is
    generic (
        MAX_GROUPS     : positive := 2 ** 14;  -- rank groups of 64 instructions
        MAX_ENTRIES    : positive := 2 ** 17;  -- run records
        MAX_SKIPS      : positive := 8;        -- untracked ranges
        WALKERS        : positive := 8;        -- events walked at once
        RECORD_PORTS   : positive := 2;        -- run record reads per cycle
        RANK_LATENCY   : positive := 3;        -- cycles from a rank read to its result
        RECORD_LATENCY : positive := 3         -- the same for a run record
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
        o_too_large    : out std_logic;              -- i_entries past MAX_ENTRIES: no event taken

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

    -- Entry numbers, 0 to MAX_ENTRIES (the rank's end answers i_entries)
    constant ENTRY_BITS : positive := clog2(MAX_ENTRIES + 1);
    subtype entry_t is unsigned(ENTRY_BITS - 1 downto 0);

    type state_t is (
        S_FREE, S_TOKEN, S_GO, S_RUN,
        S_CUT_SPLIT, S_CUT_RUN, S_CUT_AFTER, S_CUT_OWN,
        S_DONE
    );

    -- Where execution is: an entry, untracked code at addr, or a branch to addr not looked up yet
    type spot_t is record
        valid    : std_logic;
        tracked  : std_logic;
        k        : entry_t;
        resumed  : std_logic;              -- an exception cut the entry, the item before took it
        taken    : unsigned(15 downto 0);  -- the entry's own sends, when resumed
        addr     : unsigned(31 downto 0);
        owed     : std_logic;              -- the lookup of addr is still to do
        resolved : std_logic;              -- addr looked up while waiting for an event
    end record;

    constant SPOT_NONE : spot_t := ('0', '0', (others => '0'), '0', (others => '0'), (others => '0'),
                                    '0', '0');

    function spot_at(k : unsigned) return spot_t is
        variable s : spot_t := SPOT_NONE;
    begin
        s.valid   := '1';
        s.tracked := '1';
        s.k       := resize(k, ENTRY_BITS);
        return s;
    end function;

    function spot_untracked(addr : unsigned(31 downto 0)) return spot_t is
        variable s : spot_t := SPOT_NONE;
    begin
        s.valid := '1';
        s.addr  := addr;
        return s;
    end function;

    function spot_owed(addr : unsigned(31 downto 0)) return spot_t is
        variable s : spot_t := SPOT_NONE;
    begin
        s.owed := '1';
        s.addr := addr;
        return s;
    end function;

    -- After an exception: its address, where execution resumes, and whether it cut a block
    type resume_t is record
        valid  : std_logic;
        addr   : unsigned(31 downto 0);
        spot   : spot_t;
        inside : std_logic;
    end record;

    constant RESUME_NONE : resume_t := ('0', (others => '0'), SPOT_NONE, '0');

    type report_t is record
        code : std_logic_vector(3 downto 0);
        addr : unsigned(31 downto 0);
    end record;

    type reports_t is array (0 to 3) of report_t;

    type walker_t is record
        state : state_t;
        asked : std_logic;  -- the read of this state is granted, its answer not in yet

        -- The read the walker wants, registered from its state for grant
        want_rank  : std_logic;
        want_rec   : std_logic;
        rank_addr  : unsigned(31 downto 0);
        rank_split : std_logic;
        rec_entry  : entry_t;

        -- The event
        kind   : std_logic_vector(2 downto 0);
        count  : unsigned(4 downto 0);
        bits   : std_logic_vector(23 downto 0);
        addr   : unsigned(31 downto 0);
        atoms     : std_logic_vector(23 downto 0);  -- bits from the atom walked on, shifted down
        left      : unsigned(4 downto 0);           -- the atoms from it on
        last_atom : std_logic;                      -- it is the last

        early     : std_logic;              -- started at the branch target, before the token
        early_rep : natural range 0 to 4;   -- reports of that target's lookup
        target    : unsigned(31 downto 0);  -- that target, or the one looked up with no event
        carried   : std_logic;              -- started from the token
        idle_go   : std_logic;              -- no event: looking up the target the token owes

        go_target : unsigned(31 downto 0);
        go_ends   : std_logic;              -- the lookup is the event's last step

        where  : spot_t;
        cut    : spot_t;  -- where the exception found execution
        resume : resume_t;

        -- The item
        it_started : std_logic;
        it_first   : entry_t;
        it_last    : entry_t;
        it_sends   : unsigned(31 downto 0);
        it_resumed : std_logic;

        reports   : reports_t;
        nreports  : natural range 0 to 4;
        untracked : unsigned(5 downto 0);

        -- The exception's split and run
        rk_ok     : std_logic;
        rk_j      : entry_t;                -- the entry the exception falls in
        rk_start  : std_logic;              -- at its start
        run_sends : unsigned(10 downto 0);  -- the run's, from the cut entry
        cut_after : unsigned(10 downto 0);  -- the run's after the block the exception falls in
    end record;

    constant WALKER_FREE : walker_t := (
        state      => S_FREE,
        asked      => '0',
        want_rank  => '0',
        want_rec   => '0',
        rank_addr  => (others => '0'),
        rank_split => '0',
        rec_entry  => (others => '0'),
        kind       => (others => '0'),
        count      => (others => '0'),
        bits       => (others => '0'),
        addr       => (others => '0'),
        atoms      => (others => '0'),
        left       => (others => '0'),
        last_atom  => '0',
        early      => '0',
        early_rep  => 0,
        target     => (others => '0'),
        carried    => '0',
        idle_go    => '0',
        go_target  => (others => '0'),
        go_ends    => '0',
        where      => SPOT_NONE,
        cut        => SPOT_NONE,
        resume     => RESUME_NONE,
        it_started => '0',
        it_first   => (others => '0'),
        it_last    => (others => '0'),
        it_sends   => (others => '0'),
        it_resumed => '0',
        reports    => (others => ((others => '0'), (others => '0'))),
        nreports   => 0,
        untracked  => (others => '0'),
        rk_ok      => '0',
        rk_j       => (others => '0'),
        rk_start   => '0',
        run_sends  => (others => '0'),
        cut_after  => (others => '0')
    );

    type walkers_t is array (0 to WALKERS - 1) of walker_t;

    -- The event walks atoms
    function walks(data : std_logic_vector(63 downto 0)) return boolean is
    begin
        return (data(63 downto 61) = KIND_BRANCH or data(63 downto 61) = KIND_ATOMS)
               and data(60 downto 56) /= "00000";
    end function;

    -- Its atoms end with an E: the next event can start at its target
    function ends_taken(data : std_logic_vector(63 downto 0)) return boolean is
        variable n : natural := to_integer(unsigned(data(60 downto 56)));
    begin
        return data(63 downto 61) = KIND_BRANCH and n > 0 and n <= 24 and data(31 + n) = '1';
    end function;

    -- The reads a walker asks for in its state
    function wants_rank(x : walker_t) return boolean is
    begin
        return (x.state = S_GO or x.state = S_CUT_SPLIT) and x.asked = '0';
    end function;

    function wants_record(x : walker_t) return boolean is
    begin
        return (x.state = S_RUN or x.state = S_CUT_RUN or x.state = S_CUT_AFTER or x.state = S_CUT_OWN)
               and x.asked = '0';
    end function;

    function record_entry(x : walker_t) return unsigned is
    begin
        case x.state is
            when S_RUN     => return x.where.k;
            when S_CUT_RUN => return x.cut.k;
            when S_CUT_AFTER =>
                if x.rk_start = '1' then
                    return x.rk_j;
                end if;
                return x.rk_j + 1;
            when others => return x.rk_j;
        end case;
    end function;

    -- The early start was right: the walk before ended at the branch target
    function early_right(x : walker_t; tok : spot_t) return boolean is
    begin
        return x.early = '0' or ((tok.owed = '1' or tok.resolved = '1') and tok.addr = x.target);
    end function;

    -- Reports already given: the target looked up with no event reported then
    function early_skip(x : walker_t; tok : spot_t) return natural is
    begin
        if x.early = '1' and tok.resolved = '1' then
            return x.early_rep;
        end if;
        return 0;
    end function;

    -- What the token's walker x does, with given of its reports given: walk again (its early
    -- start was wrong), give a report, give its item, or pass the token on
    function gives_redo(x : walker_t; tok : spot_t) return boolean is
    begin
        return x.state = S_DONE and not early_right(x, tok);
    end function;

    function gives_rep(x : walker_t; tok : spot_t; given : natural) return boolean is
    begin
        return x.state = S_DONE and early_right(x, tok) and given + early_skip(x, tok) < x.nreports;
    end function;

    function gives_item(x : walker_t; tok : spot_t; given : natural) return boolean is
    begin
        return x.state = S_DONE and early_right(x, tok) and not gives_rep(x, tok, given)
               and x.it_started = '1' and x.idle_go = '0';
    end function;

    function gives_pass(x : walker_t; tok : spot_t; given : natural; ready : std_logic) return boolean is
    begin
        return x.state = S_DONE and early_right(x, tok) and not gives_rep(x, tok, given)
               and (not gives_item(x, tok, given) or ready = '1');
    end function;

    -- The first bit set at or after from, else the first set below it
    function first_from(x : std_logic_vector; from : natural) return std_logic_vector is
        variable all_x : unsigned(x'length - 1 downto 0) := unsigned(x);
        variable hi    : unsigned(x'length - 1 downto 0) := unsigned(x);
    begin
        for b in hi'range loop
            if b < from then
                hi(b) := '0';
            end if;
        end loop;
        if hi /= 0 then
            return std_logic_vector(hi and not (hi - 1));
        end if;
        return std_logic_vector(all_x and not (all_x - 1));
    end function;

    -- The bit set in a one-hot vector
    function index_of(x : std_logic_vector) return natural is
        variable n : unsigned(7 downto 0) := (others => '0');
    begin
        for b in x'range loop
            if x(b) = '1' then
                n := n or to_unsigned(b, 8);
            end if;
        end loop;
        return to_integer(n);
    end function;

    signal wk : walkers_t;

    -- take
    signal turn        : natural range 0 to WALKERS - 1;  -- the walker of the next event
    signal next_early  : std_logic;                       -- the next event may start at once
    signal next_target : unsigned(31 downto 0);           -- at the target of the last one
    signal take        : std_logic;
    signal take_early  : std_logic;

    -- grant
    signal rank_grant : std_logic_vector(WALKERS - 1 downto 0);
    signal rec_grant  : std_logic_vector(WALKERS - 1 downto 0);

    signal rank_s_valid : std_logic;
    signal rank_s_tag   : natural range 0 to WALKERS - 1;
    signal rank_s_addr  : unsigned(31 downto 0);
    signal rank_s_split : std_logic;
    signal rank_m_valid : std_logic;
    signal rank_m_tag   : natural range 0 to WALKERS - 1;
    signal rank_m_ok    : std_logic;
    signal rank_m_entry : unsigned(31 downto 0);
    signal rank_m_start : std_logic;

    signal runs_s_valid : std_logic_vector(RECORD_PORTS - 1 downto 0);
    signal runs_s_tag   : tag_array_t(0 to RECORD_PORTS - 1);
    signal runs_s_entry : entry_array_t(0 to RECORD_PORTS - 1);
    signal runs_m_valid : std_logic_vector(RECORD_PORTS - 1 downto 0);
    signal runs_m_tag   : tag_array_t(0 to RECORD_PORTS - 1);
    signal runs_m_hit   : std_logic_vector(RECORD_PORTS * WALKERS - 1 downto 0);
    signal runs_m_run   : run_array_t(0 to RECORD_PORTS - 1);

    signal rank_we, runs_we : std_logic;
    signal too_large        : std_logic;

    -- give
    signal tok_at     : natural range 0 to WALKERS - 1;  -- the walker of the next event to give
    signal tok_where  : spot_t;
    signal tok_resume : resume_t;
    signal given      : natural range 0 to 4;            -- its reports given so far
    signal holder     : walker_t;
    signal give_redo  : std_logic;                       -- its early start was wrong
    signal give_rep   : std_logic;                       -- it gives a report
    signal give_item  : std_logic;                       -- it has an item to give
    signal give_pass  : std_logic;                       -- it is through: the token moves on
    signal item_flags : std_logic_vector(31 downto 0);
    signal all_free   : std_logic;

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

    o_events          <= events;
    o_items           <= items;
    o_lookups         <= lookups;
    o_records         <= records;
    o_item_stall      <= item_stall;
    o_busy_cycles     <= busy;
    o_reports         <= reports;
    o_untracked_atoms <= untracked_atoms;

    -- The tables

    rank_we <= i_table_we when i_table_sel = TABLE_RANK_BITS or i_table_sel = TABLE_RANK_COUNTS
               else '0';
    runs_we <= i_table_we when i_table_sel = TABLE_RUNS else '0';

    rank : entity work.drain_rank
        generic map (
            MAX_GROUPS  => MAX_GROUPS,
            MAX_ENTRIES => MAX_ENTRIES,
            TAGS        => WALKERS,
            LATENCY     => RANK_LATENCY
        )
        port map (
            aclk        => aclk,
            i_rank_base => i_rank_base,
            i_rank_size => i_rank_size,
            i_entries   => i_entries,
            i_we        => rank_we,
            i_sel       => i_table_sel,
            i_addr      => i_table_addr,
            i_data      => i_table_data,
            s_valid     => rank_s_valid,
            s_tag       => rank_s_tag,
            s_addr      => rank_s_addr,
            s_split     => rank_s_split,
            m_valid     => rank_m_valid,
            m_tag       => rank_m_tag,
            m_ok        => rank_m_ok,
            m_entry     => rank_m_entry,
            m_start     => rank_m_start
        );

    runs : entity work.drain_runs
        generic map (
            MAX_ENTRIES => MAX_ENTRIES,
            PORTS       => RECORD_PORTS,
            TAGS        => WALKERS,
            LATENCY     => RECORD_LATENCY
        )
        port map (
            aclk      => aclk,
            i_entries => i_entries,
            i_we      => runs_we,
            i_addr    => i_table_addr,
            i_data    => i_table_data(16 downto 0),
            s_valid   => runs_s_valid,
            s_tag     => runs_s_tag,
            s_entry   => runs_s_entry,
            m_valid   => runs_m_valid,
            m_tag     => runs_m_tag,
            m_hit     => runs_m_hit,
            m_run     => runs_m_run
        );

    skips : process(aclk)
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                skip_lo <= (others => (others => '0'));
                skip_hi <= (others => (others => '0'));
            elsif i_skip_we = '1' then
                skip_lo(i_skip_sel) <= i_skip_lo;
                skip_hi(i_skip_sel) <= i_skip_hi;
            end if;
        end if;
    end process;

    -- take: the next event to the walker whose turn it is, when free

    s_event_tready <= '1' when wk(turn).state = S_FREE and too_large = '0' else '0';
    take           <= s_event_tvalid when wk(turn).state = S_FREE and too_large = '0' else '0';
    take_early     <= take and next_early when walks(s_event_tdata) else '0';

    take_events : process(aclk)
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                turn        <= 0;
                next_early  <= '0';
                next_target <= (others => '0');
                events      <= (others => '0');
            elsif take = '1' then
                turn        <= (turn + 1) mod WALKERS;
                next_target <= unsigned(s_event_tdata(31 downto 0));
                events      <= sat_inc(events);
                if ends_taken(s_event_tdata) then
                    next_early <= '1';
                else
                    next_early <= '0';
                end if;
            end if;
        end if;
    end process;

    -- Set out of reset when the tables hold more entries than the drain numbers: no event taken
    check_size : process(aclk)
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                too_large <= '0';
            elsif i_entries > MAX_ENTRIES then
                too_large <= '1';
            end if;
        end if;
    end process;

    o_too_large <= too_large;

    assert not (rising_edge(aclk) and aresetn = '1' and s_event_tvalid = '1'
                and i_entries > MAX_ENTRIES)
        report "drain_pipe: i_entries is past MAX_ENTRIES" severity failure;

    -- grant: the reads asked for, oldest event first: the token's walker, then on in rotation.
    -- An early event, younger than all others, asks as it is taken.

    grant : process(wk, tok_at, take_early, turn, next_target)
        variable want_rank : std_logic_vector(WALKERS - 1 downto 0);
        variable want_rec  : std_logic_vector(WALKERS - 1 downto 0);
        variable g, recs   : std_logic_vector(WALKERS - 1 downto 0);
        variable addr      : unsigned(31 downto 0);
        variable split     : std_logic;
        variable entry     : entry_t;
    begin
        for w in 0 to WALKERS - 1 loop
            want_rank(w) := wk(w).want_rank;
            want_rec(w)  := wk(w).want_rec;
        end loop;

        g     := first_from(want_rank, tok_at);
        addr  := (others => '0');
        split := '0';
        for w in 0 to WALKERS - 1 loop
            if g(w) = '1' then
                addr  := addr or wk(w).rank_addr;
                split := split or wk(w).rank_split;
            end if;
        end loop;
        if want_rank /= (want_rank'range => '0') then
            rank_grant   <= g;
            rank_s_valid <= '1';
            rank_s_tag   <= index_of(g);
            rank_s_addr  <= addr;
            rank_s_split <= split;
        else
            rank_grant       <= (others => '0');
            rank_grant(turn) <= take_early;
            rank_s_valid     <= take_early;
            rank_s_tag       <= turn;
            rank_s_addr      <= next_target;
            rank_s_split     <= '0';
        end if;

        recs := (others => '0');
        for p in 0 to RECORD_PORTS - 1 loop
            g     := first_from(want_rec and not recs, tok_at);
            recs  := recs or g;
            entry := (others => '0');
            for w in 0 to WALKERS - 1 loop
                if g(w) = '1' then
                    entry := entry or wk(w).rec_entry;
                end if;
            end loop;
            runs_s_valid(p) <= '0';
            if g /= (g'range => '0') then
                runs_s_valid(p) <= '1';
            end if;
            runs_s_tag(p)   <= index_of(g);
            runs_s_entry(p) <= resize(entry, 32);
        end loop;
        rec_grant <= recs;
    end process;

    count_reads : process(aclk)
        variable n : natural range 0 to RECORD_PORTS;
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                lookups <= (others => '0');
                records <= (others => '0');
            else
                if rank_s_valid = '1' then
                    lookups <= sat_inc(lookups);
                end if;
                n := 0;
                for p in 0 to RECORD_PORTS - 1 loop
                    if runs_s_valid(p) = '1' then
                        n := n + 1;
                    end if;
                end loop;
                if records + n < records then
                    records <= (others => '1');
                else
                    records <= records + n;
                end if;
            end if;
        end if;
    end process;

    -- walker: one event at a time

    walk : for w in 0 to WALKERS - 1 generate
        walker : process(aclk)
            variable r, v     : walker_t;  -- the walker now, and next
            variable got_rank : boolean;
            variable got_run  : boolean;
            variable run      : run_t;
            variable e        : std_logic;
            variable last     : entry_t;
            variable k, j     : entry_t;
            variable res      : resume_t;

            procedure report_lost(code : std_logic_vector(3 downto 0); addr : unsigned) is
            begin
                assert v.nreports < 4 report "drain_pipe: more than 4 reports in an event" severity failure;
                v.reports(v.nreports) := (code, resize(addr, 32));
                v.nreports            := v.nreports + 1;
            end procedure;

            -- Into a state that reads
            procedure read(state : state_t) is
            begin
                v.state := state;
                v.asked := '0';
            end procedure;

            -- Look target up; ends: the event is through after it
            procedure go(target : unsigned(31 downto 0); ends : std_logic) is
            begin
                v.go_target := target;
                v.go_ends   := ends;
                read(S_GO);
            end procedure;

            procedure give(first, last : entry_t; sends : unsigned; resumed : std_logic) is
            begin
                v.it_started := '1';
                v.it_first   := first;
                v.it_last    := last;
                v.it_sends   := resize(sends, 32);
                v.it_resumed := resumed;
                v.state      := S_DONE;
            end procedure;

            -- The atom from where: a record in a block, else the remaining atoms at once
            procedure at_atom is
            begin
                if v.where.valid = '1' and v.where.tracked = '1' then
                    read(S_RUN);
                else
                    v.untracked := v.untracked + resize(v.left, 6);
                    if v.kind = KIND_BRANCH then
                        v.where := spot_owed(v.addr);
                    end if;
                    v.state := S_DONE;
                end if;
            end procedure;

            procedure after_atom is
            begin
                if v.last_atom = '1' then
                    v.state := S_DONE;
                else
                    v.atoms := '0' & v.atoms(23 downto 1);
                    v.left  := v.left - 1;
                    if v.left = 1 then
                        v.last_atom := '1';
                    end if;
                    at_atom;
                end if;
            end procedure;

            -- The exception falls inside block rk_j, whose own sends are own
            procedure cut_inside(own : unsigned(10 downto 0)) is
            begin
                v.resume.spot         := spot_at(v.rk_j);
                v.resume.spot.resumed := '1';
                v.resume.spot.taken   := resize(own, 16);
                v.resume.inside       := '1';
                give(v.cut.k, v.rk_j, v.run_sends - v.cut_after - v.cut.taken(10 downto 0), v.cut.resumed);
            end procedure;

            procedure cut_own is
            begin
                if v.rk_j > v.cut.k then
                    read(S_CUT_OWN);
                else
                    cut_inside(v.run_sends - v.cut_after);
                end if;
            end procedure;

            -- The event, from where and resume
            procedure start is
            begin
                case v.kind is
                    when KIND_BRANCH | KIND_ATOMS =>
                        if v.count /= 0 then
                            at_atom;
                        else  -- back from the kernel, or a sync
                            res            := v.resume;
                            v.resume.valid := '0';
                            if res.valid = '1' and res.addr = v.addr and res.spot.valid = '1' then
                                v.where := res.spot;
                                v.state := S_DONE;
                            else
                                if res.valid = '1' and res.addr /= v.addr and res.inside = '1' then
                                    report_lost(REPORT_RETURNED, v.addr);
                                end if;
                                go(v.addr, '1');
                            end if;
                        end if;
                    when KIND_EXCEPTION =>
                        v.cut           := v.where;
                        v.where         := SPOT_NONE;
                        v.resume.valid  := '1';
                        v.resume.addr   := v.addr;
                        v.resume.inside := '0';
                        v.resume.spot   := SPOT_NONE;
                        v.state         := S_DONE;
                        if v.cut.valid = '1' and v.cut.tracked = '0' then
                            v.resume.spot := spot_untracked(v.addr);
                        elsif v.cut.valid = '1' then
                            read(S_CUT_SPLIT);
                        end if;
                    when others =>
                        v.where        := SPOT_NONE;
                        v.resume.valid := '0';
                        v.state        := S_DONE;
                end case;
            end procedure;

            procedure fresh is
            begin
                v.atoms      := v.bits;
                v.left       := v.count;
                v.last_atom  := '0';
                if v.count = 1 then
                    v.last_atom := '1';
                end if;
                v.it_started := '0';
                v.it_sends   := (others => '0');
                v.nreports   := 0;
                v.untracked  := (others => '0');
                v.early      := '0';
                v.early_rep  := 0;
                v.carried    := '0';
                v.idle_go    := '0';
            end procedure;

            -- From where the token left execution
            procedure from_token is
            begin
                v.carried        := '1';
                v.resume         := tok_resume;
                v.where          := tok_where;
                v.where.resolved := '0';
                if tok_where.owed = '1' then
                    go(tok_where.addr, '0');
                else
                    start;
                end if;
            end procedure;
        begin
            if rising_edge(aclk) then
                if aresetn = '0' then
                    wk(w) <= WALKER_FREE;
                else
                    r := wk(w);
                    v := r;

                    got_rank := r.asked = '1' and rank_m_valid = '1' and rank_m_tag = w;
                    got_run  := false;
                    for p in 0 to RECORD_PORTS - 1 loop
                        if r.asked = '1' and runs_m_hit(p * WALKERS + w) = '1' then
                            got_run := true;
                            run     := runs_m_run(p);
                        end if;
                    end loop;
                    if rank_grant(w) = '1' or rec_grant(w) = '1' then
                        v.asked := '1';
                    end if;

                    e := r.atoms(0);

                    case r.state is

                        when S_FREE =>  -- take is s_event_tvalid, the tables fitting
                            if s_event_tvalid = '1' and too_large = '0' and turn = w then
                                v.kind  := s_event_tdata(63 downto 61);
                                v.count := unsigned(s_event_tdata(60 downto 56));
                                v.bits  := s_event_tdata(55 downto 32);
                                v.addr  := unsigned(s_event_tdata(31 downto 0));
                                fresh;
                                if next_early = '1' and walks(s_event_tdata) then
                                    v.early  := '1';
                                    v.target := next_target;
                                    go(next_target, '0');
                                    v.asked  := rank_grant(w);
                                else
                                    v.state := S_TOKEN;
                                end if;
                            elsif tok_at = w and s_event_tvalid = '0' and tok_where.owed = '1' then
                                fresh;
                                v.idle_go := '1';
                                v.target  := tok_where.addr;
                                go(tok_where.addr, '1');
                            end if;

                        when S_TOKEN =>
                            if tok_at = w then
                                from_token;
                            end if;

                        when S_GO =>
                            if got_rank then
                                if r.go_target = unsigned(OUTSIDE) then
                                    report_lost(REPORT_LEFT_RANGE, r.go_target);
                                    v.where := SPOT_NONE;
                                elsif rank_m_ok = '1' then
                                    v.where := spot_at(rank_m_entry);
                                elsif in_skips(r.go_target, skip_lo, skip_hi, i_skip_count) then
                                    v.where := spot_untracked(r.go_target);
                                else
                                    report_lost(REPORT_NOT_A_BLOCK, r.go_target);
                                    v.where := SPOT_NONE;
                                end if;
                                if r.early = '1' then
                                    v.early_rep := v.nreports;
                                end if;
                                if r.go_ends = '1' then
                                    v.state := S_DONE;
                                else
                                    start;
                                end if;
                            end if;

                        -- An atom's run: N goes on after it, E to the branch target

                        when S_RUN =>
                            if got_run then
                                k    := r.where.k;
                                last := resize(run.last, ENTRY_BITS);
                                if r.it_started = '0' then
                                    v.it_started := '1';
                                    v.it_first   := k;
                                    v.it_resumed := r.where.resumed;
                                end if;
                                v.it_sends := r.it_sends + resize(run.sends, 32) - resize(r.where.taken, 32);
                                v.it_last  := last;
                                if e = '0' and run.off = '1' then
                                    report_lost(REPORT_OFF_TABLE, last);
                                    v.where := SPOT_NONE;
                                    v.state := S_DONE;
                                elsif e = '0' then
                                    v.where := spot_at(run.next_k);
                                    after_atom;
                                elsif r.kind = KIND_BRANCH and r.last_atom = '1' then
                                    v.where := spot_owed(r.addr);
                                    after_atom;
                                else
                                    report_lost(REPORT_NO_TARGET, last);
                                    v.where := SPOT_NONE;
                                    v.state := S_DONE;
                                end if;
                            end if;

                        -- An exception: the block it falls in, then the sends before it

                        when S_CUT_SPLIT =>
                            if got_rank then
                                v.rk_ok    := rank_m_ok;
                                v.rk_j     := resize(rank_m_entry, ENTRY_BITS);
                                v.rk_start := rank_m_start;
                                read(S_CUT_RUN);
                            end if;

                        when S_CUT_RUN =>
                            if got_run then
                                k           := r.cut.k;
                                j           := r.rk_j;
                                last        := resize(run.last, ENTRY_BITS);
                                v.run_sends := run.sends;
                                if r.rk_ok = '1' and r.rk_start = '1'
                                   and ((k < j and j <= last) or (j = k and r.cut.resumed = '0')) then
                                    -- on a boundary: blocks k to j - 1 ran
                                    if j > k then
                                        read(S_CUT_AFTER);
                                    else
                                        v.resume.spot := spot_at(j);
                                        v.state       := S_DONE;
                                    end if;
                                elsif r.rk_ok = '1' and r.rk_start = '0' and k <= j and j <= last then
                                    -- inside block j: it runs to its end
                                    if j < last then
                                        read(S_CUT_AFTER);
                                    else
                                        v.cut_after := (others => '0');
                                        cut_own;
                                    end if;
                                else
                                    report_lost(REPORT_PAST_BLOCK, r.addr);
                                    v.resume.valid := '0';
                                    v.state        := S_DONE;
                                end if;
                            end if;

                        when S_CUT_AFTER =>
                            if got_run then
                                v.cut_after := run.sends;
                                if r.rk_start = '1' then
                                    v.resume.spot := spot_at(r.rk_j);
                                    give(r.cut.k, r.rk_j - 1, r.run_sends - run.sends - r.cut.taken(10 downto 0),
                                         r.cut.resumed);
                                else
                                    cut_own;
                                end if;
                            end if;

                        when S_CUT_OWN =>
                            if got_run then
                                cut_inside(run.sends - r.cut_after);
                            end if;

                        -- Walked: give, or with a wrong early start, walk again

                        when S_DONE =>  -- the walker is the holder: its own state, not the holder's mux
                            if tok_at = w and gives_redo(r, tok_where) then
                                report "drain_pipe: early start wrong, walking again" severity note;
                                fresh;
                                v.state := S_TOKEN;
                            elsif tok_at = w and gives_pass(r, tok_where, given, m_item_tready) then
                                v.state := S_FREE;
                            end if;

                    end case;

                    -- The read of the next state
                    v.want_rank  := '0';
                    v.want_rec   := '0';
                    v.rank_split := '0';
                    if wants_rank(v) then
                        v.want_rank := '1';
                    end if;
                    if wants_record(v) then
                        v.want_rec := '1';
                    end if;
                    if v.state /= S_GO then
                        v.rank_split := '1';
                    end if;
                    -- Chosen from the state left, not the one entered: only registers on the way
                    case r.state is
                        when S_FREE =>
                            if s_event_tvalid = '1' and too_large = '0' and turn = w then
                                v.rank_addr := next_target;
                            else
                                v.rank_addr := tok_where.addr;
                            end if;
                        when S_TOKEN =>
                            if tok_where.owed = '1' then
                                v.rank_addr := tok_where.addr;
                            else
                                v.rank_addr := r.addr;
                            end if;
                        when S_GO =>
                            if got_rank then
                                v.rank_addr := r.addr;
                            end if;
                        when others =>
                            null;
                    end case;
                    case r.state is
                        when S_RUN =>
                            if got_run then
                                v.rec_entry := resize(run.next_k, ENTRY_BITS);
                            end if;
                        when S_GO =>
                            v.rec_entry := resize(rank_m_entry, ENTRY_BITS);
                        when S_TOKEN =>
                            v.rec_entry := tok_where.k;
                        when others =>
                            v.rec_entry := record_entry(v);
                    end case;

                    wk(w) <= v;
                end if;
            end if;
        end process;
    end generate;

    -- give: the token holder's reports, one a cycle, then its item

    holder    <= wk(tok_at);
    give_redo <= '1' when gives_redo(holder, tok_where) else '0';
    give_rep  <= '1' when gives_rep(holder, tok_where, given) else '0';
    give_item <= '1' when gives_item(holder, tok_where, given) else '0';
    give_pass <= '1' when gives_pass(holder, tok_where, given, m_item_tready) else '0';

    m_item_tvalid <= give_item;
    item_flags    <= (0 => holder.it_resumed, others => '0');
    m_item_tdata  <= std_logic_vector(resize(holder.it_first, 32))
                     & std_logic_vector(resize(holder.it_last, 32))
                     & std_logic_vector(holder.it_sends) & item_flags;

    free : process(wk)
        variable f : std_logic;
    begin
        f := '1';
        for w in 0 to WALKERS - 1 loop
            if wk(w).state /= S_FREE then
                f := '0';
            end if;
        end loop;
        all_free <= f;
    end process;

    o_idle <= all_free and not tok_where.owed;

    give_items : process(aclk)
        variable rep : report_t;
    begin
        if rising_edge(aclk) then
            o_report_valid <= '0';
            if aresetn = '0' then
                tok_at          <= 0;
                tok_where       <= SPOT_NONE;
                tok_resume      <= RESUME_NONE;
                given           <= 0;
                items           <= (others => '0');
                reports         <= (others => '0');
                item_stall      <= (others => '0');
                busy            <= (others => '0');
                untracked_atoms <= (others => '0');
            else
                if all_free = '0' then
                    busy <= sat_inc(busy);
                end if;
                if give_item = '1' and m_item_tready = '0' then
                    item_stall <= sat_inc(item_stall);
                end if;

                if give_rep = '1' then
                    rep            := holder.reports(given + early_skip(holder, tok_where));
                    o_report_valid <= '1';
                    o_report_code  <= rep.code;
                    o_report_addr  <= rep.addr;
                    reports        <= sat_inc(reports);
                    given          <= given + 1;
                end if;

                if give_pass = '1' then
                    if give_item = '1' then
                        items <= sat_inc(items);
                    end if;
                    if untracked_atoms + holder.untracked < untracked_atoms then
                        untracked_atoms <= (others => '1');
                    else
                        untracked_atoms <= untracked_atoms + holder.untracked;
                    end if;
                    tok_where          <= holder.where;
                    tok_where.resolved <= '0';
                    if holder.idle_go = '1' then
                        -- no event: the token keeps its place, its target now looked up
                        tok_where.resolved <= '1';
                        tok_where.addr     <= holder.target;
                    else
                        tok_at <= (tok_at + 1) mod WALKERS;
                    end if;
                    if holder.carried = '1' then
                        tok_resume <= holder.resume;
                    end if;
                    given <= 0;
                end if;
            end if;
        end if;
    end process;

end architecture;
