library ieee;
use ieee.std_logic_1164.all;

use work.drain_pkg.all;

-- Pipelined drain
--
-- Gives one item per event, from two tables the post-link step emits and the PS writes.
--
--   i_table_* --+-----------------------+
--               v                       v
--         drain_rank               drain_runs
--     where blocks start      per entry: its run's end, sends
--             ^   |                   ^   |
--     lookups |   | entries   records |   |
--      splits |   v                   |   v
--   s_event ----> drain_walk -----------------> m_item, o_report
--
-- drain_walk hands the events to WALKERS walkers in rotation and gives their
-- items in order; the tables answer each read RANK_LATENCY or RECORD_LATENCY
-- cycles later, tagged with the walker.
--
-- Ports:
--   i_rank_base, i_rank_size   the instructions the rank covers
--   i_entries                  the run records
--   i_table_*                  the tables' write port (TABLE_RANK_BITS, TABLE_RANK_COUNTS, TABLE_RUNS)
--   i_skip_*                   untracked ranges [lo, hi), written one at a time after reset
--   s_event_*                  events from the compactor
--   m_item_*                   items: first entry, last entry, sends, resumed bit
--   o_report_*                 reports: the trace and the tables disagree
--   o_idle                     waiting for an event
--   o_too_large                i_entries past MAX_ENTRIES: no event taken
--   o_events ...               counters, saturating, cleared on reset
--
-- Generics:
--   MAX_GROUPS                 rank groups of 64 instructions
--   MAX_ENTRIES                run records
--   MAX_SKIPS                  untracked ranges, at most 255
--   WALKERS                    events walked at once
--   RECORD_PORTS               run record reads per cycle
--   RANK_LATENCY               cycles from a rank read to its answer, at least 3
--   RECORD_LATENCY             the same for a run record

entity drain_pipe is
    generic (
        MAX_GROUPS     : positive := 2 ** 14;
        MAX_ENTRIES    : positive := 2 ** 17;
        MAX_SKIPS      : positive := 8;
        WALKERS        : positive := 8;
        RECORD_PORTS   : positive := 2;
        RANK_LATENCY   : positive := 3;
        RECORD_LATENCY : positive := 3
    );
    port (
        aclk    : in  std_logic;
        aresetn : in  std_logic;

        -- Configuration, held while running
        i_rank_base : in std_logic_vector(31 downto 0);
        i_rank_size : in std_logic_vector(31 downto 0);
        i_entries   : in std_logic_vector(31 downto 0);

        i_table_we   : in std_logic;
        i_table_sel  : in std_logic_vector(1 downto 0);
        i_table_addr : in std_logic_vector(31 downto 0);
        i_table_data : in std_logic_vector(63 downto 0);

        i_skip_we    : in std_logic;
        i_skip_sel   : in std_logic_vector(7 downto 0);
        i_skip_lo    : in std_logic_vector(31 downto 0);
        i_skip_hi    : in std_logic_vector(31 downto 0);
        i_skip_count : in std_logic_vector(7 downto 0);

        s_event_tdata  : in  std_logic_vector(63 downto 0);
        s_event_tvalid : in  std_logic;
        s_event_tready : out std_logic;

        m_item_tdata  : out std_logic_vector(127 downto 0);
        m_item_tvalid : out std_logic;
        m_item_tready : in  std_logic;

        o_report_valid : out std_logic;
        o_report_code  : out std_logic_vector(3 downto 0);
        o_report_addr  : out std_logic_vector(31 downto 0);  -- an address, or an entry for REPORT_OFF_TABLE
        o_idle         : out std_logic;
        o_too_large    : out std_logic;

        o_events          : out std_logic_vector(31 downto 0);
        o_items           : out std_logic_vector(31 downto 0);
        o_lookups         : out std_logic_vector(31 downto 0);  -- rank reads
        o_records         : out std_logic_vector(31 downto 0);  -- run record reads
        o_item_stall      : out std_logic_vector(31 downto 0);  -- cycles waiting to give an item
        o_busy_cycles     : out std_logic_vector(31 downto 0);  -- not waiting for an event
        o_reports         : out std_logic_vector(31 downto 0);
        o_untracked_atoms : out std_logic_vector(31 downto 0)   -- atoms with no known block
    );
end entity;

architecture rtl of drain_pipe is

    -- One tag per walker, then the token unit's
    constant TAGS     : positive := WALKERS + 1;
    constant TAG_BITS : positive := clog2(TAGS);

    signal rank_s_valid  : std_logic;
    signal rank_s_tag    : std_logic_vector(TAG_BITS - 1 downto 0);
    signal rank_s_offset : std_logic_vector(31 downto 0);
    signal rank_s_split  : std_logic;
    signal rank_m_valid  : std_logic;
    signal rank_m_tag    : std_logic_vector(TAG_BITS - 1 downto 0);
    signal rank_m_ok     : std_logic;
    signal rank_m_entry  : std_logic_vector(31 downto 0);
    signal rank_m_start  : std_logic;

    signal runs_s_valid : std_logic_vector(RECORD_PORTS - 1 downto 0);
    signal runs_s_tag   : std_logic_vector(RECORD_PORTS * TAG_BITS - 1 downto 0);
    signal runs_s_entry : std_logic_vector(RECORD_PORTS * 32 - 1 downto 0);
    signal runs_m_hit   : std_logic_vector(RECORD_PORTS * TAGS - 1 downto 0);
    signal runs_m_sends : std_logic_vector(RECORD_PORTS * 11 - 1 downto 0);
    signal runs_m_last  : std_logic_vector(RECORD_PORTS * 32 - 1 downto 0);
    signal runs_m_next  : std_logic_vector(RECORD_PORTS * 32 - 1 downto 0);
    signal runs_m_off   : std_logic_vector(RECORD_PORTS - 1 downto 0);

begin

    rank : entity work.drain_rank
        generic map (
            MAX_GROUPS  => MAX_GROUPS,
            MAX_ENTRIES => MAX_ENTRIES,
            TAGS        => TAGS,
            LATENCY     => RANK_LATENCY
        )
        port map (
            aclk        => aclk,
            i_rank_size => i_rank_size,
            i_entries   => i_entries,
            i_we        => i_table_we,
            i_sel       => i_table_sel,
            i_addr      => i_table_addr,
            i_data      => i_table_data,
            s_valid     => rank_s_valid,
            s_tag       => rank_s_tag,
            s_offset    => rank_s_offset,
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
            TAGS        => TAGS,
            LATENCY     => RECORD_LATENCY
        )
        port map (
            aclk      => aclk,
            i_entries => i_entries,
            i_we      => i_table_we,
            i_sel     => i_table_sel,
            i_addr    => i_table_addr,
            i_data    => i_table_data(16 downto 0),
            s_valid   => runs_s_valid,
            s_tag     => runs_s_tag,
            s_entry   => runs_s_entry,
            m_valid   => open,
            m_tag     => open,
            m_hit     => runs_m_hit,
            m_length  => open,
            m_sends   => runs_m_sends,
            m_last    => runs_m_last,
            m_next    => runs_m_next,
            m_off     => runs_m_off
        );

    walk : entity work.drain_walk
        generic map (
            MAX_ENTRIES  => MAX_ENTRIES,
            MAX_SKIPS    => MAX_SKIPS,
            WALKERS      => WALKERS,
            RECORD_PORTS => RECORD_PORTS
        )
        port map (
            aclk              => aclk,
            aresetn           => aresetn,
            i_rank_base       => i_rank_base,
            i_entries         => i_entries,
            i_skip_we         => i_skip_we,
            i_skip_sel        => i_skip_sel,
            i_skip_lo         => i_skip_lo,
            i_skip_hi         => i_skip_hi,
            i_skip_count      => i_skip_count,
            o_rank_valid      => rank_s_valid,
            o_rank_tag        => rank_s_tag,
            o_rank_offset     => rank_s_offset,
            o_rank_split      => rank_s_split,
            i_rank_valid      => rank_m_valid,
            i_rank_tag        => rank_m_tag,
            i_rank_ok         => rank_m_ok,
            i_rank_entry      => rank_m_entry,
            i_rank_start      => rank_m_start,
            o_rec_valid       => runs_s_valid,
            o_rec_tag         => runs_s_tag,
            o_rec_entry       => runs_s_entry,
            i_rec_hit         => runs_m_hit,
            i_rec_sends       => runs_m_sends,
            i_rec_last        => runs_m_last,
            i_rec_next        => runs_m_next,
            i_rec_off         => runs_m_off,
            s_event_tdata     => s_event_tdata,
            s_event_tvalid    => s_event_tvalid,
            s_event_tready    => s_event_tready,
            m_item_tdata      => m_item_tdata,
            m_item_tvalid     => m_item_tvalid,
            m_item_tready     => m_item_tready,
            o_report_valid    => o_report_valid,
            o_report_code     => o_report_code,
            o_report_addr     => o_report_addr,
            o_idle            => o_idle,
            o_too_large       => o_too_large,
            o_events          => o_events,
            o_items           => o_items,
            o_lookups         => o_lookups,
            o_records         => o_records,
            o_item_stall      => o_item_stall,
            o_busy_cycles     => o_busy_cycles,
            o_reports         => o_reports,
            o_untracked_atoms => o_untracked_atoms
        );

end architecture;
