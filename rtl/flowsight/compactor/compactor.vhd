library ieee;
use ieee.std_logic_1164.all;

use work.compactor_pkg.all;

-- Compactor
--
-- Turns the ETM decoder's slots into drain events: the slot queue (compactor_queue) keeps the
-- slots it needs, up to 4 a cycle, and the extractor (compactor_extract) takes one a cycle.
--
--   decoder slots --> compactor_queue --entries--> compactor_extract --> m_event (drain)
--
-- Ports:
--   i_enable               slots are taken while high; the position is forgotten when it rises
--   i_trace_*              the traced range and the load bias, held while the trace runs
--   i_*N                   the decoder's slot N, in trace order
--   i_overflow_count       the decoder's overflows this cycle
--   m_event_*              the events (drain_pkg), one per beat
--   o_slots_dropped ...    counters, saturating, cleared on reset
--
-- Generics:
--   DEPTH                  slot queue entries, a power of 2, at least 8

entity compactor is
    generic (
        DEPTH : positive := 64
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_enable     : in std_logic;
        i_trace_low  : in std_logic_vector(63 downto 0);
        i_trace_high : in std_logic_vector(63 downto 0);
        i_trace_bias : in std_logic_vector(63 downto 0);

        i_atom_valid0      : in std_logic;
        i_exception_valid0 : in std_logic;
        i_address_valid0   : in std_logic;
        i_address_reg_0_0  : in std_logic_vector(63 downto 0);
        i_atom_elements0   : in std_logic_vector(23 downto 0);
        i_atom_nb0         : in std_logic_vector(4 downto 0);
        i_exception_type0  : in std_logic_vector(4 downto 0);

        i_atom_valid1      : in std_logic;
        i_exception_valid1 : in std_logic;
        i_address_valid1   : in std_logic;
        i_address_reg_0_1  : in std_logic_vector(63 downto 0);
        i_atom_elements1   : in std_logic_vector(23 downto 0);
        i_atom_nb1         : in std_logic_vector(4 downto 0);
        i_exception_type1  : in std_logic_vector(4 downto 0);

        i_atom_valid2      : in std_logic;
        i_exception_valid2 : in std_logic;
        i_address_valid2   : in std_logic;
        i_address_reg_0_2  : in std_logic_vector(63 downto 0);
        i_atom_elements2   : in std_logic_vector(23 downto 0);
        i_atom_nb2         : in std_logic_vector(4 downto 0);
        i_exception_type2  : in std_logic_vector(4 downto 0);

        i_atom_valid3      : in std_logic;
        i_exception_valid3 : in std_logic;
        i_address_valid3   : in std_logic;
        i_address_reg_0_3  : in std_logic_vector(63 downto 0);
        i_atom_elements3   : in std_logic_vector(23 downto 0);
        i_atom_nb3         : in std_logic_vector(4 downto 0);
        i_exception_type3  : in std_logic_vector(4 downto 0);

        i_overflow_count : in std_logic_vector(2 downto 0);

        m_event_tvalid : out std_logic;
        m_event_tdata  : out std_logic_vector(63 downto 0);
        m_event_tready : in  std_logic;

        o_slots_dropped : out std_logic_vector(31 downto 0);
        o_queue_peak    : out std_logic_vector(15 downto 0);  -- most entries held at once
        o_atoms_outside : out std_logic_vector(31 downto 0);  -- atoms dropped outside the range
        o_events        : out std_logic_vector(31 downto 0);
        o_overflows     : out std_logic_vector(31 downto 0);
        o_errors        : out std_logic_vector(31 downto 0)
    );
end entity;

architecture rtl of compactor is

    signal entry_valid : std_logic;
    signal entry       : std_logic_vector(ENTRY_WIDTH - 1 downto 0);
    signal entry_ready : std_logic;

begin

    queue : entity work.compactor_queue
        generic map (
            DEPTH => DEPTH
        )
        port map (
            aclk               => aclk,
            aresetn            => aresetn,
            i_enable           => i_enable,
            i_atom_valid0      => i_atom_valid0,
            i_exception_valid0 => i_exception_valid0,
            i_address_valid0   => i_address_valid0,
            i_address_reg_0_0  => i_address_reg_0_0,
            i_atom_elements0   => i_atom_elements0,
            i_atom_nb0         => i_atom_nb0,
            i_exception_type0  => i_exception_type0,
            i_atom_valid1      => i_atom_valid1,
            i_exception_valid1 => i_exception_valid1,
            i_address_valid1   => i_address_valid1,
            i_address_reg_0_1  => i_address_reg_0_1,
            i_atom_elements1   => i_atom_elements1,
            i_atom_nb1         => i_atom_nb1,
            i_exception_type1  => i_exception_type1,
            i_atom_valid2      => i_atom_valid2,
            i_exception_valid2 => i_exception_valid2,
            i_address_valid2   => i_address_valid2,
            i_address_reg_0_2  => i_address_reg_0_2,
            i_atom_elements2   => i_atom_elements2,
            i_atom_nb2         => i_atom_nb2,
            i_exception_type2  => i_exception_type2,
            i_atom_valid3      => i_atom_valid3,
            i_exception_valid3 => i_exception_valid3,
            i_address_valid3   => i_address_valid3,
            i_address_reg_0_3  => i_address_reg_0_3,
            i_atom_elements3   => i_atom_elements3,
            i_atom_nb3         => i_atom_nb3,
            i_exception_type3  => i_exception_type3,
            i_overflow_count   => i_overflow_count,
            m_valid            => entry_valid,
            m_entry            => entry,
            m_ready            => entry_ready,
            o_slots_dropped    => o_slots_dropped,
            o_queue_peak       => o_queue_peak
        );

    extract : entity work.compactor_extract
        port map (
            aclk            => aclk,
            aresetn         => aresetn,
            i_enable        => i_enable,
            i_trace_low     => i_trace_low,
            i_trace_high    => i_trace_high,
            i_trace_bias    => i_trace_bias,
            s_valid         => entry_valid,
            s_entry         => entry,
            s_ready         => entry_ready,
            m_event_tvalid  => m_event_tvalid,
            m_event_tdata   => m_event_tdata,
            m_event_tready  => m_event_tready,
            o_atoms_outside => o_atoms_outside,
            o_events        => o_events,
            o_overflows     => o_overflows,
            o_errors        => o_errors
        );

end architecture;
