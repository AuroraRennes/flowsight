library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;
use work.compactor_pkg.all;

-- Compactor: the extractor
--
-- Turns the slot queue's entries into drain events, one entry per cycle. Atoms are kept while
-- the last address is in [i_trace_low, i_trace_high), and addresses go out minus i_trace_bias.
-- An E atom waits for the next address, its target; an exception waits for the next address,
-- where execution resumes. An address taking both gives a BRANCH then an EXCEPTION, in two
-- cycles. A BRANCH entry is atoms then their target, in one cycle, or two when atoms or an
-- exception already wait. Overflows, LOST entries and errors forget where execution is until the
-- next address, and so does enable rising.
--
--   entry --> target (range, bias) --> events --> m_event register --> drain
--                                        |
--                     where, waiting atoms, waiting exception
--
-- Ports:
--   i_enable               the position is forgotten when it rises
--   i_trace_*              the traced range and the load bias, held while the trace runs
--   s_*                    the queue's entries (compactor_pkg)
--   m_event_*              the events (drain_pkg), one per beat
--   o_atoms_outside ...    counters, saturating, cleared on reset

entity compactor_extract is
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_enable     : in std_logic;
        i_trace_low  : in std_logic_vector(63 downto 0);
        i_trace_high : in std_logic_vector(63 downto 0);
        i_trace_bias : in std_logic_vector(63 downto 0);

        s_valid : in  std_logic;
        s_entry : in  std_logic_vector(ENTRY_WIDTH - 1 downto 0);
        s_ready : out std_logic;

        m_event_tvalid : out std_logic;
        m_event_tdata  : out std_logic_vector(63 downto 0);
        m_event_tready : in  std_logic;

        o_atoms_outside : out std_logic_vector(31 downto 0);  -- atoms dropped outside the range
        o_events        : out std_logic_vector(31 downto 0);
        o_overflows     : out std_logic_vector(31 downto 0);
        o_errors        : out std_logic_vector(31 downto 0)
    );
end entity;

architecture rtl of compactor_extract is

    -- Error codes, in an ERROR event's count field
    constant ERROR_E_NOT_LAST : std_logic_vector(4 downto 0) := "00001";
    constant ERROR_NO_TARGET  : std_logic_vector(4 downto 0) := "00010";
    constant ERROR_WIDE       : std_logic_vector(4 downto 0) := "00011";

    type where_t is (UNKNOWN, INSIDE, OUTSIDE_RANGE);

    function beat(kind : std_logic_vector(2 downto 0); count : std_logic_vector(4 downto 0);
                  bits : std_logic_vector(23 downto 0); address : std_logic_vector(31 downto 0))
        return std_logic_vector is
    begin
        return kind & count & bits & address;
    end function;

    function sat_add(a : unsigned(31 downto 0); b : natural) return unsigned is
    begin
        if a + b < a then
            return (a'range => '1');
        end if;
        return a + b;
    end function;

    -- Position
    signal where     : where_t;
    signal pend      : std_logic;                      -- atoms ending in E wait for their target
    signal pend_nb   : std_logic_vector(4 downto 0);
    signal pend_bits : std_logic_vector(23 downto 0);
    signal exc       : std_logic;                      -- an exception waits for its address
    signal exc_type  : std_logic_vector(4 downto 0);
    signal second    : std_logic;                      -- the entry's second event is next
    signal enable_q  : std_logic;

    -- The entry's address as a target
    signal t_inside : std_logic;
    signal t_fits   : std_logic;                       -- its offset is below OUTSIDE
    signal t_offset : std_logic_vector(31 downto 0);

    signal kind  : std_logic_vector(2 downto 0);
    signal two   : std_logic;                          -- the entry may give two events
    signal free  : std_logic;                          -- the event register takes one this cycle
    signal ready : std_logic;

    signal ev_valid : std_logic;
    signal ev_data  : std_logic_vector(63 downto 0);

    signal atoms_outside, events, overflows, errors : unsigned(31 downto 0);

begin

    -- Target
    target : process(s_entry, i_trace_low, i_trace_high, i_trace_bias)
        variable a    : unsigned(63 downto 0);
        variable diff : unsigned(64 downto 0);
    begin
        a := unsigned(s_entry(63 downto 0));
        t_inside <= '0';
        if a >= unsigned(i_trace_low) and a < unsigned(i_trace_high) then
            t_inside <= '1';
        end if;
        diff := ('0' & a) - ('0' & unsigned(i_trace_bias));
        t_fits <= '0';
        if diff(64 downto 32) = 0 and diff(31 downto 0) /= x"FFFFFFFF" then
            t_fits <= '1';
        end if;
        t_offset <= std_logic_vector(diff(31 downto 0));
    end process;

    -- Handshakes
    kind  <= s_entry(95 downto 93);
    two   <= '1' when (kind = ENTRY_ADDRESS and pend = '1' and exc = '1')
                      or (kind = ENTRY_BRANCH and (pend = '1' or exc = '1')) else '0';
    free  <= (not ev_valid) or m_event_tready;
    ready <= free and not (two and not second);

    s_ready        <= ready;
    m_event_tvalid <= ev_valid;
    m_event_tdata  <= ev_data;

    o_atoms_outside <= std_logic_vector(atoms_outside);
    o_events        <= std_logic_vector(events);
    o_overflows     <= std_logic_vector(overflows);
    o_errors        <= std_logic_vector(errors);

    -- Events
    extract : process(aclk)
        variable n_where     : where_t;
        variable n_pend      : std_logic;
        variable n_exc       : std_logic;
        variable ev0, ev1    : std_logic_vector(63 downto 0);
        variable has0, has1  : boolean;
        variable ev          : std_logic_vector(63 downto 0);
        variable has         : boolean;
        variable nb          : natural range 0 to 31;
        variable bits        : std_logic_vector(23 downto 0);
        variable not_last    : boolean;
        variable tgt         : std_logic_vector(31 downto 0);
        variable outside_cnt : natural range 0 to 31;
        variable a_nb, p_nb  : std_logic_vector(4 downto 0);   -- the entry's, the waiting ones
        variable a_bits      : std_logic_vector(23 downto 0);
        variable p_bits      : std_logic_vector(23 downto 0);

        -- The entry's next event: first, or second
        procedure push(e : std_logic_vector(63 downto 0)) is
        begin
            if has0 then
                ev1 := e; has1 := true;
            else
                ev0 := e; has0 := true;
            end if;
        end procedure;
    begin
        if rising_edge(aclk) then
            if m_event_tready = '1' then
                ev_valid <= '0';
            end if;

            if s_valid = '1' and free = '1' then
                n_where := where;
                n_pend  := pend;
                n_exc   := exc;
                p_nb    := pend_nb;
                p_bits  := pend_bits;
                ev0 := (others => '0'); has0 := false;
                ev1 := (others => '0'); has1 := false;
                outside_cnt := 0;

                -- Atoms: an ATOMS entry, or a BRANCH entry's before its target
                if kind = ENTRY_ATOMS or kind = ENTRY_BRANCH then
                    if kind = ENTRY_BRANCH then
                        a_nb   := s_entry(92 downto 88);
                        a_bits := s_entry(87 downto 64);
                    else
                        a_nb   := s_entry(28 downto 24);
                        a_bits := s_entry(23 downto 0);
                    end if;
                    nb   := to_integer(unsigned(a_nb));
                    bits := (others => '0');
                    not_last := false;
                    for i in 0 to 23 loop
                        if i < nb then
                            bits(i) := a_bits(i);
                            if i < nb - 1 and a_bits(i) = '1' then
                                not_last := true;
                            end if;
                        end if;
                    end loop;
                    if n_pend = '1' then
                        push(beat(KIND_ERROR, ERROR_NO_TARGET, x"000000", x"00000000"));
                        n_pend := '0'; n_exc := '0'; n_where := UNKNOWN;
                    end if;
                    if n_where /= INSIDE then
                        outside_cnt := nb;
                    elsif not_last then
                        push(beat(KIND_ERROR, ERROR_E_NOT_LAST, x"000000", x"00000000"));
                        n_pend := '0'; n_exc := '0'; n_where := UNKNOWN;
                    elsif nb /= 0 and bits(nb - 1) = '1' then
                        n_pend := '1';
                        p_nb   := a_nb;
                        p_bits := bits;
                    else
                        push(beat(KIND_ATOMS, a_nb, bits, x"00000000"));
                    end if;
                end if;

                if kind = ENTRY_EXCEPTION then
                    n_exc    := '1';
                    exc_type <= s_entry(4 downto 0);
                end if;

                -- An address: an ADDRESS entry, or a BRANCH entry's target
                if kind = ENTRY_ADDRESS or kind = ENTRY_BRANCH then
                    if t_inside = '1' and t_fits = '0' then
                        push(beat(KIND_ERROR, ERROR_WIDE, x"000000", x"00000000"));
                        n_pend := '0'; n_exc := '0'; n_where := UNKNOWN;
                    else
                        tgt := OUTSIDE;
                        if t_inside = '1' then
                            tgt := t_offset;
                        end if;
                        if n_pend = '1' then
                            push(beat(KIND_BRANCH, p_nb, p_bits, tgt));
                            if n_exc = '1' and t_inside = '1' then
                                push(beat(KIND_EXCEPTION, exc_type, x"000000", tgt));
                            end if;
                        elsif n_exc = '1' then
                            if t_inside = '1' then
                                push(beat(KIND_EXCEPTION, exc_type, x"000000", tgt));
                            end if;
                        elsif t_inside = '1' or n_where = INSIDE then
                            -- Entering the range, a sync, or leaving it without a branch
                            push(beat(KIND_BRANCH, "00000", x"000000", tgt));
                        end if;
                        n_pend := '0';
                        if n_exc = '1' then
                            n_exc   := '0';
                            n_where := OUTSIDE_RANGE;
                        elsif t_inside = '1' then
                            n_where := INSIDE;
                        else
                            n_where := OUTSIDE_RANGE;
                        end if;
                    end if;
                end if;

                if kind = ENTRY_OVERFLOW then
                    push(beat(KIND_OVERFLOW, "00000", x"000000", x"00000000"));
                    n_pend := '0'; n_exc := '0'; n_where := UNKNOWN;
                end if;

                if kind = ENTRY_LOST then
                    push(beat(KIND_LOST, "00000", s_entry(23 downto 0), x"00000000"));
                    n_pend := '0'; n_exc := '0'; n_where := UNKNOWN;
                end if;

                -- The first of two events keeps the entry and the position
                if two = '1' and second = '0' then
                    ev := ev0; has := has0;
                    second <= '1';
                else
                    if two = '1' then
                        ev := ev1; has := has1;
                    else
                        ev := ev0; has := has0;
                    end if;
                    second <= '0';
                    where  <= n_where;
                    pend   <= n_pend;
                    exc    <= n_exc;
                    pend_nb   <= p_nb;
                    pend_bits <= p_bits;
                    atoms_outside <= sat_add(atoms_outside, outside_cnt);
                end if;

                if has then
                    ev_valid <= '1';
                    ev_data  <= ev;
                    events   <= sat_add(events, 1);
                    if ev(63 downto 61) = KIND_OVERFLOW then
                        overflows <= sat_add(overflows, 1);
                    end if;
                    if ev(63 downto 61) = KIND_ERROR then
                        errors <= sat_add(errors, 1);
                    end if;
                end if;
            end if;

            -- Enable rising
            enable_q <= i_enable;
            if i_enable = '1' and enable_q = '0' then
                where  <= UNKNOWN;
                pend   <= '0';
                exc    <= '0';
                second <= '0';
            end if;

            if aresetn = '0' then
                where         <= UNKNOWN;
                pend          <= '0';
                exc           <= '0';
                second        <= '0';
                enable_q      <= '0';
                ev_valid      <= '0';
                atoms_outside <= (others => '0');
                events        <= (others => '0');
                overflows     <= (others => '0');
                errors        <= (others => '0');
            end if;
        end if;
    end process;

end architecture;
