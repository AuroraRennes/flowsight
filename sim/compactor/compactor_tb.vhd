library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

-- Compactor testbench on a real capture
--
-- Feeds the formatted frames of an A53 traced with branch broadcast through the decoder chain
-- (frame_deformatter, byte_stream_demux, byte_stream_compactor, etm_decoder) into the compactor,
-- one frame every FRAME_CYCLES cycles, and checks its events one by one against those
-- `insight compact` gives for the same capture. Files: PREFIX.config.hex (low, high, bias),
-- PREFIX.frames.hex (one frame per line, byte 0 in the low bits), PREFIX.events.hex (one event
-- per line), see sim/data/compactor_capture.sh.

entity compactor_tb is
    generic (
        PREFIX       : string   := "compactor_xmllint";
        -- Cycles from one frame to the next, at least 4. The capture has no timing; below 12 its
        -- tight loops (an atom and a one-byte address a branch) bring more entries than the
        -- extractor takes, and the slot queue drops slots (LOST events).
        FRAME_CYCLES : positive := 12
    );
end entity;

architecture sim of compactor_tb is

    subtype word_t is std_logic_vector(63 downto 0);
    type words_t is array (0 to 3) of word_t;
    type bits_t is array (0 to 3) of std_logic;
    type elements_t is array (0 to 3) of std_logic_vector(23 downto 0);
    type nbs_t is array (0 to 3) of unsigned(4 downto 0);
    type types_t is array (0 to 3) of std_logic_vector(4 downto 0);

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal trace_low  : word_t := (others => '0');
    signal trace_high : word_t := (others => '0');
    signal trace_bias : word_t := (others => '0');

    -- The chain
    signal frame       : std_logic_vector(127 downto 0) := (others => '0');
    signal frame_valid : std_logic := '0';

    signal deform_data  : std_logic_vector(31 downto 0);
    signal deform_ids   : std_logic_vector(27 downto 0);
    signal deform_keep  : std_logic_vector(3 downto 0);
    signal deform_valid : std_logic;
    signal deform_error : std_logic;

    signal demux_data     : std_logic_vector(31 downto 0);
    signal demux_keep0    : std_logic_vector(3 downto 0);
    signal demux_id_error : std_logic;

    signal etm_data  : std_logic_vector(31 downto 0);
    signal etm_valid : std_logic;

    signal atom_valid, exception_valid, address_valid : bits_t;
    signal address        : words_t;
    signal atom_elements  : elements_t;
    signal atom_nb        : nbs_t;
    signal exception_type : types_t;
    signal overflow_count : std_logic_vector(2 downto 0);

    signal m_valid : std_logic;
    signal m_data  : word_t;

    signal slots_dropped, atoms_filtered, atoms_outside : std_logic_vector(31 downto 0);
    signal events, overflows, errors : std_logic_vector(31 downto 0);
    signal queue_peak : std_logic_vector(15 downto 0);

    signal frames_done : boolean := false;
    signal got         : natural := 0;
    signal deform_errs : natural := 0;
    signal id_errs     : natural := 0;

    file config_file : text open read_mode is PREFIX & ".config.hex";
    file frames_file : text open read_mode is PREFIX & ".frames.hex";
    file events_file : text open read_mode is PREFIX & ".events.hex";

begin

    aclk <= not aclk after 5 ns when not done;

    deformatter : entity work.frame_deformatter
        port map (
            aclk                   => aclk,
            aresetn                => aresetn,
            i_soft_reset           => '0',
            i_frame                => frame,
            i_valid_frame          => frame_valid,
            o_data                 => deform_data,
            o_ids                  => deform_ids,
            o_keep                 => deform_keep,
            o_valid                => deform_valid,
            o_bytestream_gen_error => deform_error
        );

    demux : entity work.byte_stream_demux
        port map (
            aclk                        => aclk,
            aresetn                     => aresetn,
            i_soft_reset                => '0',
            i_data                      => deform_data,
            i_ids                       => deform_ids,
            i_keep                      => deform_keep,
            i_valid                     => deform_valid,
            o_data                      => demux_data,
            o_keep0                     => demux_keep0,
            o_keep1                     => open,
            o_keep2                     => open,
            o_keep3                     => open,
            o_keeps                     => open,
            o_bytestream_demux_id_error => demux_id_error
        );

    bytes : entity work.byte_stream_compactor
        port map (
            aclk         => aclk,
            aresetn      => aresetn,
            i_soft_reset => '0',
            i_data       => demux_data,
            i_keep       => demux_keep0,
            o_data       => etm_data,
            o_valid      => etm_valid
        );

    -- The decoder's own range only marks exceptions pending, which the compactor does not use
    decoder : entity work.etm_decoder
        port map (
            aclk                  => aclk,
            aresetn               => aresetn,
            i_soft_reset          => '0',
            i_data                => etm_data,
            i_valid               => etm_valid,
            i_trace_range_base    => (others => '0'),
            i_trace_range_end     => (others => '0'),
            o_atom_valid0         => atom_valid(0),
            o_exception_valid0    => exception_valid(0),
            o_address_valid0      => address_valid(0),
            o_ts0                 => open,
            o_address_reg_0_0     => address(0),
            o_ctxt_id0            => open,
            o_vmid0               => open,
            o_atom_elements0      => atom_elements(0),
            o_atom_nb0            => atom_nb(0),
            o_exception_type0     => exception_type(0),
            o_exception_pending0  => open,
            o_pre_exception_addr0 => open,
            o_atom_valid1         => atom_valid(1),
            o_exception_valid1    => exception_valid(1),
            o_address_valid1      => address_valid(1),
            o_ts1                 => open,
            o_address_reg_0_1     => address(1),
            o_ctxt_id1            => open,
            o_vmid1               => open,
            o_atom_elements1      => atom_elements(1),
            o_atom_nb1            => atom_nb(1),
            o_exception_type1     => exception_type(1),
            o_exception_pending1  => open,
            o_pre_exception_addr1 => open,
            o_atom_valid2         => atom_valid(2),
            o_exception_valid2    => exception_valid(2),
            o_address_valid2      => address_valid(2),
            o_ts2                 => open,
            o_address_reg_0_2     => address(2),
            o_ctxt_id2            => open,
            o_vmid2               => open,
            o_atom_elements2      => atom_elements(2),
            o_atom_nb2            => atom_nb(2),
            o_exception_type2     => exception_type(2),
            o_exception_pending2  => open,
            o_pre_exception_addr2 => open,
            o_atom_valid3         => atom_valid(3),
            o_exception_valid3    => exception_valid(3),
            o_address_valid3      => address_valid(3),
            o_ts3                 => open,
            o_address_reg_0_3     => address(3),
            o_ctxt_id3            => open,
            o_vmid3               => open,
            o_atom_elements3      => atom_elements(3),
            o_atom_nb3            => atom_nb(3),
            o_exception_type3     => exception_type(3),
            o_exception_pending3  => open,
            o_pre_exception_addr3 => open,
            o_overflow_count      => overflow_count
        );

    dut : entity work.compactor
        port map (
            aclk               => aclk,
            aresetn            => aresetn,
            i_enable           => '1',
            i_trace_low        => trace_low,
            i_trace_high       => trace_high,
            i_trace_bias       => trace_bias,
            i_atom_valid0      => atom_valid(0),
            i_exception_valid0 => exception_valid(0),
            i_address_valid0   => address_valid(0),
            i_address_reg_0_0  => address(0),
            i_atom_elements0   => atom_elements(0),
            i_atom_nb0         => std_logic_vector(atom_nb(0)),
            i_exception_type0  => exception_type(0),
            i_atom_valid1      => atom_valid(1),
            i_exception_valid1 => exception_valid(1),
            i_address_valid1   => address_valid(1),
            i_address_reg_0_1  => address(1),
            i_atom_elements1   => atom_elements(1),
            i_atom_nb1         => std_logic_vector(atom_nb(1)),
            i_exception_type1  => exception_type(1),
            i_atom_valid2      => atom_valid(2),
            i_exception_valid2 => exception_valid(2),
            i_address_valid2   => address_valid(2),
            i_address_reg_0_2  => address(2),
            i_atom_elements2   => atom_elements(2),
            i_atom_nb2         => std_logic_vector(atom_nb(2)),
            i_exception_type2  => exception_type(2),
            i_atom_valid3      => atom_valid(3),
            i_exception_valid3 => exception_valid(3),
            i_address_valid3   => address_valid(3),
            i_address_reg_0_3  => address(3),
            i_atom_elements3   => atom_elements(3),
            i_atom_nb3         => std_logic_vector(atom_nb(3)),
            i_exception_type3  => exception_type(3),
            i_overflow_count   => overflow_count,
            m_event_tvalid     => m_valid,
            m_event_tdata      => m_data,
            m_event_tready     => '1',
            o_slots_dropped    => slots_dropped,
            o_queue_peak       => queue_peak,
            o_atoms_filtered   => atoms_filtered,
            o_atoms_outside    => atoms_outside,
            o_events           => events,
            o_overflows        => overflows,
            o_errors           => errors
        );

    source : process
        variable l       : line;
        variable word    : word_t;
        variable frame_v : std_logic_vector(127 downto 0);
    begin
        readline(config_file, l);
        hread(l, word);
        trace_low <= word;
        readline(config_file, l);
        hread(l, word);
        trace_high <= word;
        readline(config_file, l);
        hread(l, word);
        trace_bias <= word;

        for i in 1 to 5 loop
            wait until falling_edge(aclk);
        end loop;
        aresetn <= '1';

        -- The deformatter takes a frame at most every 4 cycles
        assert FRAME_CYCLES >= 4 report "FRAME_CYCLES below 4" severity failure;
        while not endfile(frames_file) loop
            readline(frames_file, l);
            hread(l, frame_v);
            frame       <= frame_v;
            frame_valid <= '1';
            wait until falling_edge(aclk);
            frame_valid <= '0';
            for i in 2 to FRAME_CYCLES loop
                wait until falling_edge(aclk);
            end loop;
        end loop;
        frames_done <= true;
        wait;
    end process;

    -- Every event against the next expected one; after a mismatch the rest is only counted
    sink : process
        variable l     : line;
        variable want  : word_t;
        variable agree : boolean := true;
    begin
        wait until falling_edge(aclk);
        if m_valid = '1' then
            if endfile(events_file) then
                assert not agree
                    report "event " & integer'image(got) & " not expected: " & to_hstring(m_data)
                    severity error;
                agree := false;
            else
                readline(events_file, l);
                hread(l, want);
                assert not agree or m_data = want
                    report "event " & integer'image(got) & ": " & to_hstring(m_data) &
                           ", expected " & to_hstring(want)
                    severity error;
                agree := agree and m_data = want;
            end if;
            got <= got + 1;
        end if;
    end process;

    errors_seen : process
    begin
        wait until falling_edge(aclk);
        if aresetn = '1' and deform_error = '1' then
            deform_errs <= deform_errs + 1;
        end if;
        if aresetn = '1' and demux_id_error = '1' then
            id_errs <= id_errs + 1;
        end if;
    end process;

    check : process
        variable l     : line;
        variable left  : natural := 0;
        variable quiet : natural := 0;
    begin
        -- Done when no event came for 200 cycles after the last frame
        wait until frames_done;
        while quiet < 200 loop
            wait until falling_edge(aclk);
            if m_valid = '1' then
                quiet := 0;
            else
                quiet := quiet + 1;
            end if;
        end loop;

        while not endfile(events_file) loop
            readline(events_file, l);
            left := left + 1;
        end loop;
        assert left = 0
            report integer'image(left) & " expected events missing" severity error;
        assert to_integer(unsigned(events)) = got
            report "events counter " & integer'image(to_integer(unsigned(events))) & ", "
                   & integer'image(got) & " seen" severity error;
        assert unsigned(slots_dropped) = 0 report "slots dropped" severity error;
        assert unsigned(overflows) = 0 report "overflows" severity error;
        assert unsigned(errors) = 0 report "errors" severity error;
        assert deform_errs = 0 report "deformatter errors" severity error;
        assert id_errs = 0 report "demux ID errors" severity error;

        report "compactor_tb: " & integer'image(got) & " events, "
               & integer'image(to_integer(unsigned(atoms_filtered))) & " atoms filtered, "
               & integer'image(to_integer(unsigned(atoms_outside))) & " outside, queue peak "
               & integer'image(to_integer(unsigned(queue_peak)));
        report "compactor_tb: done";
        done <= true;
        wait;
    end process;

    watchdog : process
    begin
        wait for 10 ms;
        assert done report "watchdog" severity failure;
        wait;
    end process;

end architecture;
