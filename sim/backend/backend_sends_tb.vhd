library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.finish;

use work.backend_pkg.all;

-- Send unit testbench
--
-- Directed tests of backend_sends, the testbench standing in for the send
-- stream (send k, counted from the last feed reset, is 0x5E4D000000000000 + k;
-- offered while k is below the sends a test makes available, with gaps when it
-- asks) and for execute (fills, reads by index). Inputs change and outputs are
-- checked on the falling clock edge.

entity backend_sends_tb is
end entity;

architecture sim of backend_sends_tb is

    signal aclk    : std_logic := '0';
    signal aresetn : std_logic := '0';
    signal done    : boolean   := false;

    signal send_tdata  : std_logic_vector(63 downto 0) := (others => '0');
    signal send_tvalid : std_logic := '0';
    signal send_tready : std_logic;
    signal reset_cmd   : std_logic := '0';
    signal fill        : std_logic := '0';
    signal fill_n      : unsigned(5 downto 0) := (others => '0');
    signal filled      : std_logic;
    signal send_sel    : unsigned(4 downto 0) := (others => '0');
    signal send_value  : std_logic_vector(63 downto 0);
    signal sp, fp      : std_logic_vector(63 downto 0);
    signal sends, send_wait : unsigned(63 downto 0);

    -- The send stream
    signal feed_reset : std_logic := '0';
    signal feed_avail : natural   := 0;      -- sends offered: those below this index
    signal feed_gaps  : boolean   := false;  -- no send offered 1 cycle in 3
    signal fed        : natural   := 0;      -- sends taken since the feed reset

    function V(k : natural) return std_logic_vector is
    begin
        return x"5E4D" & std_logic_vector(to_unsigned(k, 48));
    end function;

begin

    aclk <= not aclk after 5 ns when not done;

    watchdog : process
    begin
        wait for 100 us;
        assert done report "backend_sends_tb: FAILED, stuck" severity failure;
        wait;
    end process;

    dut : entity work.backend_sends
        port map (
            aclk => aclk, aresetn => aresetn,
            s_send_tdata => send_tdata, s_send_tvalid => send_tvalid, s_send_tready => send_tready,
            i_reset_cmd => reset_cmd,
            i_fill => fill, i_fill_n => std_logic_vector(fill_n), o_filled => filled,
            i_send_sel => std_logic_vector(send_sel), o_send_value => send_value,
            o_sp => sp, o_fp => fp, unsigned(o_sends) => sends, unsigned(o_send_wait) => send_wait
        );

    -- The send stream: a send offered stays until taken; a gap only comes before one
    feeder : process(aclk)
        variable cyc, k : natural := 0;
    begin
        if rising_edge(aclk) then
            cyc := cyc + 1;
            if send_tvalid = '1' and send_tready = '1' then
                k := k + 1;
            end if;
            if feed_reset = '1' then
                k := 0;
            end if;
            if send_tvalid = '0' or send_tready = '1' or feed_reset = '1' then
                if k < feed_avail and not (feed_gaps and cyc mod 3 = 0) then
                    send_tvalid <= '1';
                    send_tdata  <= V(k);
                else
                    send_tvalid <= '0';
                end if;
            end if;
            fed <= k;
        end if;
    end process;

    stimulus : process
        variable w0, low, t : natural;

        procedure new_feed is
        begin
            feed_avail <= 0;
            feed_reset <= '1';
            wait until falling_edge(aclk);
            feed_reset <= '0';
            wait until falling_edge(aclk);
        end procedure;

        -- Ask for n sends; low gives the cycles o_filled was then seen low
        procedure fill_and_wait(n : natural; low : out natural) is
            variable c : natural := 0;
        begin
            fill   <= '1';
            fill_n <= to_unsigned(n, 6);
            wait until falling_edge(aclk);
            fill <= '0';
            while filled /= '1' and c < 2000 loop
                c := c + 1;
                wait until falling_edge(aclk);
            end loop;
            assert filled = '1' report "a fill of " & integer'image(n) & " never filled" severity error;
            low := c;
        end procedure;

        -- S0 to S(n-1) are sends first to first + n - 1
        procedure check_buffer(t : string; n, first : natural) is
        begin
            for i in 0 to n - 1 loop
                send_sel <= to_unsigned(i, 5);
                wait until falling_edge(aclk);
                assert send_value = V(first + i)
                    report t & ": S" & integer'image(i) & " = " & to_hstring(send_value) & ", expected "
                           & to_hstring(V(first + i)) severity error;
            end loop;
        end procedure;

    begin
        for i in 1 to 4 loop wait until falling_edge(aclk); end loop;
        aresetn <= '1';
        wait until falling_edge(aclk);

        -- Test 1: after the reset, ready for SP and FP, not filled
        assert send_tready = '1' and filled = '0'
            report "test1: ready " & std_logic'image(send_tready) & ", filled " & std_logic'image(filled)
            severity error;
        assert sends = 0 and send_wait = 0 report "test1: counters" severity error;

        -- Test 2: the first two sends are SP and FP; then filled, a third send not taken
        feed_avail <= 3;
        for i in 1 to 10 loop wait until falling_edge(aclk); end loop;
        assert fed = 2 report "test2: " & integer'image(fed) & " sends taken, expected 2" severity error;
        assert sp = V(0) and fp = V(1)
            report "test2: SP " & to_hstring(sp) & ", FP " & to_hstring(fp) severity error;
        assert filled = '1' and send_tready = '0'
            report "test2: filled " & std_logic'image(filled) & ", ready " & std_logic'image(send_tready)
            severity error;
        assert sends = 2 report "test2: o_sends " & integer'image(to_integer(sends)) severity error;

        -- Test 3: a fill of 3 takes the waiting send and two more, in order; o_send_wait
        -- counts the cycles o_filled was low; then no send taken
        feed_avail <= 6;
        w0 := to_integer(send_wait);
        fill_and_wait(3, low);
        assert fed = 5 report "test3: " & integer'image(fed) & " sends taken, expected 5" severity error;
        check_buffer("test3", 3, 2);
        assert low > 0 and to_integer(send_wait) - w0 = low
            report "test3: o_send_wait grew by " & integer'image(to_integer(send_wait) - w0)
                   & ", o_filled low " & integer'image(low) & " cycles" severity error;
        for i in 1 to 5 loop wait until falling_edge(aclk); end loop;
        assert fed = 5 and send_tready = '0' report "test3: a send taken past the fill" severity error;

        -- Test 4: a fill of 0 is filled the cycle after, taking nothing
        fill_and_wait(0, low);
        assert low = 0 report "test4: o_filled low " & integer'image(low) & " cycles" severity error;
        for i in 1 to 5 loop wait until falling_edge(aclk); end loop;
        assert fed = 5 report "test4: a send taken" severity error;

        -- Test 5: a fill of MAX_SENDS with gaps in the stream
        feed_gaps  <= true;
        feed_avail <= 5 + MAX_SENDS + 1;
        fill_and_wait(MAX_SENDS, low);
        assert fed = 5 + MAX_SENDS report "test5: " & integer'image(fed) & " sends taken" severity error;
        check_buffer("test5", MAX_SENDS, 5);
        assert sends = 5 + MAX_SENDS
            report "test5: o_sends " & integer'image(to_integer(sends)) severity error;
        feed_gaps <= false;

        -- Test 6: sends that come late (the one waiting is taken at once): o_filled stays
        -- low until the last one
        fill_n <= to_unsigned(4, 6);
        fill   <= '1';
        wait until falling_edge(aclk);
        fill <= '0';
        for i in 1 to 10 loop wait until falling_edge(aclk); end loop;
        assert filled = '0' and fed = 5 + MAX_SENDS + 1 report "test6: before the sends" severity error;
        feed_avail <= 5 + MAX_SENDS + 3;
        for i in 1 to 10 loop wait until falling_edge(aclk); end loop;
        assert filled = '0' report "test6: filled with 3 of 4 sends" severity error;
        feed_avail <= 5 + MAX_SENDS + 5;
        t := 0;
        while filled /= '1' and t < 20 loop
            wait until falling_edge(aclk);
            t := t + 1;
        end loop;
        assert filled = '1' report "test6: never filled" severity error;
        check_buffer("test6", 4, 5 + MAX_SENDS);
        assert send_tready = '0' report "test6: ready past the fill" severity error;

        -- Test 7: a reset command in the middle of a fill: not ready during it, then SP and
        -- FP come next; the counters keep counting
        new_feed;
        feed_avail <= 2;
        fill_n <= to_unsigned(5, 6);
        fill   <= '1';
        wait until falling_edge(aclk);
        fill <= '0';
        for i in 1 to 10 loop wait until falling_edge(aclk); end loop;
        assert fed = 2 and filled = '0' report "test7: 2 of 5 sends" severity error;
        reset_cmd <= '1';
        wait for 1 ns;  -- ready follows the command combinationally
        assert send_tready = '0' report "test7: ready during the reset command" severity error;
        wait until falling_edge(aclk);
        reset_cmd <= '0';
        wait until falling_edge(aclk);
        assert filled = '0' and send_tready = '1' and sp = x"0000000000000000"
            report "test7: not back to the start" severity error;
        feed_avail <= 4;
        for i in 1 to 10 loop wait until falling_edge(aclk); end loop;
        assert fed = 4 and sp = V(2) and fp = V(3) and filled = '1'
            report "test7: SP " & to_hstring(sp) & ", FP " & to_hstring(fp) & " after the reset command"
            severity error;
        assert sends = 5 + MAX_SENDS + 4 + 4
            report "test7: o_sends " & integer'image(to_integer(sends)) severity error;

        -- Test 8: aresetn clears the counters too
        aresetn <= '0';
        for i in 1 to 2 loop wait until falling_edge(aclk); end loop;
        aresetn <= '1';
        wait until falling_edge(aclk);
        assert sends = 0 and send_wait = 0 report "test8: counters not cleared" severity error;
        assert send_tready = '1' and filled = '0' report "test8: not back to the start" severity error;

        report "backend_sends_tb: done";
        done <= true;
        finish;
    end process;

end architecture;
