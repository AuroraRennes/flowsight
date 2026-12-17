library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end send unit
--
-- Takes the sends for execute: the first two after a reset as SP then FP, then
-- each block's sends into the send buffer, one a cycle, when execute asks.
--
-- The program's start code sends SP and FP once, before any tracked block, and
-- no record counts them. A fill of n sends writes S0 to S(n-1); o_filled is low
-- from the fill until the n-th send is taken (and until SP and FP are taken),
-- so a fill of 0 is filled the cycle after. Execute reads S<i> by index, with
-- no delay. A reset command, like aresetn, returns the unit to its start, SP
-- and FP next; the counters clear on aresetn only.
--
-- Ports:
--   s_send_*           sends, 64 bits each
--   i_reset_cmd        back to the start
--   i_fill, i_fill_n   take the next block's n sends, once the last fill has them all
--   o_filled           the last fill has all its sends
--   i_send_sel         index i of the send read on o_send_value
--   o_sp, o_fp         the start pair
--   o_sends            sends taken, SP and FP included
--   o_send_wait        cycles o_filled is low after a fill
--
-- Generics: none; the buffer holds MAX_SENDS sends (backend_pkg).

entity backend_sends is
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        s_send_tdata  : in  std_logic_vector(63 downto 0);
        s_send_tvalid : in  std_logic;
        s_send_tready : out std_logic;

        i_reset_cmd : in std_logic;

        i_fill   : in  std_logic;
        i_fill_n : in  std_logic_vector(5 downto 0);
        o_filled : out std_logic;

        i_send_sel   : in  std_logic_vector(4 downto 0);
        o_send_value : out std_logic_vector(63 downto 0);

        o_sp        : out std_logic_vector(63 downto 0);
        o_fp        : out std_logic_vector(63 downto 0);
        o_sends     : out std_logic_vector(63 downto 0);
        o_send_wait : out std_logic_vector(63 downto 0)
    );
end entity;

architecture rtl of backend_sends is

    type buffer_t is array (0 to MAX_SENDS - 1) of std_logic_vector(63 downto 0);
    signal buf : buffer_t;
    attribute ram_style : string;
    attribute ram_style of buf : signal is "distributed";

    signal start_left : natural range 0 to 2;            -- SP and FP still to take
    signal want, got  : natural range 0 to MAX_SENDS;    -- sends of the last fill, taken so far
    signal filling    : std_logic;                       -- a fill was asked since the start
    signal ready      : std_logic;
    signal filled     : std_logic;
    signal take       : std_logic;
    signal sends      : unsigned(63 downto 0);
    signal wait_count : unsigned(63 downto 0);

begin

    filled        <= '1' when start_left = 0 and got = want else '0';
    ready         <= '1' when (start_left /= 0 or got /= want)
                              and aresetn = '1' and i_reset_cmd = '0' else '0';
    take          <= ready and s_send_tvalid;
    s_send_tready <= ready;
    o_filled      <= filled;
    o_send_value  <= buf(to_integer(unsigned(i_send_sel)));
    o_sends       <= std_logic_vector(sends);
    o_send_wait   <= std_logic_vector(wait_count);

    -- The buffer: one write port (the next send of a fill), read by index
    write : process(aclk)
    begin
        if rising_edge(aclk) then
            if take = '1' and start_left = 0 then
                buf(got) <= s_send_tdata;
            end if;
        end if;
    end process;

    control : process(aclk)
    begin
        if rising_edge(aclk) then
            if take = '1' then
                sends <= sends + 1;
                if start_left = 2 then
                    o_sp <= s_send_tdata;
                elsif start_left = 1 then
                    o_fp <= s_send_tdata;
                end if;
                if start_left /= 0 then
                    start_left <= start_left - 1;
                else
                    got <= got + 1;
                end if;
            end if;

            if filling = '1' and filled = '0' then
                wait_count <= wait_count + 1;
            end if;

            if i_fill = '1' then
                assert got = want
                    report "backend_sends: a fill before the last one is filled" severity failure;
                assert unsigned(i_fill_n) <= MAX_SENDS
                    report "backend_sends: a fill of more than MAX_SENDS" severity failure;
                want    <= to_integer(unsigned(i_fill_n));
                got     <= 0;
                filling <= '1';
            end if;

            if aresetn = '0' or i_reset_cmd = '1' then
                start_left <= 2;
                want       <= 0;
                got        <= 0;
                filling    <= '0';
                o_sp       <= (others => '0');
                o_fp       <= (others => '0');
            end if;
            if aresetn = '0' then
                sends      <= (others => '0');
                wait_count <= (others => '0');
            end if;
        end if;
    end process;

end architecture;
