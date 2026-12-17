library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end execute
--
-- Pops the word queue and runs each block's words. For now a placeholder: it
-- waits for each block's sends and reads them back, counts the blocks and the
-- words, latches the first failure, and leaves the shadow unit idle.
--
-- A reset command is done once both fetch and the shadow unit are done.
--
-- Ports:
--   i_reset_cmd            a reset command, back to popping slots
--   i_*_done               fetch's and the shadow unit's command answers, one cycle each
--   o_cmd_done             end of a reset or flush command, one cycle
--   i_slot_*, o_slot_pop   the word queue's head and its pop
--   o_fill*, i_filled      the send unit: take a block's sends, they are in
--   o_send_sel             the send read, i_send_value its value
--   o_req_*                the shadow unit's operations
--   i_shadow_fail          the shadow unit's first failure
--   s_event_*, m_reply_*   syscall records and replies
--   o_status_*             first failure: code, entry, word index, address
--   o_blocks ...           counters
--   i_reg_sel, o_reg_tags  debug read of the register tags (line 0: X, 1 + n: V(n))
--   o_ckpt_*               register tags at each block start
--   o_pop_*                the slot taken, each cycle one is taken
--   o_sread_*              the send read, index and value, each cycle one is read

entity backend_execute is
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_reset_cmd         : in  std_logic;
        i_fetch_reset_done  : in  std_logic;
        i_shadow_reset_done : in  std_logic;
        i_shadow_flush_done : in  std_logic;
        o_cmd_done          : out std_logic;

        i_slot_valid : in  std_logic;
        i_slot_data  : in  std_logic_vector(SLOT_BITS - 1 downto 0);
        o_slot_pop   : out std_logic;

        o_fill       : out std_logic;
        o_fill_n     : out std_logic_vector(5 downto 0);
        i_filled     : in  std_logic;
        o_send_sel   : out std_logic_vector(4 downto 0);
        i_send_value : in  std_logic_vector(63 downto 0);

        o_req_valid   : out std_logic;
        o_req_write   : out std_logic;
        o_req_line    : out std_logic_vector(38 downto 0);
        o_req_mask    : out std_logic_vector(511 downto 0);
        o_req_data    : out std_logic_vector(511 downto 0);
        i_shadow_fail : in  std_logic_vector(3 downto 0);

        s_event_tready : out std_logic;
        m_reply_tdata  : out std_logic_vector(71 downto 0);
        m_reply_tvalid : out std_logic;

        o_status_code  : out std_logic_vector(3 downto 0);
        o_status_entry : out std_logic_vector(31 downto 0);
        o_status_word  : out std_logic_vector(31 downto 0);
        o_status_addr  : out std_logic_vector(63 downto 0);
        o_blocks       : out std_logic_vector(63 downto 0);  -- blocks finished
        o_words        : out std_logic_vector(63 downto 0);
        o_syscalls     : out std_logic_vector(63 downto 0);

        i_reg_sel     : in  std_logic_vector(5 downto 0);
        o_reg_tags    : out std_logic_vector(31 downto 0);
        o_ckpt_valid  : out std_logic;
        o_ckpt_block  : out std_logic_vector(63 downto 0);
        o_ckpt_x      : out std_logic_vector(X_REGS - 1 downto 0);
        o_ckpt_v      : out std_logic_vector(V_REGS * V_BYTES - 1 downto 0);
        o_pop_valid   : out std_logic;
        o_pop_data    : out std_logic_vector(SLOT_BITS - 1 downto 0);
        o_sread_valid : out std_logic;
        o_sread_index : out std_logic_vector(4 downto 0);
        o_sread_value : out std_logic_vector(63 downto 0)
    );
end entity;

architecture rtl of backend_execute is

    signal pop        : std_logic;
    signal pop_kind   : std_logic_vector(1 downto 0);

    -- Pops slots (E_SLOT), after a header waits for its sends (E_FILL) and reads
    -- them back, the last first (E_READ)
    type exec_t is (E_SLOT, E_FILL, E_READ);
    signal estate     : exec_t;
    signal nsends     : unsigned(5 downto 0);          -- the block's sends
    signal sread      : unsigned(4 downto 0);          -- the send read
    signal left       : unsigned(25 downto 0);         -- words left in the block
    signal blocks     : unsigned(63 downto 0);
    signal words      : unsigned(63 downto 0);
    signal fail_code  : std_logic_vector(3 downto 0);
    signal fail_entry : unsigned(31 downto 0);

    -- A reset command's answers seen so far
    signal fetch_reset  : std_logic;
    signal shadow_reset : std_logic;

begin

    pop           <= i_slot_valid when estate = E_SLOT else '0';
    pop_kind      <= i_slot_data(65 downto 64);
    o_slot_pop    <= pop;
    o_fill        <= '1' when pop = '1' and pop_kind = SLOT_HEADER else '0';
    o_fill_n      <= i_slot_data(31 downto 26);
    o_send_sel    <= std_logic_vector(sread);
    o_pop_valid   <= pop;
    o_pop_data    <= i_slot_data;
    o_sread_valid <= '1' when estate = E_READ else '0';
    o_sread_index <= std_logic_vector(sread);
    o_sread_value <= i_send_value;

    execute : process(aclk)
        -- The header's sends are read: the block ends here if it has no words
        procedure end_sends is
        begin
            estate <= E_SLOT;
            if left = 0 then
                blocks <= blocks + 1;
            end if;
        end procedure;
    begin
        if rising_edge(aclk) then
            case estate is
                when E_SLOT =>
                    if pop = '1' then
                        case pop_kind is
                            when SLOT_HEADER =>
                                left   <= unsigned(i_slot_data(25 downto 0));
                                nsends <= unsigned(i_slot_data(31 downto 26));
                                estate <= E_FILL;
                            when SLOT_WORD =>
                                left  <= left - 1;
                                words <= words + 1;
                                if left = 1 then
                                    blocks <= blocks + 1;
                                end if;
                            when others =>
                                if fail_code = FAIL_NONE then
                                    fail_code  <= i_slot_data(3 downto 0);
                                    fail_entry <= unsigned(i_slot_data(63 downto 32));
                                end if;
                        end case;
                    elsif fail_code = FAIL_NONE then
                        fail_code <= i_shadow_fail;
                    end if;

                when E_FILL =>
                    if i_filled = '1' then
                        if nsends = 0 then
                            end_sends;
                        else
                            sread  <= resize(nsends - 1, 5);
                            estate <= E_READ;
                        end if;
                    end if;

                when E_READ =>
                    if sread = 0 then
                        end_sends;
                    else
                        sread <= sread - 1;
                    end if;
            end case;

            o_cmd_done <= i_shadow_flush_done;
            if (fetch_reset = '1' or i_fetch_reset_done = '1')
                and (shadow_reset = '1' or i_shadow_reset_done = '1') then
                o_cmd_done   <= '1';
                fetch_reset  <= '0';
                shadow_reset <= '0';
            else
                fetch_reset  <= fetch_reset or i_fetch_reset_done;
                shadow_reset <= shadow_reset or i_shadow_reset_done;
            end if;

            if aresetn = '0' or i_reset_cmd = '1' then
                estate <= E_SLOT;
            end if;
            if aresetn = '0' then
                sread        <= (others => '0');
                left         <= (others => '0');
                blocks       <= (others => '0');
                words        <= (others => '0');
                fail_code    <= FAIL_NONE;
                fail_entry   <= (others => '0');
                fetch_reset  <= '0';
                shadow_reset <= '0';
                o_cmd_done   <= '0';
            end if;
        end if;
    end process;

    o_req_valid <= '0';
    o_req_write <= '0';
    o_req_line  <= (others => '0');
    o_req_mask  <= (others => '0');
    o_req_data  <= (others => '0');

    s_event_tready <= '0';
    m_reply_tdata  <= (others => '0');
    m_reply_tvalid <= '0';

    o_status_code  <= fail_code;
    o_status_entry <= std_logic_vector(fail_entry);
    o_status_word  <= (others => '0');
    o_status_addr  <= (others => '0');
    o_blocks       <= std_logic_vector(blocks);
    o_words        <= std_logic_vector(words);
    o_syscalls     <= (others => '0');

    o_reg_tags   <= (others => '0');
    o_ckpt_valid <= '0';
    o_ckpt_block <= (others => '0');
    o_ckpt_x     <= (others => '0');
    o_ckpt_v     <= (others => '0');

end architecture;
