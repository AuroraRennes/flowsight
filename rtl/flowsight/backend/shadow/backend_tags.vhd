library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end tag cache
--
-- Runs execute's operations on the tags of memory, one 512-byte line at a time
-- under a byte mask, and serves the flush and reset commands.
--
--   operation (line = program address 47:9)
--       |
--   tag cache ── hit: apply, answer (2 cycles) ─────────────────────────> answer
--       | miss
--   translation unit ── clean page, no 1 written ───────────────────────> answer, clean
--       | pointer (allocated if a 1 is written)
--   write back the dirty victim, read the line (zeros if just allocated)
--       |
--   install the line, apply ────────────────────────────────────────────> answer
--
--   line         512 bits in BRAM, bit i the tag of program byte i
--   per line     valid and dirty bits, the tag, the shadow address (page pointer
--                and line) so an eviction needs no walk
--
-- A failure stops the cache until a reset command. A flush writes every dirty
-- line back and keeps it valid. A reset waits for every write response, clears
-- both caches and has the translation unit zero level 1.
--
-- Ports:
--   i_reset_cmd        reset the shadow memory, o_reset_done when done
--   i_flush_cmd        write the dirty lines back, o_flush_done when done
--   i_req_*            an operation: the line, the byte mask, the new tags of a write
--   o_resp_*           its answer: whether a masked byte is tagged, and the first one
--   o_fail             the first failure (FAIL_SHADOW, FAIL_BUS)
--   o_x_*, i_x_*       the translation unit's requests and answers
--   o_wr_*, o_rd_*     requests to the shadow memory port
--
-- Generics:
--   TAG_LINES          tag cache size in lines

entity backend_tags is
    generic (
        TAG_LINES : positive := 512
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_shadow_base : in std_logic_vector(39 downto 0);

        i_reset_cmd  : in  std_logic;
        o_reset_done : out std_logic;
        i_flush_cmd  : in  std_logic;
        o_flush_done : out std_logic;

        i_req_valid : in  std_logic;
        o_req_ready : out std_logic;
        i_req_write : in  std_logic;
        i_req_line  : in  std_logic_vector(38 downto 0);
        i_req_mask  : in  std_logic_vector(511 downto 0);
        i_req_data  : in  std_logic_vector(511 downto 0);

        o_resp_valid : out std_logic;
        o_resp_any   : out std_logic;
        o_resp_first : out std_logic_vector(8 downto 0);
        o_fail       : out std_logic_vector(3 downto 0);

        o_x_req        : out std_logic;
        o_x_page       : out std_logic_vector(35 downto 0);
        o_x_alloc      : out std_logic;
        i_x_done       : in  std_logic;
        i_x_ptr        : in  std_logic_vector(22 downto 0);
        i_x_new        : in  std_logic;
        i_x_code       : in  std_logic_vector(3 downto 0);
        o_x_clear      : out std_logic;
        i_x_clear_done : in  std_logic;

        o_wr_valid : out std_logic;
        i_wr_ready : in  std_logic;
        o_wr_addr  : out std_logic_vector(39 downto 0);
        o_wr_data  : out std_logic_vector(511 downto 0);
        o_rd_req   : out std_logic;
        o_rd_addr  : out std_logic_vector(39 downto 0);
        i_rd_done  : in  std_logic;
        i_rd_data  : in  std_logic_vector(511 downto 0);
        i_rd_err   : in  std_logic;
        i_wr_err   : in  std_logic;
        i_idle     : in  std_logic;

        o_tag_misses : out std_logic_vector(63 downto 0);
        o_mem_wait   : out std_logic_vector(63 downto 0)   -- cycles an operation waits for a miss
    );
end entity;

architecture rtl of backend_tags is

    function log2(n : positive) return natural is
        variable r : natural := 0;
    begin
        while 2 ** r < n loop
            r := r + 1;
        end loop;
        return r;
    end function;

    constant TB_IDX : natural := log2(TAG_LINES);
    constant TB_TAG : natural := 39 - TB_IDX;            -- line bits above the index

    subtype line_t is std_logic_vector(511 downto 0);
    subtype byte_t is unsigned(8 downto 0);               -- a byte in a line

    type lines_t is array (0 to TAG_LINES - 1) of line_t;
    type ttag_t  is array (0 to TAG_LINES - 1) of unsigned(TB_TAG - 1 downto 0);
    type saddr_t is array (0 to TAG_LINES - 1) of unsigned(25 downto 0);
    signal lines  : lines_t;
    signal t_tag  : ttag_t;
    signal t_addr : saddr_t;                              -- page pointer and line
    attribute ram_style : string;
    attribute ram_style of lines  : signal is "block";
    attribute ram_style of t_tag  : signal is "distributed";
    attribute ram_style of t_addr : signal is "distributed";
    signal t_valid, t_dirty : std_logic_vector(TAG_LINES - 1 downto 0);

    signal d_raddr : unsigned(TB_IDX - 1 downto 0);      -- the line read into d_q
    signal d_q     : line_t;
    signal d_we    : std_logic;
    signal d_wdata : line_t;

    type state_t is (T_IDLE, T_LOOKUP, T_XLAT, T_EVICT, T_FILL, T_APPLY, T_STOP,
                     T_FL_READ, T_FL_WRITE, T_FL_DRAIN, T_RS_DRAIN, T_RS_CLEAR, T_RS_WAIT);
    signal state : state_t;

    signal r_write : std_logic;
    signal r_line  : unsigned(38 downto 0);
    signal r_mask  : line_t;
    signal r_data  : line_t;
    signal ptr     : unsigned(22 downto 0);               -- the page's pointer
    signal is_new  : std_logic;                           -- the page was just allocated
    signal fill    : line_t;                              -- the line read on a miss
    signal hit     : std_logic;
    signal victim  : std_logic;                           -- the line's slot holds a dirty line
    signal f_dirty : std_logic;                           -- the flushed line is dirty

    signal cur     : line_t;                              -- the line operated on
    signal masked  : line_t;
    signal new_ln  : line_t;
    signal ones    : std_logic;                           -- the write sets a masked byte
    signal any     : std_logic;                           -- a masked byte is tagged
    signal first   : byte_t;                              -- the first one

    signal reset_pending, flush_pending : std_logic;
    signal f_idx : unsigned(TB_IDX - 1 downto 0);
    signal fail  : std_logic_vector(3 downto 0);

    signal tag_misses, mem_wait : unsigned(63 downto 0);
    signal base : unsigned(39 downto 0);

    function c_idx(l : unsigned(38 downto 0)) return natural is
    begin
        return to_integer(l(TB_IDX - 1 downto 0));
    end function;

    function c_tag(l : unsigned(38 downto 0)) return unsigned is
    begin
        return l(38 downto TB_IDX);
    end function;

    -- The index of the lowest set bit, 0 when none
    function first_set(v : line_t) return byte_t is
        variable r : byte_t := (others => '0');
    begin
        for i in 511 downto 0 loop
            if v(i) = '1' then
                r := to_unsigned(i, 9);
            end if;
        end loop;
        return r;
    end function;

begin

    base <= unsigned(i_shadow_base);

    assert TAG_LINES >= 2 and 2 ** TB_IDX = TAG_LINES
        report "backend_tags: TAG_LINES must be a power of two, at least 2" severity failure;

    -- Lines: one write port, one registered read port
    hit     <= '1' when t_valid(c_idx(r_line)) = '1' and t_tag(c_idx(r_line)) = c_tag(r_line)
               else '0';
    victim  <= t_valid(c_idx(r_line)) and t_dirty(c_idx(r_line));
    f_dirty <= t_valid(to_integer(f_idx)) and t_dirty(to_integer(f_idx));
    d_raddr <= unsigned(i_req_line(TB_IDX - 1 downto 0)) when state = T_IDLE
               else f_idx when state = T_FL_READ or state = T_FL_WRITE
               else r_line(TB_IDX - 1 downto 0);
    d_we    <= '1' when (state = T_LOOKUP and hit = '1') or state = T_APPLY else '0';
    d_wdata <= new_ln when r_write = '1' else cur;

    line_ram : process(aclk)
    begin
        if rising_edge(aclk) then
            if d_we = '1' then
                lines(c_idx(r_line)) <= d_wdata;
            end if;
            d_q <= lines(to_integer(d_raddr));
        end if;
    end process;

    -- The line operated on: the cached one on a hit, the one filled on a miss
    cur    <= d_q when state = T_LOOKUP else fill;
    masked <= cur and r_mask;
    new_ln <= (cur and not r_mask) or (r_data and r_mask);
    ones   <= '1' when r_write = '1' and (r_data and r_mask) /= (line_t'range => '0') else '0';
    any    <= '0' when masked = (line_t'range => '0') else '1';
    first  <= first_set(masked);

    -- Outputs
    o_req_ready <= '1' when state = T_IDLE and reset_pending = '0' and flush_pending = '0'
                            and fail = FAIL_NONE else '0';
    o_fail      <= fail;

    o_x_page  <= std_logic_vector(r_line(38 downto 3));
    o_x_alloc <= ones;

    -- Writes: the victim on a miss, a dirty line in a flush
    o_wr_valid <= '1' when (state = T_EVICT and victim = '1')
                           or (state = T_FL_WRITE and f_dirty = '1') else '0';
    o_wr_addr  <= std_logic_vector(base + (t_addr(to_integer(f_idx)) & "000000")) when state = T_FL_WRITE
                  else std_logic_vector(base + (t_addr(c_idx(r_line)) & "000000"));
    o_wr_data  <= d_q;
    o_rd_addr  <= std_logic_vector(base + (ptr & r_line(2 downto 0) & "000000"));

    o_tag_misses <= std_logic_vector(tag_misses);
    o_mem_wait   <= std_logic_vector(mem_wait);

    fsm : process(aclk)
        variable i : natural;

        -- Answer the operation, from the line operated on or (clean) with no tag
        procedure answer(code : std_logic_vector(3 downto 0); from_line : boolean := true) is
        begin
            o_resp_valid <= '1';
            o_resp_any   <= '0';
            o_resp_first <= (others => '0');
            if from_line and code = FAIL_NONE then
                o_resp_any   <= any;
                o_resp_first <= std_logic_vector(first);
            end if;
            if code /= FAIL_NONE and fail = FAIL_NONE then
                fail <= code;
            end if;
            if code /= FAIL_NONE or fail /= FAIL_NONE then
                state <= T_STOP;
            else
                state <= T_IDLE;
            end if;
        end procedure;

        -- The command served when no operation runs
        procedure idle_commands is
        begin
            if reset_pending = '1' then
                reset_pending <= i_reset_cmd;
                flush_pending <= '0';
                state         <= T_RS_DRAIN;
            elsif flush_pending = '1' then
                flush_pending <= i_flush_cmd;
                f_idx         <= (others => '0');
                state         <= T_FL_READ;
            end if;
        end procedure;

        procedure back_to_idle is
        begin
            if fail = FAIL_NONE then
                state <= T_IDLE;
            else
                state <= T_STOP;
            end if;
        end procedure;
    begin
        if rising_edge(aclk) then
            o_resp_valid <= '0';
            o_reset_done <= '0';
            o_flush_done <= '0';
            o_x_req      <= '0';
            o_x_clear    <= '0';
            o_rd_req     <= '0';

            if i_wr_err = '1' and fail = FAIL_NONE then
                fail <= FAIL_BUS;
            end if;
            if i_reset_cmd = '1' then
                reset_pending <= '1';
            end if;
            if i_flush_cmd = '1' then
                flush_pending <= '1';
            end if;

            case state is
                when T_IDLE =>
                    if reset_pending = '1' or flush_pending = '1' then
                        idle_commands;
                    elsif fail /= FAIL_NONE then
                        state <= T_STOP;
                    elsif i_req_valid = '1' then
                        r_write <= i_req_write;
                        r_line  <= unsigned(i_req_line);
                        r_mask  <= i_req_mask;
                        r_data  <= i_req_data;
                        state   <= T_LOOKUP;
                    end if;

                when T_LOOKUP =>
                    if hit = '1' then
                        t_dirty(c_idx(r_line)) <= t_dirty(c_idx(r_line)) or r_write;
                        answer(FAIL_NONE);
                    else
                        tag_misses <= tag_misses + 1;
                        o_x_req    <= '1';
                        state      <= T_XLAT;
                    end if;

                when T_XLAT =>
                    if i_x_done = '1' then
                        ptr    <= unsigned(i_x_ptr);
                        is_new <= i_x_new;
                        if i_x_code /= FAIL_NONE then
                            answer(i_x_code, false);
                        elsif unsigned(i_x_ptr) = 0 then
                            answer(FAIL_NONE, false);
                        else
                            state <= T_EVICT;
                        end if;
                    end if;

                when T_EVICT =>
                    if victim = '0' or i_wr_ready = '1' then
                        o_rd_req <= not is_new;
                        state    <= T_FILL;
                    end if;

                when T_FILL =>
                    if is_new = '1' then
                        fill  <= (others => '0');
                        state <= T_APPLY;
                    elsif i_rd_done = '1' then
                        fill <= i_rd_data;
                        if i_rd_err = '1' then
                            answer(FAIL_BUS, false);
                        else
                            state <= T_APPLY;
                        end if;
                    end if;

                when T_APPLY =>
                    i := c_idx(r_line);
                    t_valid(i) <= '1';
                    t_dirty(i) <= r_write;
                    t_tag(i)   <= c_tag(r_line);
                    t_addr(i)  <= ptr & r_line(2 downto 0);
                    answer(FAIL_NONE);

                when T_STOP =>
                    idle_commands;

                when T_FL_READ =>
                    if reset_pending = '1' then
                        state <= T_FL_DRAIN;
                    else
                        state <= T_FL_WRITE;
                    end if;

                when T_FL_WRITE =>
                    if f_dirty = '0' or i_wr_ready = '1' then
                        t_dirty(to_integer(f_idx)) <= '0';
                        f_idx <= f_idx + 1;
                        if f_idx = TAG_LINES - 1 then
                            state <= T_FL_DRAIN;
                        else
                            state <= T_FL_READ;
                        end if;
                    end if;

                when T_FL_DRAIN =>
                    if i_idle = '1' then
                        if reset_pending = '1' then
                            reset_pending <= i_reset_cmd;
                            state         <= T_RS_DRAIN;
                        else
                            o_flush_done <= '1';
                            back_to_idle;
                        end if;
                    end if;

                when T_RS_DRAIN =>
                    if i_idle = '1' then
                        t_valid   <= (others => '0');
                        t_dirty   <= (others => '0');
                        fail      <= FAIL_NONE;
                        o_x_clear <= '1';
                        state     <= T_RS_CLEAR;
                    end if;

                when T_RS_CLEAR =>
                    if i_x_clear_done = '1' then
                        state <= T_RS_WAIT;
                    end if;

                when T_RS_WAIT =>
                    if i_idle = '1' then
                        o_reset_done <= '1';
                        back_to_idle;
                    end if;
            end case;

            case state is
                when T_XLAT | T_EVICT | T_FILL =>
                    mem_wait <= mem_wait + 1;
                when others =>
                    null;
            end case;

            if aresetn = '0' then
                state         <= T_IDLE;
                reset_pending <= '0';
                flush_pending <= '0';
                t_valid       <= (others => '0');
                t_dirty       <= (others => '0');
                fail          <= FAIL_NONE;
                tag_misses    <= (others => '0');
                mem_wait      <= (others => '0');
                o_resp_valid  <= '0';
                o_reset_done  <= '0';
                o_flush_done  <= '0';
                o_x_req       <= '0';
                o_x_clear     <= '0';
                o_rd_req      <= '0';
            end if;
        end if;
    end process;

end architecture;
