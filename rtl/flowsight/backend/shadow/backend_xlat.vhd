library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end translation unit
--
-- Gives the tag cache the shadow page of a program page, walking the two-level
-- table on a miss, and allocates the page when a 1 is written into a clean one.
--
--   page ──> translation cache ── hit ─────────────────────────────┐
--               │ miss                                             v
--               └──> level 1 ──> level 2 ──────────────────> pointer ── clean, allocate ──┐
--                    (last level-1 entry kept in a register)    │                        │
--                                                               v                        v
--                                                          answer <── level-2 table if missing,
--                                                                     page, both zeroed
--
--   shadow area:  i_shadow_base                                     i_shadow_limit
--                 | level 1, 1 MB | level 2, 1 MB | page | ... | bump ->        |
--
--   address 47:30   level-1 entry -> level-2 table
--   address 29:12   level-2 entry -> 512-byte page
--   entry           bit 31 valid, bits 22:0 pointer in 512-byte units from the base
--
-- Ports:
--   i_req, i_page      translate a page (program address 47:12), a one-cycle pulse
--   i_alloc            allocate the page if it is clean
--   o_done, o_*        the answer, one cycle: the pointer (0 clean), a page just
--                      allocated, the failure (FAIL_SHADOW, FAIL_BUS)
--   i_clear            reset: invalidate, set the bump pointer back, zero level 1
--   o_wr_*, o_rd_*     requests to the shadow memory port
--
-- Generics:
--   XLAT_ENTRIES       translation cache size in pages

entity backend_xlat is
    generic (
        XLAT_ENTRIES : positive := 256
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_shadow_base  : in std_logic_vector(39 downto 0);
        i_shadow_limit : in std_logic_vector(39 downto 0);

        i_req   : in  std_logic;
        i_page  : in  std_logic_vector(35 downto 0);
        i_alloc : in  std_logic;
        o_done  : out std_logic;
        o_ptr   : out std_logic_vector(22 downto 0);
        o_new   : out std_logic;
        o_code  : out std_logic_vector(3 downto 0);

        i_clear      : in  std_logic;
        o_clear_done : out std_logic;

        o_wr_valid : out std_logic;
        i_wr_ready : in  std_logic;
        o_wr_addr  : out std_logic_vector(39 downto 0);
        o_wr_data  : out std_logic_vector(511 downto 0);
        o_wr_strb  : out std_logic_vector(63 downto 0);
        o_rd_req   : out std_logic;
        o_rd_addr  : out std_logic_vector(39 downto 0);
        i_rd_done  : in  std_logic;
        i_rd_data  : in  std_logic_vector(511 downto 0);
        i_rd_err   : in  std_logic;

        o_xlat_misses : out std_logic_vector(63 downto 0);
        o_walks       : out std_logic_vector(63 downto 0);  -- translations reading the table
        o_allocations : out std_logic_vector(63 downto 0)   -- level-2 tables and pages
    );
end entity;

architecture rtl of backend_xlat is

    function log2(n : positive) return natural is
        variable r : natural := 0;
    begin
        while 2 ** r < n loop
            r := r + 1;
        end loop;
        return r;
    end function;

    constant XB_IDX   : natural := log2(XLAT_ENTRIES);
    constant L1_BYTES : natural := 2 ** 20;
    constant L2_LINES : natural := 2 ** 14;               -- a level-2 table, 1 MB
    constant PG_LINES : natural := 8;                     -- a shadow page, 512 bytes
    constant AREA_MAX : natural := 32;                    -- 23-bit pointers in 512-byte units

    subtype ptr_t is unsigned(22 downto 0);

    type xtag_t is array (0 to XLAT_ENTRIES - 1) of unsigned(35 - XB_IDX downto 0);
    type xptr_t is array (0 to XLAT_ENTRIES - 1) of ptr_t;
    signal x_tag : xtag_t;
    signal x_ptr : xptr_t;
    attribute ram_style : string;
    attribute ram_style of x_tag : signal is "distributed";
    attribute ram_style of x_ptr : signal is "distributed";
    signal x_valid : std_logic_vector(XLAT_ENTRIES - 1 downto 0);

    signal l1_valid : std_logic;
    signal l1_index : unsigned(17 downto 0);
    signal l1_ptr   : ptr_t;                              -- the level-2 table, 0 if none

    type state_t is (X_IDLE, X_LOOKUP, X_RD_L1, X_RD_L2, X_DECIDE, X_ALLOC, X_ZERO,
                     X_L1_ENTRY, X_PAGE, X_L2_ENTRY, X_CLEAR);
    signal state  : state_t;
    signal z_next : state_t;                              -- where X_ZERO goes when done

    signal page    : unsigned(35 downto 0);
    signal alloc   : std_logic;
    signal ptr     : ptr_t;
    signal rd_addr : unsigned(39 downto 0);               -- the entry read
    signal l1_here : std_logic;                           -- the level-1 register holds the page's

    signal bump    : unsigned(32 downto 0);               -- next free byte, from the base
    signal z_addr  : unsigned(39 downto 0);
    signal z_left  : natural range 0 to L2_LINES;

    signal wr_entry : std_logic;                          -- the write is an entry
    signal e_addr   : unsigned(39 downto 0);              -- the entry written
    signal entry    : std_logic_vector(31 downto 0);

    signal xlat_misses, walks, allocations : unsigned(63 downto 0);
    signal shadow_base, shadow_limit       : unsigned(39 downto 0);

    function idx(p : unsigned(35 downto 0)) return natural is
    begin
        return to_integer(p(XB_IDX - 1 downto 0));
    end function;

    function tg(p : unsigned(35 downto 0)) return unsigned is
    begin
        return p(35 downto XB_IDX);
    end function;

    -- The pointer an entry holds, 0 when not valid
    function entry_ptr(e : std_logic_vector(31 downto 0)) return ptr_t is
    begin
        if e(31) = '1' then
            return unsigned(e(22 downto 0));
        end if;
        return (others => '0');
    end function;

    -- The 32-bit word at addr in a 64-byte beat
    function word_at(beat : std_logic_vector(511 downto 0); addr : unsigned(39 downto 0))
        return std_logic_vector is
        variable w : natural := to_integer(addr(5 downto 2));
    begin
        return beat(32 * w + 31 downto 32 * w);
    end function;

    -- The byte strobe of the 32-bit word at addr in a 64-byte beat
    function word_strb(addr : unsigned(39 downto 0)) return std_logic_vector is
        variable s : std_logic_vector(63 downto 0) := (others => '0');
        variable w : natural := to_integer(addr(5 downto 2));
    begin
        s(4 * w + 3 downto 4 * w) := "1111";
        return s;
    end function;

begin

    shadow_base  <= unsigned(i_shadow_base);
    shadow_limit <= unsigned(i_shadow_limit);

    assert XLAT_ENTRIES >= 2 and 2 ** XB_IDX = XLAT_ENTRIES
        report "backend_xlat: XLAT_ENTRIES must be a power of two, at least 2" severity failure;

    l1_here <= '1' when l1_valid = '1' and l1_index = page(35 downto 18) else '0';

    -- Writes: a zero line, or one entry under its strobe
    o_wr_valid <= '1' when state = X_ZERO or state = X_CLEAR
                           or state = X_L1_ENTRY or state = X_L2_ENTRY else '0';
    wr_entry   <= '1' when state = X_L1_ENTRY or state = X_L2_ENTRY else '0';
    e_addr     <= shadow_base + (page(35 downto 18) & "00") when state = X_L1_ENTRY
                  else shadow_base + (l1_ptr & "000000000") + (page(17 downto 0) & "00");
    entry      <= '1' & "00000000" & std_logic_vector(bump(31 downto 9));
    o_wr_addr  <= std_logic_vector(e_addr) when wr_entry = '1' else std_logic_vector(z_addr);
    o_wr_data  <= (others => '0') when wr_entry = '0'
                  else entry & entry & entry & entry & entry & entry & entry & entry
                       & entry & entry & entry & entry & entry & entry & entry & entry;
    o_wr_strb  <= word_strb(e_addr) when wr_entry = '1' else (others => '1');
    o_rd_addr  <= std_logic_vector(rd_addr);

    o_xlat_misses <= std_logic_vector(xlat_misses);
    o_walks       <= std_logic_vector(walks);
    o_allocations <= std_logic_vector(allocations);

    fsm : process(aclk)
        variable e_ptr : ptr_t;
        variable need  : unsigned(32 downto 0);
        variable top   : unsigned(40 downto 0);           -- the area's end after the allocation

        procedure read(addr : unsigned(39 downto 0); next_state : state_t) is
        begin
            rd_addr  <= addr;
            o_rd_req <= '1';
            state    <= next_state;
        end procedure;

        procedure finish(p : ptr_t; is_new : std_logic; code : std_logic_vector(3 downto 0)) is
        begin
            o_done <= '1';
            o_ptr  <= std_logic_vector(p);
            o_new  <= is_new;
            o_code <= code;
            state  <= X_IDLE;
        end procedure;

        procedure zero(addr : unsigned(39 downto 0); n : positive; then_go : state_t) is
        begin
            z_addr <= addr;
            z_left <= n;
            z_next <= then_go;
            state  <= X_ZERO;
        end procedure;

        -- The page's pointer is known: fill the translation cache
        procedure translated(p : ptr_t) is
        begin
            x_valid(idx(page)) <= '1';
            x_tag(idx(page))   <= tg(page);
            x_ptr(idx(page))   <= p;
            ptr   <= p;
            state <= X_DECIDE;
        end procedure;
    begin
        if rising_edge(aclk) then
            o_done       <= '0';
            o_clear_done <= '0';
            o_rd_req     <= '0';

            case state is
                when X_IDLE =>
                    if i_clear = '1' then
                        x_valid  <= (others => '0');
                        l1_valid <= '0';
                        bump     <= to_unsigned(L1_BYTES, 33);
                        z_addr   <= shadow_base;
                        z_left   <= L2_LINES;
                        state    <= X_CLEAR;
                    elsif i_req = '1' then
                        page  <= unsigned(i_page);
                        alloc <= i_alloc;
                        state <= X_LOOKUP;
                    end if;

                when X_LOOKUP =>
                    if x_valid(idx(page)) = '1' and x_tag(idx(page)) = tg(page) then
                        ptr   <= x_ptr(idx(page));
                        state <= X_DECIDE;
                    else
                        xlat_misses <= xlat_misses + 1;
                        if l1_here = '1' and l1_ptr = 0 then
                            translated((others => '0'));
                        elsif l1_here = '1' then
                            walks <= walks + 1;
                            read(shadow_base + (l1_ptr & "000000000")
                                 + (page(17 downto 0) & "00"), X_RD_L2);
                        else
                            walks <= walks + 1;
                            read(shadow_base + (page(35 downto 18) & "00"), X_RD_L1);
                        end if;
                    end if;

                when X_RD_L1 =>
                    if i_rd_done = '1' then
                        e_ptr    := entry_ptr(word_at(i_rd_data, rd_addr));
                        l1_valid <= '1';
                        l1_index <= page(35 downto 18);
                        l1_ptr   <= e_ptr;
                        if i_rd_err = '1' then
                            finish((others => '0'), '0', FAIL_BUS);
                        elsif e_ptr = 0 then
                            translated((others => '0'));
                        else
                            read(shadow_base + (e_ptr & "000000000") + (page(17 downto 0) & "00"),
                                 X_RD_L2);
                        end if;
                    end if;

                when X_RD_L2 =>
                    if i_rd_done = '1' then
                        if i_rd_err = '1' then
                            finish((others => '0'), '0', FAIL_BUS);
                        else
                            translated(entry_ptr(word_at(i_rd_data, rd_addr)));
                        end if;
                    end if;

                when X_DECIDE =>
                    if ptr /= 0 or alloc = '0' then
                        finish(ptr, '0', FAIL_NONE);
                    elsif l1_here = '1' then
                        state <= X_ALLOC;
                    else
                        read(shadow_base + (page(35 downto 18) & "00"), X_RD_L1);
                    end if;

                when X_ALLOC =>
                    need := to_unsigned(PG_LINES * 64, 33);
                    if l1_ptr = 0 then
                        need := need + L1_BYTES;
                    end if;
                    top := resize(bump, 41) + need;
                    if top > resize(shadow_limit - shadow_base, 41)
                        or top > shift_left(to_unsigned(1, 41), AREA_MAX)
                        or shadow_limit < shadow_base then
                        finish((others => '0'), '0', FAIL_SHADOW);
                    elsif l1_ptr = 0 then
                        zero(shadow_base + bump, L2_LINES, X_L1_ENTRY);
                    else
                        state <= X_PAGE;
                    end if;

                when X_ZERO =>
                    if i_wr_ready = '1' then
                        z_addr <= z_addr + 64;
                        z_left <= z_left - 1;
                        if z_left = 1 then
                            state <= z_next;
                        end if;
                    end if;

                when X_L1_ENTRY =>
                    if i_wr_ready = '1' then
                        l1_ptr      <= bump(31 downto 9);
                        bump        <= bump + L1_BYTES;
                        allocations <= allocations + 1;
                        state       <= X_PAGE;
                    end if;

                when X_PAGE =>
                    zero(shadow_base + bump, PG_LINES, X_L2_ENTRY);

                when X_L2_ENTRY =>
                    if i_wr_ready = '1' then
                        x_valid(idx(page)) <= '1';
                        x_tag(idx(page))   <= tg(page);
                        x_ptr(idx(page))   <= bump(31 downto 9);
                        bump        <= bump + PG_LINES * 64;
                        allocations <= allocations + 1;
                        finish(bump(31 downto 9), '1', FAIL_NONE);
                    end if;

                when X_CLEAR =>
                    if i_wr_ready = '1' then
                        z_addr <= z_addr + 64;
                        z_left <= z_left - 1;
                        if z_left = 1 then
                            o_clear_done <= '1';
                            state        <= X_IDLE;
                        end if;
                    end if;
            end case;

            if aresetn = '0' then
                state       <= X_IDLE;
                x_valid     <= (others => '0');
                l1_valid    <= '0';
                bump        <= to_unsigned(L1_BYTES, 33);
                xlat_misses <= (others => '0');
                walks       <= (others => '0');
                allocations <= (others => '0');
                o_done       <= '0';
                o_clear_done <= '0';
                o_rd_req     <= '0';
            end if;
        end if;
    end process;

end architecture;
