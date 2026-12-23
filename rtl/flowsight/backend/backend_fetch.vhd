library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.backend_pkg.all;

-- Back end fetch
--
-- Walks each drain item entry by entry and pushes each block's header and
-- annotation words into the word queue, reading the words through a cache.
--
-- Memories:
--   records  per entry, the send count (31:26) and the word offset in .hbngannot
--            (25:0), in UltraRAM; records j and j + 1 are read together, one per
--            port, in two cycles (the UltraRAM's output register), the word count
--            being the difference (i_annot_words after the last entry)
--   cache    direct-mapped, ANNOT_LINES lines of 16 words (one 64-byte beat),
--            indexed by word offset, filled one line at a time on a miss
--
-- An item's first entry is skipped when resumed (the item before took that
-- block whole). An entry at or past i_entries, a record ending before its start
-- or past i_annot_words or with more than MAX_SENDS sends, and an error response
-- stop fetch after a failure slot.
-- A reset command, served once fetch is idle or stopped, clears the cache.
--
-- States: F_CLEAR (cache valid bits), F_IDLE, then per entry F_ENTRY F_READ
-- F_RECORD F_HEADER F_WORDS, F_MISS for each miss; F_FAIL then F_STOP.
--
-- Ports:
--   i_annot_base       address of .hbngannot, 64-byte aligned
--   i_annot_words      size of .hbngannot in words
--   i_entries          number of entries in the block table
--   i_record_*         write port of the records
--   i_reset_cmd        clear the cache, o_reset_done when done
--   s_item_*           drain items: first entry, last entry, sends, resumed bit (bit 0)
--   m_annot_*          AXI4 read master, one 64-byte beat per miss
--   o_slot_*           word queue slots (backend_pkg)
--
-- Generics:
--   MAX_ENTRIES        size of the record memory
--   ANNOT_LINES        cache size in 64-byte lines, a power of two, at least 2

entity backend_fetch is
    generic (
        MAX_ENTRIES : positive := 2 ** 17;
        ANNOT_LINES : positive := 1024
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_annot_base  : in std_logic_vector(39 downto 0);
        i_annot_words : in std_logic_vector(25 downto 0);
        i_entries     : in std_logic_vector(31 downto 0);

        i_record_we   : in std_logic;
        i_record_addr : in std_logic_vector(31 downto 0);
        i_record_data : in std_logic_vector(31 downto 0);

        i_reset_cmd  : in  std_logic;
        o_reset_done : out std_logic;

        s_item_tdata  : in  std_logic_vector(127 downto 0);
        s_item_tvalid : in  std_logic;
        s_item_tready : out std_logic;

        m_annot_araddr  : out std_logic_vector(39 downto 0);
        m_annot_arlen   : out std_logic_vector(7 downto 0);
        m_annot_arsize  : out std_logic_vector(2 downto 0);
        m_annot_arvalid : out std_logic;
        m_annot_arready : in  std_logic;
        m_annot_rdata   : in  std_logic_vector(511 downto 0);
        m_annot_rresp   : in  std_logic_vector(1 downto 0);
        m_annot_rvalid  : in  std_logic;
        m_annot_rready  : out std_logic;

        o_slot_push : out std_logic;
        o_slot_data : out std_logic_vector(SLOT_BITS - 1 downto 0);
        i_slot_full : in  std_logic;

        o_annot_misses : out std_logic_vector(63 downto 0)
    );
end entity;

architecture rtl of backend_fetch is

    function log2(n : positive) return natural is
        variable r : natural := 0;
    begin
        while 2 ** r < n loop
            r := r + 1;
        end loop;
        return r;
    end function;

    constant REC_BITS   : natural := log2(MAX_ENTRIES);
    constant INDEX_BITS : natural := log2(ANNOT_LINES);
    constant TAG_LOW    : natural := 4 + INDEX_BITS;     -- word offset bits above the index
    constant TAG_BITS   : natural := 26 - TAG_LOW;

    subtype word_t is unsigned(25 downto 0);             -- a word offset in .hbngannot

    -- Records
    type records_t is array (0 to 2 ** REC_BITS - 1) of std_logic_vector(31 downto 0);
    shared variable records : records_t;
    attribute ram_style : string;
    attribute ram_style of records : variable is "ultra";
    attribute cascade_height : integer;
    attribute cascade_height of records : variable is 4;  -- chains of 4: the read fits a cycle

    -- The write port, registered (an in-range write, taken under reset too)
    signal rec_we                 : std_logic := '0';
    signal rec_waddr              : unsigned(REC_BITS - 1 downto 0);
    signal rec_wdata              : std_logic_vector(31 downto 0);
    signal rec_addr_a, rec_addr_b : unsigned(REC_BITS - 1 downto 0);
    signal rec_a_mem, rec_b_mem   : std_logic_vector(31 downto 0);  -- the memory's outputs
    signal rec_a, rec_b           : std_logic_vector(31 downto 0);  -- records j and j + 1

    -- Cache: a valid bit and the tag per line, the line's words
    type tags_t is array (0 to ANNOT_LINES - 1) of std_logic_vector(TAG_BITS downto 0);
    type lines_t is array (0 to ANNOT_LINES - 1) of std_logic_vector(511 downto 0);
    signal tags  : tags_t;
    signal lines : lines_t;
    attribute ram_style of tags  : signal is "block";
    attribute ram_style of lines : signal is "block";

    signal rd_w    : word_t;                             -- the word read this cycle
    signal tag_we  : std_logic;
    signal tag_idx : unsigned(INDEX_BITS - 1 downto 0);
    signal tag_new : std_logic_vector(TAG_BITS downto 0);
    signal line_we : std_logic;
    signal tag_q   : std_logic_vector(TAG_BITS downto 0);
    signal line_q  : std_logic_vector(511 downto 0);
    signal out_w   : word_t := (others => '0');          -- the word read last cycle
    signal out_ok  : std_logic := '0';                   -- tag_q and line_q hold out_w's line

    type state_t is (F_CLEAR, F_IDLE, F_ENTRY, F_READ, F_RECORD,
                     F_HEADER, F_WORDS, F_MISS, F_FAIL, F_STOP);
    signal state : state_t;

    signal reset_pending : std_logic;                    -- a reset command waits
    signal clear_cmd     : std_logic;                    -- the clear answers a reset command
    signal clear_idx     : unsigned(INDEX_BITS - 1 downto 0) := (others => '0');

    signal j      : unsigned(31 downto 0) := (others => '0');  -- the entry
    signal j_next : unsigned(31 downto 0) := (others => '0');  -- j + 1
    signal at_end : std_logic;                                 -- j + 1 is past the table
    signal last   : unsigned(31 downto 0);                     -- the item's last entry
    signal sends  : std_logic_vector(5 downto 0);              -- entry j's send count
    signal count  : word_t;                                    -- entry j's word count
    signal cur    : word_t := (others => '0');                 -- the next word to push
    signal stop_w : word_t;                                    -- the end of entry j's words
    signal ar_sent : std_logic;                                -- the miss's read is pending

    signal fail_code : std_logic_vector(3 downto 0);

    signal take_item : std_logic;
    signal hit       : std_logic;                        -- cur's word is in tag_q and line_q
    signal avail     : std_logic;                        -- tag_q and line_q are cur's line
    signal push_word : std_logic;
    signal word      : std_logic_vector(31 downto 0);

    signal misses : unsigned(63 downto 0);

    signal annot_base  : unsigned(39 downto 0);
    signal annot_words : word_t;
    signal entries     : unsigned(31 downto 0);
    signal record_addr : unsigned(31 downto 0);

    function index_of(w : word_t) return unsigned is
    begin
        return w(TAG_LOW - 1 downto 4);
    end function;

    function tag_of(w : word_t) return std_logic_vector is
    begin
        return std_logic_vector(w(25 downto TAG_LOW));
    end function;

begin

    annot_base  <= unsigned(i_annot_base);
    annot_words <= unsigned(i_annot_words);
    entries     <= unsigned(i_entries);
    record_addr <= unsigned(i_record_addr);

    assert ANNOT_LINES >= 2 and 2 ** INDEX_BITS = ANNOT_LINES
        report "backend_fetch: ANNOT_LINES must be a power of two, at least 2" severity failure;

    -- Records: port A takes the writes, ports A and B read j and j + 1
    record_write : process(aclk)
    begin
        if rising_edge(aclk) then
            rec_we <= '0';
            if i_record_we = '1' and record_addr < MAX_ENTRIES then
                rec_we <= '1';
            end if;
            rec_waddr <= record_addr(REC_BITS - 1 downto 0);
            rec_wdata <= i_record_data;
        end if;
    end process;

    rec_addr_a <= rec_waddr when rec_we = '1' else j(REC_BITS - 1 downto 0);
    rec_addr_b <= j_next(REC_BITS - 1 downto 0);

    record_a : process(aclk)
    begin
        if rising_edge(aclk) then
            if rec_we = '1' then
                records(to_integer(rec_addr_a)) := rec_wdata;
            else
                rec_a_mem <= records(to_integer(rec_addr_a));
            end if;
            rec_a <= rec_a_mem;
        end if;
    end process;

    record_b : process(aclk)
    begin
        if rising_edge(aclk) then
            rec_b_mem <= records(to_integer(rec_addr_b));
            rec_b     <= rec_b_mem;
        end if;
    end process;

    -- Cache: read rd_w's line every cycle; a write makes the read unusable
    avail     <= '1' when out_ok = '1' and out_w = cur else '0';
    hit       <= '1' when avail = '1' and tag_q = '1' & tag_of(cur) else '0';
    push_word <= '1' when state = F_WORDS and hit = '1' and i_slot_full = '0' else '0';
    rd_w      <= cur + 1 when push_word = '1' else cur;
    word      <= line_q(32 * to_integer(cur(3 downto 0)) + 31
                        downto 32 * to_integer(cur(3 downto 0)));

    tag_we  <= '1' when state = F_CLEAR or line_we = '1' else '0';
    tag_idx <= clear_idx when state = F_CLEAR else index_of(cur);
    tag_new <= '1' & tag_of(cur) when state = F_MISS else (others => '0');
    line_we <= '1' when ar_sent = '1' and m_annot_rvalid = '1'
                        and m_annot_rresp(1) = '0' else '0';

    cache_tags : process(aclk)
    begin
        if rising_edge(aclk) then
            if tag_we = '1' then
                tags(to_integer(tag_idx)) <= tag_new;
            end if;
            tag_q <= tags(to_integer(index_of(rd_w)));
        end if;
    end process;

    cache_lines : process(aclk)
    begin
        if rising_edge(aclk) then
            if line_we = '1' then
                lines(to_integer(index_of(cur))) <= m_annot_rdata;
            end if;
            line_q <= lines(to_integer(index_of(rd_w)));
        end if;
    end process;

    -- Outputs
    take_item     <= '1' when state = F_IDLE and reset_pending = '0' and s_item_tvalid = '1'
                     else '0';
    s_item_tready <= '1' when state = F_IDLE and reset_pending = '0' else '0';

    m_annot_araddr  <= std_logic_vector(annot_base + resize(cur(25 downto 4) & "000000", 40));
    m_annot_arlen   <= (others => '0');  -- one 64-byte beat
    m_annot_arsize  <= "110";
    m_annot_arvalid <= '1' when state = F_MISS and ar_sent = '0' else '0';
    m_annot_rready  <= ar_sent;  -- from a register: it enables the interconnect's data path

    o_slot_push <= '1' when push_word = '1'
                            or (state = F_HEADER and i_slot_full = '0')
                            or (state = F_FAIL and i_slot_full = '0') else '0';
    o_slot_data <= SLOT_FAILURE & std_logic_vector(j) & x"0000000" & fail_code when state = F_FAIL
                   else SLOT_HEADER & std_logic_vector(j) & sends & std_logic_vector(count)
                   when state = F_HEADER
                   else SLOT_WORD & x"00000000" & word;

    o_annot_misses <= std_logic_vector(misses);

    fsm : process(aclk)
        variable first, second : unsigned(32 downto 0);
        variable start, stop : word_t;

        procedure fail(code : std_logic_vector(3 downto 0)) is
        begin
            fail_code <= code;
            state     <= F_FAIL;
        end procedure;

        -- After entry j's last word: the item's next entry, or the next item
        procedure next_entry is
        begin
            if j = last then
                state <= F_IDLE;
            else
                j      <= j_next;
                j_next <= j_next + 1;
                state  <= F_ENTRY;
            end if;
        end procedure;
    begin
        if rising_edge(aclk) then
            o_reset_done <= '0';
            out_w  <= rd_w;
            out_ok <= not tag_we;

            if i_reset_cmd = '1' then
                reset_pending <= '1';
            end if;

            case state is
                when F_CLEAR =>
                    clear_idx <= clear_idx + 1;
                    if clear_idx = ANNOT_LINES - 1 then
                        o_reset_done <= clear_cmd;
                        state        <= F_IDLE;
                    end if;

                when F_IDLE =>
                    if reset_pending = '1' then
                        reset_pending <= i_reset_cmd;
                        clear_cmd     <= '1';
                        state         <= F_CLEAR;
                    elsif take_item = '1' then
                        first  := resize(unsigned(s_item_tdata(127 downto 96)), 33)
                                  + unsigned'(0 => s_item_tdata(0));
                        second := resize(unsigned(s_item_tdata(127 downto 96)), 33)
                                  + unsigned'(s_item_tdata(0) & not s_item_tdata(0));
                        j      <= first(31 downto 0);
                        j_next <= second(31 downto 0);
                        last   <= unsigned(s_item_tdata(95 downto 64));
                        if first <= unsigned(s_item_tdata(95 downto 64)) then
                            state <= F_ENTRY;
                        end if;
                    end if;

                when F_ENTRY =>
                    at_end <= '0';
                    if j_next >= entries or j_next >= MAX_ENTRIES then
                        at_end <= '1';
                    end if;
                    if j >= entries or j >= MAX_ENTRIES then
                        fail(FAIL_UNKNOWN);
                    else
                        state <= F_READ;
                    end if;

                when F_READ =>  -- the records' second cycle
                    state <= F_RECORD;

                when F_RECORD =>
                    start := unsigned(rec_a(25 downto 0));
                    if at_end = '1' then
                        stop := annot_words;
                    else
                        stop := unsigned(rec_b(25 downto 0));
                    end if;
                    sends  <= rec_a(31 downto 26);
                    count  <= stop - start;
                    cur    <= start;
                    stop_w <= stop;
                    if stop < start or stop > annot_words
                        or unsigned(rec_a(31 downto 26)) > MAX_SENDS then
                        fail(FAIL_RECORD);
                    else
                        state <= F_HEADER;
                    end if;

                when F_HEADER =>
                    if i_slot_full = '0' then
                        if count = 0 then
                            next_entry;
                        else
                            state <= F_WORDS;
                        end if;
                    end if;

                when F_WORDS =>
                    if push_word = '1' then
                        cur <= cur + 1;
                        if cur + 1 = stop_w then
                            next_entry;
                        end if;
                    elsif avail = '1' and hit = '0' then
                        ar_sent <= '0';
                        state   <= F_MISS;
                    end if;

                when F_MISS =>
                    if ar_sent = '0' then
                        ar_sent <= m_annot_arready;
                    elsif m_annot_rvalid = '1' then
                        ar_sent <= '0';
                        if m_annot_rresp(1) = '1' then
                            fail(FAIL_BUS);
                        else
                            misses <= misses + 1;
                            state  <= F_WORDS;
                        end if;
                    end if;

                when F_FAIL =>
                    if i_slot_full = '0' then
                        state <= F_STOP;
                    end if;

                when F_STOP =>
                    if reset_pending = '1' then
                        reset_pending <= i_reset_cmd;
                        clear_cmd     <= '1';
                        state         <= F_CLEAR;
                    end if;
            end case;

            if aresetn = '0' then
                state         <= F_CLEAR;
                clear_idx     <= (others => '0');
                clear_cmd     <= '0';
                reset_pending <= '0';
                ar_sent       <= '0';
                misses        <= (others => '0');
                o_reset_done  <= '0';
            end if;
        end if;
    end process;

end architecture;
