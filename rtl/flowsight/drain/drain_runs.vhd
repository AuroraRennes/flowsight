library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.drain_pkg.all;

-- Pipelined drain: the run records
--
-- Holds .hbngruns, written by the PS: per entry, the entries after it up to the
-- end of its run (bits 5:0) and the run's sends (bits 16:6).
--
-- Takes PORTS reads a cycle; each is answered LATENCY cycles after it, with its
-- tag, also given one-hot in m_hit. A record past the table (at i_entries or
-- after) reads as zero. The answer also gives the run's last entry, the entry
-- after it, and whether that one is past the table.

entity drain_runs is
    generic (
        MAX_ENTRIES : positive := 2 ** 17;
        PORTS       : positive := 2;
        TAGS        : positive := 8;
        LATENCY     : positive := 3   -- cycles from a request to its answer, at least 3
    );
    port (
        aclk : in std_logic;

        i_entries : in unsigned(31 downto 0);  -- configuration, held while running

        -- The table, one record at a time
        i_we   : in std_logic;
        i_addr : in unsigned(31 downto 0);
        i_data : in std_logic_vector(16 downto 0);

        s_valid : in std_logic_vector(PORTS - 1 downto 0);
        s_tag   : in tag_array_t(0 to PORTS - 1);
        s_entry : in entry_array_t(0 to PORTS - 1);

        m_valid : out std_logic_vector(PORTS - 1 downto 0);
        m_tag   : out tag_array_t(0 to PORTS - 1);
        m_hit   : out std_logic_vector(PORTS * TAGS - 1 downto 0);  -- bit p * TAGS + tag: valid with that tag
        m_run   : out run_array_t(0 to PORTS - 1)
    );
end entity;

architecture rtl of drain_runs is

    -- Entry numbers, 0 to MAX_ENTRIES
    constant ENTRY_BITS : positive := clog2(MAX_ENTRIES + 1);
    subtype entry_t is unsigned(ENTRY_BITS - 1 downto 0);

    type word_array_t is array (natural range <>) of std_logic_vector(16 downto 0);
    signal mem : word_array_t(0 to MAX_ENTRIES - 1);

    -- Side by side, not chained: a chain of BRAMs is too slow to read in a cycle
    attribute cascade_height : integer;
    attribute cascade_height of mem : signal is 1;

    type stage_t is record
        valid  : std_logic;
        tag    : natural range 0 to TAGS - 1;
        hit    : std_logic_vector(TAGS - 1 downto 0);  -- the tag, one-hot, when valid
        word   : std_logic_vector(16 downto 0);        -- as read; the last stage's, zero if not held
        held   : std_logic;                            -- the entry is in the table
        entry  : entry_t;                              -- the entry read
        succ   : entry_t;                              -- the entry after it
        room   : unsigned(6 downto 0);                 -- the table's entries after it, up to 64
        last   : entry_t;                              -- the answer's, set by the last stage
        next_k : entry_t;
        off    : std_logic;
    end record;

    constant STAGE_EMPTY : stage_t := (
        valid => '0', tag => 0, hit => (others => '0'), word => (others => '0'), held => '0',
        entry => (others => '0'), succ => (others => '0'), room => (others => '0'),
        last => (others => '0'), next_k => (others => '0'), off => '0'
    );

    -- The requests, registered
    type request_t is record
        valid : std_logic;
        tag   : natural range 0 to TAGS - 1;
        entry : natural range 0 to MAX_ENTRIES - 1;
        full  : entry_t;  -- the entry asked for
        succ  : entry_t;
    end record;

    type requests_t is array (0 to PORTS - 1) of request_t;
    -- Copied as needed: they drive the address of many memories
    attribute max_fanout : integer;
    signal reqs : requests_t := (others => ('0', 0, 0, (others => '0'), (others => '0')));

    attribute max_fanout of reqs : signal is 16;

    type pipe_t is array (0 to LATENCY - 2) of stage_t;
    type pipes_t is array (0 to PORTS - 1) of pipe_t;
    signal pipes : pipes_t := (others => (others => STAGE_EMPTY));

    -- Flip-flops, not shift registers: the answer leaves from them
    attribute shreg_extract : string;
    attribute shreg_extract of pipes : signal is "no";

begin

    assert LATENCY >= 3 report "drain_runs: LATENCY is at least 3" severity failure;

    tables : process(aclk)
    begin
        if rising_edge(aclk) then
            if i_we = '1' and i_addr < MAX_ENTRIES then
                mem(to_integer(i_addr)) <= i_data;
            end if;
        end if;
    end process;

    -- The request, then the read, then LATENCY - 2 stages, per port; the last one adds the length
    read : process(aclk)
        variable left : unsigned(ENTRY_BITS downto 0);
        variable len  : unsigned(5 downto 0);
    begin
        if rising_edge(aclk) then
            for p in 0 to PORTS - 1 loop
                reqs(p).valid <= s_valid(p);
                reqs(p).tag   <= s_tag(p);
                reqs(p).entry <= to_integer(s_entry(p) mod MAX_ENTRIES);
                reqs(p).full  <= resize(s_entry(p), ENTRY_BITS);
                reqs(p).succ  <= resize(s_entry(p), ENTRY_BITS) + 1;

                pipes(p)(0).valid <= reqs(p).valid;
                pipes(p)(0).tag   <= reqs(p).tag;
                pipes(p)(0).entry <= reqs(p).full;
                pipes(p)(0).succ  <= reqs(p).succ;
                pipes(p)(0).held  <= '1';
                left := ('0' & resize(i_entries, ENTRY_BITS)) - ('0' & reqs(p).succ);
                if left(ENTRY_BITS) = '1' then  -- the entry is past the table
                    pipes(p)(0).held <= '0';
                    pipes(p)(0).room <= (others => '0');
                elsif left > 64 then
                    pipes(p)(0).room <= to_unsigned(64, 7);
                else
                    pipes(p)(0).room <= left(6 downto 0);
                end if;
                for t in 0 to TAGS - 1 loop
                    if reqs(p).valid = '1' and reqs(p).tag = t then
                        pipes(p)(0).hit(t) <= '1';
                    else
                        pipes(p)(0).hit(t) <= '0';
                    end if;
                end loop;
                pipes(p)(0).word <= mem(reqs(p).entry);
                for s in 1 to LATENCY - 2 loop
                    pipes(p)(s) <= pipes(p)(s - 1);
                end loop;
                -- a record past the table reads as zero
                len := unsigned(pipes(p)(LATENCY - 3).word(5 downto 0));
                if pipes(p)(LATENCY - 3).held = '0' then
                    len := (others => '0');
                    pipes(p)(LATENCY - 2).word <= (others => '0');
                end if;
                pipes(p)(LATENCY - 2).last   <= pipes(p)(LATENCY - 3).entry + len;
                pipes(p)(LATENCY - 2).next_k <= pipes(p)(LATENCY - 3).succ + len;
                if resize(len, 7) >= pipes(p)(LATENCY - 3).room then
                    pipes(p)(LATENCY - 2).off <= '1';
                else
                    pipes(p)(LATENCY - 2).off <= '0';
                end if;
            end loop;
        end if;
    end process;

    answers : for p in 0 to PORTS - 1 generate
        m_valid(p)      <= pipes(p)(LATENCY - 2).valid;
        m_tag(p)        <= pipes(p)(LATENCY - 2).tag;
        m_hit((p + 1) * TAGS - 1 downto p * TAGS) <= pipes(p)(LATENCY - 2).hit;
        m_run(p).length <= unsigned(pipes(p)(LATENCY - 2).word(5 downto 0));
        m_run(p).sends  <= unsigned(pipes(p)(LATENCY - 2).word(16 downto 6));
        m_run(p).last   <= resize(pipes(p)(LATENCY - 2).last, 32);
        m_run(p).next_k <= resize(pipes(p)(LATENCY - 2).next_k, 32);
        m_run(p).off    <= pipes(p)(LATENCY - 2).off;
    end generate;

end architecture;
