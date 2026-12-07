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
-- tag, also given one-hot in m_hit. An entry past MAX_ENTRIES reads as zero.

entity drain_runs is
    generic (
        MAX_ENTRIES : positive := 2 ** 17;
        PORTS       : positive := 2;
        TAGS        : positive := 8;
        LATENCY     : positive := 3   -- cycles from a request to its answer, at least 2
    );
    port (
        aclk : in std_logic;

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

    type word_array_t is array (natural range <>) of std_logic_vector(16 downto 0);
    signal mem : word_array_t(0 to MAX_ENTRIES - 1);

    -- Side by side, not chained: a chain of BRAMs is too slow to read in a cycle
    attribute cascade_height : integer;
    attribute cascade_height of mem : signal is 1;

    type stage_t is record
        valid : std_logic;
        tag   : natural range 0 to TAGS - 1;
        hit   : std_logic_vector(TAGS - 1 downto 0);  -- the tag, one-hot, when valid
        word  : std_logic_vector(16 downto 0);
    end record;

    constant STAGE_EMPTY : stage_t := ('0', 0, (others => '0'), (others => '0'));

    -- The requests, registered: the entry, and whether it is held
    type request_t is record
        valid : std_logic;
        tag   : natural range 0 to TAGS - 1;
        held  : boolean;
        entry : natural range 0 to MAX_ENTRIES - 1;
    end record;

    type requests_t is array (0 to PORTS - 1) of request_t;
    signal reqs : requests_t := (others => ('0', 0, false, 0));

    type pipe_t is array (0 to LATENCY - 2) of stage_t;
    type pipes_t is array (0 to PORTS - 1) of pipe_t;
    signal pipes : pipes_t := (others => (others => STAGE_EMPTY));

    -- Flip-flops, not shift registers: the answer leaves from them
    attribute shreg_extract : string;
    attribute shreg_extract of pipes : signal is "no";

begin

    assert LATENCY >= 2 report "drain_runs: LATENCY is at least 2" severity failure;

    tables : process(aclk)
    begin
        if rising_edge(aclk) then
            if i_we = '1' and i_addr < MAX_ENTRIES then
                mem(to_integer(i_addr)) <= i_data;
            end if;
        end if;
    end process;

    -- The request, then the read, then LATENCY - 2 stages, per port
    read : process(aclk)
    begin
        if rising_edge(aclk) then
            for p in 0 to PORTS - 1 loop
                reqs(p).valid <= s_valid(p);
                reqs(p).tag   <= s_tag(p);
                reqs(p).held  <= s_entry(p) < MAX_ENTRIES;
                reqs(p).entry <= to_integer(s_entry(p) mod MAX_ENTRIES);

                pipes(p)(0).valid <= reqs(p).valid;
                pipes(p)(0).tag   <= reqs(p).tag;
                for t in 0 to TAGS - 1 loop
                    if reqs(p).valid = '1' and reqs(p).tag = t then
                        pipes(p)(0).hit(t) <= '1';
                    else
                        pipes(p)(0).hit(t) <= '0';
                    end if;
                end loop;
                if reqs(p).held then
                    pipes(p)(0).word <= mem(reqs(p).entry);
                else
                    pipes(p)(0).word <= (others => '0');
                end if;
                for s in 1 to LATENCY - 2 loop
                    pipes(p)(s) <= pipes(p)(s - 1);
                end loop;
            end loop;
        end if;
    end process;

    answers : for p in 0 to PORTS - 1 generate
        m_valid(p)      <= pipes(p)(LATENCY - 2).valid;
        m_tag(p)        <= pipes(p)(LATENCY - 2).tag;
        m_hit((p + 1) * TAGS - 1 downto p * TAGS) <= pipes(p)(LATENCY - 2).hit;
        m_run(p).length <= unsigned(pipes(p)(LATENCY - 2).word(5 downto 0));
        m_run(p).sends  <= unsigned(pipes(p)(LATENCY - 2).word(16 downto 6));
    end generate;

end architecture;
