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
-- tag. An entry past MAX_ENTRIES reads as zero.

entity drain_runs is
    generic (
        MAX_ENTRIES : positive := 2 ** 17;
        PORTS       : positive := 2;
        TAGS        : positive := 8;
        LATENCY     : positive := 2   -- cycles from a request to its answer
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
        m_run   : out run_array_t(0 to PORTS - 1)
    );
end entity;

architecture rtl of drain_runs is

    type word_array_t is array (natural range <>) of std_logic_vector(16 downto 0);
    signal mem : word_array_t(0 to MAX_ENTRIES - 1);

    type stage_t is record
        valid : std_logic;
        tag   : natural range 0 to TAGS - 1;
        word  : std_logic_vector(16 downto 0);
    end record;

    constant STAGE_EMPTY : stage_t := ('0', 0, (others => '0'));

    type pipe_t is array (0 to LATENCY - 1) of stage_t;
    type pipes_t is array (0 to PORTS - 1) of pipe_t;
    signal pipes : pipes_t := (others => (others => STAGE_EMPTY));

begin

    tables : process(aclk)
    begin
        if rising_edge(aclk) then
            if i_we = '1' and i_addr < MAX_ENTRIES then
                mem(to_integer(i_addr)) <= i_data;
            end if;
        end if;
    end process;

    -- The read, then LATENCY - 1 stages, per port
    read : process(aclk)
    begin
        if rising_edge(aclk) then
            for p in 0 to PORTS - 1 loop
                pipes(p)(0).valid <= s_valid(p);
                pipes(p)(0).tag   <= s_tag(p);
                if s_entry(p) < MAX_ENTRIES then
                    pipes(p)(0).word <= mem(to_integer(s_entry(p)));
                else
                    pipes(p)(0).word <= (others => '0');
                end if;
                for s in 1 to LATENCY - 1 loop
                    pipes(p)(s) <= pipes(p)(s - 1);
                end loop;
            end loop;
        end if;
    end process;

    answers : for p in 0 to PORTS - 1 generate
        m_valid(p)      <= pipes(p)(LATENCY - 1).valid;
        m_tag(p)        <= pipes(p)(LATENCY - 1).tag;
        m_run(p).length <= unsigned(pipes(p)(LATENCY - 1).word(5 downto 0));
        m_run(p).sends  <= unsigned(pipes(p)(LATENCY - 1).word(16 downto 6));
    end generate;

end architecture;
