library ieee;
use ieee.std_logic_1164.all;

-- Compactor: a register slice between the slot queue and the extractor
--
-- Registers the entries and the ready, at full rate: a second register takes the entry that
-- arrives in the cycle the output stalls.

entity compactor_slice is
    generic (
        WIDTH : positive := 67
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        s_valid : in  std_logic;
        s_entry : in  std_logic_vector(WIDTH - 1 downto 0);
        s_ready : out std_logic;

        m_valid : out std_logic;
        m_entry : out std_logic_vector(WIDTH - 1 downto 0);
        m_ready : in  std_logic
    );
end entity;

architecture rtl of compactor_slice is

    signal out_valid  : std_logic;
    signal out_entry  : std_logic_vector(WIDTH - 1 downto 0);
    signal skid_valid : std_logic;
    signal skid_entry : std_logic_vector(WIDTH - 1 downto 0);

begin

    s_ready <= not skid_valid;
    m_valid <= out_valid;
    m_entry <= out_entry;

    process (aclk)
    begin
        if rising_edge(aclk) then
            if skid_valid = '0' then
                if out_valid = '0' or m_ready = '1' then
                    out_valid <= s_valid;
                    out_entry <= s_entry;
                elsif s_valid = '1' then
                    skid_valid <= '1';
                    skid_entry <= s_entry;
                end if;
            elsif m_ready = '1' then
                out_entry  <= skid_entry;
                skid_valid <= '0';
            end if;

            if aresetn = '0' then
                out_valid  <= '0';
                skid_valid <= '0';
            end if;
        end if;
    end process;

end architecture;
