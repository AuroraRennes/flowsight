library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity stm_decoder_axi is
    port (
        aclk        : in  std_logic;
        aresetn     : in  std_logic;

        -- Decoder slots
        i_valid0   : in std_logic;
        i_payload0   : in std_logic_vector(63 downto 0);
        i_valid1   : in std_logic;
        i_payload1   : in std_logic_vector(63 downto 0);
        i_valid2   : in std_logic;
        i_payload2   : in std_logic_vector(63 downto 0);
        i_valid3   : in std_logic;
        i_payload3   : in std_logic_vector(63 downto 0);
        i_valid4   : in std_logic;
        i_payload4   : in std_logic_vector(63 downto 0);
        i_valid5   : in std_logic;
        i_payload5   : in std_logic_vector(63 downto 0);
        i_valid6   : in std_logic;
        i_payload6   : in std_logic_vector(63 downto 0);
        i_valid7   : in std_logic;
        i_payload7   : in std_logic_vector(63 downto 0);

        -- AXI-Stream FIFO interface
        axi_tready : in  std_logic;
        axi_tdata  : out std_logic_vector(511 downto 0); -- 8*64bits = 512, AXI expects
        axi_tvalid : out std_logic;
        axi_tlast  : out std_logic
    );
end stm_decoder_axi;

architecture Behavioral of stm_decoder_axi is
    -- Payload with its highest bit substitued for its corresponding valid signal
    subtype slot_record_t is std_logic_vector(63 downto 0);

    signal record0, record1, record2, record3, record4, record5, record6, record7 : slot_record_t;
    signal packet_valid: std_logic;

begin

    -- Pack each slot, since the data are addresses, we can safely
    -- use the upper bit to encode the valid signal.
    record0 <= i_payload0(63 downto 1) & i_valid0;
    record1 <= i_payload1(63 downto 1) & i_valid1;
    record2 <= i_payload2(63 downto 1) & i_valid2;
    record3 <= i_payload3(63 downto 1) & i_valid3;
    record4 <= i_payload4(63 downto 1) & i_valid4;
    record5 <= i_payload5(63 downto 1) & i_valid5;
    record6 <= i_payload6(63 downto 1) & i_valid6;
    record7 <= i_payload7(63 downto 1) & i_valid7;

    -- Ready when any valid is up
    packet_valid <= i_valid0 or i_valid1 or i_valid2 or i_valid3
                 or i_valid4 or i_valid5 or i_valid6 or i_valid7;

-- Combine into one wide AXI-Stream beat
axi_handshake: process(aclk)
begin
    if rising_edge(aclk) then
        if aresetn = '0' then
            axi_tdata  <= (others => '0');
            axi_tvalid <= '0';
            axi_tlast  <= '0';
        else
            if packet_valid = '1' and axi_tready = '1' then
                -- only send when any slot is valid
                axi_tdata  <= record7 & record6 & record5 & record4 & record3 & record2 & record1 & record0;
                axi_tvalid <= '1';
                axi_tlast  <= '1';
            else
                axi_tvalid <= '0';
                axi_tlast  <= '0';
            end if;
        end if;
    end if;
end process;
end Behavioral;
