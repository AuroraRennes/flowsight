library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity etm_decoder_axi is
    generic (
        ATOM_ELTS_SIZE : integer := 24;
        ATOM_NB_SIZE   : integer := 5
    );
    port (
        aclk        : in  std_logic;
        aresetn     : in  std_logic;

        -- Decoder slots
        i_atom_valid0      : in  std_logic;
        i_exception_valid0 : in  std_logic;
        i_address_reg_0_0  : in  std_logic_vector(63 downto 0);
        i_atom_elements0   : in  std_logic_vector(ATOM_ELTS_SIZE-1 downto 0);
        i_atom_nb0         : in  unsigned(ATOM_NB_SIZE-1 downto 0);

        i_atom_valid1      : in  std_logic;
        i_exception_valid1 : in  std_logic;
        i_address_reg_0_1  : in  std_logic_vector(63 downto 0);
        i_atom_elements1   : in  std_logic_vector(ATOM_ELTS_SIZE-1 downto 0);
        i_atom_nb1         : in  unsigned(ATOM_NB_SIZE-1 downto 0);

        i_atom_valid2      : in  std_logic;
        i_exception_valid2 : in  std_logic;
        i_address_reg_0_2  : in  std_logic_vector(63 downto 0);
        i_atom_elements2   : in  std_logic_vector(ATOM_ELTS_SIZE-1 downto 0);
        i_atom_nb2         : in  unsigned(ATOM_NB_SIZE-1 downto 0);

        i_atom_valid3      : in  std_logic;
        i_exception_valid3 : in  std_logic;
        i_address_reg_0_3  : in  std_logic_vector(63 downto 0);
        i_atom_elements3   : in  std_logic_vector(ATOM_ELTS_SIZE-1 downto 0);
        i_atom_nb3         : in  unsigned(ATOM_NB_SIZE-1 downto 0);

        -- AXI-Stream FIFO interface
        axi_tready : in  std_logic;
        axi_tdata  : out std_logic_vector(511 downto 0); -- 4×96 bits = 384, AXI-DMA expects a power of two so 128bit padding...
        axi_tvalid : out std_logic;
        axi_tlast  : out std_logic
    );
end etm_decoder_axi;

architecture Behavioral of etm_decoder_axi is

    -- per-byte record width: 64 + ATOM_ELTS_SIZE (24) + ATOM_NB_SIZE (5) + 2 (valid exc/valid atom) rounded to 96
    subtype slot_record_t is std_logic_vector(95 downto 0);

    signal padding : std_logic_vector(127 downto 0);

    signal record0, record1, record2, record3 : slot_record_t;
    signal packet_valid: std_logic;

begin

    -- Pack each slot
    record0 <= i_address_reg_0_0 & i_atom_elements0 & std_logic_vector(i_atom_nb0) & i_atom_valid0 & i_exception_valid0 & '0';
    record1 <= i_address_reg_0_1 & i_atom_elements1 & std_logic_vector(i_atom_nb1) & i_atom_valid1 & i_exception_valid1 & '0';
    record2 <= i_address_reg_0_2 & i_atom_elements2 & std_logic_vector(i_atom_nb2) & i_atom_valid2 & i_exception_valid2 & '0';
    record3 <= i_address_reg_0_3 & i_atom_elements3 & std_logic_vector(i_atom_nb3) & i_atom_valid3 & i_exception_valid3 & '0';

    -- Ready when any valid is up
    packet_valid <= i_atom_valid0 or i_exception_valid0
                 or i_atom_valid1 or i_exception_valid1
                 or i_atom_valid2 or i_exception_valid2
                 or i_atom_valid3 or i_exception_valid3;

-- Combine into one wide AXI-Stream beat
axi_handshake: process(aclk)
begin
    padding <= (others => '0');
    if rising_edge(aclk) then
        if aresetn = '0' then
            axi_tdata  <= (others => '0');
            axi_tvalid <= '0';
            axi_tlast  <= '0';
        else
            if packet_valid = '1' and axi_tready = '1' then
                -- only send when any slot is valid
                axi_tdata  <= padding & record3 & record2 & record1 & record0;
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
