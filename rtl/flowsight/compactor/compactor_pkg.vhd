library ieee;
use ieee.std_logic_1164.all;

-- Compactor package: the slot queue's entries, between compactor_queue and compactor_extract

package compactor_pkg is

    -- An entry: the kind in bits 66:64, its payload in 63:0
    constant ENTRY_WIDTH : positive := 67;

    -- Atoms: the count in 28:24, the atoms in 23:0 (bit 0 the oldest, E = 1)
    constant ENTRY_ATOMS     : std_logic_vector(2 downto 0) := "000";
    -- The exception type in 4:0, its address follows
    constant ENTRY_EXCEPTION : std_logic_vector(2 downto 0) := "001";
    -- An address packet's whole address
    constant ENTRY_ADDRESS   : std_logic_vector(2 downto 0) := "010";
    -- The decoder saw an overflow in that cycle
    constant ENTRY_OVERFLOW  : std_logic_vector(2 downto 0) := "011";
    -- Slots dropped on a full queue, their count in 23:0
    constant ENTRY_LOST      : std_logic_vector(2 downto 0) := "100";

end package;
