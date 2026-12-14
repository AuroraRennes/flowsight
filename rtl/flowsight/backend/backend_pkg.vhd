library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Back end package
--
-- Constants shared by the back end and its testbench: status codes, reply
-- kinds, syscall record operations and the register tag layout.

package backend_pkg is

    -- Status codes, the first failure (o_status_code)
    constant FAIL_NONE    : std_logic_vector(3 downto 0) := x"0";
    constant FAIL_ALARM   : std_logic_vector(3 downto 0) := x"1";  -- an ALARM word
    constant FAIL_EVENT   : std_logic_vector(3 downto 0) := x"2";  -- a tag move or a signal
    constant FAIL_SHADOW  : std_logic_vector(3 downto 0) := x"3";  -- shadow area exhausted
    constant FAIL_REPORT  : std_logic_vector(3 downto 0) := x"4";  -- a drain report
    constant FAIL_UNKNOWN : std_logic_vector(3 downto 0) := x"5";  -- a block with no record

    -- Reply kinds, bits 65:64 of a reply (bits 63:0: the first tagged address)
    constant REPLY_CLEAN   : std_logic_vector(1 downto 0) := "00";
    constant REPLY_TAINTED : std_logic_vector(1 downto 0) := "01";
    constant REPLY_FAILED  : std_logic_vector(1 downto 0) := "10";

    -- Syscall record operations, bits 7:0 of an operation's first word
    constant OP_LABEL       : natural := 0;  -- address, length
    constant OP_CHECK_RANGE : natural := 1;  -- address, length
    constant OP_MOVE        : natural := 2;  -- destination, length, source
    constant OP_SIGNAL      : natural := 3;  -- handler, restorer, SP, FP

    -- Number of words after an operation's first word
    function op_words(op : natural) return natural;

    -- Register tags: one bit per X register, one per byte of each V register
    constant X_REGS    : natural := 31;
    constant V_REGS    : natural := 32;
    constant V_BYTES   : natural := 16;
    constant REG_LINES : natural := 1 + V_REGS;  -- debug read port: X tags, then each V's

end package;

package body backend_pkg is

    function op_words(op : natural) return natural is
    begin
        case op is
            when OP_MOVE   => return 3;
            when OP_SIGNAL => return 4;
            when others    => return 2;
        end case;
    end function;

end package body;
