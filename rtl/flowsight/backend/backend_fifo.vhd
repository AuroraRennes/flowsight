library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Back end FIFO
--
-- A first-word-fall-through FIFO in block RAM, with an output register in
-- front of the memory: a slot pushed into an empty FIFO shows two cycles later.
--
-- Ports:
--   i_push, i_data     push a slot when o_full is low
--   o_valid, o_data    the oldest slot, taken by i_pop
--   i_clear            drop every slot
--
-- Generics:
--   WIDTH              slot width in bits
--   DEPTH              number of slots in the memory (the output register holds one more)

entity backend_fifo is
    generic (
        WIDTH : positive;
        DEPTH : positive
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;
        i_clear : in std_logic;

        i_push : in  std_logic;
        i_data : in  std_logic_vector(WIDTH - 1 downto 0);
        o_full : out std_logic;

        o_valid : out std_logic;
        o_data  : out std_logic_vector(WIDTH - 1 downto 0);
        i_pop   : in  std_logic
    );
end entity;

architecture rtl of backend_fifo is

    type mem_t is array (0 to DEPTH - 1) of std_logic_vector(WIDTH - 1 downto 0);
    signal mem : mem_t;

    signal wr_ptr, rd_ptr : natural range 0 to DEPTH - 1;
    signal count          : natural range 0 to DEPTH;    -- slots in the memory
    signal out_valid      : std_logic;
    signal full           : std_logic;                   -- count = DEPTH, from a register
    signal load           : std_logic;                   -- the output register takes the next slot

begin

    o_full  <= full;
    o_valid <= out_valid;
    load    <= '1' when count /= 0 and (out_valid = '0' or i_pop = '1') else '0';

    write : process(aclk)
    begin
        if rising_edge(aclk) then
            if i_push = '1' and full = '0' then
                mem(wr_ptr) <= i_data;
            end if;
        end if;
    end process;

    read : process(aclk)
    begin
        if rising_edge(aclk) then
            if load = '1' then
                o_data <= mem(rd_ptr);
            end if;
        end if;
    end process;

    pointers : process(aclk)
        variable pushed, loaded : boolean;
    begin
        if rising_edge(aclk) then
            pushed := i_push = '1' and full = '0';
            loaded := load = '1';
            if aresetn = '0' or i_clear = '1' then
                wr_ptr    <= 0;
                rd_ptr    <= 0;
                count     <= 0;
                full      <= '0';
                out_valid <= '0';
            else
                if pushed then
                    wr_ptr <= (wr_ptr + 1) mod DEPTH;
                end if;
                if loaded then
                    rd_ptr <= (rd_ptr + 1) mod DEPTH;
                end if;
                if pushed and not loaded then
                    count <= count + 1;
                    if count = DEPTH - 1 then
                        full <= '1';
                    end if;
                elsif loaded and not pushed then
                    count <= count - 1;
                    full  <= '0';
                end if;
                if loaded then
                    out_valid <= '1';
                elsif i_pop = '1' then
                    out_valid <= '0';
                end if;
            end if;
        end if;
    end process;

end architecture;
