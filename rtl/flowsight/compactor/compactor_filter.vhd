library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Compactor: the slot filter
--
-- Drops, a cycle after the decoder, the slots the extractor would drop without an event, so that
-- the slot queue only gets the ones it needs: atoms while the last address is outside
-- [i_trace_low, i_trace_high), and an address outside when the last one was outside too. Keeps
-- the address that leaves the range, and the one after an exception, which then counts as
-- outside. The last address only changes on an address slot, where the decoder's address is
-- whole. A slot is what the queue sees in it: an atom first, then an exception, then an address.
-- An overflow, or enable low, makes the last address outside.
--
-- Ports:
--   i_enable               low: nothing is dropped, the last address is outside
--   i_trace_low/high       the traced range, held while the trace runs
--   i_*N, i_overflow_count the decoder's slot N and overflows, in trace order
--   o_*N, o_overflow_count the same a cycle later, with the dropped slots' valids low
--   o_atoms_filtered       the atoms dropped, saturating, cleared on reset

entity compactor_filter is
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        i_enable     : in std_logic;
        i_trace_low  : in std_logic_vector(63 downto 0);
        i_trace_high : in std_logic_vector(63 downto 0);

        i_atom_valid0      : in std_logic;
        i_exception_valid0 : in std_logic;
        i_address_valid0   : in std_logic;
        i_address_reg_0_0  : in std_logic_vector(63 downto 0);
        i_atom_elements0   : in std_logic_vector(23 downto 0);
        i_atom_nb0         : in std_logic_vector(4 downto 0);
        i_exception_type0  : in std_logic_vector(4 downto 0);

        i_atom_valid1      : in std_logic;
        i_exception_valid1 : in std_logic;
        i_address_valid1   : in std_logic;
        i_address_reg_0_1  : in std_logic_vector(63 downto 0);
        i_atom_elements1   : in std_logic_vector(23 downto 0);
        i_atom_nb1         : in std_logic_vector(4 downto 0);
        i_exception_type1  : in std_logic_vector(4 downto 0);

        i_atom_valid2      : in std_logic;
        i_exception_valid2 : in std_logic;
        i_address_valid2   : in std_logic;
        i_address_reg_0_2  : in std_logic_vector(63 downto 0);
        i_atom_elements2   : in std_logic_vector(23 downto 0);
        i_atom_nb2         : in std_logic_vector(4 downto 0);
        i_exception_type2  : in std_logic_vector(4 downto 0);

        i_atom_valid3      : in std_logic;
        i_exception_valid3 : in std_logic;
        i_address_valid3   : in std_logic;
        i_address_reg_0_3  : in std_logic_vector(63 downto 0);
        i_atom_elements3   : in std_logic_vector(23 downto 0);
        i_atom_nb3         : in std_logic_vector(4 downto 0);
        i_exception_type3  : in std_logic_vector(4 downto 0);

        i_overflow_count : in std_logic_vector(2 downto 0);

        o_atom_valid0      : out std_logic;
        o_exception_valid0 : out std_logic;
        o_address_valid0   : out std_logic;
        o_address_reg_0_0  : out std_logic_vector(63 downto 0);
        o_atom_elements0   : out std_logic_vector(23 downto 0);
        o_atom_nb0         : out std_logic_vector(4 downto 0);
        o_exception_type0  : out std_logic_vector(4 downto 0);

        o_atom_valid1      : out std_logic;
        o_exception_valid1 : out std_logic;
        o_address_valid1   : out std_logic;
        o_address_reg_0_1  : out std_logic_vector(63 downto 0);
        o_atom_elements1   : out std_logic_vector(23 downto 0);
        o_atom_nb1         : out std_logic_vector(4 downto 0);
        o_exception_type1  : out std_logic_vector(4 downto 0);

        o_atom_valid2      : out std_logic;
        o_exception_valid2 : out std_logic;
        o_address_valid2   : out std_logic;
        o_address_reg_0_2  : out std_logic_vector(63 downto 0);
        o_atom_elements2   : out std_logic_vector(23 downto 0);
        o_atom_nb2         : out std_logic_vector(4 downto 0);
        o_exception_type2  : out std_logic_vector(4 downto 0);

        o_atom_valid3      : out std_logic;
        o_exception_valid3 : out std_logic;
        o_address_valid3   : out std_logic;
        o_address_reg_0_3  : out std_logic_vector(63 downto 0);
        o_atom_elements3   : out std_logic_vector(23 downto 0);
        o_atom_nb3         : out std_logic_vector(4 downto 0);
        o_exception_type3  : out std_logic_vector(4 downto 0);

        o_overflow_count : out std_logic_vector(2 downto 0);

        o_atoms_filtered : out std_logic_vector(31 downto 0)
    );
end entity;

architecture rtl of compactor_filter is

    type bits_t is array (0 to 3) of std_logic;
    type addresses_t is array (0 to 3) of std_logic_vector(63 downto 0);
    type nbs_t is array (0 to 3) of std_logic_vector(4 downto 0);

    signal atom_in, exc_in, addr_in : bits_t;
    signal address_in : addresses_t;
    signal nb_in      : nbs_t;

    -- The last address was inside the range; an exception waits for its address
    signal inside_last : std_logic;
    signal exc_wait    : std_logic;

    signal atom_out, exc_out, addr_out : bits_t;
    signal dropped_last : natural range 0 to 127;  -- added to the counter a cycle later
    signal filtered     : unsigned(31 downto 0);

begin

    atom_in    <= (i_atom_valid0, i_atom_valid1, i_atom_valid2, i_atom_valid3);
    exc_in     <= (i_exception_valid0, i_exception_valid1, i_exception_valid2, i_exception_valid3);
    addr_in    <= (i_address_valid0, i_address_valid1, i_address_valid2, i_address_valid3);
    address_in <= (i_address_reg_0_0, i_address_reg_0_1, i_address_reg_0_2, i_address_reg_0_3);
    nb_in      <= (i_atom_nb0, i_atom_nb1, i_atom_nb2, i_atom_nb3);

    process (aclk)
        variable inside  : std_logic;
        variable waiting : std_logic;
        variable here    : boolean;
        variable dropped : natural range 0 to 127;
    begin
        if rising_edge(aclk) then
            -- An overflow goes before its cycle's slots
            inside  := inside_last;
            waiting := exc_wait;
            if i_enable = '0' or unsigned(i_overflow_count) /= 0 then
                inside  := '0';
                waiting := '0';
            end if;
            dropped := 0;

            for n in 0 to 3 loop
                here := unsigned(address_in(n)) >= unsigned(i_trace_low) and
                        unsigned(address_in(n)) < unsigned(i_trace_high);
                atom_out(n) <= '0';
                exc_out(n)  <= '0';
                addr_out(n) <= '0';
                if atom_in(n) = '1' then
                    if inside = '1' or i_enable = '0' then
                        atom_out(n) <= '1';
                    else
                        dropped := dropped + to_integer(unsigned(nb_in(n)));
                    end if;
                elsif exc_in(n) = '1' then
                    exc_out(n) <= '1';
                    waiting    := '1';
                elsif addr_in(n) = '1' then
                    if here or inside = '1' or waiting = '1' or i_enable = '0' then
                        addr_out(n) <= '1';
                    end if;
                    -- Where an exception resumes, the kernel runs next
                    if waiting = '1' or not here then
                        inside := '0';
                    else
                        inside := '1';
                    end if;
                    waiting := '0';
                end if;
            end loop;

            inside_last <= inside;
            exc_wait    <= waiting;
            if i_enable = '0' then
                inside_last <= '0';
                exc_wait    <= '0';
            end if;

            dropped_last <= dropped;
            if filtered + dropped_last < filtered then
                filtered <= (others => '1');
            else
                filtered <= filtered + dropped_last;
            end if;

            o_address_reg_0_0 <= i_address_reg_0_0;
            o_address_reg_0_1 <= i_address_reg_0_1;
            o_address_reg_0_2 <= i_address_reg_0_2;
            o_address_reg_0_3 <= i_address_reg_0_3;
            o_atom_elements0  <= i_atom_elements0;
            o_atom_elements1  <= i_atom_elements1;
            o_atom_elements2  <= i_atom_elements2;
            o_atom_elements3  <= i_atom_elements3;
            o_atom_nb0        <= i_atom_nb0;
            o_atom_nb1        <= i_atom_nb1;
            o_atom_nb2        <= i_atom_nb2;
            o_atom_nb3        <= i_atom_nb3;
            o_exception_type0 <= i_exception_type0;
            o_exception_type1 <= i_exception_type1;
            o_exception_type2 <= i_exception_type2;
            o_exception_type3 <= i_exception_type3;
            o_overflow_count  <= i_overflow_count;

            if aresetn = '0' then
                inside_last      <= '0';
                exc_wait         <= '0';
                atom_out         <= (others => '0');
                exc_out          <= (others => '0');
                addr_out         <= (others => '0');
                o_overflow_count <= (others => '0');
                dropped_last     <= 0;
                filtered         <= (others => '0');
            end if;
        end if;
    end process;

    o_atom_valid0      <= atom_out(0);
    o_atom_valid1      <= atom_out(1);
    o_atom_valid2      <= atom_out(2);
    o_atom_valid3      <= atom_out(3);
    o_exception_valid0 <= exc_out(0);
    o_exception_valid1 <= exc_out(1);
    o_exception_valid2 <= exc_out(2);
    o_exception_valid3 <= exc_out(3);
    o_address_valid0   <= addr_out(0);
    o_address_valid1   <= addr_out(1);
    o_address_valid2   <= addr_out(2);
    o_address_valid3   <= addr_out(3);

    o_atoms_filtered <= std_logic_vector(filtered);

end architecture;
