library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

-- AXI memory model (VHDL-2008)
--
-- Stands in for the DDR4 behind the back end's two masters: a sparse memory of
-- 64-byte lines behind two AXI4 slave ports taking one aligned beat each.
--
-- Ports:
--   s_annot_*            read port for the annotation cache
--   s_shadow_*           read/write port for the tag cache and the walker
--   i_*_base, i_*_bytes  address range each port may access
--   o_*_rejects          number of rejected accesses when FATAL is false
--   axi_mem_store        backdoor to the memory (in axi_mem_pkg), see also axi_mem_load
--
-- Generics:
--   *_LATENCY            response delay in cycles
--   *_JITTER             maximum random extra delay in cycles
--   *_READY_GAPS         drop ready on random cycles
--   SEED                 random seed
--   FATAL                stop the simulation on a rejected access (else answer SLVERR)

package axi_mem_pkg is

    subtype mem_addr_t is unsigned(39 downto 0);
    subtype mem_line_t is std_logic_vector(511 downto 0);

    type mem_store_t is protected
        procedure clear;
        impure function written(addr : mem_addr_t) return boolean;      -- the line holding addr
        impure function read(addr : mem_addr_t) return mem_line_t;      -- 'U' when never written
        procedure write(addr : mem_addr_t; data : mem_line_t; strb : std_logic_vector(63 downto 0));
        impure function read_word(addr : mem_addr_t) return std_logic_vector;  -- 32 bits, aligned
        procedure write_word(addr : mem_addr_t; data : std_logic_vector(31 downto 0));
        impure function lines return natural;
    end protected;

    shared variable axi_mem_store : mem_store_t;

    -- Writes the 32-bit hex words of path from addr on, and zeroes the rest of the last line
    procedure axi_mem_load(path : string; addr : mem_addr_t; words : out natural);

end package;

package body axi_mem_pkg is

    type mem_store_t is protected body
        constant HASH_SIZE : positive := 2 ** 16;

        type node_t;
        type node_ptr is access node_t;
        type node_t is record
            key  : unsigned(33 downto 0);  -- addr(39 downto 6)
            data : mem_line_t;
            next_node : node_ptr;
        end record;
        type buckets_t is array (0 to HASH_SIZE - 1) of node_ptr;

        variable buckets : buckets_t;
        variable count   : natural := 0;

        function hash(key : unsigned(33 downto 0)) return natural is
        begin
            return to_integer(key(15 downto 0) xor key(31 downto 16));
        end function;

        impure function find(addr : mem_addr_t) return node_ptr is
            variable n : node_ptr := buckets(hash(addr(39 downto 6)));
        begin
            while n /= null loop
                if n.key = addr(39 downto 6) then
                    return n;
                end if;
                n := n.next_node;
            end loop;
            return null;
        end function;

        procedure clear is
            variable n, next_n : node_ptr;
        begin
            for i in buckets'range loop
                n := buckets(i);
                while n /= null loop
                    next_n := n.next_node;
                    deallocate(n);
                    n := next_n;
                end loop;
                buckets(i) := null;
            end loop;
            count := 0;
        end procedure;

        impure function written(addr : mem_addr_t) return boolean is
        begin
            return find(addr) /= null;
        end function;

        impure function read(addr : mem_addr_t) return mem_line_t is
            variable n : node_ptr := find(addr);
        begin
            if n = null then
                return (mem_line_t'range => 'U');
            end if;
            return n.data;
        end function;

        procedure write(addr : mem_addr_t; data : mem_line_t;
                        strb : std_logic_vector(63 downto 0)) is
            variable n : node_ptr := find(addr);
            variable h : natural;
        begin
            if n = null then
                h := hash(addr(39 downto 6));
                n := new node_t'(addr(39 downto 6), (others => 'U'), buckets(h));
                buckets(h) := n;
                count := count + 1;
            end if;
            for b in 0 to 63 loop
                if strb(b) = '1' then
                    n.data(8 * b + 7 downto 8 * b) := data(8 * b + 7 downto 8 * b);
                end if;
            end loop;
        end procedure;

        impure function read_word(addr : mem_addr_t) return std_logic_vector is
            constant VALUE : mem_line_t := read(addr);
            constant W     : natural := to_integer(addr(5 downto 2));
        begin
            return VALUE(32 * W + 31 downto 32 * W);
        end function;

        procedure write_word(addr : mem_addr_t; data : std_logic_vector(31 downto 0)) is
            constant W     : natural := to_integer(addr(5 downto 2));
            variable value : mem_line_t := (others => '0');
            variable strb  : std_logic_vector(63 downto 0) := (others => '0');
        begin
            value(32 * W + 31 downto 32 * W) := data;
            strb(4 * W + 3 downto 4 * W) := "1111";
            write(addr, value, strb);
        end procedure;

        impure function lines return natural is
        begin
            return count;
        end function;
    end protected body;

    procedure axi_mem_load(path : string; addr : mem_addr_t; words : out natural) is
        file f     : text;
        variable l : line;
        variable w : std_logic_vector(31 downto 0);
        variable a : mem_addr_t := addr;
    begin
        assert addr(5 downto 0) = 0
            report "axi_mem_load: " & path & " at a misaligned address" severity failure;
        file_open(f, path, read_mode);
        words := 0;
        while not endfile(f) loop
            readline(f, l);
            hread(l, w);
            axi_mem_store.write_word(a, w);
            a := a + 4;
            words := words + 1;
        end loop;
        file_close(f);
        while a(5 downto 0) /= 0 loop
            axi_mem_store.write_word(a, x"00000000");
            a := a + 4;
        end loop;
    end procedure;

end package body;


library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;

use work.axi_mem_pkg.all;

-- AXI memory model: one port (see axi_mem)

entity axi_mem_port is
    generic (
        NAME       : string;
        WRITABLE   : boolean;
        LATENCY    : positive;
        JITTER     : natural;
        READY_GAPS : boolean;
        SEED       : positive;
        STREAM     : positive;          -- the port's own random streams, from SEED
        FATAL      : boolean
    );
    port (
        aclk      : in  std_logic;
        i_base    : in  mem_addr_t;     -- the port's area
        i_bytes   : in  mem_addr_t;
        o_rejects : out natural;

        s_awaddr  : in  mem_addr_t;
        s_awlen   : in  std_logic_vector(7 downto 0);
        s_awsize  : in  std_logic_vector(2 downto 0);
        s_awvalid : in  std_logic;
        s_awready : out std_logic;
        s_wdata   : in  mem_line_t;
        s_wstrb   : in  std_logic_vector(63 downto 0);
        s_wlast   : in  std_logic;
        s_wvalid  : in  std_logic;
        s_wready  : out std_logic;
        s_bresp   : out std_logic_vector(1 downto 0);
        s_bvalid  : out std_logic;
        s_bready  : in  std_logic;
        s_araddr  : in  mem_addr_t;
        s_arlen   : in  std_logic_vector(7 downto 0);
        s_arsize  : in  std_logic_vector(2 downto 0);
        s_arvalid : in  std_logic;
        s_arready : out std_logic;
        s_rdata   : out mem_line_t;
        s_rresp   : out std_logic_vector(1 downto 0);
        s_rlast   : out std_logic;
        s_rvalid  : out std_logic;
        s_rready  : in  std_logic
    );
end entity;

architecture Simulation of axi_mem_port is

    constant OKAY   : std_logic_vector(1 downto 0) := "00";
    constant SLVERR : std_logic_vector(1 downto 0) := "10";

    signal read_rejects, write_rejects : natural := 0;

    -- Why the access is rejected, or "" when it is not
    impure function refusal(addr : mem_addr_t; len : std_logic_vector; size : std_logic_vector;
                            write : boolean) return string is
    begin
        if write and not WRITABLE then
            return "a write on a read-only port";
        elsif is_x(addr) then
            return "an undefined address";
        elsif unsigned(len) /= 0 then
            return "a burst of " & integer'image(to_integer(unsigned(len)) + 1) & " beats";
        elsif unsigned(size) /= 6 then
            return "a beat of " & integer'image(2 ** to_integer(unsigned(size))) & " bytes, not 64";
        elsif addr(5 downto 0) /= 0 then
            return "a misaligned address";
        elsif addr < i_base or resize(addr, 41) + 64 > resize(i_base, 41) + i_bytes then
            return "an address outside the area " & to_hstring(i_base) & " + "
                & to_hstring(i_bytes);
        elsif not write and not axi_mem_store.written(addr) then
            return "a read of a line never written";
        end if;
        return "";
    end function;

    procedure refuse(message : string; addr : mem_addr_t) is
    begin
        if FATAL then
            report "axi_mem: " & NAME & ": " & message & ", at " & to_hstring(addr)
                severity failure;
        else
            report "axi_mem: " & NAME & ": rejected " & message & ", at " & to_hstring(addr);
        end if;
    end procedure;

begin

    o_rejects <= read_rejects + write_rejects;

    reads : process
        variable s1     : positive := SEED;
        variable s2     : positive := 2 * STREAM - 1;
        variable r      : real;
        variable addr   : mem_addr_t;
        variable len    : std_logic_vector(7 downto 0);
        variable size   : std_logic_vector(2 downto 0);
        variable delay  : natural;
        variable reason : line;
    begin
        s_arready <= '0';
        s_rvalid  <= '0';
        s_rlast   <= '0';
        s_rresp   <= OKAY;
        s_rdata   <= (others => '0');
        loop
            uniform(s1, s2, r);
            if READY_GAPS and r < 0.3 then
                s_arready <= '0';
            else
                s_arready <= '1';
            end if;
            wait until rising_edge(aclk);
            if s_arvalid = '1' and s_arready = '1' then
                addr := s_araddr;
                len  := s_arlen;
                size := s_arsize;
                s_arready <= '0';
                delay := LATENCY;
                if JITTER > 0 then
                    uniform(s1, s2, r);
                    delay := delay + integer(trunc(r * real(JITTER + 1)));
                end if;
                for i in 1 to delay - 1 loop
                    wait until rising_edge(aclk);
                end loop;
                reason := new string'(refusal(addr, len, size, false));
                if reason.all = "" then
                    s_rdata <= axi_mem_store.read(addr);
                    s_rresp <= OKAY;
                else
                    refuse(reason.all, addr);
                    read_rejects <= read_rejects + 1;
                    s_rdata <= (others => 'X');
                    s_rresp <= SLVERR;
                end if;
                deallocate(reason);
                s_rlast  <= '1';
                s_rvalid <= '1';
                loop
                    wait until rising_edge(aclk);
                    exit when s_rready = '1';
                end loop;
                s_rvalid <= '0';
                s_rlast  <= '0';
            end if;
        end loop;
    end process;

    writes : process
        variable s1     : positive := SEED;
        variable s2     : positive := 2 * STREAM;
        variable r      : real;
        variable have_aw, have_w : boolean := false;
        variable addr   : mem_addr_t;
        variable len    : std_logic_vector(7 downto 0);
        variable size   : std_logic_vector(2 downto 0);
        variable data   : mem_line_t;
        variable strb   : std_logic_vector(63 downto 0);
        variable last   : std_logic;
        variable delay  : natural;
        variable reason : line;
    begin
        s_awready <= '0';
        s_wready  <= '0';
        s_bvalid  <= '0';
        s_bresp   <= OKAY;
        loop
            uniform(s1, s2, r);
            if have_aw or (READY_GAPS and r < 0.3) then
                s_awready <= '0';
            else
                s_awready <= '1';
            end if;
            uniform(s1, s2, r);
            if have_w or (READY_GAPS and r < 0.3) then
                s_wready <= '0';
            else
                s_wready <= '1';
            end if;
            wait until rising_edge(aclk);
            if s_awvalid = '1' and s_awready = '1' then
                addr := s_awaddr;
                len  := s_awlen;
                size := s_awsize;
                have_aw := true;
            end if;
            if s_wvalid = '1' and s_wready = '1' then
                data := s_wdata;
                strb := s_wstrb;
                last := s_wlast;
                have_w := true;
            end if;
            if have_aw and have_w then
                s_awready <= '0';
                s_wready  <= '0';
                delay := LATENCY;
                if JITTER > 0 then
                    uniform(s1, s2, r);
                    delay := delay + integer(trunc(r * real(JITTER + 1)));
                end if;
                for i in 1 to delay - 1 loop
                    wait until rising_edge(aclk);
                end loop;
                reason := new string'(refusal(addr, len, size, true));
                if reason.all = "" and last /= '1' then
                    deallocate(reason);
                    reason := new string'("a single beat without WLAST");
                end if;
                if reason.all = "" then
                    axi_mem_store.write(addr, data, strb);
                    s_bresp <= OKAY;
                else
                    refuse(reason.all, addr);
                    write_rejects <= write_rejects + 1;
                    s_bresp <= SLVERR;
                end if;
                deallocate(reason);
                s_bvalid <= '1';
                loop
                    wait until rising_edge(aclk);
                    exit when s_bready = '1';
                end loop;
                s_bvalid <= '0';
                have_aw := false;
                have_w  := false;
            end if;
        end loop;
    end process;

end architecture;


library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.axi_mem_pkg.all;

-- AXI memory model: the annotation port and the shadow port on axi_mem_store

entity axi_mem is
    generic (
        ANNOT_LATENCY     : positive := 40;     -- cycles, about 160 ns at 250 MHz
        ANNOT_JITTER      : natural  := 0;
        ANNOT_READY_GAPS  : boolean  := false;
        SHADOW_LATENCY    : positive := 40;
        SHADOW_JITTER     : natural  := 0;
        SHADOW_READY_GAPS : boolean  := false;
        SEED              : positive := 1;
        FATAL             : boolean  := true    -- false: count rejected accesses, answer SLVERR
    );
    port (
        aclk : in std_logic;

        i_annot_base     : in  mem_addr_t;
        i_annot_bytes    : in  mem_addr_t;
        o_annot_rejects  : out natural;
        s_annot_araddr   : in  mem_addr_t;
        s_annot_arlen    : in  std_logic_vector(7 downto 0);
        s_annot_arsize   : in  std_logic_vector(2 downto 0);
        s_annot_arvalid  : in  std_logic;
        s_annot_arready  : out std_logic;
        s_annot_rdata    : out mem_line_t;
        s_annot_rresp    : out std_logic_vector(1 downto 0);
        s_annot_rlast    : out std_logic;
        s_annot_rvalid   : out std_logic;
        s_annot_rready   : in  std_logic;
        -- the write channels, tied off by a read-only master
        s_annot_awaddr   : in  mem_addr_t := (others => '0');
        s_annot_awlen    : in  std_logic_vector(7 downto 0) := (others => '0');
        s_annot_awsize   : in  std_logic_vector(2 downto 0) := "110";
        s_annot_awvalid  : in  std_logic := '0';
        s_annot_awready  : out std_logic;
        s_annot_wdata    : in  mem_line_t := (others => '0');
        s_annot_wstrb    : in  std_logic_vector(63 downto 0) := (others => '0');
        s_annot_wlast    : in  std_logic := '0';
        s_annot_wvalid   : in  std_logic := '0';
        s_annot_wready   : out std_logic;
        s_annot_bresp    : out std_logic_vector(1 downto 0);
        s_annot_bvalid   : out std_logic;
        s_annot_bready   : in  std_logic := '1';

        i_shadow_base    : in  mem_addr_t;
        i_shadow_bytes   : in  mem_addr_t;
        o_shadow_rejects : out natural;
        s_shadow_awaddr  : in  mem_addr_t;
        s_shadow_awlen   : in  std_logic_vector(7 downto 0);
        s_shadow_awsize  : in  std_logic_vector(2 downto 0);
        s_shadow_awvalid : in  std_logic;
        s_shadow_awready : out std_logic;
        s_shadow_wdata   : in  mem_line_t;
        s_shadow_wstrb   : in  std_logic_vector(63 downto 0);
        s_shadow_wlast   : in  std_logic;
        s_shadow_wvalid  : in  std_logic;
        s_shadow_wready  : out std_logic;
        s_shadow_bresp   : out std_logic_vector(1 downto 0);
        s_shadow_bvalid  : out std_logic;
        s_shadow_bready  : in  std_logic;
        s_shadow_araddr  : in  mem_addr_t;
        s_shadow_arlen   : in  std_logic_vector(7 downto 0);
        s_shadow_arsize  : in  std_logic_vector(2 downto 0);
        s_shadow_arvalid : in  std_logic;
        s_shadow_arready : out std_logic;
        s_shadow_rdata   : out mem_line_t;
        s_shadow_rresp   : out std_logic_vector(1 downto 0);
        s_shadow_rlast   : out std_logic;
        s_shadow_rvalid  : out std_logic;
        s_shadow_rready  : in  std_logic
    );
end entity;

architecture Simulation of axi_mem is
begin

    print_seed : process
    begin
        report "axi_mem: SEED " & integer'image(SEED);
        wait;
    end process;

    annot : entity work.axi_mem_port
        generic map (
            NAME       => "annotation port",
            WRITABLE   => false,
            LATENCY    => ANNOT_LATENCY,
            JITTER     => ANNOT_JITTER,
            READY_GAPS => ANNOT_READY_GAPS,
            SEED       => SEED,
            STREAM     => 1,
            FATAL      => FATAL
        )
        port map (
            aclk      => aclk,
            i_base    => i_annot_base,
            i_bytes   => i_annot_bytes,
            o_rejects => o_annot_rejects,
            s_awaddr  => s_annot_awaddr,
            s_awlen   => s_annot_awlen,
            s_awsize  => s_annot_awsize,
            s_awvalid => s_annot_awvalid,
            s_awready => s_annot_awready,
            s_wdata   => s_annot_wdata,
            s_wstrb   => s_annot_wstrb,
            s_wlast   => s_annot_wlast,
            s_wvalid  => s_annot_wvalid,
            s_wready  => s_annot_wready,
            s_bresp   => s_annot_bresp,
            s_bvalid  => s_annot_bvalid,
            s_bready  => s_annot_bready,
            s_araddr  => s_annot_araddr,
            s_arlen   => s_annot_arlen,
            s_arsize  => s_annot_arsize,
            s_arvalid => s_annot_arvalid,
            s_arready => s_annot_arready,
            s_rdata   => s_annot_rdata,
            s_rresp   => s_annot_rresp,
            s_rlast   => s_annot_rlast,
            s_rvalid  => s_annot_rvalid,
            s_rready  => s_annot_rready
        );

    shadow : entity work.axi_mem_port
        generic map (
            NAME       => "shadow port",
            WRITABLE   => true,
            LATENCY    => SHADOW_LATENCY,
            JITTER     => SHADOW_JITTER,
            READY_GAPS => SHADOW_READY_GAPS,
            SEED       => SEED,
            STREAM     => 2,
            FATAL      => FATAL
        )
        port map (
            aclk      => aclk,
            i_base    => i_shadow_base,
            i_bytes   => i_shadow_bytes,
            o_rejects => o_shadow_rejects,
            s_awaddr  => s_shadow_awaddr,
            s_awlen   => s_shadow_awlen,
            s_awsize  => s_shadow_awsize,
            s_awvalid => s_shadow_awvalid,
            s_awready => s_shadow_awready,
            s_wdata   => s_shadow_wdata,
            s_wstrb   => s_shadow_wstrb,
            s_wlast   => s_shadow_wlast,
            s_wvalid  => s_shadow_wvalid,
            s_wready  => s_shadow_wready,
            s_bresp   => s_shadow_bresp,
            s_bvalid  => s_shadow_bvalid,
            s_bready  => s_shadow_bready,
            s_araddr  => s_shadow_araddr,
            s_arlen   => s_shadow_arlen,
            s_arsize  => s_shadow_arsize,
            s_arvalid => s_shadow_arvalid,
            s_arready => s_shadow_arready,
            s_rdata   => s_shadow_rdata,
            s_rresp   => s_shadow_rresp,
            s_rlast   => s_shadow_rlast,
            s_rvalid  => s_shadow_rvalid,
            s_rready  => s_shadow_rready
        );

end architecture;
