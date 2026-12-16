library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;

use work.axi_mem_pkg.all;

-- axi_mem self-test (VHDL-2008)
--
-- One master on each port of axi_mem (FATAL off), both checking against a
-- copy of their area:
--   the annotation port   reads an image the test writes to a file and loads
--                         through the backdoor (axi_mem_load)
--   the shadow port       writes and reads a small area, full lines, single
--                         words and random strobes
--
-- Three phases on each port, the two ports at once: fixed accesses (each
-- order of AW and W, RREADY and BREADY held low, a partly written line),
-- TRANSACTIONS random ones (random holds and gaps), then every rejected
-- access, each answered SLVERR, counted once and leaving the memory as it
-- was. Each response must come LATENCY to LATENCY + JITTER cycles after its
-- request. Before the rejects, the shadow port takes bursts of posted writes:
-- up to WRITES outstanding and no more, the responses in order, at least
-- LATENCY cycles after their write, each line written by its response. At the
-- end the backdoor must hold the copies' lines and no other.

entity axi_mem_tb is
    generic (
        LATENCY      : positive := 40;
        JITTER       : natural  := 0;
        READY_GAPS   : boolean  := false;
        SEED         : positive := 1;
        WRITES       : positive := 16;      -- the shadow port's posted writes
        TRANSACTIONS : positive := 2000     -- random accesses per port
    );
end entity;

architecture Simulation of axi_mem_tb is

    constant CLK_PERIOD   : time := 4 ns;
    constant ANNOT_BASE   : mem_addr_t := x"0040000000";
    constant ANNOT_WORDS  : natural := 1000;                          -- the last line half padding
    constant ANNOT_LINES  : natural := (ANNOT_WORDS + 15) / 16;
    constant SHADOW_BASE  : mem_addr_t := x"0040100000";
    constant SHADOW_LINES : natural := 64;                            -- the last never written
    constant ANNOT_FILE   : string := "axi_mem_tb.annot.hex";
    constant OKAY         : std_logic_vector(1 downto 0) := "00";
    constant SLVERR       : std_logic_vector(1 downto 0) := "10";
    constant SIZE_64      : std_logic_vector(2 downto 0) := "110";
    constant ONE_BEAT     : std_logic_vector(7 downto 0) := x"00";
    constant POSTED_MAX   : natural := 256;                           -- writes in one burst

    type addr_v is array (0 to 1) of mem_addr_t;
    type line_v is array (0 to 1) of mem_line_t;
    type strb_v is array (0 to 1) of std_logic_vector(63 downto 0);
    type len_v  is array (0 to 1) of std_logic_vector(7 downto 0);
    type size_v is array (0 to 1) of std_logic_vector(2 downto 0);
    type resp_v is array (0 to 1) of std_logic_vector(1 downto 0);
    type nat_v  is array (0 to 1) of natural;
    type bool_v is array (0 to 1) of boolean;

    -- Port 0 is the annotation port, port 1 the shadow port
    signal aclk : std_logic := '0';
    signal awaddr, araddr  : addr_v := (others => (others => '0'));
    signal awlen, arlen    : len_v  := (others => ONE_BEAT);
    signal awsize, arsize  : size_v := (others => SIZE_64);
    signal wdata, rdata    : line_v;
    signal wstrb           : strb_v := (others => (others => '0'));
    signal bresp, rresp    : resp_v;
    signal awvalid, wvalid, wlast, bready, arvalid, rready : std_logic_vector(0 to 1) := "00";
    signal awready, wready, bvalid, arready, rvalid, rlast : std_logic_vector(0 to 1);
    signal rejects : nat_v;

    signal done         : bool_v := (false, false);
    signal errors       : nat_v := (0, 0);
    signal held   : nat_v := (0, 0);        -- the lines each copy holds
    signal finished     : boolean := false;

    -- The annotation image's word k
    function annot_word(k : natural) return std_logic_vector is
    begin
        if k >= ANNOT_WORDS then
            return x"00000000";
        end if;
        return std_logic_vector(resize(to_unsigned(k + 1, 32) * unsigned'(x"9E3779B1"), 32));
    end function;

    function pick(p : natural; a, b : mem_addr_t) return mem_addr_t is
    begin
        if p = 0 then
            return a;
        end if;
        return b;
    end function;

    function pick(p : natural; a, b : natural) return natural is
    begin
        if p = 0 then
            return a;
        end if;
        return b;
    end function;

begin

    aclk <= not aclk after CLK_PERIOD / 2 when not finished;

    dut : entity work.axi_mem
        generic map (
            ANNOT_LATENCY     => LATENCY,
            ANNOT_JITTER      => JITTER,
            ANNOT_READY_GAPS  => READY_GAPS,
            SHADOW_LATENCY    => LATENCY,
            SHADOW_JITTER     => JITTER,
            SHADOW_READY_GAPS => READY_GAPS,
            SHADOW_WRITES     => WRITES,
            SEED              => SEED,
            FATAL             => false
        )
        port map (
            aclk => aclk,

            i_annot_base     => ANNOT_BASE,
            i_annot_bytes    => to_unsigned(64 * ANNOT_LINES, 40),
            o_annot_rejects  => rejects(0),
            s_annot_araddr   => araddr(0),
            s_annot_arlen    => arlen(0),
            s_annot_arsize   => arsize(0),
            s_annot_arvalid  => arvalid(0),
            s_annot_arready  => arready(0),
            s_annot_rdata    => rdata(0),
            s_annot_rresp    => rresp(0),
            s_annot_rlast    => rlast(0),
            s_annot_rvalid   => rvalid(0),
            s_annot_rready   => rready(0),
            s_annot_awaddr   => awaddr(0),
            s_annot_awlen    => awlen(0),
            s_annot_awsize   => awsize(0),
            s_annot_awvalid  => awvalid(0),
            s_annot_awready  => awready(0),
            s_annot_wdata    => wdata(0),
            s_annot_wstrb    => wstrb(0),
            s_annot_wlast    => wlast(0),
            s_annot_wvalid   => wvalid(0),
            s_annot_wready   => wready(0),
            s_annot_bresp    => bresp(0),
            s_annot_bvalid   => bvalid(0),
            s_annot_bready   => bready(0),

            i_shadow_base    => SHADOW_BASE,
            i_shadow_bytes   => to_unsigned(64 * SHADOW_LINES, 40),
            o_shadow_rejects => rejects(1),
            s_shadow_awaddr  => awaddr(1),
            s_shadow_awlen   => awlen(1),
            s_shadow_awsize  => awsize(1),
            s_shadow_awvalid => awvalid(1),
            s_shadow_awready => awready(1),
            s_shadow_wdata   => wdata(1),
            s_shadow_wstrb   => wstrb(1),
            s_shadow_wlast   => wlast(1),
            s_shadow_wvalid  => wvalid(1),
            s_shadow_wready  => wready(1),
            s_shadow_bresp   => bresp(1),
            s_shadow_bvalid  => bvalid(1),
            s_shadow_bready  => bready(1),
            s_shadow_araddr  => araddr(1),
            s_shadow_arlen   => arlen(1),
            s_shadow_arsize  => arsize(1),
            s_shadow_arvalid => arvalid(1),
            s_shadow_arready => arready(1),
            s_shadow_rdata   => rdata(1),
            s_shadow_rresp   => rresp(1),
            s_shadow_rlast   => rlast(1),
            s_shadow_rvalid  => rvalid(1),
            s_shadow_rready  => rready(1)
        );

    masters : for p in 0 to 1 generate
        constant NAME  : string := "port " & integer'image(p);
        constant BASE  : mem_addr_t := pick(p, ANNOT_BASE, SHADOW_BASE);
        constant LINES : natural := pick(p, ANNOT_LINES, SHADOW_LINES);
    begin
        master : process
            type lines_t is array (0 to LINES - 1) of mem_line_t;
            variable ref     : lines_t := (others => (others => 'U'));
            variable written : boolean_vector(0 to LINES - 1) := (others => false);
            variable nerrors : natural := 0;
            variable s1      : positive := SEED;
            variable s2      : positive := 101 + p;
            variable data    : mem_line_t;
            variable strb    : std_logic_vector(63 downto 0);
            variable resp    : std_logic_vector(1 downto 0);
            variable n, k, before : natural;

            procedure fail(message : string) is
            begin
                if nerrors < 20 then
                    report "axi_mem_tb: " & NAME & ": " & message severity error;
                end if;
                nerrors := nerrors + 1;
            end procedure;

            procedure rand(range_n : positive; v : out natural) is
                variable r : real;
            begin
                uniform(s1, s2, r);
                v := integer(trunc(r * real(range_n))) mod range_n;
            end procedure;

            procedure rand_line(v : out mem_line_t) is
                variable half : natural;
            begin
                for i in 0 to 31 loop
                    rand(2 ** 16, half);
                    v(16 * i + 15 downto 16 * i) := std_logic_vector(to_unsigned(half, 16));
                end loop;
            end procedure;

            -- Waits for the response LATENCY to LATENCY + JITTER cycles after the request
            procedure await(signal valid : std_logic; what : string) is
                variable n : natural := 0;
            begin
                loop
                    wait until rising_edge(aclk);
                    n := n + 1;
                    exit when valid = '1' or n > LATENCY + JITTER;
                end loop;
                if valid /= '1' then
                    fail(what & ": no response after " & integer'image(n) & " cycles");
                    loop
                        wait until rising_edge(aclk);
                        exit when valid = '1';
                    end loop;
                elsif n < LATENCY then
                    fail(what & ": a response after " & integer'image(n)
                         & " cycles, under LATENCY");
                end if;
            end procedure;

            -- hold: cycles the ready stays low once valid is seen; -1 raises it with the request
            procedure axi_read(addr : mem_addr_t; len : std_logic_vector(7 downto 0);
                           size : std_logic_vector(2 downto 0); hold : integer;
                           data : out mem_line_t; resp : out std_logic_vector(1 downto 0)) is
                variable got : mem_line_t;
            begin
                araddr(p)  <= addr;
                arlen(p)   <= len;
                arsize(p)  <= size;
                arvalid(p) <= '1';
                loop
                    wait until rising_edge(aclk);
                    exit when arready(p) = '1';
                end loop;
                arvalid(p) <= '0';
                if hold < 0 then
                    rready(p) <= '1';
                end if;
                await(rvalid(p), "read at " & to_hstring(addr));
                got  := rdata(p);
                resp := rresp(p);
                if rlast(p) /= '1' then
                    fail("read at " & to_hstring(addr) & ": RLAST low");
                end if;
                if hold >= 0 then
                    for i in 1 to hold loop
                        wait until rising_edge(aclk);
                        if rvalid(p) /= '1' or rdata(p) /= got then
                            fail("read at " & to_hstring(addr)
                                 & ": RVALID or RDATA changed before RREADY");
                        end if;
                    end loop;
                    rready(p) <= '1';
                    wait until rising_edge(aclk);
                end if;
                rready(p) <= '0';
                wait until rising_edge(aclk);
                if rvalid(p) /= '0' then
                    fail("read at " & to_hstring(addr) & ": RVALID still high after the handshake");
                end if;
                data := got;
            end procedure;

            -- w_first: W before AW (by gap cycles), else AW before W; gap 0: both at once
            procedure axi_write(addr : mem_addr_t; len : std_logic_vector(7 downto 0);
                            size : std_logic_vector(2 downto 0); data : mem_line_t;
                            strb : std_logic_vector(63 downto 0); last : std_logic;
                            w_first : boolean; gap : natural; hold : integer;
                            resp : out std_logic_vector(1 downto 0)) is
                variable aw_at, w_at     : natural := 0;    -- the cycle each valid rises
                variable aw_wait, w_wait : boolean := true;
                variable n : natural := 0;
            begin
                if w_first then
                    aw_at := gap;
                else
                    w_at := gap;
                end if;
                awaddr(p) <= addr;
                awlen(p)  <= len;
                awsize(p) <= size;
                wdata(p)  <= data;
                wstrb(p)  <= strb;
                wlast(p)  <= last;
                loop
                    if aw_wait and n >= aw_at then
                        awvalid(p) <= '1';
                    end if;
                    if w_wait and n >= w_at then
                        wvalid(p) <= '1';
                    end if;
                    wait until rising_edge(aclk);
                    n := n + 1;
                    if awvalid(p) = '1' and awready(p) = '1' then
                        aw_wait := false;
                        awvalid(p) <= '0';
                    end if;
                    if wvalid(p) = '1' and wready(p) = '1' then
                        w_wait := false;
                        wvalid(p) <= '0';
                    end if;
                    exit when not aw_wait and not w_wait;
                end loop;
                if hold < 0 then
                    bready(p) <= '1';
                end if;
                await(bvalid(p), "write at " & to_hstring(addr));
                resp := bresp(p);
                if hold >= 0 then
                    for i in 1 to hold loop
                        wait until rising_edge(aclk);
                        if bvalid(p) /= '1' then
                            fail("write at " & to_hstring(addr) & ": BVALID dropped before BREADY");
                        end if;
                    end loop;
                    bready(p) <= '1';
                    wait until rising_edge(aclk);
                end if;
                bready(p) <= '0';
                wait until rising_edge(aclk);
                if bvalid(p) /= '0' then
                    fail("write at " & to_hstring(addr)
                         & ": BVALID still high after the handshake");
                end if;
            end procedure;

            impure function line_addr(index : natural) return mem_addr_t is
            begin
                return BASE + to_unsigned(64 * index, 40);
            end function;

            procedure check_read(index : natural; hold : integer) is
                variable data : mem_line_t;
                variable resp : std_logic_vector(1 downto 0);
            begin
                axi_read(line_addr(index), ONE_BEAT, SIZE_64, hold, data, resp);
                if resp /= OKAY then
                    fail("read of line " & integer'image(index) & ": response " & to_string(resp));
                elsif data /= ref(index) then
                    fail("read of line " & integer'image(index) & ": " & to_hstring(data)
                         & ", expected " & to_hstring(ref(index)));
                end if;
            end procedure;

            procedure check_write(index : natural; data : mem_line_t;
                                  strb : std_logic_vector(63 downto 0);
                                  w_first : boolean; gap : natural; hold : integer) is
                variable resp : std_logic_vector(1 downto 0);
            begin
                axi_write(line_addr(index), ONE_BEAT, SIZE_64, data, strb, '1', w_first, gap, hold,
                          resp);
                if resp /= OKAY then
                    fail("write of line " & integer'image(index) & ": response " & to_string(resp));
                end if;
                for b in 0 to 63 loop
                    if strb(b) = '1' then
                        ref(index)(8 * b + 7 downto 8 * b) := data(8 * b + 7 downto 8 * b);
                    end if;
                end loop;
                written(index) := true;
            end procedure;

            -- A rejected access: SLVERR, counted once, and the line it aims at unchanged
            procedure check_reject(what : string; is_write : boolean; addr : mem_addr_t;
                                   len : std_logic_vector(7 downto 0);
                                   size : std_logic_vector(2 downto 0);
                                   last : std_logic := '1') is
                variable data  : mem_line_t;
                variable r     : std_logic_vector(1 downto 0);
                variable index : integer;
            begin
                before := rejects(p);
                if is_write then
                    rand_line(data);
                    axi_write(addr, len, size, data, (others => '1'), last, false, 1, 0, r);
                else
                    axi_read(addr, len, size, 0, data, r);
                end if;
                if r /= SLVERR then
                    fail(what & ": response " & to_string(r) & ", not SLVERR");
                end if;
                if rejects(p) /= before + 1 then
                    fail(what & ": " & integer'image(rejects(p) - before)
                         & " rejects counted, not 1");
                end if;
                index := to_integer(addr(39 downto 6)) - to_integer(BASE(39 downto 6));
                if index >= 0 and index < LINES then
                    if axi_mem_store.read(line_addr(index)) /= ref(index) then
                        fail(what & ": line " & integer'image(index) & " changed");
                    end if;
                end if;
            end procedure;

            file f       : text;
            variable l   : line;
            variable w_first : boolean;
            variable gap, hold, op : natural;
            variable bits : mem_line_t;

            type nat_a  is array (0 to POSTED_MAX - 1) of natural;
            type line_a is array (0 to POSTED_MAX - 1) of mem_line_t;
            type strb_a is array (0 to POSTED_MAX - 1) of std_logic_vector(63 downto 0);

            -- count writes issued back to back without waiting for their responses; fill:
            -- BREADY low until WRITES are outstanding (which must be reached, and not passed),
            -- else BREADY random
            procedure posted_burst(count : positive; fill : boolean) is
                variable index : nat_a;         -- the line each write aims at
                variable wd    : line_a;        -- its data and strobes
                variable ws    : strb_a;
                variable want  : line_a;        -- that line once the write is done
                variable taken : nat_a;         -- the cycle the write was taken
                variable issued, answered, cycle, outstanding, most, b_at : natural := 0;
                variable aw_wait, w_wait : boolean := false;
                variable full : boolean := false;
            begin
                for i in 0 to count - 1 loop
                    rand(LINES - 1, index(i));
                    rand_line(data);
                    rand(2, op);
                    if op = 0 then
                        strb := (others => '1');
                    else
                        rand_line(bits);
                        strb := bits(63 downto 0);
                    end if;
                    for b in 0 to 63 loop
                        if strb(b) = '1' then
                            ref(index(i))(8 * b + 7 downto 8 * b) := data(8 * b + 7 downto 8 * b);
                        end if;
                    end loop;
                    written(index(i)) := true;
                    wd(i)    := data;
                    ws(i)    := strb;
                    want(i) := ref(index(i));
                end loop;
                loop
                    if not aw_wait and not w_wait and issued < count then
                        awaddr(p)  <= line_addr(index(issued));
                        awlen(p)   <= ONE_BEAT;
                        awsize(p)  <= SIZE_64;
                        wdata(p)   <= wd(issued);
                        wstrb(p)   <= ws(issued);
                        wlast(p)   <= '1';
                        awvalid(p) <= '1';
                        wvalid(p)  <= '1';
                        aw_wait := true;
                        w_wait  := true;
                    end if;
                    if fill then
                        if outstanding = WRITES then
                            full := true;
                        end if;
                        if full then
                            bready(p) <= '1';
                        else
                            bready(p) <= '0';
                        end if;
                    else
                        rand(2, op);
                        if op = 1 then
                            bready(p) <= '1';
                        else
                            bready(p) <= '0';
                        end if;
                    end if;
                    -- Half a cycle on, the memory has settled: the response shown is the oldest
                    -- write's, whose line must already hold it (and no later write)
                    wait until falling_edge(aclk);
                    if bvalid(p) = '1' and answered < issued
                       and axi_mem_store.read(line_addr(index(answered))) /= want(answered) then
                        fail("posted write " & integer'image(answered) & ": line "
                             & integer'image(index(answered)) & " not as written when answered");
                    end if;
                    wait until rising_edge(aclk);
                    cycle := cycle + 1;
                    if bvalid(p) = '1' and bready(p) = '1' then
                        if answered >= issued then
                            fail("posted: a response with no write outstanding");
                        else
                            if bresp(p) /= OKAY then
                                fail("posted write " & integer'image(answered) & ": response "
                                     & to_string(bresp(p)));
                            end if;
                            if cycle - taken(answered) < LATENCY then
                                fail("posted write " & integer'image(answered) & ": answered "
                                     & integer'image(cycle - taken(answered))
                                     & " cycles after it was taken, under LATENCY");
                            end if;
                            answered := answered + 1;
                            outstanding := outstanding - 1;
                        end if;
                    end if;
                    if awvalid(p) = '1' and awready(p) = '1' then
                        awvalid(p) <= '0';
                        aw_wait := false;
                    end if;
                    if wvalid(p) = '1' and wready(p) = '1' then
                        wvalid(p) <= '0';
                        w_wait := false;
                    end if;
                    if awvalid(p) = '1' or wvalid(p) = '1' then
                        if not aw_wait and not w_wait then
                            taken(issued) := cycle;
                            issued := issued + 1;
                            outstanding := outstanding + 1;
                            if outstanding > most then
                                most := outstanding;
                            end if;
                        end if;
                    end if;
                    exit when answered = count;
                    if cycle > count * (LATENCY + JITTER + 10) + 1000 then
                        fail("posted: stuck, " & integer'image(answered) & " of "
                             & integer'image(count) & " answered");
                        exit;
                    end if;
                end loop;
                bready(p) <= '0';
                if most > WRITES then
                    fail("posted: " & integer'image(most) & " writes outstanding, over WRITES");
                elsif fill and most /= WRITES then
                    fail("posted: " & integer'image(most) & " writes outstanding at most, not "
                         & integer'image(WRITES));
                end if;
                wait until rising_edge(aclk);
            end procedure;
        begin
            -- The annotation image: written to a file, loaded through the backdoor
            if p = 0 then
                file_open(f, ANNOT_FILE, write_mode);
                for k in 0 to ANNOT_WORDS - 1 loop
                    hwrite(l, annot_word(k));
                    writeline(f, l);
                end loop;
                file_close(f);
                axi_mem_load(ANNOT_FILE, ANNOT_BASE, n);
                if n /= ANNOT_WORDS then
                    fail("axi_mem_load read " & integer'image(n) & " words");
                end if;
                for i in 0 to LINES - 1 loop
                    for w in 0 to 15 loop
                        ref(i)(32 * w + 31 downto 32 * w) := annot_word(16 * i + w);
                    end loop;
                    written(i) := true;
                end loop;
            end if;
            for i in 1 to 4 loop
                wait until rising_edge(aclk);
            end loop;

            -- Fixed accesses
            if p = 0 then
                check_read(0, -1);
                check_read(LINES - 1, 0);   -- the padded line
                check_read(LINES / 2, 5);
                for w in 0 to 15 loop
                    if axi_mem_store.read_word(line_addr(LINES - 1) + 4 * w)
                       /= annot_word(16 * (LINES - 1) + w) then
                        fail("backdoor word " & integer'image(w) & " of the last line");
                    end if;
                end loop;
            else
                rand_line(data);
                check_write(0, data, (others => '1'), false, 2, -1);    -- AW first
                check_read(0, -1);
                rand_line(data);
                strb := (others => '0');
                strb(15 downto 12) := "1111";
                check_write(0, data, strb, true, 3, 0);                 -- W first, one word
                check_read(0, 0);
                rand_line(data);
                check_write(1, data, (others => '1'), false, 0, 5);     -- together, BREADY held
                check_read(1, 5);
                rand_line(data);
                strb := (others => '0');
                strb(3 downto 0) := "1111";
                check_write(5, data, strb, false, 1, 0);                -- the rest of line 5 'U'
                check_read(5, -1);
                axi_mem_store.write_word(line_addr(2) + 8, x"12345678");  -- backdoor in, port out
                ref(2)(95 downto 64) := x"12345678";
                written(2) := true;
                check_read(2, 0);
            end if;

            -- Random accesses
            for t in 1 to TRANSACTIONS loop
                rand(LINES - 1, k);     -- never the last line
                rand(6, hold);
                rand(2, op);
                if p = 1 and (op = 0 or not written(k)) then
                    rand_line(data);
                    rand(3, op);
                    if op = 0 then
                        strb := (others => '1');
                    elsif op = 1 then
                        rand(16, n);
                        strb := (others => '0');
                        strb(4 * n + 3 downto 4 * n) := "1111";
                    else
                        rand_line(bits);
                        strb := bits(63 downto 0);
                    end if;
                    rand(2, op);
                    w_first := op = 1;
                    rand(4, gap);
                    check_write(k, data, strb, w_first, gap, hold - 1);
                else
                    check_read(k, hold - 1);
                end if;
                rand(4, gap);
                for i in 1 to gap loop
                    wait until rising_edge(aclk);
                end loop;
            end loop;

            -- Posted writes on the shadow port, the area's reads checked again after them
            if p = 1 then
                assert 2 * WRITES + 3 <= POSTED_MAX report "WRITES over 126" severity failure;
                posted_burst(2 * WRITES + 3, true);
                for i in 1 to 4 loop
                    posted_burst(50, false);
                end loop;
                for i in 0 to LINES - 2 loop
                    if written(i) then
                        check_read(i, -1);
                    end if;
                end loop;
            end if;

            -- Rejected accesses
            check_reject("a burst", false, BASE, x"01", SIZE_64);
            check_reject("a 32-byte beat", false, BASE, ONE_BEAT, "101");
            check_reject("a misaligned read", false, BASE + 4, ONE_BEAT, SIZE_64);
            check_reject("a read below the area", false, BASE - 64, ONE_BEAT, SIZE_64);
            check_reject("a read past the area", false, line_addr(LINES), ONE_BEAT, SIZE_64);
            if p = 0 then
                check_reject("a write", true, BASE, ONE_BEAT, SIZE_64);
            else
                check_reject("a read of a line never written", false, line_addr(LINES - 1),
                             ONE_BEAT, SIZE_64);
                check_reject("a burst write", true, BASE, x"03", SIZE_64);
                check_reject("a 4-byte write", true, BASE, ONE_BEAT, "010");
                check_reject("a misaligned write", true, BASE + 8, ONE_BEAT, SIZE_64);
                check_reject("a write past the area", true, line_addr(LINES), ONE_BEAT, SIZE_64);
                check_reject("a write without WLAST", true, BASE, ONE_BEAT, SIZE_64, '0');
            end if;

            -- The backdoor holds the copy
            for i in 0 to LINES - 1 loop
                if axi_mem_store.written(line_addr(i)) /= written(i) then
                    fail("line " & integer'image(i) & " written " & boolean'image(written(i))
                         & " in the copy, not in the memory");
                elsif axi_mem_store.read(line_addr(i)) /= ref(i) then
                    fail("backdoor line " & integer'image(i) & " differs from the copy");
                end if;
            end loop;
            n := 0;
            for i in 0 to LINES - 1 loop
                if written(i) then
                    n := n + 1;
                end if;
            end loop;
            held(p) <= n;

            report "axi_mem_tb: " & NAME & ": " & integer'image(TRANSACTIONS) & " random accesses, "
                & integer'image(rejects(p)) & " rejected, " & integer'image(n) & " lines";
            errors(p) <= nerrors;
            done(p)   <= true;
            wait;
        end process;
    end generate;

    finish : process
        variable lines : natural;
    begin
        wait until done(0) and done(1);
        lines := axi_mem_store.lines;
        if lines /= held(0) + held(1) then
            report "axi_mem_tb: the memory holds " & integer'image(lines) & " lines, not "
                & integer'image(held(0) + held(1)) severity error;
        end if;
        if errors(0) + errors(1) = 0 and lines = held(0) + held(1) then
            report "axi_mem_tb: PASSED";
        else
            report "axi_mem_tb: FAILED, " & integer'image(errors(0) + errors(1)) & " errors"
                severity failure;
        end if;
        finished <= true;
        std.env.finish;
    end process;

    watchdog : process
    begin
        wait for (TRANSACTIONS + 100) * (LATENCY + JITTER + 30) * CLK_PERIOD;
        report "axi_mem_tb: FAILED, stuck" severity failure;
        wait;
    end process;

end architecture;
