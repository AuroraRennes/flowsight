library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- FlowSight control block
--
-- The PS's AXI-Lite slave for the coprocessor: configuration, tables, commands, the first
-- failures and the interrupt. 64-bit values take two words, low then high.
--
--   0x00_0000  ID            R     "FSC" (31:8), layout version (7:0)
--   0x00_0004  CTRL          RW    0: ENABLE, events reach the drain
--   0x00_0008  CMD           W     0: RESET (core reset, skips written again, back-end reset)
--                                  1: FLUSH (tag cache written back)
--   0x00_000C  STATUS        R     0: command running, 1: drain idle, 2: drain too_large
--   0x00_0010  IRQ_STATUS    R/W1C 0: drain report, 1: back-end failure, 2: command done
--   0x00_0014  IRQ_ENABLE    RW    the same bits
--   0x00_0020  ENTRIES       RW    block table entries, both units
--   0x00_0024  RANK_BASE     RW    0x28 RANK_SIZE
--   0x00_0030  ANNOT_BASE    RW    lo/hi, 0x38 ANNOT_WORDS
--   0x00_0040  SHADOW_BASE   RW    lo/hi, 0x48 SHADOW_LIMIT lo/hi
--   0x00_0050  TRACE_LOW     RW    lo/hi, 0x58 TRACE_HIGH lo/hi, 0x60 TRACE_BIAS lo/hi
--   0x00_0080  REPORT_CODE   R     the first drain report, 0x84 REPORT_ADDR
--   0x00_0090  FAIL_CODE     R     the back end's first failure, 0x94 FAIL_ENTRY, 0x98 FAIL_WORD,
--                                  0xA0 FAIL_ADDR lo/hi (reading lo latches hi)
--   0x00_00C0  REG_SEL       RW    0xC4 REG_TAGS, the selected register tags
--   0x00_0100  SKIP_COUNT    RW    0x108 + 16 i: SKIP(i) lo, + 4: hi (the hi write sends it)
--   0x10_0000  RECORDS       W     back-end records, 4 bytes each
--   0x20_0000  RUNS          W     drain run records, 4 bytes each
--   0x30_0000  RANK_BITS     W     drain rank bits, 8 bytes each (the hi write sends it)
--   0x38_0000  RANK_COUNTS   W     drain rank counts, 4 bytes each
--
-- Ports:
--   s_axi_*                AXI-Lite slave, 4 MB
--   o_irq                  level, IRQ_STATUS and IRQ_ENABLE share a bit
--   o_core_aresetn         reset of the drain, the back end and their stats
--   o_enable               CTRL.ENABLE, for the event path
--   o_trace_*              the compactor's traced range [low, high) and load bias
--   o_table_*, o_skip_*    the drain's table and skip ports
--   o_record_*             the back end's record port
--   o_reset_cmd ...        the back end's commands, i_cmd_done their end
--   i_report_*             the drain's reports
--   i_status_*             the back end's first failure
--
-- Generics:
--   MAX_SKIPS              untracked ranges, as in the drain

entity flowsight_ctrl is
    generic (
        MAX_SKIPS : positive := 8
    );
    port (
        aclk    : in std_logic;
        aresetn : in std_logic;

        s_axi_awaddr  : in  std_logic_vector(21 downto 0);
        s_axi_awvalid : in  std_logic;
        s_axi_awready : out std_logic;
        s_axi_wdata   : in  std_logic_vector(31 downto 0);
        s_axi_wstrb   : in  std_logic_vector(3 downto 0);
        s_axi_wvalid  : in  std_logic;
        s_axi_wready  : out std_logic;
        s_axi_bresp   : out std_logic_vector(1 downto 0);
        s_axi_bvalid  : out std_logic;
        s_axi_bready  : in  std_logic;
        s_axi_araddr  : in  std_logic_vector(21 downto 0);
        s_axi_arvalid : in  std_logic;
        s_axi_arready : out std_logic;
        s_axi_rdata   : out std_logic_vector(31 downto 0);
        s_axi_rresp   : out std_logic_vector(1 downto 0);
        s_axi_rvalid  : out std_logic;
        s_axi_rready  : in  std_logic;

        o_irq          : out std_logic;
        o_core_aresetn : out std_logic;
        o_enable       : out std_logic;

        -- Compactor
        o_trace_low  : out std_logic_vector(63 downto 0);
        o_trace_high : out std_logic_vector(63 downto 0);
        o_trace_bias : out std_logic_vector(63 downto 0);

        -- Drain
        o_rank_base : out std_logic_vector(31 downto 0);
        o_rank_size : out std_logic_vector(31 downto 0);
        o_entries   : out std_logic_vector(31 downto 0);

        o_table_we   : out std_logic;
        o_table_sel  : out std_logic_vector(1 downto 0);
        o_table_addr : out std_logic_vector(31 downto 0);
        o_table_data : out std_logic_vector(63 downto 0);

        o_skip_we    : out std_logic;
        o_skip_sel   : out std_logic_vector(7 downto 0);
        o_skip_lo    : out std_logic_vector(31 downto 0);
        o_skip_hi    : out std_logic_vector(31 downto 0);
        o_skip_count : out std_logic_vector(7 downto 0);

        i_report_valid : in std_logic;
        i_report_code  : in std_logic_vector(3 downto 0);
        i_report_addr  : in std_logic_vector(31 downto 0);
        i_idle         : in std_logic;
        i_too_large    : in std_logic;

        -- Back end
        o_annot_base   : out std_logic_vector(39 downto 0);
        o_annot_words  : out std_logic_vector(25 downto 0);
        o_shadow_base  : out std_logic_vector(39 downto 0);
        o_shadow_limit : out std_logic_vector(39 downto 0);

        o_record_we   : out std_logic;
        o_record_addr : out std_logic_vector(31 downto 0);
        o_record_data : out std_logic_vector(31 downto 0);

        o_reset_cmd : out std_logic;
        o_flush_cmd : out std_logic;
        i_cmd_done  : in  std_logic;

        i_status_code  : in std_logic_vector(3 downto 0);
        i_status_entry : in std_logic_vector(31 downto 0);
        i_status_word  : in std_logic_vector(31 downto 0);
        i_status_addr  : in std_logic_vector(63 downto 0);

        o_reg_sel  : out std_logic_vector(5 downto 0);
        i_reg_tags : in  std_logic_vector(31 downto 0)
    );
end entity;

architecture rtl of flowsight_ctrl is

    -- Tell the block design that o_core_aresetn is a reset synchronous to aclk
    attribute X_INTERFACE_INFO      : string;
    attribute X_INTERFACE_PARAMETER : string;
    attribute X_INTERFACE_INFO of aclk : signal is "xilinx.com:signal:clock:1.0 aclk CLK";
    attribute X_INTERFACE_PARAMETER of aclk : signal is
        "ASSOCIATED_BUSIF s_axi, ASSOCIATED_RESET aresetn:o_core_aresetn";
    attribute X_INTERFACE_INFO of o_core_aresetn : signal is
        "xilinx.com:signal:reset:1.0 o_core_aresetn RST";
    attribute X_INTERFACE_PARAMETER of o_core_aresetn : signal is "POLARITY ACTIVE_LOW";

    constant ID : std_logic_vector(31 downto 0) := x"46534302";  -- "FSC", layout 2

    -- Register offsets in bytes
    constant R_ID           : natural := 16#000#;
    constant R_CTRL         : natural := 16#004#;
    constant R_CMD          : natural := 16#008#;
    constant R_STATUS       : natural := 16#00C#;
    constant R_IRQ_STATUS   : natural := 16#010#;
    constant R_IRQ_ENABLE   : natural := 16#014#;
    constant R_ENTRIES      : natural := 16#020#;
    constant R_RANK_BASE    : natural := 16#024#;
    constant R_RANK_SIZE    : natural := 16#028#;
    constant R_ANNOT_LO     : natural := 16#030#;
    constant R_ANNOT_HI     : natural := 16#034#;
    constant R_ANNOT_WORDS  : natural := 16#038#;
    constant R_SHADOW_LO    : natural := 16#040#;
    constant R_SHADOW_HI    : natural := 16#044#;
    constant R_LIMIT_LO     : natural := 16#048#;
    constant R_LIMIT_HI     : natural := 16#04C#;
    constant R_LOW_LO       : natural := 16#050#;
    constant R_LOW_HI       : natural := 16#054#;
    constant R_HIGH_LO      : natural := 16#058#;
    constant R_HIGH_HI      : natural := 16#05C#;
    constant R_BIAS_LO      : natural := 16#060#;
    constant R_BIAS_HI      : natural := 16#064#;
    constant R_REPORT_CODE  : natural := 16#080#;
    constant R_REPORT_ADDR  : natural := 16#084#;
    constant R_FAIL_CODE    : natural := 16#090#;
    constant R_FAIL_ENTRY   : natural := 16#094#;
    constant R_FAIL_WORD    : natural := 16#098#;
    constant R_FAIL_ADDR_LO : natural := 16#0A0#;
    constant R_FAIL_ADDR_HI : natural := 16#0A4#;
    constant R_REG_SEL      : natural := 16#0C0#;
    constant R_REG_TAGS     : natural := 16#0C4#;
    constant R_SKIP_COUNT   : natural := 16#100#;
    constant R_SKIPS        : natural := 16#108#;

    -- Drain table selectors, as in drain_pkg
    constant SEL_RANK_BITS   : std_logic_vector(1 downto 0) := "00";
    constant SEL_RANK_COUNTS : std_logic_vector(1 downto 0) := "01";
    constant SEL_RUNS        : std_logic_vector(1 downto 0) := "10";

    constant HOLD_CYCLES : natural := 16;  -- core reset length

    type word_array_t is array (natural range <>) of std_logic_vector(31 downto 0);
    type cmd_state_t is (C_IDLE, C_HOLD, C_SKIPS, C_RESET, C_FLUSH, C_WAIT);

    -- AXI-Lite
    signal awready, wready, bvalid : std_logic;
    signal arready, rvalid         : std_logic;
    signal aw_seen, w_seen, ar_seen : std_logic;
    signal awaddr_r, araddr_r      : std_logic_vector(21 downto 0);
    signal wdata_r, rdata          : std_logic_vector(31 downto 0);

    -- Registers
    signal enable       : std_logic;
    signal irq_status   : std_logic_vector(2 downto 0);
    signal irq_enable   : std_logic_vector(2 downto 0);
    signal entries      : std_logic_vector(31 downto 0);
    signal rank_base    : std_logic_vector(31 downto 0);
    signal rank_size    : std_logic_vector(31 downto 0);
    signal annot_base   : std_logic_vector(39 downto 0);
    signal annot_words  : std_logic_vector(25 downto 0);
    signal shadow_base  : std_logic_vector(39 downto 0);
    signal shadow_limit : std_logic_vector(39 downto 0);
    signal trace_low    : std_logic_vector(63 downto 0);
    signal trace_high   : std_logic_vector(63 downto 0);
    signal trace_bias   : std_logic_vector(63 downto 0);
    signal reg_sel      : std_logic_vector(5 downto 0);
    signal skip_count   : std_logic_vector(7 downto 0);
    signal skip_lo      : word_array_t(0 to MAX_SKIPS - 1);
    signal skip_hi      : word_array_t(0 to MAX_SKIPS - 1);
    signal skip_pending : std_logic_vector(MAX_SKIPS - 1 downto 0);  -- not yet in the drain
    signal rank_lo      : std_logic_vector(31 downto 0);             -- low half of a rank bits write
    signal fail_hi      : std_logic_vector(31 downto 0);             -- FAIL_ADDR hi, latched

    -- First failures
    signal report_seen : std_logic;
    signal report_code : std_logic_vector(3 downto 0);
    signal report_addr : std_logic_vector(31 downto 0);
    signal fail_seen   : std_logic;

    -- Commands
    signal cmd_state : cmd_state_t;
    signal hold      : natural range 0 to HOLD_CYCLES;
    signal core_rstn : std_logic;

    function index(addr : std_logic_vector; hi, lo : natural) return std_logic_vector is
    begin
        return std_logic_vector(resize(unsigned(addr(hi downto lo)), 32));
    end function;

begin

    assert MAX_SKIPS <= 255 report "flowsight_ctrl: MAX_SKIPS past 255" severity failure;

    s_axi_awready <= awready;
    s_axi_wready  <= wready;
    s_axi_bvalid  <= bvalid;
    s_axi_bresp   <= "00";
    s_axi_arready <= arready;
    s_axi_rvalid  <= rvalid;
    s_axi_rdata   <= rdata;
    s_axi_rresp   <= "00";

    o_core_aresetn <= core_rstn;
    o_enable       <= enable;
    o_rank_base    <= rank_base;
    o_rank_size    <= rank_size;
    o_entries      <= entries;
    o_skip_count   <= skip_count;
    o_annot_base   <= annot_base;
    o_annot_words  <= annot_words;
    o_shadow_base  <= shadow_base;
    o_shadow_limit <= shadow_limit;
    o_trace_low    <= trace_low;
    o_trace_high   <= trace_high;
    o_trace_bias   <= trace_bias;
    o_reg_sel      <= reg_sel;

    process(aclk)
        variable off  : natural;
        variable k    : natural;
        variable sets   : std_logic_vector(2 downto 0);  -- IRQ_STATUS bits set this cycle
        variable clears : std_logic_vector(2 downto 0);  -- and cleared
    begin
        if rising_edge(aclk) then
            o_table_we  <= '0';
            o_record_we <= '0';
            o_skip_we   <= '0';
            o_reset_cmd <= '0';
            o_flush_cmd <= '0';
            sets   := "000";
            clears := "000";

            -- Write channel: address and data in any order, then the response
            awready <= '0';
            wready  <= '0';
            if aw_seen = '0' and awready = '0' and s_axi_awvalid = '1' then
                awready  <= '1';
                awaddr_r <= s_axi_awaddr;
                aw_seen  <= '1';
            end if;
            if w_seen = '0' and wready = '0' and s_axi_wvalid = '1' then
                wready  <= '1';
                wdata_r <= s_axi_wdata;
                w_seen  <= '1';
            end if;
            if bvalid = '1' and s_axi_bready = '1' then
                bvalid  <= '0';
                aw_seen <= '0';
                w_seen  <= '0';
            end if;

            -- Register writes
            if aw_seen = '1' and w_seen = '1' and bvalid = '0' then
                bvalid <= '1';
                off := to_integer(unsigned(awaddr_r(19 downto 0)));
                case awaddr_r(21 downto 20) is
                    when "00" =>
                        case off is
                            when R_CTRL =>
                                enable <= wdata_r(0);
                            when R_CMD =>
                                if cmd_state = C_IDLE then
                                    if wdata_r(0) = '1' then
                                        cmd_state <= C_HOLD;
                                        hold      <= HOLD_CYCLES;
                                        clears    := "111";
                                    elsif wdata_r(1) = '1' then
                                        cmd_state <= C_FLUSH;
                                    end if;
                                end if;
                            when R_IRQ_STATUS =>
                                clears := wdata_r(2 downto 0);
                            when R_IRQ_ENABLE  => irq_enable <= wdata_r(2 downto 0);
                            when R_ENTRIES     => entries <= wdata_r;
                            when R_RANK_BASE   => rank_base <= wdata_r;
                            when R_RANK_SIZE   => rank_size <= wdata_r;
                            when R_ANNOT_LO    => annot_base(31 downto 0) <= wdata_r;
                            when R_ANNOT_HI    => annot_base(39 downto 32) <= wdata_r(7 downto 0);
                            when R_ANNOT_WORDS => annot_words <= wdata_r(25 downto 0);
                            when R_SHADOW_LO   => shadow_base(31 downto 0) <= wdata_r;
                            when R_SHADOW_HI   => shadow_base(39 downto 32) <= wdata_r(7 downto 0);
                            when R_LIMIT_LO    => shadow_limit(31 downto 0) <= wdata_r;
                            when R_LIMIT_HI    => shadow_limit(39 downto 32) <= wdata_r(7 downto 0);
                            when R_LOW_LO      => trace_low(31 downto 0) <= wdata_r;
                            when R_LOW_HI      => trace_low(63 downto 32) <= wdata_r;
                            when R_HIGH_LO     => trace_high(31 downto 0) <= wdata_r;
                            when R_HIGH_HI     => trace_high(63 downto 32) <= wdata_r;
                            when R_BIAS_LO     => trace_bias(31 downto 0) <= wdata_r;
                            when R_BIAS_HI     => trace_bias(63 downto 32) <= wdata_r;
                            when R_REG_SEL     => reg_sel <= wdata_r(5 downto 0);
                            when R_SKIP_COUNT  => skip_count <= wdata_r(7 downto 0);
                            when others =>
                                if off >= R_SKIPS and off < R_SKIPS + 16 * MAX_SKIPS then
                                    k := (off - R_SKIPS) / 16;
                                    if (off - R_SKIPS) mod 16 = 0 then
                                        skip_lo(k) <= wdata_r;
                                    elsif (off - R_SKIPS) mod 16 = 4 then
                                        skip_hi(k) <= wdata_r;
                                        skip_pending(k) <= '1';
                                    end if;
                                end if;
                        end case;
                    when "01" =>
                        o_record_we   <= '1';
                        o_record_addr <= index(awaddr_r, 19, 2);
                        o_record_data <= wdata_r;
                    when "10" =>
                        o_table_we   <= '1';
                        o_table_sel  <= SEL_RUNS;
                        o_table_addr <= index(awaddr_r, 19, 2);
                        o_table_data <= x"00000000" & wdata_r;
                    when others =>
                        if awaddr_r(19) = '0' then
                            if awaddr_r(2) = '0' then
                                rank_lo <= wdata_r;
                            else
                                o_table_we   <= '1';
                                o_table_sel  <= SEL_RANK_BITS;
                                o_table_addr <= index(awaddr_r, 18, 3);
                                o_table_data <= wdata_r & rank_lo;
                            end if;
                        else
                            o_table_we   <= '1';
                            o_table_sel  <= SEL_RANK_COUNTS;
                            o_table_addr <= index(awaddr_r, 18, 2);
                            o_table_data <= x"00000000" & wdata_r;
                        end if;
                end case;
            end if;

            -- Read channel
            arready <= '0';
            if ar_seen = '0' and arready = '0' and s_axi_arvalid = '1' then
                arready  <= '1';
                araddr_r <= s_axi_araddr;
                ar_seen  <= '1';
            end if;
            if rvalid = '1' and s_axi_rready = '1' then
                rvalid  <= '0';
                ar_seen <= '0';
            end if;

            -- Register reads
            if ar_seen = '1' and rvalid = '0' then
                rvalid <= '1';
                rdata  <= (others => '0');
                off := to_integer(unsigned(araddr_r(19 downto 0)));
                if araddr_r(21 downto 20) = "00" then
                    case off is
                        when R_ID           => rdata <= ID;
                        when R_CTRL         => rdata(0) <= enable;
                        when R_STATUS       =>
                            if cmd_state /= C_IDLE then
                                rdata(0) <= '1';
                            end if;
                            rdata(1) <= i_idle;
                            rdata(2) <= i_too_large;
                        when R_IRQ_STATUS   => rdata(2 downto 0) <= irq_status;
                        when R_IRQ_ENABLE   => rdata(2 downto 0) <= irq_enable;
                        when R_ENTRIES      => rdata <= entries;
                        when R_RANK_BASE    => rdata <= rank_base;
                        when R_RANK_SIZE    => rdata <= rank_size;
                        when R_ANNOT_LO     => rdata <= annot_base(31 downto 0);
                        when R_ANNOT_HI     => rdata(7 downto 0) <= annot_base(39 downto 32);
                        when R_ANNOT_WORDS  => rdata(25 downto 0) <= annot_words;
                        when R_SHADOW_LO    => rdata <= shadow_base(31 downto 0);
                        when R_SHADOW_HI    => rdata(7 downto 0) <= shadow_base(39 downto 32);
                        when R_LIMIT_LO     => rdata <= shadow_limit(31 downto 0);
                        when R_LIMIT_HI     => rdata(7 downto 0) <= shadow_limit(39 downto 32);
                        when R_LOW_LO       => rdata <= trace_low(31 downto 0);
                        when R_LOW_HI       => rdata <= trace_low(63 downto 32);
                        when R_HIGH_LO      => rdata <= trace_high(31 downto 0);
                        when R_HIGH_HI      => rdata <= trace_high(63 downto 32);
                        when R_BIAS_LO      => rdata <= trace_bias(31 downto 0);
                        when R_BIAS_HI      => rdata <= trace_bias(63 downto 32);
                        when R_REPORT_CODE  => rdata(3 downto 0) <= report_code;
                        when R_REPORT_ADDR  => rdata <= report_addr;
                        when R_FAIL_CODE    => rdata(3 downto 0) <= i_status_code;
                        when R_FAIL_ENTRY   => rdata <= i_status_entry;
                        when R_FAIL_WORD    => rdata <= i_status_word;
                        when R_FAIL_ADDR_LO =>
                            rdata   <= i_status_addr(31 downto 0);
                            fail_hi <= i_status_addr(63 downto 32);
                        when R_FAIL_ADDR_HI => rdata <= fail_hi;
                        when R_REG_SEL      => rdata(5 downto 0) <= reg_sel;
                        when R_REG_TAGS     => rdata <= i_reg_tags;
                        when R_SKIP_COUNT   => rdata(7 downto 0) <= skip_count;
                        when others =>
                            if off >= R_SKIPS and off < R_SKIPS + 16 * MAX_SKIPS then
                                k := (off - R_SKIPS) / 16;
                                if (off - R_SKIPS) mod 16 = 0 then
                                    rdata <= skip_lo(k);
                                elsif (off - R_SKIPS) mod 16 = 4 then
                                    rdata <= skip_hi(k);
                                end if;
                            end if;
                    end case;
                end if;
            end if;

            -- Skips go to the drain one per cycle, the lowest pending first
            if core_rstn = '1' then
                k := 0;
                for i in MAX_SKIPS - 1 downto 0 loop
                    if skip_pending(i) = '1' then
                        k := i;
                    end if;
                end loop;
                if skip_pending(k) = '1' then
                    o_skip_we  <= '1';
                    o_skip_sel <= std_logic_vector(to_unsigned(k, 8));
                    o_skip_lo  <= skip_lo(k);
                    o_skip_hi  <= skip_hi(k);
                    skip_pending(k) <= '0';
                end if;
            end if;

            -- Commands
            case cmd_state is
                when C_IDLE =>
                    null;
                when C_HOLD =>
                    if hold = 0 then
                        cmd_state <= C_SKIPS;
                    else
                        hold <= hold - 1;
                    end if;
                when C_SKIPS =>
                    if unsigned(skip_pending) = 0 then
                        cmd_state <= C_RESET;
                    end if;
                when C_RESET =>
                    o_reset_cmd <= '1';
                    cmd_state   <= C_WAIT;
                when C_FLUSH =>
                    o_flush_cmd <= '1';
                    cmd_state   <= C_WAIT;
                when C_WAIT =>
                    if i_cmd_done = '1' then
                        sets(2)   := '1';
                        cmd_state <= C_IDLE;
                    end if;
            end case;

            -- The core is held in reset at the start of RESET; the drain forgets its skips
            if cmd_state = C_HOLD and hold /= 0 then
                core_rstn    <= '0';
                skip_pending <= (others => '1');
                report_seen  <= '0';
                report_code  <= (others => '0');
                report_addr  <= (others => '0');
                fail_seen    <= '0';
            else
                core_rstn <= '1';
            end if;

            -- First failures, once the core runs
            if core_rstn = '1' and cmd_state /= C_HOLD then
                if i_report_valid = '1' and report_seen = '0' then
                    report_seen <= '1';
                    report_code <= i_report_code;
                    report_addr <= i_report_addr;
                    sets(0)     := '1';
                end if;
                if unsigned(i_status_code) /= 0 and fail_seen = '0' then
                    fail_seen <= '1';
                    sets(1)   := '1';
                end if;
            end if;

            -- Setting a bit wins over clearing it in the same cycle
            irq_status <= (irq_status and not clears) or sets;

            if aresetn = '0' then
                awready      <= '0';
                wready       <= '0';
                bvalid       <= '0';
                arready      <= '0';
                rvalid       <= '0';
                aw_seen      <= '0';
                w_seen       <= '0';
                ar_seen      <= '0';
                enable       <= '0';
                irq_status   <= "000";
                irq_enable   <= "000";
                entries      <= (others => '0');
                rank_base    <= (others => '0');
                rank_size    <= (others => '0');
                annot_base   <= (others => '0');
                annot_words  <= (others => '0');
                shadow_base  <= (others => '0');
                shadow_limit <= (others => '0');
                trace_low    <= (others => '0');
                trace_high   <= (others => '0');
                trace_bias   <= (others => '0');
                reg_sel      <= (others => '0');
                skip_count   <= (others => '0');
                skip_lo      <= (others => (others => '0'));
                skip_hi      <= (others => (others => '0'));
                skip_pending <= (others => '0');
                report_seen  <= '0';
                report_code  <= (others => '0');
                report_addr  <= (others => '0');
                fail_seen    <= '0';
                cmd_state    <= C_IDLE;
                hold         <= 0;
                core_rstn    <= '0';
                o_table_we   <= '0';
                o_record_we  <= '0';
                o_skip_we    <= '0';
                o_reset_cmd  <= '0';
                o_flush_cmd  <= '0';
            end if;
        end if;
    end process;

    o_irq_r : process(aclk)
    begin
        if rising_edge(aclk) then
            if (irq_status and irq_enable) /= "000" then
                o_irq <= '1';
            else
                o_irq <= '0';
            end if;
            if aresetn = '0' then
                o_irq <= '0';
            end if;
        end if;
    end process;

end architecture;
