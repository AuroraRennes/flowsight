## FlowSight: tracking information flow through CoreSight

Vivado project for the FlowSight hardware on the ZCU104: the Zynq MPSoC with CoreSight trace
routed to the PL, the CoreSight decoder, and a MicroBlaze-V as control plane. The tag-propagation
coprocessor is not in the design yet.

> The project uses [vivgit](https://github.com/QDucasse/vivgit) for reproducibility and versioning.
> The decoder comes from [decode-sight](https://github.com/AuroraRennes/decode-sight), as a
> submodule.

### Getting started

Clone with the submodules (tested with Xilinx tools 2024.2):

```bash
git clone --recursive <url>
# or, in an existing clone
git submodule update --init
```

Then build:

```bash
make PROJECT=flowsight project   # creates the .xpr from bd/flowsight.tcl
make PROJECT=flowsight synth     # project + synthesis
make PROJECT=flowsight impl      # implementation, produces .xsa/.bit/.bin
```

> `export PROJECT=flowsight` once avoids repeating it. See the vivgit README for the boot image,
> the overlay, the MicroBlaze BSP and the block-design workflow (`update`, `NO_UPDATE=1`).

### Layout

| Path | Contents |
|---|---|
| `bd/flowsight.tcl` | block design |
| `constraints/flowsight/` | PL DDR4 SODIMM, PMOD UART of the MicroBlaze, asynchronous clock groups |
| `ext/decode-sight/` | decoder submodule; `rtl.ext` lists the directories used (`rtl/coresight-trace-decoder`, `rtl/stats`) |
| `rtl/flowsight/drain/` | the drain (`drain_seq.vhd`, `drain_pkg.vhd`), not in the block design yet |
| `sim/` | testbenches; `sim/data/` their inputs |
| `scripts/` | vivgit submodule |

The MicroBlaze applications will go in `microblaze/`.

### Drain

The drain follows the compactor's events through the HBNG block table and takes each block's sends,
the front end of the coprocessor alone (header of `rtl/flowsight/drain/drain_seq.vhd`). `drain_tb` runs it on
the cases listed in `sim/data/drain_cases.txt` and checks its walk against InSight's model of it:

```bash
make PROJECT=flowsight sim TB=drain_tb SIM_TIME=all
```

The cases in `sim/data/` are small hand-made programs, written by `sim/data/drain_examples.py` from
InSight's environment. A traced program gives a case with
`insight drain <elf> <trace> --testbench <prefix>`.

### Block design

- **Zynq MPSoC:** trace over EMIO, 32-bit; `pl_clk0` (250 MHz) is both the PL trace clock and the
  decoder clock.
- **`coresight_decoder`** (`pl_clk0`): frame generator, deformatter, demux, ETM and STM compactors
  and decoders, plus:
  - `axi_interface_0`: decoder control (soft reset, trace range) and error counters;
  - `decoder_stats_0`: packet/atom statistics, fed by the ETM decoder outputs.

  The decoder outputs are not consumed by anything else yet.
- **MicroBlaze-V** (`pl_clk3`, 300 MHz): 16 KB of LMB BRAM, MDM, UART on the PMOD, PL DDR4 through
  `axi_smc_ddr`. Its peripheral SmartConnect crosses into the decoder clock domain.

| MicroBlaze address | Peripheral |
|---|---|
| `0x0000_0000` | LMB BRAM (16 KB) |
| `0x4000_0000` | PL DDR4 (1 GB) |
| `0x8000_0000` | `axi_uartlite_mb` |
| `0x8001_0000` | decoder `axi_interface` (4 KB), registers in `ext/decode-sight/rtl/README.md` |
| `0x8002_0000` | `decoder_stats_lut` (4 KB), same README |

### History

The earlier experiments, where the MicroBlaze consumed the decoded trace through DMA or FIFOs, plus
the throughput benches and the BBT dispatcher draft, are on the `archive/2026-02-experiments`
branch (see `archive/README.md` there).
