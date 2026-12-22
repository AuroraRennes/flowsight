## FlowSight: tracking information flow through CoreSight

Vivado project for the FlowSight hardware on the ZCU104: the Zynq MPSoC with CoreSight trace
routed to the PL, the CoreSight decoder, and the tag-propagation coprocessor (the drain and the
back end) on the PL DDR4.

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
> the overlay and the block-design workflow (`update`, `NO_UPDATE=1`).

### Layout

| Path | Contents |
|---|---|
| `bd/flowsight.tcl` | block design |
| `constraints/flowsight/` | PL DDR4 SODIMM, asynchronous clock groups |
| `ext/decode-sight/` | decoder submodule; `rtl.ext` lists the directories used (`rtl/coresight-trace-decoder`, `rtl/stats`) |
| `rtl/flowsight/flowsight_ctrl.vhd` | the coprocessor's control block, the PS's AXI-Lite slave |
| `rtl/flowsight/compactor/` | the event compactor: decoder slots to drain events (`compactor.vhd`) |
| `rtl/flowsight/drain/` | the drains (`drain_seq.vhd`, `drain_pipe.vhd`, `drain_pkg.vhd`) |
| `sim/` | testbenches: `sim/insight/` those checked against InSight's files in `sim/data/`, `sim/models/` the AXI memory model and its own testbench |
| `scripts/` | vivgit submodule |

### Drain

The drain follows the compactor's events through the HBNG tables and accounts for each block's
sends, the front end of the coprocessor alone. There are two: `drain_seq`, the sequential baseline,
walks the block table block by block and takes the sends; `drain_pipe` walks two small tables the
post-link step builds (the rank map and one run record per entry) and gives one item per event, the
range of entries it ran and their sends, walking `WALKERS` events at once (8 by default) on the
tables held by `drain_rank` and `drain_runs` (headers of `rtl/flowsight/drain/drain_seq.vhd` and
`drain_pipe.vhd`). `drain_tb` runs one of them (`DUT`, `seq` by default) on the cases listed in
`sim/data/drain_cases.txt` and checks it against InSight's model of it:

```bash
make PROJECT=flowsight sim TB=drain_tb SIM_TIME=all
make PROJECT=flowsight sim TB=drain_tb SIM_TIME=all GENERICS="DUT=pipe"
```

The cases in `sim/data/` are small hand-made programs, written by `sim/data/drain_examples.py` from
InSight's environment. A traced program gives a case with
`insight drain <elf> <trace> --testbench <prefix>`; `GENERICS="CASES=<list>"` runs other cases.

### AXI memory model

`sim/models/axi_mem.vhd` stands in for the PL DDR4 in the back end's testbench: a sparse memory of 64-byte
lines behind two AXI4 slave ports, the annotation port (read only) and the shadow port, each
answering one aligned 64-byte beat inside its area after `LATENCY` cycles (plus up to `JITTER`),
with optional ready gaps; any other access stops the simulation. Reads are taken one at a time;
the shadow port takes up to `SHADOW_WRITES` writes (16) before their responses, answers them in
order, and writes each line when its response is given. `axi_mem_tb` tests it, `WRITES` setting
the posted writes:

```bash
make PROJECT=flowsight sim TB=axi_mem_tb SIM_TIME=all
make PROJECT=flowsight sim TB=axi_mem_tb SIM_TIME=all GENERICS="JITTER=13 READY_GAPS=true SEED=7"
make PROJECT=flowsight sim TB=axi_mem_tb SIM_TIME=all GENERICS="LATENCY=2 JITTER=40 WRITES=8"
```

### Back end

`rtl/flowsight/backend/backend.vhd` runs each block's annotation words on the register and memory
tags. So far, fetch (`backend_fetch.vhd`) walks the drain's items entry by entry, reads each entry's
record and the block's words through the annotation cache, and pushes a header and the words into the
word queue (`backend_fifo.vhd`). The send unit (`backend_sends.vhd`) takes the program's first two
sends as SP and FP, then each block's sends into a 32-send buffer when execute pops the block's header.
A placeholder execute takes one slot a cycle, waits for each block's sends and reads them back, counts
the blocks and the words, and latches the first failure. `backend_tb` runs it on the cases listed in
`sim/data/backend_cases.txt`, with `axi_mem` as its memory: it checks that each case's files agree with
each other, then compares every slot execute takes with the stream it builds from the items, the
records and the annotation words, every send execute reads with the values, SP and FP with the first
two, and the annotation misses with a model of the cache:

```bash
make PROJECT=flowsight sim TB=backend_tb SIM_TIME=all
make PROJECT=flowsight sim TB=backend_tb SIM_TIME=all GENERICS="ANNOT_LINES=2 WORD_QUEUE=1"
make PROJECT=flowsight sim TB=backend_tb SIM_TIME=all GENERICS="SEND_GAPS=true CORRUPT=bus"
```

`SEND_GAPS` leaves random cycles without a send offered, and offers none until 200 cycles after the first
slot is taken, so execute waits for SP and FP.

`CORRUPT` (`entry`, `record`, `sends` or `bus`) alters each case after loading and checks the failure
it gives.

The hand cases are copied from their build directory by `sim/data/backend_cases.sh <build directory>`
(`--check` reports the files that differ); `GENERICS="CASES=<list>"` runs other cases.

### Block design

- **Zynq MPSoC:** trace over EMIO, 32-bit; `pl_clk0` (250 MHz) is the PL trace clock, the
  decoder's and the coprocessor's; `pl_clk1` (250 MHz) runs the peripheral port.
  `M_AXI_HPM0_LPD` reaches the decoder's and the coprocessor's registers, `M_AXI_HPM0_FPD` the
  PL DDR4; `pl_ps_irq0` takes the coprocessor's interrupt.
- **`coresight_decoder`** (`pl_clk0`): frame generator, deformatter, demux, ETM and STM compactors
  and decoders, plus:
  - `axi_interface_0`: decoder control (soft reset, trace range) and error counters;
  - `decoder_stats_0`: packet/atom statistics, fed by the ETM decoder outputs.

  The ETM decoder's slots also go out of the hierarchy, to the compactor.
- **Coprocessor** (`pl_clk0`): `compactor_0` (`compactor`) turns the decoder's slots into events
  for `drain_0` (`drain_pipe`), which gives its items to `backend_0` (`backend`) through a register
  slice; the back end's annotation and shadow masters share `axi_smc_ddr` with the PS. `ctrl_0` (`flowsight_ctrl`, register map in
  its header) configures the three, loads the drain's and the back end's tables, resets them and
  raises the interrupt. The back end's send and syscall streams are not connected yet (tied to 0
  by the block design).
- **PL DDR4** (4 GB SODIMM, 266 MHz UI clock): `axi_smc_ddr` crosses into its clock domain.

| PS address | Peripheral |
|---|---|
| `0x8001_0000` | decoder `axi_interface_0` (4 KB), registers in `ext/decode-sight/rtl/README.md` |
| `0x8002_0000` | `decoder_stats_lut` (4 KB), same README |
| `0x8040_0000` | `flowsight_ctrl` (4 MB), registers and table windows in its header |
| `0x4_0000_0000` | PL DDR4 (4 GB), at the same address for the back end's masters |

### History

The earlier experiments, where the MicroBlaze consumed the decoded trace through DMA or FIFOs, plus
the throughput benches and the BBT dispatcher draft, are on the `archive/2026-02-experiments`
branch (see `archive/README.md` there).
