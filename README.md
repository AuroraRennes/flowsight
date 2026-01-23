## Flowsight: Tracking information flow through CoreSight

This repository contains the sources and scripts to setup a Vivado project that simply instantiates the Zynq MPSoC, configures CoreSight and a decoder (both ETM/STM), alongside a Microblaze-V with required connections.

> The project uses [vivgit](https://github.com/QDucasse/vivgit) for reproducibility and versioning.

### Usage

Simply clone the project (tested with Xilinx tools version 2024.2):

```bash
make PROJECT=flowsight create   # Creates the xpr project file
make PROJECT=flowsight synth    # Runs synthesis and implementation
```

> Note: or `export PROJECT=flowsight` once and for all

For the Microblaze project:

```bash
make PROJECT=flowsight sdt
make PROJECT=flowsight bsp
make PROJECT=flowsight MB_PROJECT=<mb_proj_name> elf-mb
```

For the overlay, a simple empty one works here:

```
# microuart_overlay.dtsi

/dts-v1/;
/plugin/;

&fpga_full {
	firmware-name = "flowsight.bin";
};

&amba {
};
```

> For more information on the other missing parts: boot image and overlay generation, bitstream installation, ... please refer to [vivgit](https://github.com/QDucasse/vivgit) documentation

