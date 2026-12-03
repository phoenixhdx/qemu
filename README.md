<p align="center">
  <img src=".github/phoenixhdx-banner.svg" alt="PhoenixHDX" width="820">
</p>

<p align="center">
  <img alt="QEMU 11.1.2" src="https://img.shields.io/badge/QEMU-11.1.2-ffb627">
  <img alt="machine mpc83xx" src="https://img.shields.io/badge/machine-mpc83xx-f46036">
  <img alt="Emulates the HDX 7000" src="https://img.shields.io/badge/emulates-HDX_7000-2ea44f">
  <img alt="GPL-2.0" src="https://img.shields.io/badge/license-GPL--2.0-2ea44f">
</p>

<p align="center"><b>English</b> · <a href="README.es.md">Español</a> · <a href="README.pt-BR.md">Português (Brasil)</a></p>

# PhoenixHDX QEMU: the HDX 7000 board, emulated

This is the emulator of [PhoenixHDX](https://github.com/phoenixhdx), the firmware that gives Polycom
HDX video-conferencing systems a second life. The branch **`phoenixhdx-11.1`** is
[QEMU](https://www.qemu.org) **v11.1.2** plus a new machine, **`-M mpc83xx`**, that emulates the
Polycom HDX 7000 board closely enough to boot its U-Boot from flash, the original Polycom system,
and the PhoenixHDX image with its Linux 6.12 kernel — consoles, network, CompactFlash and both
monitor outputs included.

Upstream QEMU has the e300 core but no MPC83xx board at all. Everything outside the files listed
below is upstream QEMU, unchanged. The upstream README is still here: [`README.rst`](README.rst).

## What this branch adds

**The SoC (Freescale MPC8343E, e300c1 core)**

| Device | Source | Notes |
|---|---|---|
| The `mpc83xx` machine | `hw/ppc/mpc83xx.c` | IMMR, system configuration, reset, local bus, DUART, board wiring; boots from `-kernel` or from flash with U-Boot |
| IPIC interrupt controller | `hw/intc/fsl_ipic.c` | |
| PCI host bridge | `hw/pci-host/mpc83xx_pci.c` | with the board's PCI-to-PCI bridges and functions |
| Elo DMA controller | `hw/dma/fsl_elo_dma.c` | 4 channels |
| SPI controller | `hw/ssi/mpc83xx_spi.c` | |
| I2C | `hw/i2c/mpc_i2c.c`, `hw/i2c/i2c_mux_pca954x.c` | PCA9544 mux with the board's chips behind it |
| RTC | `hw/rtc/ds1672.c` | Maxim DS1672 |
| Ethernet | `hw/net/fsl_etsec/` | eTSEC/MDIO fixes for the board's switch |
| NOR flash, CompactFlash | `hw/block/pflash_cfi01.c`, machine | CFI flash for U-Boot; CompactFlash in True-IDE mode on the local bus |
| e300 CPU fixes | `target/ppc/` | fixes to the 603/e300 emulation needed to run a real 83xx Linux |

**The HDX hardware**

| Device | Source | Notes |
|---|---|---|
| Control FPGA and displays | `hw/ppc/mpc83xx.c` | registers, interrupt controller, OSD windows; MON1 and MON2 (DVI-I) and MON3 (RCA) as QEMU consoles (VNC/SDL), monitors with EDID that can be plugged and unplugged |
| FPGA serial ports | `hw/misc/hdx-fpga-uart.c` | the RS-232 ports, with an emulated camera behind them (`camera-family`: JCCP+ such as the EagleEye, or VISCA) |
| Gennum GF9450 scalers | `hw/ppc/hsi-9450.c` | the HSI transport and the output scalers |
| Video chips on I2C | `hw/misc/hdx-i2c-video.c` | the Knute/Gipper/Drake crossbars, DVI transmitters, EDID |
| PixelWorks digitizer | `hw/misc/hdx-pixelworks.c` | its serial protocol |
| DaVinci DM6467 ×3 | `hw/misc/hdx-davinci.c`, `-codec.c`, `-net.c` | the host-visible behavior of the DSP firmware, Ethernet over PCI, H.264 decoding via the host's libavcodec (optional, loaded at run time) |
| DM642 ×4 | `hw/misc/hdx-dm642.c`, `hdx-dm642-fw.c` | PCI link, DMA and the firmware as seen from the host |
| TriMedia TM1700 | `hw/misc/hdx-trimedia.c` | the audio DSP as seen from the host |
| IPC plumbing | `hw/misc/hdx-ipc.c`, `hdx-msg-unit.c`, `pci-ram-stub.c` | FPGA semaphore, message-unit doorbells, generic PCI stand-ins |
| Front panel and remote | machine properties | the restore button, the infrared remote control |

The DSP programs (ARM/C64x+/C64x/TriMedia code) cannot run inside `qemu-system-ppc`, so the DSPs
are **high-level models** of what the host observes over PCI. A new HMP command, `hdx_dm642`, pokes
a DM642 (dump, fill, DMA, test frame). Machine options are listed by
`qemu-system-ppc -M mpc83xx,help` (e.g. `camera-family`, `mon1`/`mon2`/`mon3`, `mon1-edid`,
`output-rotation`, `restore-button`, `ir-key`); several can be changed at run time with `qom-set`.

## Building

```sh
git clone --depth 1 --branch phoenixhdx-11.1 https://github.com/phoenixhdx/qemu
cd qemu
./configure --target-list=ppc-softmmu --enable-slirp --enable-vnc --enable-fdt \
            --disable-docs --disable-werror --disable-tools --disable-guest-agent
make -j"$(nproc)"
# -> build/qemu-system-ppc
```

Those are the options PhoenixHDX uses. With the FFmpeg headers installed, adding
`-Dhdx_ffmpeg=enabled` to `configure` (`auto` by default) makes the emulated DaVinci decode H.264
with the host's libavcodec; without it the model shows a test pattern.

## Running

The PhoenixHDX build (`make qemu`, `make emulate`) builds this QEMU and boots the full image the
way the unit does: U-Boot from flash, the CompactFlash with its A/B slots, SSH, the web console and
both monitors over VNC. By hand, with a kernel from
[`phoenixhdx/linux`](https://github.com/phoenixhdx/linux) and an HDX device tree:

```sh
build/qemu-system-ppc -M mpc83xx -m 256 \
  -kernel vmlinux -dtb hdx.dtb -initrd initrd.cpio.gz \
  -append "console=ttyS0,115200" -serial mon:stdio -nic user \
  -display none -vnc 127.0.0.1:1,display=hdx-control-fpga,head=0
```

## Related repositories

| Repository | What |
|---|---|
| [`phoenixhdx/linux`](https://github.com/phoenixhdx/linux) | The kernel: Linux 6.12 + HDX drivers |
| [`phoenixhdx/develop`](https://github.com/phoenixhdx/develop) | PhoenixHDX: system software, image build and the QEMU test bench (private) |
| [`phoenixhdx/firmware`](https://github.com/phoenixhdx/firmware) | PhoenixHDX releases (private) |

## License and credits

QEMU is licensed under the **GNU General Public License version 2** (some parts under compatible
licenses); see [`COPYING`](COPYING), [`COPYING.LIB`](COPYING.LIB) and [`LICENSE`](LICENSE). Our
additions are **GPL-2.0-or-later**, as stated by the SPDX line of each file. All credit for QEMU
goes to its upstream developers; this repository is a fork of
[`qemu/qemu`](https://github.com/qemu/qemu).

## Disclaimer

PhoenixHDX is an independent project, **not affiliated with, endorsed by or sponsored by Polycom,
Inc. or HP Inc.** "Polycom", "HDX" and "EagleEye" are trademarks of their respective owners and are
used here only to identify the hardware being emulated. No Polycom firmware is included in this
repository.
