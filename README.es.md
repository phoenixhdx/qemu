<p align="center">
  <img src=".github/phoenixhdx-banner.svg" alt="PhoenixHDX" width="820">
</p>

<p align="center">
  <img alt="QEMU 11.1.2" src="https://img.shields.io/badge/QEMU-11.1.2-ffb627">
  <img alt="máquina mpc83xx" src="https://img.shields.io/badge/m%C3%A1quina-mpc83xx-f46036">
  <img alt="Emula el HDX 7000" src="https://img.shields.io/badge/emula-HDX_7000-2ea44f">
  <img alt="GPL-2.0" src="https://img.shields.io/badge/licencia-GPL--2.0-2ea44f">
</p>

<p align="center"><a href="README.md">English</a> · <b>Español</b> · <a href="README.pt-BR.md">Português (Brasil)</a></p>

# QEMU de PhoenixHDX: la placa del HDX 7000, emulada

Este es el emulador de [PhoenixHDX](https://github.com/phoenixhdx), el firmware que les da una
segunda vida a los equipos de videoconferencia Polycom HDX. La rama **`phoenixhdx-11.1`** es
[QEMU](https://www.qemu.org) **v11.1.2** más una máquina nueva, **`-M mpc83xx`**, que emula la
placa del Polycom HDX 7000 lo suficiente como para arrancar su U-Boot desde la flash, el sistema
original de Polycom y la imagen de PhoenixHDX con su kernel Linux 6.12, con consolas, red,
CompactFlash y las salidas de monitor.

QEMU de upstream tiene el núcleo e300 pero ninguna placa MPC83xx. Todo lo que está fuera de los
archivos de abajo es QEMU de upstream, sin cambios. El README de upstream sigue acá:
[`README.rst`](README.rst).

## Qué agrega esta rama

**El SoC (Freescale MPC8343E, núcleo e300c1)**

| Dispositivo | Fuente | Notas |
|---|---|---|
| La máquina `mpc83xx` | `hw/ppc/mpc83xx.c` | IMMR, configuración del sistema, reset, bus local, DUART, cableado de la placa; arranca con `-kernel` o desde la flash con U-Boot |
| Controlador de interrupciones IPIC | `hw/intc/fsl_ipic.c` | |
| Puente PCI | `hw/pci-host/mpc83xx_pci.c` | con los puentes PCI-PCI y las funciones de la placa |
| DMA Elo | `hw/dma/fsl_elo_dma.c` | 4 canales |
| Controlador SPI | `hw/ssi/mpc83xx_spi.c` | |
| I2C | `hw/i2c/mpc_i2c.c`, `hw/i2c/i2c_mux_pca954x.c` | mux PCA9544 con los chips de la placa detrás |
| RTC | `hw/rtc/ds1672.c` | Maxim DS1672 |
| Ethernet | `hw/net/fsl_etsec/` | arreglos de eTSEC/MDIO para el switch de la placa |
| Flash NOR, CompactFlash | `hw/block/pflash_cfi01.c`, máquina | flash CFI para U-Boot; CompactFlash en modo True-IDE en el bus local |
| Arreglos del CPU e300 | `target/ppc/` | arreglos de la emulación del 603/e300 necesarios para correr un Linux 83xx real |

**El hardware del HDX**

| Dispositivo | Fuente | Notas |
|---|---|---|
| FPGA de control y pantallas | `hw/ppc/mpc83xx.c` | registros, controlador de interrupciones, ventanas OSD; MON1 y MON2 (DVI-I) y MON3 (RCA) como consolas de QEMU (VNC/SDL), monitores con EDID que se pueden enchufar y desenchufar |
| Puertos serie de la FPGA | `hw/misc/hdx-fpga-uart.c` | los puertos RS-232, con una cámara emulada detrás (`camera-family`: JCCP+ como la EagleEye, o VISCA) |
| Escaladores Gennum GF9450 | `hw/ppc/hsi-9450.c` | el transporte HSI y los escaladores de salida |
| Chips de video en I2C | `hw/misc/hdx-i2c-video.c` | los crossbars Knute/Gipper/Drake, los transmisores DVI, el EDID |
| Digitalizador PixelWorks | `hw/misc/hdx-pixelworks.c` | su protocolo serie |
| DaVinci DM6467 ×3 | `hw/misc/hdx-davinci.c`, `-codec.c`, `-net.c` | lo que el anfitrión ve del firmware del DSP, Ethernet por PCI, decodificación H.264 con la libavcodec del anfitrión (opcional, cargada en tiempo de ejecución) |
| DM642 ×4 | `hw/misc/hdx-dm642.c`, `hdx-dm642-fw.c` | enlace PCI, DMA y el firmware visto desde el anfitrión |
| TriMedia TM1700 | `hw/misc/hdx-trimedia.c` | el DSP de audio visto desde el anfitrión |
| IPC | `hw/misc/hdx-ipc.c`, `hdx-msg-unit.c`, `pci-ram-stub.c` | semáforo de la FPGA, doorbells de la message unit, funciones PCI genéricas |
| Panel frontal y control remoto | propiedades de la máquina | el botón de restauración, el control remoto infrarrojo |

Los programas de los DSP (código ARM/C64x+/C64x/TriMedia) no pueden correr dentro de
`qemu-system-ppc`, así que los DSP son **modelos de alto nivel** de lo que el anfitrión observa por
PCI. Una orden HMP nueva, `hdx_dm642`, toca un DM642 (volcado, relleno, DMA, cuadro de prueba). Las
opciones de la máquina se listan con `qemu-system-ppc -M mpc83xx,help` (p. ej. `camera-family`,
`mon1`/`mon2`/`mon3`, `mon1-edid`, `output-rotation`, `restore-button`, `ir-key`); varias se pueden
cambiar en marcha con `qom-set`.

## Cómo compilar

```sh
git clone --depth 1 --branch phoenixhdx-11.1 https://github.com/phoenixhdx/qemu
cd qemu
./configure --target-list=ppc-softmmu --enable-slirp --enable-vnc --enable-fdt \
            --disable-docs --disable-werror --disable-tools --disable-guest-agent
make -j"$(nproc)"
# -> build/qemu-system-ppc
```

Son las opciones que usa PhoenixHDX. Con los headers de FFmpeg instalados, agregar
`-Dhdx_ffmpeg=enabled` a `configure` (`auto` por omisión) hace que el DaVinci emulado decodifique
H.264 con la libavcodec del anfitrión; sin eso el modelo muestra un patrón de prueba.

## Cómo correrlo

El armado de PhoenixHDX (`make qemu`, `make emulate`) compila este QEMU y arranca la imagen
completa como el equipo: U-Boot desde la flash, la CompactFlash con sus slots A/B, SSH, la consola
web y los dos monitores por VNC. A mano, con un kernel de
[`phoenixhdx/linux`](https://github.com/phoenixhdx/linux) y un device tree del HDX:

```sh
build/qemu-system-ppc -M mpc83xx -m 256 \
  -kernel vmlinux -dtb hdx.dtb -initrd initrd.cpio.gz \
  -append "console=ttyS0,115200" -serial mon:stdio -nic user \
  -display none -vnc 127.0.0.1:1,display=hdx-control-fpga,head=0
```

## Repositorios relacionados

| Repositorio | Qué es |
|---|---|
| [`phoenixhdx/linux`](https://github.com/phoenixhdx/linux) | El kernel: Linux 6.12 + drivers del HDX |
| [`phoenixhdx/develop`](https://github.com/phoenixhdx/develop) | PhoenixHDX: el sistema, el armado de la imagen y el banco de pruebas en QEMU (privado) |
| [`phoenixhdx/firmware`](https://github.com/phoenixhdx/firmware) | Las versiones de PhoenixHDX (privado) |

## Licencia y créditos

QEMU se distribuye bajo la **GNU General Public License versión 2** (algunas partes con licencias
compatibles); ver [`COPYING`](COPYING), [`COPYING.LIB`](COPYING.LIB) y [`LICENSE`](LICENSE). Lo que
agregamos es **GPL-2.0-or-later**, como dice la línea SPDX de cada archivo. Todo el crédito de QEMU
es de sus desarrolladores de upstream; este repositorio es un fork de
[`qemu/qemu`](https://github.com/qemu/qemu).

## Aviso

PhoenixHDX es un proyecto independiente, **sin relación con Polycom, Inc. ni con HP Inc.**, que no
lo respaldan ni lo patrocinan. "Polycom", "HDX" y "EagleEye" son marcas de sus respectivos dueños y
se usan sólo para identificar el hardware emulado. Este repositorio no incluye firmware de Polycom.
