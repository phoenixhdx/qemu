<p align="center">
  <img src=".github/phoenixhdx-banner.svg" alt="PhoenixHDX" width="820">
</p>

<p align="center">
  <img alt="QEMU 11.1.2" src="https://img.shields.io/badge/QEMU-11.1.2-ffb627">
  <img alt="máquina mpc83xx" src="https://img.shields.io/badge/m%C3%A1quina-mpc83xx-f46036">
  <img alt="Emula o HDX 7000" src="https://img.shields.io/badge/emula-HDX_7000-2ea44f">
  <img alt="GPL-2.0" src="https://img.shields.io/badge/licen%C3%A7a-GPL--2.0-2ea44f">
</p>

<p align="center"><a href="README.md">English</a> · <a href="README.es.md">Español</a> · <b>Português (Brasil)</b></p>

# QEMU do PhoenixHDX: a placa do HDX 7000, emulada

Este é o emulador do [PhoenixHDX](https://github.com/phoenixhdx), o firmware que dá uma segunda
vida aos sistemas de videoconferência Polycom HDX. O branch **`phoenixhdx-11.1`** é o
[QEMU](https://www.qemu.org) **v11.1.2** mais uma máquina nova, **`-M mpc83xx`**, que emula a placa
do Polycom HDX 7000 o suficiente para iniciar o seu U-Boot pela flash, o sistema original da
Polycom e a imagem do PhoenixHDX com o seu kernel Linux 6.12, com consoles, rede, CompactFlash e as
saídas de monitor.

O QEMU do upstream tem o núcleo e300 mas nenhuma placa MPC83xx. Tudo o que está fora dos arquivos
abaixo é QEMU do upstream, sem mudanças. O README do upstream continua aqui:
[`README.rst`](README.rst).

## O que este branch adiciona

**O SoC (Freescale MPC8343E, núcleo e300c1)**

| Dispositivo | Fonte | Notas |
|---|---|---|
| A máquina `mpc83xx` | `hw/ppc/mpc83xx.c` | IMMR, configuração do sistema, reset, barramento local, DUART, ligações da placa; inicia com `-kernel` ou pela flash com U-Boot |
| Controlador de interrupções IPIC | `hw/intc/fsl_ipic.c` | |
| Ponte PCI | `hw/pci-host/mpc83xx_pci.c` | com as pontes PCI-PCI e as funções da placa |
| DMA Elo | `hw/dma/fsl_elo_dma.c` | 4 canais |
| Controlador SPI | `hw/ssi/mpc83xx_spi.c` | |
| I2C | `hw/i2c/mpc_i2c.c`, `hw/i2c/i2c_mux_pca954x.c` | mux PCA9544 com os chips da placa atrás |
| RTC | `hw/rtc/ds1672.c` | Maxim DS1672 |
| Ethernet | `hw/net/fsl_etsec/` | correções de eTSEC/MDIO para o switch da placa |
| Flash NOR, CompactFlash | `hw/block/pflash_cfi01.c`, máquina | flash CFI para o U-Boot; CompactFlash em modo True-IDE no barramento local |
| Correções da CPU e300 | `target/ppc/` | correções da emulação do 603/e300 necessárias para rodar um Linux 83xx real |

**O hardware do HDX**

| Dispositivo | Fonte | Notas |
|---|---|---|
| FPGA de controle e telas | `hw/ppc/mpc83xx.c` | registradores, controlador de interrupções, janelas OSD; MON1 e MON2 (DVI-I) e MON3 (RCA) como consoles do QEMU (VNC/SDL), monitores com EDID que podem ser conectados e desconectados |
| Portas seriais da FPGA | `hw/misc/hdx-fpga-uart.c` | as portas RS-232, com uma câmera emulada atrás (`camera-family`: JCCP+ como a EagleEye, ou VISCA) |
| Escaladores Gennum GF9450 | `hw/ppc/hsi-9450.c` | o transporte HSI e os escaladores de saída |
| Chips de vídeo no I2C | `hw/misc/hdx-i2c-video.c` | os crossbars Knute/Gipper/Drake, os transmissores DVI, o EDID |
| Digitalizador PixelWorks | `hw/misc/hdx-pixelworks.c` | o seu protocolo serial |
| DaVinci DM6467 ×3 | `hw/misc/hdx-davinci.c`, `-codec.c`, `-net.c` | o que o host vê do firmware do DSP, Ethernet por PCI, decodificação H.264 com a libavcodec do host (opcional, carregada em tempo de execução) |
| DM642 ×4 | `hw/misc/hdx-dm642.c`, `hdx-dm642-fw.c` | link PCI, DMA e o firmware visto pelo host |
| TriMedia TM1700 | `hw/misc/hdx-trimedia.c` | o DSP de áudio visto pelo host |
| IPC | `hw/misc/hdx-ipc.c`, `hdx-msg-unit.c`, `pci-ram-stub.c` | semáforo da FPGA, doorbells da message unit, funções PCI genéricas |
| Painel frontal e controle remoto | propriedades da máquina | o botão de restauração, o controle remoto infravermelho |

Os programas dos DSPs (código ARM/C64x+/C64x/TriMedia) não podem rodar dentro do
`qemu-system-ppc`, então os DSPs são **modelos de alto nível** do que o host observa pelo PCI. Um
novo comando HMP, `hdx_dm642`, mexe em um DM642 (dump, preenchimento, DMA, quadro de teste). As
opções da máquina são listadas com `qemu-system-ppc -M mpc83xx,help` (por exemplo `camera-family`,
`mon1`/`mon2`/`mon3`, `mon1-edid`, `output-rotation`, `restore-button`, `ir-key`); várias podem
ser mudadas com a máquina rodando, via `qom-set`.

## Como compilar

```sh
git clone --depth 1 --branch phoenixhdx-11.1 https://github.com/phoenixhdx/qemu
cd qemu
./configure --target-list=ppc-softmmu --enable-slirp --enable-vnc --enable-fdt \
            --disable-docs --disable-werror --disable-tools --disable-guest-agent
make -j"$(nproc)"
# -> build/qemu-system-ppc
```

São as opções que o PhoenixHDX usa. Com os headers do FFmpeg instalados, adicionar
`-Dhdx_ffmpeg=enabled` ao `configure` (`auto` por padrão) faz o DaVinci emulado decodificar H.264
com a libavcodec do host; sem isso o modelo mostra um padrão de teste.

## Como rodar

O build do PhoenixHDX (`make qemu`, `make emulate`) compila este QEMU e inicia a imagem completa
como o equipamento: U-Boot pela flash, o CompactFlash com os slots A/B, SSH, o console web e os
dois monitores por VNC. Manualmente, com um kernel do
[`phoenixhdx/linux`](https://github.com/phoenixhdx/linux) e um device tree do HDX:

```sh
build/qemu-system-ppc -M mpc83xx -m 256 \
  -kernel vmlinux -dtb hdx.dtb -initrd initrd.cpio.gz \
  -append "console=ttyS0,115200" -serial mon:stdio -nic user \
  -display none -vnc 127.0.0.1:1,display=hdx-control-fpga,head=0
```

## Repositórios relacionados

| Repositório | O que é |
|---|---|
| [`phoenixhdx/linux`](https://github.com/phoenixhdx/linux) | O kernel: Linux 6.12 + drivers do HDX |
| [`phoenixhdx/develop`](https://github.com/phoenixhdx/develop) | PhoenixHDX: o sistema, o build da imagem e a bancada de testes no QEMU (privado) |
| [`phoenixhdx/firmware`](https://github.com/phoenixhdx/firmware) | As versões do PhoenixHDX (privado) |

## Licença e créditos

O QEMU é distribuído sob a **GNU General Public License versão 2** (algumas partes sob licenças
compatíveis); veja [`COPYING`](COPYING), [`COPYING.LIB`](COPYING.LIB) e [`LICENSE`](LICENSE). O que
adicionamos é **GPL-2.0-or-later**, como diz a linha SPDX de cada arquivo. Todo o crédito do QEMU é
dos seus desenvolvedores do upstream; este repositório é um fork do
[`qemu/qemu`](https://github.com/qemu/qemu).

## Aviso

O PhoenixHDX é um projeto independente, **sem relação com a Polycom, Inc. nem com a HP Inc.**, que
não o endossam nem o patrocinam. "Polycom", "HDX" e "EagleEye" são marcas de seus respectivos donos
e são usadas apenas para identificar o hardware emulado. Este repositório não inclui firmware da
Polycom.
