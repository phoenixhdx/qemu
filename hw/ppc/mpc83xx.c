/*
 * Minimal Freescale/NXP MPC83xx (e300 core) board, modelled on the MPC8349E
 *
 * Emulates just enough of the SoC to boot a Linux kernel built for
 * PPC_83xx the way U-Boot would start it:
 *   - e300 core (default e300c3), RAM at 0
 *   - IMMR block (1 MiB, default 0xE0000000); every unmodelled register is
 *     logged with "-d unimp" so the next thing to implement is visible
 *   - System configuration (IMMRBAR, SPRIDR, SPCR...) and reset module
 *   - IPIC interrupt controller
 *   - DUART (two 16550)
 *   - two TSEC Ethernet controllers (QEMU's eTSEC model, MDIO included)
 *   - display (1920x1080 ARGB8888 big-endian): by default the video memory
 *     behind the control FPGA's BAR0 (PCI 0x70000000), which ipc.ko fills
 *     by DMA from the DDR frame buffer at 0x0F800000 on write() to fb0;
 *     "-M mpc83xx,fb-source=ddr" shows the DDR frame buffer instead
 *   - DMA controller (4 channels, IMMR+0x8100, IPIC 71)
 *   - two I2C controllers (IMMR+0x3000/0x3100, IPIC 14/15) with the chips
 *     where the real HDX 7000 has them (see hdx_i2c_create): on 0x3100 the
 *     PCA9544 mux at 0x70 (channels -> i2c-2..5), the DS1672 RTC at 0x68,
 *     and the video chips in the mux channels, the monitor EDID behind the
 *     Drake's DDC routing
 *   - PCI1 host (indirect config at IMMR+0x8300) with the board's PCI
 *     functions as stand-ins: control FPGA (0123:0001) and a TI DaVinci DSP
 *     (104c:9065); BARs are pre-assigned at reset like U-Boot does
 *   - CompactFlash in True-IDE mode on the local bus (-drive if=ide), as
 *     wired on the MPC8349E-mITX derived boards: CS at 0xF0000000, register
 *     stride 2, control block at 0xF001000C, external IRQ7
 *
 * Firmware boot: with "-drive if=pflash,file=flash.img" and no -kernel, the
 * board starts like the real one: 8 MiB CFI flash at 0xFF800000 (the HDX
 * layout, U-Boot at 0xFFF00000), core out of reset at 0xFFF00100, IMMR at
 * its reset address 0xFF400000 until IMMRBAR moves it, reset configuration
 * words for 133 MHz CSB / 400 MHz core, and 16 KiB at 0xFD000000 for
 * U-Boot's init RAM (on silicon that is data cache locked as RAM).
 *
 * Direct boot: -kernel takes an ELF vmlinux, a uImage or a raw binary (loaded at 0).
 * The device tree is the one given with -dtb (patched with memory size,
 * clocks and bootargs, like U-Boot does), or a built-in minimal one modelled
 * on the MPC8315E-RDB.  r3 = DTB address, r4 = r5 = 0, MMU off.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "cpu.h"
#include "hw/ppc/ppc.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/char/serial-mm.h"
#include "hw/intc/fsl_ipic.h"
#include "hw/misc/unimp.h"
#include "hw/net/fsl_etsec/etsec.h"
#include "net/net.h"
#include "hw/ide/mmio.h"
#include "ui/console.h"
#include "hw/block/flash.h"
#include "system/block-backend.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pci_host.h"
#include "hw/pci-host/mpc83xx_pci.h"
#include "hw/pci/pci_bridge.h"
#include "hw/misc/pci-ram-stub.h"
#include "hw/ppc/hsi-9450.h"
#include "hw/dma/fsl_elo_dma.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/i2c_mux_pca954x.h"
#include "hw/display/edid.h"
#include "hw/misc/hdx-i2c-video.h"
#include "hw/misc/hdx-ipc.h"
#include "hw/misc/hdx-msg-unit.h"
#include "hw/misc/hdx-davinci.h"
#include "hw/misc/hdx-trimedia.h"
#include "hw/misc/hdx-dm642.h"
#include "hw/misc/hdx-fpga-uart.h"
#include "hw/ssi/mpc83xx_spi.h"
#include "hw/ssi/ssi.h"
#include "trace.h"
#include "system/blockdev.h"
#include "system/system.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/device_tree.h"
#include "elf.h"
#include <libfdt.h>

#define MPC83XX_IMMR_BASE_DEFAULT   0xE0000000ULL
#define MPC83XX_IMMR_BASE_RESET     0xFF400000ULL   /* IMMRBAR out of reset */

/* Firmware boot (HDX flash layout) */
#define FLASH_BASE          0xFF800000ULL
#define FLASH_SIZE          (8 * MiB)
#define FLASH_SECTOR_SIZE   (128 * KiB)
#define RESET_VECTOR        0xFFF00100ULL
/*
 * Before DDR is up, U-Boot runs its stack out of locked data cache, at an
 * address of its choosing: 0xFD000000 for the MPC8349E-mITX build we
 * compile, 0x40000000 for Polycom's own U-Boot (read off the HDX's flash).
 * Plain RAM at both stands in for the cache.
 */
#define INIT_RAM_BASE       0xFD000000ULL
#define INIT_RAM_POLYCOM    0x40000000ULL
#define INIT_RAM_SIZE       (16 * KiB)

/*
 * Reset configuration words, as measured on a real HDX (timebase 66.67 MHz):
 * 66.67 MHz CLKIN, SPMF 4 -> 266.67 MHz CSB, core PLL 0x23 -> 1.5x CSB =
 * 400 MHz, DDR = CSB; PCI host.
 */
#define RCWL_DEFAULT        0x04230000
#define RCWH_DEFAULT        0xAE60A002
#define SPMR_DEFAULT        0x04A30000      /* real HDX: CKID=1 (PCI 33 MHz) */
#define IMMR_CLK_SPMR       0x0A00
#define MPC83XX_IMMR_SIZE           (1 * MiB)

/* Offsets inside IMMR */
#define IMMR_SYSCONF        0x0000
#define IMMR_SYSCONF_SIZE   0x0200
#define IMMR_IPIC           0x0700
#define IMMR_RESET          0x0900
#define IMMR_RESET_SIZE     0x0100
#define IMMR_GPIO1          0x0C00
#define IMMR_GPIO_SIZE      0x0018
#define IMMR_DUART0         0x4500
#define IMMR_DUART1         0x4600
#define IMMR_TSEC1          0x24000
#define IMMR_TSEC2          0x25000

/* IPIC vectors */
#define IPIC_VEC_UART1      9
#define IPIC_VEC_UART2      10
#define IPIC_VEC_TSEC1_TX   32      /* then RX, ERR */
#define IPIC_VEC_TSEC2_TX   35
#define IPIC_VEC_IRQ7       23

#define IMMR_PCI1_CFG       0x8300
#define IMMR_DMA            0x8100
#define IMMR_SPI            0x7000
#define IPIC_VEC_SPI        16
#define IMMR_I2C0           0x3000
#define IMMR_I2C1           0x3100
#define IPIC_VEC_I2C0       14
#define IPIC_VEC_I2C1       15
#define IPIC_VEC_DMA        71
/*
 * The PCI interrupt of the board: external IRQ6 of the IPIC (vector 22).
 * The board's device tree maps the INTA of the PCI hierarchy to it
 * (interrupt-map = <0x8000 0x00 0x00 0x01 0x01 0x16 0x08>, vector 0x16 = 22)
 * [kerneltest/linux612/g3-fb.dts; dtb/g3.dtb, the tree the HDX ships].
 */
#define IPIC_VEC_IRQ6       22
/*
 * The message unit of the MPC83xx (IMMR + 0x8068): how a DSP tells the host
 * that it has data.  It is an IPIC "internal low" source (SIMSR_L bit 5), that
 * is, the vector 64 + 5 = 69, which is the vector the firmware's ipc.ko asks
 * for: irq_create_mapping(0, 0x45) [re/out/ipc.c:260-268].
 */
#define IMMR_MSG_UNIT       0x8068
#define IPIC_VEC_MSG_UNIT   69
#define IPIC_VEC_GPIO1      74      /* GPIO1 interrupt cascade */
#define IPIC_VEC_FPGA_UART  18      /* RS-232 UARTs of the FPGAs (external IRQ2) */

/* Window of the Brio FPGA's UARTs (the Brio FPGA is not on the PCI bus) */
#define HDX_FPGA_UART_BRIO_BASE 0xE1000000ULL
#define IPIC_VEC_FPGA       17      /* external IRQ1: the control FPGA */

/* PCI windows, 1:1 with PCI bus addresses (MPC8349E-mITX U-Boot layout) */
#define PCI_MEM_BASE        0x70000000ULL   /* non-prefetchable, 256M */
#define PCI_MEM_SIZE        0x10000000ULL
#define PCI_PMEM_BASE       0x80000000ULL   /* prefetchable, 1G */
#define PCI_PMEM_SIZE       0x40000000ULL
#define PCI_IOWIN_BASE         0xE2000000ULL   /* POBAR1: no PCILAW behind */
#define PCI_IOWIN_SIZE         0x01000000ULL

/*
 * PCI functions of the HDX and where its U-Boot leaves their BARs, taken
 * from /proc/bus/pci/devices and /proc/iomem of a real unit
 * (docs/hdx-fisico). The control FPGA is a pci-ram-stub stand-in: RAM
 * behind every BAR. The DSPs have a model of their own:
 *   00:10.0 1131:5406  Philips/NXP TriMedia
 *   00:11.0 12d8:8150  Pericom PCI-PCI bridge -> bus 1
 *   00:12.0 12d8:8150  Pericom PCI-PCI bridge -> bus 8
 *   00:13.0 0123:0001  control FPGA: BAR0 registers, BAR2 video memory
 *   01:00-03.0 104c:9065  4x TI C64x
 *   08:01-03.0 104c:b002  3x TI DaVinci-HD
 */
#define HDX_BAR_IO          (1u << 0)
#define HDX_BAR_PREF        (1u << 1)

typedef struct HdxPciBar {
    uint32_t addr;
    uint32_t size;
    uint32_t flags;
} HdxPciBar;

typedef struct HdxPciFn {
    uint8_t bus;                /* 0, or the bridge's secondary bus */
    uint8_t slot;
    uint16_t vendor, device;
    const char *type;           /* the model of the function, or NULL */
    int ipc_index;              /* the index in ipc_info[], or -1 */
    HdxPciBar bar[6];
} HdxPciFn;

#define P HDX_BAR_PREF
/*
 * The ipc_index is the position of the DSP in the ipc_info[] table of the
 * firmware's ipc.ko, which enumerates the DSPs by PCI device ID: first the
 * TriMedia (0x1131:0x5406), then the C64x (0x104c:0x9065) and finally the
 * DaVinci-HD (0x104c:0xb002)
 * [re/out/ipc.c:3038-3083].  It is the bit the DSP occupies in the message
 * unit's bitmap (bit 1 + ipc_index), the one the host reads at IMMR + 0x8068
 * to know which DSP has data [re/out/ipc.c:317-330].
 */
static const HdxPciFn hdx_pci_fns[] = {
    { 0, 0x10, 0x1131, 0x5406, TYPE_HDX_TRIMEDIA, 0,
      { { 0xb8000000, 64 * MiB, P },
        { 0x7ce00000, 2 * MiB } } },
    { 0, 0x13, 0x0123, 0x0001, NULL, -1,
      { { 0x7cb00000, 1 * MiB },
        { 0x7cc00000, 4 * KiB },
        { 0x70000000, 16 * MiB },
        { 0x71000000, 16 * MiB } } },
    /*
     * The four DM642s (the DSPs de video).  Their BAR2 is the I/O space of
     * 16 bytes with the HSR, the HDCR and the DSPP.
     *
     * The real unit leaves the BAR2 at the I/O ports 0xfffff0, 0xffffe0,
     * 0xffffd0 and 0xffeff0, but QEMU's pci_bridge can only forward the
     * first 64 KiB of the I/O space (the bit of "32 bits" of the register
     * of the window is not writable), so the model puts them in the first
     * 64 KiB, in the same relative place.  The driver does not care: it
     * takes the address from the configuration space.
     */
    { 1, 0, 0x104c, 0x9065, TYPE_HDX_DM642, 1,
      { { 0xbfc00000, 4 * MiB, P }, { 0x7f800000, 8 * MiB },
        { 0xfff0, 16, HDX_BAR_IO } } },
    { 1, 1, 0x104c, 0x9065, TYPE_HDX_DM642, 2,
      { { 0xbf800000, 4 * MiB, P }, { 0x7f000000, 8 * MiB },
        { 0xffe0, 16, HDX_BAR_IO } } },
    { 1, 2, 0x104c, 0x9065, TYPE_HDX_DM642, 3,
      { { 0xbf400000, 4 * MiB, P }, { 0x7e800000, 8 * MiB },
        { 0xffd0, 16, HDX_BAR_IO } } },
    { 1, 3, 0x104c, 0x9065, TYPE_HDX_DM642, 4,
      { { 0xbf000000, 4 * MiB, P }, { 0x7e000000, 8 * MiB },
        { 0xeff0, 16, HDX_BAR_IO } } },
    { 8, 1, 0x104c, 0xb002, TYPE_HDX_DAVINCI, 5,
      { { 0x73c00000, 32 * KiB }, { 0x73c08000, 32 * KiB },
        { 0x73800000, 4 * MiB },
        { 0xb0000000, 128 * KiB, P },
        { 0x80000000, 256 * MiB, P } } },
    { 8, 2, 0x104c, 0xb002, TYPE_HDX_DAVINCI, 6,
      { { 0x73c10000, 32 * KiB }, { 0x73c18000, 32 * KiB },
        { 0x73400000, 4 * MiB },
        { 0xb0020000, 128 * KiB, P },
        { 0x90000000, 256 * MiB, P } } },
    { 8, 3, 0x104c, 0xb002, TYPE_HDX_DAVINCI, 7,
      { { 0x73c20000, 32 * KiB }, { 0x73c28000, 32 * KiB },
        { 0x73000000, 4 * MiB },
        { 0xb0040000, 128 * KiB, P },
        { 0xa0000000, 256 * MiB, P } } },
};
#undef P

/* The two PCI-PCI bridges and their windows (from the real unit's dmesg) */
typedef struct HdxPciBridge {
    uint8_t slot, secondary;
    uint32_t io_base, io_limit, mem_base, mem_limit, pref_base, pref_limit;
} HdxPciBridge;

static const HdxPciBridge hdx_pci_bridges[] = {
    { 0x11, 1, 0xffe000, 0xffffff, 0x7e000000, 0x7fffffff,
      0xbf000000, 0xbfffffff },
    { 0x12, 8, 0xffc000, 0xffdfff, 0x73000000, 0x75ffffff,
      0x80000000, 0xb3ffffff },
};

#define HDX_FPGA_FN         1       /* index in hdx_pci_fns */
#define HDX_FPGA_VIDEO_BAR  2       /* "ControlFPGA_BAR2" in ipc.ko */
#define HDX_FPGA_HSI_BAR    1       /* comm regs de los escaladores 9450 */
#define HDX_FPGA_OSD_SIZE   (16 * MiB)  /* cada plano OSD (BAR2 / BAR3) */
#define HDX_FPGA_OSD_WIN    (8 * MiB)   /* la ventana paginada del BAR */

#define HDX_TSEC1_PHY_ADDR  1
#define HDX_PHY_ID          0x00221430      /* Micrel, read off a real unit */

#define LBC_CF_BASE         0xF0000000ULL
#define LBC_CF_CTL          0xF001000CULL

/* Clocks (real HDX): 266 MHz CSB, 400 MHz core; timebase = CSB/4 */
#define CSB_FREQ_HZ         266666666
#define CORE_FREQ_HZ        400000000
#define TB_FREQ_HZ          (CSB_FREQ_HZ / 4)

/*
 * Frame buffer in DDR (ipc.ko: ioremap(0x0F800000, 8M), 1920x1080x32): the
 * CPU draws here (mmap of /dev/fb0) and write() on fb0 DMAs it, row by row,
 * to the video memory at PCI 0x70000000 (control FPGA BAR0), which is what
 * the monitor shows.
 */
#define FB_BASE             0x0F800000ULL
#define FB_WIDTH            1920
#define FB_HEIGHT           1080

/* Linux' early mapping on 83xx is only guaranteed to cover the first 16M */
#define BOOTMAP_SIZE        (16 * MiB)

/*
 * Las tres salidas de video del HDX (MON1, MON2, MON3) y su bus de tarjeta
 * (el del crossbar Drake + la ROM EDID).  El driver del kernel
 * (linux/drivers/gpu/drm/tiny/ofdrm.c) usa los mismos numeros:
 * ddc_bus1=0 (i2c-0), ddc_bus2=2 (i2c-2), ddc_bus3=5 (i2c-5).
 */
#define HDX_NUM_OUTPUTS      3
#define HDX_OUT_MON1         0
#define HDX_OUT_MON2         1
#define HDX_OUT_MON3         2

/* La rotacion de cada salida, en grados antihorarios (0/90/180/270). */
static uint32_t hdx_output_rotation[HDX_NUM_OUTPUTS] = { 0, 0, 0 };

/*
 * Que salida es la "principal" (la primera consola, la que sale por el
 * screendump del QMP y la primera del VNC).  Sirve para ver por separado
 * cada una de las tres salidas.
 */
static unsigned int hdx_primary_output;

/*
 * El monitor enchufado en cada salida (docs/hdx-fisico/catalogo/
 * 19-deteccion-monitor.md).  Un monitor es lo que hay del otro lado del
 * cable: su ROM EDID (la DDC, que el Drake encamina al canal 3 del mux) y
 * la pantalla.  Desenchufado:
 *   - nadie contesta en 0x50 detras del Drake (NACK, como en el equipo real
 *     sin monitor; es lo unico que el HDX tiene para saber si hay monitor:
 *     las tomas DVI-I no llevan el HPD -pin 16- a ningun registro ni
 *     interrupcion que el software lea, ver el capitulo 19);
 *   - la ventana de esa salida (VNC/SDL/screendump) queda negra: no hay
 *     monitor que muestre nada.
 * La RCA (MON3) no tiene DDC: solo cambia la pantalla.
 *
 * Se elige al arrancar (-M mpc83xx,mon1=off,mon2-edid=1280x1024-analog) y
 * se cambia en caliente con qom-set sobre /machine (tools/hdx-monitor.py).
 */
#define HDX_EDID_MAX         256

typedef struct HdxMonitor {
    bool connected;
    char *edid_spec;            /* lo pedido (NULL = el monitor de fabrica) */
    uint8_t edid[HDX_EDID_MAX]; /* el contenido de la ROM EDID */
    unsigned edid_len;          /* 128 o 256 (0 = sin DDC: la RCA) */
} HdxMonitor;

static HdxMonitor hdx_monitor[HDX_NUM_OUTPUTS] = {
    [HDX_OUT_MON1] = { .connected = true },
    [HDX_OUT_MON2] = { .connected = true },
    [HDX_OUT_MON3] = { .connected = true },
};

/* Registros de comm del HSI (los mismos que en hsi-9450.c) */
#define HDX_HSI_BAR_SIZE       4096
#define HDX_HSI_CHAN_STRIDE    0x100
#define HDX_HSI_MASTER_CA      0xb4
#define HDX_HSI_MASTER_TOP     0xfc
#define HDX_HSI_READY          0x01000000

/* Opcodes del 9450 */
#define HDX_HSI_OP_SET_FB      0x104
#define HDX_HSI_OP_SET_MODE    0x406
#define HDX_HSI_OP_SET_PARAM   0x11d    /* [sub, ...] (doc 23 §12.3) */

/* Los sub-comandos del 0x11d que componen la salida (vhad.ko) */
#define HDX_9450_WIN_A_ONOFF   0x01     /* [1, on]: ventana de video A */
#define HDX_9450_WIN_A_SIZE    0x03     /* [3, w, h, x, y] */
#define HDX_9450_OSD_ONOFF     0x14     /* [0x14, on] */
#define HDX_9450_OSD_Z         0x15     /* [0x15, z] */
#define HDX_9450_WIN_B_ONOFF   0x29     /* [0x29, on]: ventana B (PiP) */
#define HDX_9450_WIN_B_SIZE    0x2b     /* [0x2b, w, h, x, y] */
#define HDX_9450_VIDEO_Z       0x38     /* [0x38, z] */

/* Numero maximo de palabras de un paquete HSI */
#define HDX_HSI_MAX_PAYLOAD    16

/* La geometria de una fuente (un escalador) */
/* Una ventana de video del 9450 (entrada A = puerto 0, B = puerto 1) */
typedef struct HdxVideoWin {
    bool on;
    bool sized;                 /* el driver mando su tamaño/posicion */
    uint16_t w, h, x, y;
} HdxVideoWin;

typedef struct HdxHsiGeom {
    uint16_t mode_code;         /* el codigo de modo (SetMode) */
    uint16_t fb_width;          /* el ancho activo (SetFrameBuffer) */
    uint16_t fb_height;         /* el alto del frame buffer */
    uint16_t h_off, v_off;      /* la zona del OSD que se escanea */
    unsigned width;             /* la resolucion del modo */
    unsigned height;
    bool valid;                 /* ya se programo un modo */
    HdxVideoWin win[2];         /* las ventanas de video A y B */
    bool osd_off;               /* 0x11d [0x14, 0] */
    bool z_set;                 /* el driver fijo el orden de capas */
    uint16_t osd_z, video_z;
} HdxHsiGeom;

typedef struct HdxHsiShadow {
    struct Mpc83xxState *s;
    MemoryRegion *hsi;          /* el device del 9450 */
    MemoryRegion iomem;
    uint32_t regs[HDX_HSI_BAR_SIZE / 4];  /* copia de los registros */
    HdxHsiGeom ch[2];
} HdxHsiShadow;

typedef struct Mpc83xxBootInfo {
    hwaddr entry;
    hwaddr dtb_addr;
    hwaddr stack;
} Mpc83xxBootInfo;

typedef struct Mpc83xxState {
    MemoryRegion immr;
    MemoryRegion sysconf;
    MemoryRegion reset;
    hwaddr immr_base;
    uint32_t sysconf_regs[IMMR_SYSCONF_SIZE / 4];
    uint32_t reset_regs[IMMR_RESET_SIZE / 4];
    eTSEC *tsec[2];
    bool firmware;              /* boot from flash (U-Boot) */
    I2CBus *i2c1;               /* where the PCA9544 mux sits */
    Mpc83xxSpiState *spi;
    uint32_t *immr_regs;        /* backing store for unmodelled IMMR regs */
    MemoryRegion immr_regs_mr;
    MemoryRegion init_ram;
    MemoryRegion init_ram_polycom;
    MemoryRegion gpio1;
    MemoryRegion fpga_cfg;
    MemoryRegion fpga_ir;         /* BAR0 + 0x200C: infrared receiver */
    uint32_t fpga_cfg_regs[2];
    uint32_t fpga_ir_reg;         /* last key the FPGA received */
    bool fpga_ir_pending;         /* an interrupt is waiting to be served */
    qemu_irq fpga_ir_irq;         /* the FPGA's interrupt (IPIC vector 17) */
    uint32_t gpio1_regs[IMMR_GPIO_SIZE / 4];
    uint32_t gpio1_last_pins;     /* last level seen on the input pins */
    qemu_irq gpio1_irq;           /* GPIO1 interrupt cascade (IPIC 74) */
    qemu_irq micro_cs;          /* GPIO1[23]: front panel micro chip select */
    bool restore_button;        /* front restore button held down */
    bool service_console;       /* console strap pulled low */
    uint32_t ir_key;            /* key code of the remote to inject */
    bool ir_repeat;             /* the injected key is a repeat */
    PCIDevice *pci_fn[ARRAY_SIZE(hdx_pci_fns)];
    PCIDevice *pci_bridge[ARRAY_SIZE(hdx_pci_bridges)];
    Hsi9450State *hsi_9450;   /* transporte HSI de los escaladores 9450 */
    struct HdxHsiShadow hsi_shadow; /* la geometria que se programa en el 9450 */
    /*
     * Dos salidas de video, como la placa real: la FPGA de control tiene dos
     * framebuffers, BAR3 0x71000000 (salida 1: donde dibuja el dispmon de
     * U-Boot) y BAR2 0x70000000 (salida 2: adonde va ipc.ko con
     * frame_buffer_base_offset=0 en CHURCHILL). Cada una es una consola de QEMU.
     */
    struct HdxOutput {
        struct Mpc83xxState *s;
        QemuConsole *con;
        uint8_t *fb_ptr;
        bool surface_set;
        unsigned index;            /* que salida es (MON1/MON2/MON3) */
        unsigned src;              /* que fuente la alimenta (0=MAIN, 1=SEC) */
        /*
         * Rotacion de la salida (0/90/180/270 grados antihorarios).  El HDX
         * no tiene hardware de rotacion: la orientacion la declara el
         * monitor en su EDID (display descriptor) y el emulador la aplica al
         * componer la superficie de la consola.
         */
        uint32_t rotation;
        uint8_t *rot_buf;        /* buffer de la superficie (escalada) */
        unsigned mode_w, mode_h; /* geometria del modo programado */
        unsigned fb_w, fb_h;     /* area activa del OSD que escanea el 9450 */
        unsigned surf_w, surf_h; /* geometria de la superficie */
    } out[HDX_NUM_OUTPUTS];
    /*
     * Los chips de video que deciden si una salida da imagen (los consulta
     * la composicion de cada consola, ver hdx_output_picture()).
     */
    HdxI2cVideo *drake;           /* crossbar de los monitores (canal 3) */
    HdxI2cVideo *gipper;          /* crossbar de las fuentes (canal 1) */
    HdxDavinciState *hdam_dsp;    /* el DM6467 cableado a la HDAM */
    HdxDm642State *vdsp[4];       /* los DM642: entradas DSP0..3 del Gipper */
    HdxI2cVideo *ch7303[2];       /* transmisor de MON1 / MON2 (canal 2) */
    HdxI2cVideo *ths7303[2];      /* amplificador RGB de MON1 / MON2 */
    uint8_t *src_ptr[2];          /* el plano OSD de cada fuente (MAIN/SEC) */
    MemoryRegion fpga_osd_ctrl;   /* BAR0 + 0xa008: OSD0ctrl / OSD1ctrl */
    MemoryRegion osd_mem[2];      /* la memoria OSD de cada plano */
    MemoryRegion osd_win[2];      /* BAR2/BAR3 [0, 8M): la pagina elegida */
    MemoryRegion osd_hi[2];       /* BAR2/BAR3 [8M, 16M): lineal */
    bool osd_paged;
    uint32_t osd_ctrl[2];
    bool ddr_fb_reserved;       /* RAM at FB_BASE kept out of Linux */
    bool fb_source_ddr;         /* display DDR fb instead of video memory */
    /* System watchdog (IMMR+0x200): resets the board if not serviced */
    MemoryRegion wdt;
    QEMUTimer *wdt_timer;
    uint32_t wdt_swcrr;         /* SWCRR latch */
    bool wdt_locked;            /* SWCRR is write-once after reset */
    uint16_t wdt_svc;           /* last SWSRR write (service sequence) */
    /* Real Time Clock module (IMMR+0x300): Polycom's 1 kHz system time base */
    MemoryRegion rtc;
    uint32_t rtc_cnr, rtc_ldr, rtc_psr, rtc_evr, rtc_alr;
    uint32_t rtc_base;          /* RTCTR at rtc_t0 */
    int64_t rtc_t0;             /* QEMU_CLOCK_VIRTUAL ns of the last reload */
} Mpc83xxState;

/* System Watchdog Control Register (SWCRR) bits */
#define SWCRR_SWEN  0x00000004  /* watchdog enable */
#define SWCRR_SWRI  0x00000002  /* 1 = reset on timeout, 0 = interrupt */
#define SWCRR_SWPR  0x00000001  /* 1 = prescale the counter by 2^16 */
typedef struct HdxOutput HdxOutput;

static Mpc83xxState mpc83xx;

/*
 * The family of the camera that is behind the camera ports of the FPGAs:
 * "none" (nobody), "jvc" (the MPTZ-6, MPTZ-8 and MPTZ-9, which speak
 * JCCP+), "plcm" (the PLCM JCCP+), "rabbiteye" or "sony" (the VISCA
 * cameras of Sony).  It is set with the property of the machine.
 */
static char *mpc83xx_camera_family;
static bool mpc83xx_camera_bad_length;

/* ---------------------------------------------------------------------- */
/* System configuration block (IMMR + 0x000)                              */

#define SYSCONF_IMMRBAR     0x000
#define SYSCONF_SPRIDR      0x108
#define SYSCONF_SPCR        0x110

/*
 * MPC8343E rev 3.0, as read off a real HDX 7000 (SPRIDR 0x80360300, PVR
 * 0x80830031): e300c1 core. Real
 * parts report PVR 0x8083xxxx (Linux masks the top bit, U-Boot checks it).
 */
#define MPC8349E_PVR        0x80830031
#define MPC8343E_SPRIDR     0x80360300

static uint64_t sysconf_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;

    switch (addr) {
    case SYSCONF_IMMRBAR:
        return s->immr_base;
    case SYSCONF_SPRIDR:
        return MPC8343E_SPRIDR;
    default:
        return s->sysconf_regs[addr / 4];
    }
}

static void sysconf_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    Mpc83xxState *s = opaque;

    switch (addr) {
    case SYSCONF_IMMRBAR:
        /* relocate the whole IMMR block (U-Boot does this first thing) */
        val &= 0xFFF00000;
        if (val != s->immr_base) {
            s->immr_base = val;
            memory_region_set_address(&s->immr, val);
        }
        break;
    case SYSCONF_SPRIDR:
        break;      /* read-only */
    default:
        s->sysconf_regs[addr / 4] = val;
        break;
    }
}

static const MemoryRegionOps sysconf_ops = {
    .read = sysconf_read,
    .write = sysconf_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ---------------------------------------------------------------------- */
/* GPIO1 (IMMR + 0xC00): the HDX's buttons and straps                     */

#define GPIO_GPDIR          0x00
#define GPIO_GPODR          0x04
#define GPIO_GPDAT          0x08
#define GPIO_GPIER          0x0c    /* pending interrupts (write 1 to clear) */
#define GPIO_GPIMR          0x10    /* interrupt mask */
#define GPIO_GPICR          0x14    /* edge control: 1 = only falling edges */

/*
 * Levels of GPIO1's input pins on a real HDX 7000 (GPDAT read under Linux,
 * nothing pressed). Polycom's U-Boot reads two of them at power-on:
 *   GPIO1[6]  restore button, active low: 0 = run factory_restore_cmd
 *   GPIO1[11] console strap: 1 = consolenable=0 (production)
 */
#define HDX_GPIO1_PINS          0xFFF5CFF4
#define HDX_GPIO1_RESTORE_BTN   (0x80000000u >> 6)
#define HDX_GPIO1_CONSOLE       (0x80000000u >> 11)
#define HDX_GPIO1_PGA_CS        (0x80000000u >> 21)     /* spi1.0 */
#define HDX_GPIO1_MICRO_CS      (0x80000000u >> 23)     /* spi1.1 */

/* Level of the input pins right now (the board's straps and buttons) */
static uint32_t gpio1_pins(Mpc83xxState *s)
{
    uint32_t pins = HDX_GPIO1_PINS;

    if (s->restore_button) {
        pins &= ~HDX_GPIO1_RESTORE_BTN;
    }
    if (s->service_console) {
        pins &= ~HDX_GPIO1_CONSOLE;
    }
    return pins;
}

/*
 * The GPIO interrupt controller: every input pin that changes level
 * raises the cascade interrupt (IPIC vector 74), which the guest's
 * gpio-mpc8xxx driver splits per pin.  The pending bits live in GPIER
 * (write 1 to clear) and the mask in GPIMR, as in the 85xx layout the
 * upstream driver expects.
 */
static void gpio1_update_irq(Mpc83xxState *s)
{
    uint32_t pins = gpio1_pins(s);
    uint32_t changed = pins ^ s->gpio1_last_pins;
    uint32_t dir = s->gpio1_regs[GPIO_GPDIR / 4];
    uint32_t ier = s->gpio1_regs[GPIO_GPIER / 4];
    uint32_t icr = s->gpio1_regs[GPIO_GPICR / 4];
    int i;

    for (i = 0; i < 32; i++) {
        uint32_t mask = 0x80000000u >> i;
        bool falling;

        if (!(changed & mask) || (dir & mask)) {
            continue;               /* not an input, or did not change */
        }
        falling = !(pins & mask);
        /* GPIER bit set: only falling edges; clear: both edges */
        if ((icr & mask) && !falling) {
            continue;
        }
        ier |= mask;
    }

    s->gpio1_regs[GPIO_GPIER / 4] = ier;
    s->gpio1_last_pins = pins;

    if (s->gpio1_irq) {
        qemu_set_irq(s->gpio1_irq,
                     !!(ier & s->gpio1_regs[GPIO_GPIMR / 4]));
    }
}

static uint64_t gpio1_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;
    uint32_t pins, dir;

    if (addr != GPIO_GPDAT) {
        return s->gpio1_regs[addr / 4];
    }
    pins = gpio1_pins(s);
    s->gpio1_last_pins = pins;
    /* outputs read back what was driven, inputs the pin level */
    dir = s->gpio1_regs[GPIO_GPDIR / 4];
    return (s->gpio1_regs[GPIO_GPDAT / 4] & dir) | (pins & ~dir);
}

static void gpio1_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    Mpc83xxState *s = opaque;
    uint32_t out;

    if (addr == GPIO_GPIER) {
        /* write 1 to clear the pending interrupts */
        s->gpio1_regs[GPIO_GPIER / 4] &= ~val;
    } else {
        s->gpio1_regs[addr / 4] = val;
    }
    /* chip selects driven by the board's SPI cs_control (active low) */
    out = s->gpio1_regs[GPIO_GPDAT / 4] | ~s->gpio1_regs[GPIO_GPDIR / 4];
    if (s->micro_cs) {
        qemu_set_irq(s->micro_cs, !!(out & HDX_GPIO1_MICRO_CS));
    }
    gpio1_update_irq(s);
}

static const MemoryRegionOps gpio1_ops = {
    .read = gpio1_read,
    .write = gpio1_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ---------------------------------------------------------------------- */
/* Reset module (IMMR + 0x900)                                            */

#define RESET_RPR           0x18
#define RESET_RCR           0x1c
#define RESET_RPR_MAGIC     0x52535445      /* "RSTE" */
#define RESET_RCR_SWHR      0x2
#define RESET_RCR_SWSR      0x1

static uint64_t reset_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;

    return s->reset_regs[addr / 4];
}

static void reset_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    Mpc83xxState *s = opaque;

    s->reset_regs[addr / 4] = val;
    if (addr == RESET_RCR && (val & (RESET_RCR_SWHR | RESET_RCR_SWSR)) &&
        s->reset_regs[RESET_RPR / 4] == RESET_RPR_MAGIC) {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

static const MemoryRegionOps reset_ops = {
    .read = reset_read,
    .write = reset_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ---------------------------------------------------------------------- */
/*
 * System watchdog (IMMR+0x200), as the MPC834x has it. The firmware enables
 * it (SWCRR, write-once after reset) and must then service it (the 0x556c/
 * 0xaa39 sequence to SWSRR) before the counter expires, or the board resets.
 * The 2.6.33 kernel's mpc8xxx_wdt driver keeps it alive; a kernel that does
 * not service it in time is reset-looped here exactly as on the real unit.
 * Timeout = prescaler(2^16 if SWPR) * SWTC / CSB.  SWCRR regs:
 *   +0x04 SWCRR, +0x08 SWCNR, +0x0e SWSRR (16-bit).
 */
static void mpc83xx_wdt_arm(Mpc83xxState *s)
{
    uint32_t swtc = s->wdt_swcrr >> 16;
    uint64_t presc = (s->wdt_swcrr & SWCRR_SWPR) ? 0x10000 : 1;
    uint64_t ns;

    if (swtc == 0) {
        swtc = 0x10000;         /* SWTC = 0 counts the full range */
    }
    ns = presc * (uint64_t)swtc * 1000000000ULL / CSB_FREQ_HZ;
    timer_mod(s->wdt_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    qemu_log_mask(CPU_LOG_RESET,
                  "mpc83xx: watchdog (re)armed at t=%" PRId64 " ms, "
                  "fires in %" PRIu64 " ms\n",
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1000000,
                  ns / 1000000);
}

static void mpc83xx_wdt_expired(void *opaque)
{
    Mpc83xxState *s = opaque;

    if (s->wdt_swcrr & SWCRR_SWRI) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "mpc83xx: watchdog expired, resetting board\n");
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

static uint64_t wdt_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;

    switch (addr) {
    case 0x04:                  /* SWCRR */
        return s->wdt_swcrr;
    case 0x08:                  /* SWCNR: current count (not modelled) */
        return s->wdt_swcrr >> 16;
    default:
        return 0;
    }
}

static void wdt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    Mpc83xxState *s = opaque;

    switch (addr) {
    case 0x04:                  /* SWCRR: writable only once after reset */
        if (!s->wdt_locked) {
            s->wdt_locked = true;
            s->wdt_swcrr = val;
            if (val & SWCRR_SWEN) {
                mpc83xx_wdt_arm(s);
            }
        }
        break;
    case 0x0e:                  /* SWSRR: 0x556c then 0xaa39 services the WDT */
        if (s->wdt_svc == 0x556c && (val & 0xffff) == 0xaa39 &&
            (s->wdt_swcrr & SWCRR_SWEN)) {
            mpc83xx_wdt_arm(s);
        }
        s->wdt_svc = val & 0xffff;
        break;
    }
}

static const MemoryRegionOps wdt_ops = {
    .read = wdt_read,
    .write = wdt_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
};

/* ---------------------------------------------------------------------- */
/* Real Time Clock module (IMMR+0x300)                                     */

/*
 * avc programs it as the 1 kHz system clock: RTPSR = 0x411AA (266 666),
 * RTLDR = 0, RTCNR = 0x80 (CLEN), and RealTimeMilliSeconds() reads RTCTR
 * (docs/hdx-fisico/diseno-drivers/31-reloj-comun-sincronizacion.md §1.1).
 * The counter ticks at CSB / (RTPSR + 1) while CLEN is set; whether the
 * divider is PSR or PSR + 1 is not confirmed (±2.5 ppm at 1 kHz).  It runs
 * on QEMU_CLOCK_VIRTUAL, the same clock as the timebase, so TB:RTC is exact.
 */
#define RTC_CNR     0x00
#define RTC_LDR     0x04
#define RTC_PSR     0x08
#define RTC_CTR     0x0c
#define RTC_EVR     0x10
#define RTC_ALR     0x14
#define RTCNR_CLEN  0x80

static uint32_t mpc83xx_rtc_ctr(Mpc83xxState *s)
{
    int64_t dt;

    if (!(s->rtc_cnr & RTCNR_CLEN)) {
        return s->rtc_base;
    }
    dt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->rtc_t0;
    /* CSB cycles first: muldiv64() takes 32-bit factors */
    return s->rtc_base + (uint32_t)(muldiv64(dt, CSB_FREQ_HZ,
                                             NANOSECONDS_PER_SECOND) /
                                    ((uint64_t)s->rtc_psr + 1));
}

/* Restart the count from 'ctr' with the current settings */
static void mpc83xx_rtc_reload(Mpc83xxState *s, uint32_t ctr)
{
    s->rtc_base = ctr;
    s->rtc_t0 = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static uint64_t rtc_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;

    switch (addr) {
    case RTC_CNR: return s->rtc_cnr;
    case RTC_LDR: return s->rtc_ldr;
    case RTC_PSR: return s->rtc_psr;
    case RTC_CTR: return mpc83xx_rtc_ctr(s);
    case RTC_EVR: return s->rtc_evr;
    case RTC_ALR: return s->rtc_alr;
    }
    return 0;
}

static void rtc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    Mpc83xxState *s = opaque;
    uint32_t now = mpc83xx_rtc_ctr(s);

    switch (addr) {
    case RTC_CNR:
        s->rtc_cnr = val;
        mpc83xx_rtc_reload(s, now);
        break;
    case RTC_LDR:               /* loading RTLDR also loads the counter */
        s->rtc_ldr = val;
        mpc83xx_rtc_reload(s, val);
        break;
    case RTC_PSR:
        s->rtc_psr = val;
        mpc83xx_rtc_reload(s, now);
        break;
    case RTC_EVR:               /* write 1 to clear */
        s->rtc_evr &= ~val;
        break;
    case RTC_ALR:
        s->rtc_alr = val;
        break;
    }
}

static const MemoryRegionOps rtc_ops = {
    .read = rtc_read,
    .write = rtc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ---------------------------------------------------------------------- */
/* An address with no local access window                                  */

/*
 * The core's access to an address that no LAW decodes ends with a
 * Transfer Error Acknowledge: a machine check (SRR1 bit 13, "Transfer error
 * ack signal" in Linux), see ppc_cpu_do_transaction_failed().  The PCI I/O
 * window of the HDX is one of these: Polycom's U-Boot opens an outbound
 * window for it (POBAR1 = 0xE2000000, 1 MiB) but no PCILAW, so not a single
 * I/O port of the bus can be reached [measured on a real HDX 7000,
 * 2026-10-22: PCILAWBAR0/1 = 0x80000000/0x70000000 only;
 * docs/hdx-fisico/diseno-drivers/34-dm642-dvi2.md].  Booting the DM642
 * through their I/O BAR hung the real unit; this region makes the
 * emulator do the same instead of quietly working.
 */
static MemTxResult no_law_read_tx(void *opaque, hwaddr addr, uint64_t *data,
                                  unsigned size, MemTxAttrs attrs)
{
    qemu_log_mask(LOG_GUEST_ERROR,
                  "mpc83xx: read of 0x%" HWADDR_PRIx " (+%s): no LAW, TEA\n",
                  addr, (const char *)opaque);
    *data = 0;
    return MEMTX_ERROR;
}

static MemTxResult no_law_write_tx(void *opaque, hwaddr addr, uint64_t data,
                                   unsigned size, MemTxAttrs attrs)
{
    qemu_log_mask(LOG_GUEST_ERROR,
                  "mpc83xx: write of 0x%" HWADDR_PRIx " (+%s): no LAW, TEA\n",
                  addr, (const char *)opaque);
    return MEMTX_ERROR;
}

static const MemoryRegionOps no_law_ops = {
    .read_with_attrs = no_law_read_tx,
    .write_with_attrs = no_law_write_tx,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

/* ---------------------------------------------------------------------- */
/* IMMR registers nobody models: read back what was written, and log it    */

static uint64_t immr_regs_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;
    uint32_t word = s->immr_regs[addr / 4];
    uint64_t val;

    switch (size) {
    case 4:  val = word; break;
    case 2:  val = (word >> (16 - 8 * (addr & 2))) & 0xffff; break;
    default: val = (word >> (24 - 8 * (addr & 3))) & 0xff; break;
    }
    qemu_log_mask(LOG_UNIMP, "immr: unimplemented device read  (size %u, "
                  "offset 0x%05" HWADDR_PRIx ") = 0x%" PRIx64 "\n",
                  size, addr, val);
    return val;
}

static void immr_regs_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    Mpc83xxState *s = opaque;
    uint32_t *word = &s->immr_regs[addr / 4];
    int shift;

    qemu_log_mask(LOG_UNIMP, "immr: unimplemented device write (size %u, "
                  "offset 0x%05" HWADDR_PRIx ", value 0x%" PRIx64 ")\n",
                  size, addr, val);
    switch (size) {
    case 4:
        *word = val;
        break;
    case 2:
        shift = 16 - 8 * (addr & 2);
        *word = (*word & ~(0xffffu << shift)) | ((val & 0xffff) << shift);
        break;
    default:
        shift = 24 - 8 * (addr & 3);
        *word = (*word & ~(0xffu << shift)) | ((val & 0xff) << shift);
        break;
    }
}

static const MemoryRegionOps immr_regs_ops = {
    .read = immr_regs_read,
    .write = immr_regs_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---------------------------------------------------------------------- */
/* La geometria del modo que el driver programa en los escaladores 9450    */
/* ---------------------------------------------------------------------- */

/*
 * El escalador Gennum 9450 (qemu/hw/ppc/hsi-9450.c) genera el timing de
 * la salida: el driver le manda un SetFrameBuffer (el ancho activo y el
 * alto del frame buffer) y un SetMode (el codigo de modo) por HSI, y el
 * 9450 escala el plano OSD a ese timing.
 *
 * El device del 9450 guarda el codigo de modo y el alto del frame buffer,
 * pero ese fichero no se toca en este cambio, asi que la geometria se
 * saca de los mismos paquetes HSI que el driver escribe en el BAR1 de la
 * FPGA de control: una sombra por encima del 9450 que los copia y los
 * descodifica (SetFrameBuffer/SetMode).  Asi la superficie de cada salida
 * sale con la geometria del modo REALMENTE programado, y no con una
 * constante.
 */

/*
 * La tabla modo -> resolucion es la del driver (ofdrm_9450_mode_code):
 * el codigo que el driver manda en el SetMode.
 */
static const struct {
    uint16_t code;
    uint16_t w;
    uint16_t h;
} hdx_9450_modes[] = {
    { 0x28,  640,  480 }, { 0x08,  720,  480 }, { 0x2d,  800,  600 },
    { 0x31, 1024,  768 }, { 0x0b, 1280,  720 }, { 0x38, 1280,  960 },
    { 0x3a, 1280, 1024 }, { 0x43, 1680, 1050 }, { 0x46, 1600, 1200 },
    { 0x19, 1920, 1080 },
};

/* Las palabras del HSI son de 16 bits, byte-swapped dentro del registro */
static uint16_t hdx_hsi_get_word(uint32_t v)
{
    return (v >> 24) | ((v >> 8) & 0xff00);
}

static void hdx_hsi_shadow_update_geom(HdxHsiShadow *sh, unsigned ch)
{
    HdxHsiGeom *g = &sh->ch[ch];
    unsigned i;

    g->valid = false;
    for (i = 0; i < ARRAY_SIZE(hdx_9450_modes); i++) {
        if (hdx_9450_modes[i].code == g->mode_code) {
            g->width = hdx_9450_modes[i].w;
            g->height = hdx_9450_modes[i].h;
            g->valid = true;
            return;
        }
    }
    /* Codigo desconocido: se usa el frame buffer que declaro el driver. */
    if (g->fb_width) {
        g->width = g->fb_width;
        g->height = g->fb_height ? g->fb_height : FB_HEIGHT;
        g->valid = true;
    }
}

/*
 * Los 0x11d con los que vhad.ko (y ofdrm con la ruta "video") arman la
 * salida del 9450: las dos ventanas de video, el OSD y el orden de capas
 * (doc 23 §12.3; medido en el HDX real, doc 26 §2-3).  Un 0x11d sin
 * argumentos es el HSI_Init_HL de la deteccion.
 */
static void hdx_hsi_shadow_param(HdxHsiGeom *g, const uint16_t *a,
                                 unsigned len)
{
    HdxVideoWin *w;

    if (len < 2) {
        return;
    }
    switch (a[0]) {
    case HDX_9450_WIN_A_ONOFF:
    case HDX_9450_WIN_B_ONOFF:
        g->win[a[0] == HDX_9450_WIN_B_ONOFF].on = a[1] != 0;
        break;
    case HDX_9450_WIN_A_SIZE:
    case HDX_9450_WIN_B_SIZE:
        if (len >= 5) {
            w = &g->win[a[0] == HDX_9450_WIN_B_SIZE];
            w->w = a[1];
            w->h = a[2];
            w->x = a[3];
            w->y = a[4];
            w->sized = true;
        }
        break;
    case HDX_9450_OSD_ONOFF:
        g->osd_off = a[1] == 0;
        break;
    case HDX_9450_OSD_Z:
        g->osd_z = a[1];
        g->z_set = true;
        break;
    case HDX_9450_VIDEO_Z:
        g->video_z = a[1];
        g->z_set = true;
        break;
    default:
        break;
    }
}

/* El driver dispara el paquete escribiendo el bit READY en MasterCA */
static void hdx_hsi_shadow_exec(HdxHsiShadow *sh, unsigned ch)
{
    hwaddr base = ch * HDX_HSI_CHAN_STRIDE;
    uint16_t hw[HDX_HSI_MAX_PAYLOAD + 2] = { 0 };
    uint16_t op;
    unsigned len, i;

    hw[0] = hdx_hsi_get_word(sh->regs[(base + HDX_HSI_MASTER_TOP) / 4]);
    op = hw[0] & 0x0fff;
    len = (hw[0] >> 12) + 1;
    if (len > HDX_HSI_MAX_PAYLOAD) {
        len = HDX_HSI_MAX_PAYLOAD;
    }
    for (i = 1; i <= len + 1 && i < ARRAY_SIZE(hw); i++) {
        hw[i] = hdx_hsi_get_word(
            sh->regs[(base + HDX_HSI_MASTER_TOP - 4 * i) / 4]);
    }

    switch (op) {
    case HDX_HSI_OP_SET_FB:
        /* [ancho activo, alto del fb, h_off, v_off]: v_off = zona del OSD */
        if (len >= 2) {
            sh->ch[ch].fb_width = hw[1];
            sh->ch[ch].fb_height = hw[2];
        }
        if (len >= 4) {
            sh->ch[ch].h_off = hw[3];
            sh->ch[ch].v_off = hw[4];
        }
        break;
    case HDX_HSI_OP_SET_PARAM:
        hdx_hsi_shadow_param(&sh->ch[ch], hw + 1, len);
        break;
    case HDX_HSI_OP_SET_MODE:
        if (len >= 2) {
            sh->ch[ch].mode_code = hw[2];
            hdx_hsi_shadow_update_geom(sh, ch);
            info_report("mpc83xx: el escalador 9450 #%u: modo 0x%02x "
                        "(%ux%u), area activa %ux%u", ch, hw[2],
                        sh->ch[ch].width, sh->ch[ch].height,
                        sh->ch[ch].fb_width, sh->ch[ch].fb_height);
        }
        break;
    default:
        break;
    }
}

static uint64_t hdx_hsi_shadow_read(void *opaque, hwaddr addr, unsigned size)
{
    HdxHsiShadow *sh = opaque;
    MemoryRegion *hsi = sh->hsi;

    if (!hsi->ops->read) {
        return 0;
    }
    return hsi->ops->read(hsi->opaque, addr, size);
}

static void hdx_hsi_shadow_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    HdxHsiShadow *sh = opaque;
    MemoryRegion *hsi = sh->hsi;
    unsigned ch;

    if (size == 4 && addr < HDX_HSI_BAR_SIZE) {
        sh->regs[addr / 4] = val;
    }
    for (ch = 0; ch < 2; ch++) {
        hwaddr ca = ch * HDX_HSI_CHAN_STRIDE + HDX_HSI_MASTER_CA;

        if (addr == ca && (val & HDX_HSI_READY)) {
            hdx_hsi_shadow_exec(sh, ch);
        }
    }
    if (hsi->ops->write) {
        hsi->ops->write(hsi->opaque, addr, val, size);
    }
}

static const MemoryRegionOps hdx_hsi_shadow_ops = {
    .read = hdx_hsi_shadow_read,
    .write = hdx_hsi_shadow_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void hdx_hsi_shadow_init(Mpc83xxState *s, MemoryRegion *hsi)
{
    HdxHsiShadow *sh = &s->hsi_shadow;

    sh->s = s;
    sh->hsi = hsi;
    /*
     * La ventana B (PiP) del 9450 #0 queda encendida desde el arranque: sin
     * fuente pinta un rectangulo negro abajo a la izquierda (medido en el
     * HDX real, doc 26 §2 paso 12).  HIPOTESIS: igual en el #1.
     */
    sh->ch[0].win[1].on = true;
    sh->ch[1].win[1].on = true;
    /* y la A tambien (las barras del VPIF se ven sin programar el 9450) */
    sh->ch[0].win[0].on = true;
    sh->ch[1].win[0].on = true;
    memory_region_init_io(&sh->iomem, OBJECT(s), &hdx_hsi_shadow_ops, sh,
                          "hdx-hsi-shadow", HDX_HSI_BAR_SIZE);
}

static MemoryRegion *hdx_hsi_shadow_mr(Mpc83xxState *s)
{
    return &s->hsi_shadow.iomem;
}

/*
 * La geometria de la fuente "src" (0 = MAIN/OSD0 = BAR2, 1 = SEC/OSD1 =
 * BAR3): la del modo programado en su 9450 y el area activa del OSD.
 */
static void hdx_hsi_shadow_geometry(Mpc83xxState *s, unsigned src,
                                    unsigned *mode_w, unsigned *mode_h,
                                    unsigned *fb_w, unsigned *fb_h)
{
    const HdxHsiGeom *g = &s->hsi_shadow.ch[src];

    if (g->valid && g->width && g->height) {
        *mode_w = g->width;
        *mode_h = g->height;
    } else {
        *mode_w = FB_WIDTH;
        *mode_h = FB_HEIGHT;
    }
    if (g->fb_width) {
        *fb_w = g->fb_width;
    } else {
        *fb_w = *mode_w;
    }
    *fb_h = g->fb_height ? g->fb_height : FB_HEIGHT;
}

/* ---------------------------------------------------------------------- */
/* Display: la composicion de cada salida                                  */

/*
 * La cadena de una salida DVI del HDX (medida en el equipo, docs/hdx-fisico/
 * diseno-drivers/23 §12, 26):
 *
 *   Gipper (I2C 0x58): cada puerto de salida elige una entrada
 *       MAIN_A (0x20) -> entrada A del 9450 #0   MAIN_B (0x21) -> B del #0
 *       SEC_A  (0x22) -> entrada A del 9450 #1   SEC_B  (0x23) -> B del #1
 *       valor 0x80 | de << 5 | fuente: 0/1 = DSP0/DSP1, 0x15 = HDAM (el VPIF
 *       del DM6467 de pciDev 3), habilitada con IN-SELECT 0x14 = 0x80
 *   9450 #n: el plano de video (ventana A a pantalla completa o donde diga
 *       0x11d [3,w,h,x,y], ventana B = PiP) y ENCIMA el OSD de la FPGA
 *       (ARGB8888 LE con alfa; alfa 0 = se ve el video), escalado al modo
 *       de SetMode y leido desde la fila v_off de SetFrameBuffer
 *   Drake (I2C 0x59): MONx elige el 9450 (MAIN = #0, SEC = #1)
 *   CH7303/THS7303: el transmisor de la toma
 *
 * Las entradas DSP0..3 del Gipper son los video ports de los DM642 (el
 * modelo del firmware v0.image, doc 34).  El HDX no tiene hardware de rotacion: la orientacion la declara
 * el monitor en su EDID y el emulador la aplica al componer la superficie.
 *
 *   0°:   dest(x,y) = src(x,y)
 *   90°:  dest(x,y) = src(W-1-y, x)      (antihorario)
 *   180°: dest(x,y) = src(W-1-x, H-1-y)
 *   270°: dest(x,y) = src(y, H-1-x)      (antihorario)
 */
#define HDX_GIPPER_IN_HDAM      0x14    /* IN-SELECT 0x10 + 4 */
#define HDX_GIPPER_OUT_SELECT   0x20
#define HDX_GIPPER_SRC_HDAM     0x15

/* Una ventana de video ya resuelta para esta composicion */
typedef struct HdxWinPlane {
    bool on;
    unsigned x0, y0, x1, y1;    /* el rectangulo, en el modo */
    uint32_t *rgb;              /* el video escalado al rectangulo, o NULL */
} HdxWinPlane;

/*
 * El video que lleva el puerto "port" del Gipper (MAIN_A/B, SEC_A/B), o
 * NULL: la entrada HDAM (el VPIF del DM6467 de pciDev 3) o DSP0..3 (el
 * video port del DM642 #n, doc 34), habilitada en IN-SELECT 0x10 + entrada.
 */
static const HdxDavinciVpifFrame *hdx_gipper_frame(Mpc83xxState *s,
                                                   unsigned port,
                                                   HdxDavinciVpifFrame *buf)
{
    uint8_t sel, in;

    if (!s->gipper) {
        return NULL;
    }
    sel = s->gipper->regs[HDX_GIPPER_OUT_SELECT + port];
    /*
     * Con el DE forzado a 0 (bits 6:5 = 0, el 0x95) el 9450 no ve video
     * activo: negro con sincronismo (doc 23 §12.2, doc 26 §3).
     */
    if (!(sel & 0x80) || ((sel >> 5) & 3) == 0) {
        return NULL;
    }
    in = sel & 0x1f;
    if (in == HDX_GIPPER_SRC_HDAM) {
        if (!(s->gipper->regs[HDX_GIPPER_IN_HDAM] & 0x80) || !s->hdam_dsp ||
            !hdx_davinci_vpif_frame(s->hdam_dsp, buf)) {
            return NULL;
        }
        return buf;
    }
    if (in < 4) {
        if (!(s->gipper->regs[0x10 + in] & 0x80) || !s->vdsp[in] ||
            !hdx_dm642_vport_frame(s->vdsp[in], buf)) {
            return NULL;
        }
        return buf;
    }
    return NULL;
}

static uint8_t hdx_clip8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/*
 * El 9450 escala el video de su entrada al rectangulo de la ventana
 * (nearest neighbour).  La entrada es el 4:2:2 YCbCr del VPIF (BT.601).
 */
static void hdx_win_prepare(HdxWinPlane *wp, const HdxVideoWin *w,
                            unsigned which, unsigned mw, unsigned mh,
                            const HdxDavinciVpifFrame *f)
{
    unsigned x, y, rw, rh;

    wp->rgb = NULL;
    wp->on = w->on;
    if (!w->on) {
        return;
    }
    if (w->sized) {
        wp->x0 = MIN(w->x, mw);
        wp->y0 = MIN(w->y, mh);
        wp->x1 = MIN((unsigned)w->x + w->w, mw);
        wp->y1 = MIN((unsigned)w->y + w->h, mh);
    } else if (which == 0) {
        /*
         * La ventana A como la deja el arranque: encendida, arriba a la
         * izquierda y sin escalar (medido: el 1280x720 del VPIF arriba y
         * una franja negra abajo en un monitor de 1280x1024, README).
         */
        wp->x0 = wp->y0 = 0;
        wp->x1 = f ? MIN(f->width, mw) : mw;
        wp->y1 = f ? MIN(f->height, mh) : mh;
    } else {
        /*
         * La ventana B (PiP) como la deja el arranque: encendida, abajo a
         * la izquierda (medido); el tamaño (un cuarto) es una HIPOTESIS.
         */
        wp->x0 = 0;
        wp->y0 = mh - mh / 4;
        wp->x1 = mw / 4;
        wp->y1 = mh;
    }
    if (!f || wp->x1 <= wp->x0 || wp->y1 <= wp->y0) {
        return;
    }
    rw = wp->x1 - wp->x0;
    rh = wp->y1 - wp->y0;
    wp->rgb = g_new(uint32_t, (size_t)rw * rh);
    for (y = 0; y < rh; y++) {
        unsigned sy = (uint64_t)y * f->height / rh;
        const uint8_t *yr = f->y + (size_t)sy * f->pitch;
        const uint8_t *cr = f->c + (size_t)sy * f->pitch;

        for (x = 0; x < rw; x++) {
            unsigned sx = (uint64_t)x * f->width / rw;
            int Y = (yr[sx] - 16) * 298;
            int cb = cr[sx & ~1u] - 128, cv = cr[sx | 1u] - 128;

            wp->rgb[(size_t)y * rw + x] =
                (hdx_clip8((Y + 409 * cv + 128) >> 8) << 16) |
                (hdx_clip8((Y - 100 * cb - 208 * cv + 128) >> 8) << 8) |
                hdx_clip8((Y + 516 * cb + 128) >> 8);
        }
    }
}

/* El plano de video en (ux, uy) del modo: negro si no hay ventana */
static uint32_t hdx_video_at(const HdxWinPlane *win, unsigned ux, unsigned uy,
                             bool *inside)
{
    /* la ventana B (PiP) va encima de la A */
    for (int i = 1; i >= 0; i--) {
        const HdxWinPlane *w = &win[i];

        if (w->on && ux >= w->x0 && ux < w->x1 && uy >= w->y0 &&
            uy < w->y1) {
            *inside = true;
            return w->rgb ? w->rgb[(size_t)(uy - w->y0) * (w->x1 - w->x0) +
                                   (ux - w->x0)] : 0;
        }
    }
    *inside = false;
    return 0;
}

static void mpc83xx_fb_blit(HdxOutput *o, unsigned dw, unsigned dh,
                            const HdxWinPlane *win, bool osd_on,
                            bool video_on_top)
{
    const unsigned stride = FB_WIDTH;     /* el paso del OSD (el pitch) */
    const unsigned sw = o->fb_w;          /* el area activa que ve el 9450 */
    const unsigned sh = o->fb_h;
    const unsigned mw = o->mode_w;        /* el modo programado */
    const unsigned mh = o->mode_h;
    uint8_t *dst = o->rot_buf;
    unsigned x, y;

    for (y = 0; y < dh; y++) {
        for (x = 0; x < dw; x++) {
            unsigned ux, uy;       /* coordenadas en el modo (ya girado) */
            int64_t fx, fy;        /* coordenadas en el OSD, en 16.16 */
            int64_t ix, iy;
            unsigned x0, y0, x1, y1;
            unsigned ax, ay;
            const uint8_t *p00, *p01, *p10, *p11;
            uint8_t *d;
            uint32_t video;
            uint64_t alpha;
            bool inside;

            switch (o->rotation) {
            case 1:
                ux = mw - 1 - y;
                uy = x;
                break;
            case 2:
                ux = mw - 1 - x;
                uy = mh - 1 - y;
                break;
            case 3:
                ux = y;
                uy = mh - 1 - x;
                break;
            default:
                ux = x;
                uy = y;
                break;
            }
            video = hdx_video_at(win, ux, uy, &inside);
            d = dst + ((size_t)y * dw + x) * 4;
            d[0] = 0;
            if (!osd_on || (video_on_top && inside)) {
                d[1] = video >> 16;
                d[2] = video >> 8;
                d[3] = video;
                continue;
            }

            /* el centro del pixel del modo, en coordenadas del OSD */
            fx = (((int64_t)ux * 2 + 1) * sw * 65536) / (int64_t)(mw * 2)
                 - 32768;
            fy = (((int64_t)uy * 2 + 1) * sh * 65536) / (int64_t)(mh * 2)
                 - 32768;
            if (fx < 0) {
                fx = 0;
            }
            if (fy < 0) {
                fy = 0;
            }
            ix = fx >> 16;
            iy = fy >> 16;
            if (ix > (int64_t)sw - 1) {
                ix = sw - 1;
            }
            if (iy > (int64_t)sh - 1) {
                iy = sh - 1;
            }
            ax = fx & 0xffff;            /* fraccion horizontal (0..65535) */
            ay = fy & 0xffff;            /* fraccion vertical */

            x0 = ix;
            y0 = iy;
            x1 = (ix + 1 < (int64_t)sw) ? ix + 1 : ix;
            y1 = (iy + 1 < (int64_t)sh) ? iy + 1 : iy;

            p00 = o->fb_ptr + ((size_t)y0 * stride + x0) * 4;
            p01 = o->fb_ptr + ((size_t)y0 * stride + x1) * 4;
            p10 = o->fb_ptr + ((size_t)y1 * stride + x0) * 4;
            p11 = o->fb_ptr + ((size_t)y1 * stride + x1) * 4;

            /*
             * La FPGA lee el OSD como ARGB8888 little-endian (medido en el
             * HDX real, 2026-10-21): en memoria B,G,R,A.  El alfa mezcla el
             * OSD sobre el plano de video del 9450 (alfa 0 = se ve el video;
             * sin video, negro).  Se interpola en premultiplicado.
             *
             * La superficie del emulador es b8g8r8x8, que en un host
             * little-endian guarda los bytes como X,R,G,B.
             */
            {
                uint64_t top = (uint64_t)p00[3] * (65536 - ax) +
                               (uint64_t)p01[3] * ax;
                uint64_t bot = (uint64_t)p10[3] * (65536 - ax) +
                               (uint64_t)p11[3] * ax;

                alpha = (top * (65536 - ay) + bot * ay) >> 32;  /* 0..255 */
            }
            for (unsigned c = 0; c < 3; c++) {
                static const unsigned osd_byte[3] = { 2, 1, 0 }; /* R,G,B */
                const unsigned k = osd_byte[c];
                uint64_t top = (uint64_t)p00[k] * p00[3] * (65536 - ax) +
                               (uint64_t)p01[k] * p01[3] * ax;
                uint64_t bot = (uint64_t)p10[k] * p10[3] * (65536 - ax) +
                               (uint64_t)p11[k] * p11[3] * ax;
                uint64_t v = (top * (65536 - ay) + bot * ay) >> 32;
                uint64_t vid = (video >> (16 - 8 * c)) & 0xff;

                v = (v + vid * (255 - MIN(alpha, 255)) + 127) / 255;
                d[c + 1] = v > 255 ? 255 : v;
            }
        }
    }
}

static bool hdx_output_picture(HdxOutput *o, unsigned *src)
{
    Mpc83xxState *s = o->s;

    *src = o->src;
    if (!hdx_monitor[o->index].connected) {
        return false;           /* sin monitor no hay nada que ver */
    }
    if (s->drake) {
        uint8_t mon = s->drake->regs[0x10 + o->index];

        if ((mon & 0x80) && ((mon >> 1) & 0x3f) < 2) {
            *src = (mon >> 1) & 0x3f;
        }
        if (mon & 0x01) {
            return false;
        }
        if (s->drake->regs[0x30 + *src] & 0x01) {
            return false;
        }
    }
    if (o->index == HDX_OUT_MON1 && *src == 0 && s->osd_ctrl[1] != 0) {
        return false;
    }
    if (o->index <= HDX_OUT_MON2 && s->ch7303[o->index] &&
        s->ch7303[o->index]->regs[0xa1] == 0x0b) {
        HdxI2cVideo *amp = s->ths7303[o->index];

        for (unsigned ch = 1; ch <= 3; ch++) {
            if (!amp || amp->regs[ch] != 0xdb) {
                return false;
            }
        }
    }
    return true;
}

static bool mpc83xx_fb_update(void *opaque)
{
    HdxOutput *o = opaque;
    Mpc83xxState *s = o->s;
    unsigned mode_w, mode_h, fb_w, fb_h, src;
    bool picture = hdx_output_picture(o, &src);
    const HdxHsiGeom *g = &s->hsi_shadow.ch[src];
    HdxDavinciVpifFrame frame[2];
    HdxWinPlane win[2] = { 0 };
    unsigned v_off;

    /*
     * La geometria de la superficie es la del modo programado en el 9450 de
     * esta fuente (la que manda el driver por HSI); con rotacion de 90/270
     * grados la superficie va transpuesta.  Si el modo cambia (el driver
     * reconfigura la salida), la superficie se rehace.
     */
    hdx_hsi_shadow_geometry(s, src, &mode_w, &mode_h, &fb_w, &fb_h);

    /* el OSD se lee desde la fila v_off (el doble buffer de ofdrm) */
    o->fb_ptr = s->src_ptr[src];
    v_off = s->fb_source_ddr ? 0 : g->v_off;
    if (o->fb_ptr && (v_off + fb_h) * FB_WIDTH * 4 <= HDX_FPGA_OSD_SIZE) {
        o->fb_ptr += (size_t)v_off * FB_WIDTH * 4;
    }

    if (!o->surface_set || o->mode_w != mode_w || o->mode_h != mode_h ||
        o->fb_w != fb_w || o->fb_h != fb_h) {
        /* la memoria del OSD es A,R,G,B (ver mpc83xx_fb_blit) */
        DisplaySurface *surface;

        o->mode_w = mode_w;
        o->mode_h = mode_h;
        o->fb_w = fb_w;
        o->fb_h = fb_h;
        o->surf_w = (o->rotation & 1) ? o->mode_h : o->mode_w;
        o->surf_h = (o->rotation & 1) ? o->mode_w : o->mode_h;

        g_free(o->rot_buf);
        o->rot_buf = g_malloc0((size_t)o->surf_w * o->surf_h * 4);
        if (!o->rot_buf) {
            return false;
        }
        surface = qemu_create_displaysurface_from(o->surf_w, o->surf_h,
                                                   PIXMAN_b8g8r8x8,
                                                   o->surf_w * 4, o->rot_buf);
        qemu_console_set_surface(o->con, surface);
        o->surface_set = true;
    }
    if (picture && o->fb_ptr) {
        /*
         * El plano de video del 9450 #src: sus entradas A y B son los
         * puertos MAIN_A/MAIN_B (#0) o SEC_A/SEC_B (#1) del Gipper, cada
         * uno con la fuente que elige el Gipper: la HDAM (el VPIF del
         * DM6467 de pciDev 3) o DSP0..3 (los DM642).
         */
        for (unsigned i = 0; i < 2; i++) {
            hdx_win_prepare(&win[i], &g->win[i], i, mode_w, mode_h,
                            hdx_gipper_frame(s, 2 * src + i, &frame[i]));
        }
        mpc83xx_fb_blit(o, o->surf_w, o->surf_h, win, !g->osd_off,
                        g->z_set && g->video_z > g->osd_z);
        g_free(win[0].rgb);
        g_free(win[1].rgb);
    } else {
        memset(o->rot_buf, 0, (size_t)o->surf_w * o->surf_h * 4);
    }
    qemu_console_update_full(o->con);
    return true;
}

static void mpc83xx_fb_invalidate(void *opaque)
{
    HdxOutput *o = opaque;

    o->surface_set = false;
}

static const GraphicHwOps mpc83xx_fb_ops = {
    .gfx_update = mpc83xx_fb_update,
    .invalidate = mpc83xx_fb_invalidate,
};

/* ---------------------------------------------------------------------- */
/* The PCI interrupt lines                                                 */

/*
 * The root complex has the four INTx lines of a PCI bus (INTA..INTD).  On
 * the HDX they all end up in the same IPIC vector (22, the external IRQ6 of
 * the SoC), because the board has a single PCI interrupt and the device
 * tree maps the INTA of the whole PCI hierarchy to it
 * (kerneltest/linux612/g3-fb.dts, interrupt-map).
 *
 * The lines have to be OR'ed among themselves: the level of a qemu_irq
 * input is the last level it was given, it is not the sum of the levels of
 * the outputs that feed it.
 */
#define HDX_PCI_NR_INT_LINES 4

typedef struct HdxPciIrqHub HdxPciIrqHub;

typedef struct HdxPciIrqLine {
    HdxPciIrqHub *hub;
    int n;                      /* the line: 0 = INTA ... 3 = INTD */
} HdxPciIrqLine;

struct HdxPciIrqHub {
    Mpc83xxState *s;
    qemu_irq out;               /* to the IPIC */
    int level[HDX_PCI_NR_INT_LINES];
};

static void hdx_pci_irq_line(void *opaque, int n, int level)
{
    HdxPciIrqLine *line = opaque;
    HdxPciIrqHub *hub = line->hub;
    bool any = false;

    hub->level[line->n] = level;
    for (int i = 0; i < HDX_PCI_NR_INT_LINES; i++) {
        any |= hub->level[i];
    }
    qemu_set_irq(hub->out, any);
}

/* ---------------------------------------------------------------------- */
/* Device tree                                                            */

/* Built-in DT, used when no -dtb is given. Modelled on mpc8315erdb.dts. */
static void *mpc83xx_create_fdt(MachineState *ms, int *size)
{
    void *fdt = create_device_tree(size);
    const char *soc = "/immr@e0000000";
    char *node;
    uint32_t ipic_ph;
    int i;

    qemu_fdt_setprop_string(fdt, "/", "compatible", "fsl,mpc8315erdb");
    qemu_fdt_setprop_string(fdt, "/", "model", "QEMU MPC83xx");
    qemu_fdt_setprop_cell(fdt, "/", "#address-cells", 1);
    qemu_fdt_setprop_cell(fdt, "/", "#size-cells", 1);

    qemu_fdt_add_subnode(fdt, "/aliases");
    qemu_fdt_add_subnode(fdt, "/chosen");

    qemu_fdt_add_subnode(fdt, "/cpus");
    qemu_fdt_setprop_cell(fdt, "/cpus", "#address-cells", 1);
    qemu_fdt_setprop_cell(fdt, "/cpus", "#size-cells", 0);
    qemu_fdt_add_subnode(fdt, "/cpus/PowerPC,8315@0");
    qemu_fdt_setprop_string(fdt, "/cpus/PowerPC,8315@0", "device_type", "cpu");
    qemu_fdt_setprop_cell(fdt, "/cpus/PowerPC,8315@0", "reg", 0);
    qemu_fdt_setprop_cell(fdt, "/cpus/PowerPC,8315@0", "d-cache-line-size", 32);
    qemu_fdt_setprop_cell(fdt, "/cpus/PowerPC,8315@0", "i-cache-line-size", 32);
    qemu_fdt_setprop_cell(fdt, "/cpus/PowerPC,8315@0", "d-cache-size", 16384);
    qemu_fdt_setprop_cell(fdt, "/cpus/PowerPC,8315@0", "i-cache-size", 16384);

    qemu_fdt_add_subnode(fdt, "/memory");
    qemu_fdt_setprop_string(fdt, "/memory", "device_type", "memory");

    qemu_fdt_add_subnode(fdt, soc);
    qemu_fdt_setprop_cell(fdt, soc, "#address-cells", 1);
    qemu_fdt_setprop_cell(fdt, soc, "#size-cells", 1);
    qemu_fdt_setprop_string(fdt, soc, "device_type", "soc");
    qemu_fdt_setprop(fdt, soc, "compatible",
                     "fsl,mpc8315-immr\0simple-bus",
                     sizeof("fsl,mpc8315-immr\0simple-bus"));
    qemu_fdt_setprop_cells(fdt, soc, "ranges", 0, MPC83XX_IMMR_BASE_DEFAULT,
                           MPC83XX_IMMR_SIZE);
    qemu_fdt_setprop_cells(fdt, soc, "reg", MPC83XX_IMMR_BASE_DEFAULT,
                           IMMR_SYSCONF_SIZE);

    node = g_strdup_printf("%s/interrupt-controller@%x", soc, IMMR_IPIC);
    qemu_fdt_add_subnode(fdt, node);
    qemu_fdt_setprop_string(fdt, node, "compatible", "fsl,ipic");
    qemu_fdt_setprop(fdt, node, "interrupt-controller", NULL, 0);
    qemu_fdt_setprop_cell(fdt, node, "#address-cells", 0);
    qemu_fdt_setprop_cell(fdt, node, "#interrupt-cells", 2);
    qemu_fdt_setprop_cells(fdt, node, "reg", IMMR_IPIC, FSL_IPIC_MMIO_SIZE);
    ipic_ph = qemu_fdt_alloc_phandle(fdt);
    qemu_fdt_setprop_cell(fdt, node, "phandle", ipic_ph);
    qemu_fdt_setprop_cell(fdt, node, "linux,phandle", ipic_ph);
    g_free(node);

    for (i = 0; i < 2; i++) {
        hwaddr off = i ? IMMR_DUART1 : IMMR_DUART0;
        char *alias = g_strdup_printf("serial%d", i);

        node = g_strdup_printf("%s/serial@%" HWADDR_PRIx, soc, off);
        qemu_fdt_add_subnode(fdt, node);
        qemu_fdt_setprop_string(fdt, node, "device_type", "serial");
        qemu_fdt_setprop(fdt, node, "compatible", "fsl,ns16550\0ns16550",
                         sizeof("fsl,ns16550\0ns16550"));
        qemu_fdt_setprop_cell(fdt, node, "cell-index", i);
        qemu_fdt_setprop_cells(fdt, node, "reg", off, 0x100);
        qemu_fdt_setprop_cells(fdt, node, "interrupts",
                               i ? IPIC_VEC_UART2 : IPIC_VEC_UART1, 0x8);
        qemu_fdt_setprop_cell(fdt, node, "interrupt-parent", ipic_ph);
        qemu_fdt_setprop_string(fdt, "/aliases", alias, node);
        if (i == 0) {
            qemu_fdt_setprop_string(fdt, "/chosen", "stdout-path", node);
        }
        g_free(alias);
        g_free(node);
    }

    return fdt;
}

/* Find the IMMR base from the soc node's "ranges" (child 0 -> parent). */
static hwaddr mpc83xx_fdt_immr_base(void *fdt)
{
    int off = fdt_node_offset_by_prop_value(fdt, -1, "device_type", "soc",
                                            sizeof("soc"));
    const fdt32_t *ranges;
    int len;

    if (off < 0) {
        return MPC83XX_IMMR_BASE_DEFAULT;
    }
    ranges = fdt_getprop(fdt, off, "ranges", &len);
    if (!ranges || len < 12) {
        return MPC83XX_IMMR_BASE_DEFAULT;
    }
    return fdt32_to_cpu(ranges[1]);
}

/* Patch the tree like U-Boot's ft_board_setup()/fdt_fixup_memory() do. */
static void mpc83xx_fixup_fdt(MachineState *ms, void *fdt,
                              hwaddr initrd_base, hwaddr initrd_size)
{
    int off;

    off = fdt_node_offset_by_prop_value(fdt, -1, "device_type", "memory",
                                        sizeof("memory"));
    if (off < 0) {
        qemu_fdt_add_subnode(fdt, "/memory");
        qemu_fdt_setprop_string(fdt, "/memory", "device_type", "memory");
        off = fdt_path_offset(fdt, "/memory");
    }
    {
        /*
         * Keep a smaller size from the board's tree: on these boards the
         * top of DDR is reserved for the video frame buffer.
         */
        const fdt32_t *reg = fdt_getprop(fdt, off, "reg", NULL);
        uint32_t size = reg ? fdt32_to_cpu(reg[1]) : 0;

        if (!size || size > ms->ram_size) {
            size = ms->ram_size;
        }
        if (mpc83xx.ddr_fb_reserved && size > FB_BASE) {
            size = FB_BASE;
        }
        fdt_setprop_u32(fdt, off, "reg", 0);
        fdt_appendprop_u32(fdt, off, "reg", size);
    }

    off = fdt_node_offset_by_prop_value(fdt, -1, "device_type", "cpu",
                                        sizeof("cpu"));
    while (off >= 0) {
        fdt_setprop_u32(fdt, off, "timebase-frequency", TB_FREQ_HZ);
        fdt_setprop_u32(fdt, off, "bus-frequency", CSB_FREQ_HZ);
        fdt_setprop_u32(fdt, off, "clock-frequency", CORE_FREQ_HZ);
        off = fdt_node_offset_by_prop_value(fdt, off, "device_type", "cpu",
                                            sizeof("cpu"));
    }

    off = fdt_node_offset_by_prop_value(fdt, -1, "device_type", "soc",
                                        sizeof("soc"));
    if (off >= 0) {
        fdt_setprop_u32(fdt, off, "bus-frequency", CSB_FREQ_HZ);
    }

    off = fdt_node_offset_by_compatible(fdt, -1, "ns16550");
    while (off >= 0) {
        fdt_setprop_u32(fdt, off, "clock-frequency", CSB_FREQ_HZ);
        off = fdt_node_offset_by_compatible(fdt, off, "ns16550");
    }

    /*
     * TSEC1's PHY is at MII address 1. The g3.dtb installed on a real HDX
     * (from ike_boot.tar.gz, not in the update package) says reg = <1>;
     * the copies in the firmware's rootfs say 0, so fix those up.
     */
    off = fdt_node_offset_by_prop_value(fdt, -1, "device_type",
                                        "ethernet-phy",
                                        sizeof("ethernet-phy"));
    if (off >= 0) {
        fdt_setprop_u32(fdt, off, "reg", HDX_TSEC1_PHY_ADDR);
    }

    /* MAC addresses, as U-Boot's fdt_fixup_ethernet() does */
    off = fdt_node_offset_by_compatible(fdt, -1, "gianfar");
    while (off >= 0) {
        const fdt32_t *reg = fdt_getprop(fdt, off, "reg", NULL);
        int idx = reg && fdt32_to_cpu(reg[0]) == IMMR_TSEC2 ? 1 : 0;
        const uint8_t *mac = mpc83xx.tsec[idx]->conf.macaddr.a;

        fdt_setprop(fdt, off, "local-mac-address", mac, 6);
        fdt_setprop(fdt, off, "mac-address", mac, 6);
        off = fdt_node_offset_by_compatible(fdt, off, "gianfar");
    }

    if (fdt_path_offset(fdt, "/chosen") < 0) {
        qemu_fdt_add_subnode(fdt, "/chosen");
    }
    if (ms->kernel_cmdline && *ms->kernel_cmdline) {
        qemu_fdt_setprop_string(fdt, "/chosen", "bootargs",
                                ms->kernel_cmdline);
    }
    if (initrd_size) {
        qemu_fdt_setprop_cell(fdt, "/chosen", "linux,initrd-start",
                              initrd_base);
        qemu_fdt_setprop_cell(fdt, "/chosen", "linux,initrd-end",
                              initrd_base + initrd_size);
    }
}

/* ---------------------------------------------------------------------- */
/* Boot                                                                   */

static uint64_t kernel_virt_to_phys(void *opaque, uint64_t addr)
{
    /* ppc32 kernels are linked at KERNELBASE (normally 0xC0000000) */
    return addr >= 0xC0000000 ? addr - 0xC0000000 : addr;
}

static void mpc83xx_cpu_reset(void *opaque)
{
    PowerPCCPU *cpu = opaque;
    CPUPPCState *env = &cpu->env;
    Mpc83xxBootInfo *bi = env->load_info;

    cpu_reset(CPU(cpu));
    /* cpu_reset() restores the model's PVR: report the real SoC's */
    if (object_dynamic_cast(OBJECT(cpu), POWERPC_CPU_TYPE_NAME("e300c1"))) {
        env->spr[SPR_PVR] = MPC8349E_PVR;
    }
    /* watchdog: SWCRR is writable again after a reset, counter stopped */
    if (mpc83xx.wdt_timer) {
        timer_del(mpc83xx.wdt_timer);
        mpc83xx.wdt_locked = false;
        mpc83xx.wdt_swcrr = 0;
        mpc83xx.wdt_svc = 0;
        /*
         * On the real HDX the firmware (RCW/U-Boot) leaves the System Watchdog
         * already enabled (reset mode, ~16 s) before the kernel runs. When we
         * boot a kernel directly (-kernel, no firmware), mirror that: pre-arm
         * it here so a kernel that fails to service it in time gets reset
         * exactly as the real unit does. The firmware path lets the guest arm
         * it itself, so only do this when booting a bare kernel.
         */
        if (bi && !mpc83xx.firmware) {
            mpc83xx.wdt_locked = true;    /* firmware already wrote SWCRR once */
            mpc83xx.wdt_swcrr = (0xffffu << 16) |
                                SWCRR_SWEN | SWCRR_SWRI | SWCRR_SWPR;
            mpc83xx_wdt_arm(&mpc83xx);
        }
    }
    if (mpc83xx.firmware) {
        /* HRCWH[BMS] high: exception prefix 0xFFF00000, start at 0x100 */
        ppc_store_msr(env, env->msr | (1ull << MSR_EP));
        env->nip = RESET_VECTOR;
    } else if (bi) {
        env->gpr[1] = bi->stack;
        env->gpr[3] = bi->dtb_addr;
        env->gpr[4] = 0;
        env->gpr[5] = 0;        /* != 0 would mean "OF client interface" */
        env->nip = bi->entry;
    }
    cpu_ppc_tb_reset(env);
}

static hwaddr mpc83xx_load_kernel(MachineState *ms, Mpc83xxBootInfo *bi)
{
    uint64_t entry, low, high;
    hwaddr hw_entry, loadaddr;
    ssize_t sz;

    sz = load_elf(ms->kernel_filename, NULL, kernel_virt_to_phys, NULL,
                  &entry, &low, &high, NULL, ELFDATA2MSB, PPC_ELF_MACHINE,
                  0, 0);
    if (sz > 0) {
        bi->entry = kernel_virt_to_phys(NULL, entry);
        return high;            /* includes .bss */
    }

    sz = load_uimage(ms->kernel_filename, &hw_entry, &loadaddr, NULL,
                     NULL, NULL);
    if (sz > 0) {
        bi->entry = hw_entry;
        /* .bss is not part of the image: leave generous room */
        return loadaddr + sz + 4 * MiB;
    }

    sz = load_image_targphys(ms->kernel_filename, 0, ms->ram_size,
                             NULL);
    if (sz > 0) {
        bi->entry = 0;
        return sz + 4 * MiB;
    }

    error_report("could not load kernel '%s'", ms->kernel_filename);
    exit(1);
}

static PCIBus *hdx_pci_bus(Mpc83xxState *s, PCIBus *root, int busnr)
{
    for (int i = 0; i < ARRAY_SIZE(hdx_pci_bridges); i++) {
        if (hdx_pci_bridges[i].secondary == busnr) {
            return pci_bridge_get_sec_bus(PCI_BRIDGE(s->pci_bridge[i]));
        }
    }
    return root;
}


/*
 * Control FPGA, BAR0 + 0xD800: the port Polycom's U-Boot loads the video
 * FPGAs' bitstreams through (little-endian registers). It writes 1 to the
 * control register and waits for bit 0 to drop, then streams the data
 * into +0xD804. Modelled as "done at once"; the data goes nowhere.
 */
#define HDX_FPGA_CFG        0xD800
#define HDX_FPGA_CFG_SIZE   0x8

/* The global IPC semaphore of the control FPGA (BAR0 + 0x14) */
#define HDX_FPGA_SEMAPHORE  0x14

static uint64_t hdx_fpga_cfg_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;
    uint32_t v = s->fpga_cfg_regs[addr / 4];

    return addr == 0 ? v & ~1u : v;
}

static void hdx_fpga_cfg_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
    Mpc83xxState *s = opaque;

    s->fpga_cfg_regs[addr / 4] = val;
}

static const MemoryRegionOps hdx_fpga_cfg_ops = {
    .read = hdx_fpga_cfg_read,
    .write = hdx_fpga_cfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Control FPGA, BAR0 + 0x200C: the infrared receiver.
 *
 * The FPGA decodes the remote control and leaves the result in this
 * register (little endian, like the rest of the FPGA's register file):
 *
 *   bits  7:0   system code (Polycom uses 0x35: the high nibble is the
 *               "remote channel" id, the low nibble is always 5)
 *   bits 13:8   key code (6 bits)
 *   bit     15  key repeat flag
 *   bits 27:25  key repeat filter length
 *
 * When a key arrives the FPGA raises the SoC's external interrupt 1
 * (IPIC vector 17; the vendor driver used irq_create_mapping(0, 0x11))
 * and reading the register clears the pending interrupt, like the real
 * status register does.
 */
#define HDX_FPGA_IR          0x200C
#define HDX_FPGA_IR_SIZE     0x4

#define HDX_IR_SYSTEM_MASK   0x000000ff
#define HDX_IR_KEY_MASK      0x00003f00
#define HDX_IR_REPEAT        0x00008000

static uint64_t hdx_fpga_ir_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxState *s = opaque;
    uint32_t v = s->fpga_ir_reg;

    trace_hdx_ir_read(v);

    /* reading the status register clears the pending interrupt */
    s->fpga_ir_pending = false;
    if (s->fpga_ir_irq) {
        qemu_set_irq(s->fpga_ir_irq, 0);
    }
    return v;
}

static void hdx_fpga_ir_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    Mpc83xxState *s = opaque;

    trace_hdx_ir_write(val);

    /* the guest programs the system code and the repeat filter here */
    s->fpga_ir_reg = val;
}

static const MemoryRegionOps hdx_fpga_ir_ops = {
    .read = hdx_fpga_ir_read,
    .write = hdx_fpga_ir_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Control FPGA, BAR0 + 0xa008 / 0xa00c: OSD0ctrl y OSD1ctrl, los registros
 * de control HSI de los dos planos OSD (gpHSIControlOSD0/1).  Llevan el
 * descriptor de pagina de la ventana de 8 MB del BAR2/BAR3 (SetHSIPage,
 * como vhad.ko y ofdrm_set_hsi_page()): los primeros 8 MB del BAR son una
 * ventana a la memoria OSD de la FPGA, en la pagina que diga el registro.
 * El 9450 escanea esa memoria desde su base (la direccion 0x6000000 de la
 * FPGA, el osd_base de ofdrm) mas la fila v_off de su SetFrameBuffer: asi
 * funciona el doble buffer del OSD (zona 0 en la fila 0, zona 1 en la
 * 1100, que cae en la segunda pagina).
 *
 * Lo que si se modela es lo medido en el HDX real (2026-10-21): con
 * OSD1ctrl distinto de 0 la imagen de la fuente MAIN desaparece de MON1.
 * U-Boot los deja a 0, y el driver los restaura a ese valor de reposo
 * despues de cada pagina.  Al reset de la placa la FPGA se recarga: 0.
 */
#define HDX_FPGA_OSD_CTRL       0xa008
#define HDX_FPGA_OSD_CTRL_SIZE  0x8

static uint64_t hdx_fpga_osd_ctrl_read(void *opaque, hwaddr addr,
                                       unsigned size)
{
    Mpc83xxState *s = opaque;

    return s->osd_ctrl[addr / 4];
}

/*
 * El descriptor de pagina: ofdrm escribe con out_be32 los bytes de
 * u = ((addr >> 1) & 0x7fc00000) + 0x6000000 | 7 (menos 0x3000000 si pasa
 * de 0x8ffffff) con el byte 1 descartado; el registro (LE) lo ve como u.
 * La pagina es la direccion de la FPGA 2 * (u - 0x6000000).  Un valor que no
 * cae en la memoria OSD (el 0 de reposo de U-Boot) deja la pagina 0.
 */
#define HDX_FPGA_OSD_BASE       0x6000000u

static uint32_t hdx_osd_page_offset(uint32_t val)
{
    uint32_t u = val & 0xffff0000u;
    uint64_t page;

    if (u < 0x09000000u) {
        u += 0x03000000u;
    }
    if (u < HDX_FPGA_OSD_BASE) {
        return 0;
    }
    page = 2ull * (u - HDX_FPGA_OSD_BASE);
    if (page < HDX_FPGA_OSD_BASE ||
        page - HDX_FPGA_OSD_BASE + HDX_FPGA_OSD_WIN > HDX_FPGA_OSD_SIZE) {
        return 0;
    }
    return page - HDX_FPGA_OSD_BASE;
}

static void hdx_fpga_osd_ctrl_write(void *opaque, hwaddr addr, uint64_t val,
                                    unsigned size)
{
    Mpc83xxState *s = opaque;
    unsigned plane = addr / 4;

    s->osd_ctrl[plane] = val;
    if (plane < 2 && s->osd_paged) {
        memory_region_set_alias_offset(&s->osd_win[plane],
                                       hdx_osd_page_offset(val));
    }
}

static const MemoryRegionOps hdx_fpga_osd_ctrl_ops = {
    .read = hdx_fpga_osd_ctrl_read,
    .write = hdx_fpga_osd_ctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void hdx_fpga_osd_ctrl_reset(void *opaque)
{
    Mpc83xxState *s = opaque;

    s->osd_ctrl[0] = 0;
    s->osd_ctrl[1] = 0;
    for (unsigned i = 0; s->osd_paged && i < 2; i++) {
        memory_region_set_alias_offset(&s->osd_win[i], 0);
    }
}

static void hdx_pci_create(Mpc83xxState *s, PCIBus *root,
                            HdxMsgUnitState *mu)
{
    for (int i = 0; i < ARRAY_SIZE(hdx_pci_bridges); i++) {
        PCIDevice *d = pci_new(PCI_DEVFN(hdx_pci_bridges[i].slot, 0),
                               "pci-bridge");

        qdev_prop_set_uint8(DEVICE(d), PCI_BRIDGE_DEV_PROP_CHASSIS_NR, i + 1);
        qdev_prop_set_bit(DEVICE(d), PCI_BRIDGE_DEV_PROP_SHPC, false);
        pci_realize_and_unref(d, root, &error_fatal);
        /* Pericom PI7C8150 IDs, as on the board */
        pci_set_word(d->config + PCI_VENDOR_ID, 0x12d8);
        pci_set_word(d->config + PCI_DEVICE_ID, 0x8150);
        s->pci_bridge[i] = d;
    }

    for (int i = 0; i < ARRAY_SIZE(hdx_pci_fns); i++) {
        const HdxPciFn *f = &hdx_pci_fns[i];
        PCIDevice *d;
        uint8_t pref = 0, io = 0;

        if (f->type) {
            /*
             * The DSPs have a model of their own, which declares its own
             * BARs; the table above only says where the BARs are.
             */
            d = pci_new(PCI_DEVFN(f->slot, 0), f->type);
            if (object_class_property_find(object_get_class(OBJECT(d)),
                                           "name")) {
                g_autofree char *name =
                    g_strdup_printf("%s@%02x.%x", f->type, f->bus, f->slot);

                qdev_prop_set_string(DEVICE(d), "name", name);
            }
            pci_realize_and_unref(d, hdx_pci_bus(s, root, f->bus),
                                  &error_fatal);
            s->pci_fn[i] = d;
            if (!strcmp(f->type, TYPE_HDX_DM642)) {
                /*
                 * A name for each DM642: the way of injecting a frame in
                 * the SDRAM of the DSP and of launching its DMA is a
                 * property of the device, so the user has to know which
                 * one he is talking to (hdx-dm642-0 .. hdx-dm642-3, in
                 * the order of the enumeration of ipc.ko).
                 */
                DEVICE(d)->id = g_strdup_printf("hdx-dm642-%d",
                                                f->ipc_index - 1);
                if (f->ipc_index >= 1 && f->ipc_index <= 4) {
                    /* DM642 #n (01:0n.0) -> la entrada DSPn del Gipper */
                    s->vdsp[f->ipc_index - 1] = HDX_DM642(d);
                }
            }
            /*
             * The way a DSP tells the host that it has data: it writes the
             * message unit of the SoC (IMMR + 0x8068), which raises the
             * host's IRQ 69.  The message unit has one input per DSP, in
             * the order in which ipc.ko enumerates them (the ipc_index of
             * the table above).
             */
            if (!strcmp(f->type, TYPE_HDX_DAVINCI)) {
                /*
                 * El DM6467 avisa al host escribiendo 1 << ProcessorNum en
                 * el bus 0x30000000 + 0x8068 (doc 24 §2.7), que solo llega
                 * al message unit si la PIMMR del host esta ahi: no se
                 * modela (dm6467_rproc sondea los anillos).  El que tiene
                 * el display cableado a la entrada HDAM del Gipper es el de
                 * pciDev 3 (doc 23 §12.1, doc 26).
                 */
                if (f->bus == 8 && f->slot == 3) {
                    s->hdam_dsp = HDX_DAVINCI(d);
                }
                continue;
            }
            if (mu && f->ipc_index >= 0) {
                qdev_connect_gpio_out_named(DEVICE(d), "host-message", 0,
                                            qdev_get_gpio_in(DEVICE(mu),
                                                             f->ipc_index));
            }
            continue;
        }

        d = pci_new(PCI_DEVFN(f->slot, 0), TYPE_PCI_RAM_STUB);
        qdev_prop_set_uint16(DEVICE(d), "vendor-id", f->vendor);
        qdev_prop_set_uint16(DEVICE(d), "device-id", f->device);
        for (int b = 0; b < 6; b++) {
            g_autofree char *prop = g_strdup_printf("bar%d-size", b);

            if (!f->bar[b].size) {
                continue;
            }
            qdev_prop_set_uint64(DEVICE(d), prop, f->bar[b].size);
            pref |= (f->bar[b].flags & HDX_BAR_PREF) ? 1 << b : 0;
            io |= (f->bar[b].flags & HDX_BAR_IO) ? 1 << b : 0;
        }
        qdev_prop_set_uint8(DEVICE(d), "prefetch-mask", pref);
        qdev_prop_set_uint8(DEVICE(d), "io-mask", io);
        pci_realize_and_unref(d, hdx_pci_bus(s, root, f->bus), &error_fatal);
        s->pci_fn[i] = d;
        if (i == HDX_FPGA_FN) {
            /*
             * Un nombre para la FPGA de control: asi se puede pedir una
             * captura de cada salida con el screendump del QMP
             * ({"device": "hdx-control-fpga", "head": N}).
             */
            DEVICE(d)->id = g_strdup("hdx-control-fpga");
        }
    }

    /*
     * the control FPGA's configuration port, over its RAM-backed BAR0.
     * Priority 2, like the IR register below: the window of the RS-232
     * ports covers the whole BAR0 with priority 1 and would shadow it.
     */
    memory_region_init_io(&s->fpga_cfg, NULL, &hdx_fpga_cfg_ops, s,
                          "hdx-fpga-cfg", HDX_FPGA_CFG_SIZE);
    memory_region_add_subregion_overlap(
        pci_ram_stub_bar_mr(PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]), 0),
        HDX_FPGA_CFG, &s->fpga_cfg, 2);

    /*
     * The global semaphore of the control FPGA (BAR0 + 0x14): ipc.ko takes it
     * before it touches the structures it shares with the DSPs
     * [re/out/ipc.c:1994-2027, 2074, 2176, 2216;
     * docs/hdx-fisico/catalogo/04-dsp-e-ipc.md §5].  Priority 2 for the
     * same reason as the IR register: the RS-232 window covers BAR0.
     */
    {
        DeviceState *sem = qdev_new(TYPE_HDX_IPC_SEMAPHORE);

        qdev_realize(sem, NULL, &error_fatal);
        memory_region_add_subregion_overlap(
            pci_ram_stub_bar_mr(PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]), 0),
            HDX_FPGA_SEMAPHORE,
            hdx_ipc_semaphore_mr(HDX_IPC_SEMAPHORE(sem)), 2);
    }

    /*
     * BAR1 of the control FPGA (4 KiB at 0x7cc00000) is not plain RAM: it
     * holds the HSI comm registers of the two Gennum 9450 output scalers.
     * The stand-in gives RAM behind the BAR; the HSI model goes on top of
     * it, so the guest sees the scaler's registers (and the RAM below).
     */
    {
        DeviceState *hsi = qdev_new(TYPE_HSI_9450);

        qdev_realize(hsi, NULL, &error_fatal);
        s->hsi_9450 = HSI_9450(hsi);
        memory_region_add_subregion_overlap(
            pci_ram_stub_bar_mr(PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]),
                                HDX_FPGA_HSI_BAR),
            0, hsi_9450_mr(s->hsi_9450), 1);
        /*
         * Por encima del 9450, una sombra que sigue los mismos paquetes
         * HSI que el driver envia, para saber que modo quedo programado en
         * cada escalador (ver hdx_hsi_shadow): de ahi sale la geometria de
         * la superficie de cada salida.
         */
        hdx_hsi_shadow_init(s, hsi_9450_mr(s->hsi_9450));
        memory_region_add_subregion_overlap(
            pci_ram_stub_bar_mr(PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]),
                                HDX_FPGA_HSI_BAR),
            0, hdx_hsi_shadow_mr(s), 2);
    }

    /*
     * The infrared receiver of the control FPGA (BAR0 + 0x200C): a
     * register the guest reads, and that the host fills when a key of
     * the remote is pressed (the "ir-key" property).
     *
     * The priority is 2 (and not 1 like the other windows of the BAR0)
     * because the window of the RS-232 ports covers the WHOLE BAR0: it
     * is added later, and with the same priority it would be rendered
     * first and would shadow this register.  The guest would then read
     * zeros from 0x200C, the driver would never see the key and the
     * interrupt would stay asserted (the board would end in a reset by
     * the watchdog).
     */
    memory_region_init_io(&s->fpga_ir, NULL, &hdx_fpga_ir_ops, s,
                          "hdx-fpga-ir", HDX_FPGA_IR_SIZE);
    memory_region_add_subregion_overlap(
        pci_ram_stub_bar_mr(PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]), 0),
        HDX_FPGA_IR, &s->fpga_ir, 2);

    /*
     * OSD0ctrl / OSD1ctrl (BAR0 + 0xa008): prioridad 2 por lo mismo que el
     * IR (la ventana de los RS-232 cubre todo el BAR0).
     */
    memory_region_init_io(&s->fpga_osd_ctrl, NULL, &hdx_fpga_osd_ctrl_ops, s,
                          "hdx-fpga-osd-ctrl", HDX_FPGA_OSD_CTRL_SIZE);
    memory_region_add_subregion_overlap(
        pci_ram_stub_bar_mr(PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]), 0),
        HDX_FPGA_OSD_CTRL, &s->fpga_osd_ctrl, 2);
    qemu_register_reset(hdx_fpga_osd_ctrl_reset, s);
}

/*
 * Front panel / power microcontroller on SPI (spi1.1, "microdevice").
 * Frames are 4 bytes under one chip select; the reply is clocked out in the
 * same frame: R0 = status/version (bit 7 panel on, bits 6..0 version as
 * major<<4 | minor), R1 (bit 7 = power button released: the driver's
 * powerswitch_stat tests the byte it stores right after R0), R2, R3 = 0x06
 * ACK / 0x0F failure, which can only depend on B0..B2.
 * From Linux, B2's low nibble is ((B0 & 0x7f) + B1) & 0xf and B3 is 0xA5.
 * Answers like a unit with nothing pressed: version 3.2 (what CHURCHILL's
 * ike_micropgm.bin says), button released. Reverse-engineered from
 * spi_microdevice.ko; reflash mode and power control are not modelled.
 */
#define TYPE_HDX_MICRO "hdx-microdevice"
OBJECT_DECLARE_SIMPLE_TYPE(HdxMicroState, HDX_MICRO)

struct HdxMicroState {
    SSIPeripheral parent_obj;
    uint8_t tx[4];
    int idx;
};

static const uint8_t hdx_micro_status[3] = { 0x32, 0x80, 0x80 };

static uint32_t hdx_micro_transfer(SSIPeripheral *dev, uint32_t val)
{
    HdxMicroState *m = HDX_MICRO(dev);
    uint8_t r;

    if (m->idx >= 4) {
        return 0xff;
    }
    m->tx[m->idx] = val;
    if (m->idx < 3) {
        r = hdx_micro_status[m->idx];
    } else {
        bool ok = (m->tx[2] & 0xf) == (((m->tx[0] & 0x7f) + m->tx[1]) & 0xf);

        r = ok ? 0x06 : 0x0f;
        trace_hdx_micro_frame(m->tx[0], m->tx[1], m->tx[2], val, r);
    }
    m->idx++;
    return r;
}

static int hdx_micro_set_cs(SSIPeripheral *dev, bool select)
{
    HDX_MICRO(dev)->idx = 0;
    return 0;
}

static void hdx_micro_realize(SSIPeripheral *dev, Error **errp)
{
}

static void hdx_micro_class_init(ObjectClass *klass, const void *data)
{
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = hdx_micro_realize;
    k->transfer = hdx_micro_transfer;
    k->set_cs = hdx_micro_set_cs;
    k->cs_polarity = SSI_CS_LOW;
}

static const TypeInfo hdx_micro_info = {
    .name          = TYPE_HDX_MICRO,
    .parent        = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(HdxMicroState),
    .class_init    = hdx_micro_class_init,
};

static void hdx_micro_register(void)
{
    type_register_static(&hdx_micro_info);
}
type_init(hdx_micro_register)

/*
 * Placeholder for the HDX's userspace-driven I2C chips (FPGAs, video
 * encoders, EEPROMs...): answers at its address like the real part, so a bus
 * scan matches the real unit, and behaves as a 256-byte register file
 * (pointer byte first, auto-increment). Contents start at 0xff (blank).
 */
#define TYPE_HDX_I2C_STUB "hdx-i2c-stub"
OBJECT_DECLARE_SIMPLE_TYPE(HdxI2cStub, HDX_I2C_STUB)

struct HdxI2cStub {
    I2CSlave parent_obj;
    uint8_t init[256];          /* contents after reset */
    uint8_t regs[256];
    uint8_t ptr;
    bool addr_byte;
};

static int hdx_i2c_stub_event(I2CSlave *i2c, enum i2c_event event)
{
    HdxI2cStub *st = HDX_I2C_STUB(i2c);

    if (event == I2C_START_SEND) {
        st->addr_byte = true;
    }
    return 0;
}

static uint8_t hdx_i2c_stub_recv(I2CSlave *i2c)
{
    HdxI2cStub *st = HDX_I2C_STUB(i2c);

    return st->regs[st->ptr++];
}

static int hdx_i2c_stub_send(I2CSlave *i2c, uint8_t data)
{
    HdxI2cStub *st = HDX_I2C_STUB(i2c);

    if (st->addr_byte) {
        st->ptr = data;
        st->addr_byte = false;
    } else {
        st->regs[st->ptr++] = data;
    }
    return 0;
}

static void hdx_i2c_stub_reset(DeviceState *dev)
{
    HdxI2cStub *st = HDX_I2C_STUB(dev);

    memcpy(st->regs, st->init, sizeof(st->regs));
    st->ptr = 0;
    st->addr_byte = false;
}

static void hdx_i2c_stub_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = hdx_i2c_stub_event;
    k->recv = hdx_i2c_stub_recv;
    k->send = hdx_i2c_stub_send;
    device_class_set_legacy_reset(DEVICE_CLASS(klass), hdx_i2c_stub_reset);
}

static void hdx_i2c_stub_instance_init(Object *obj)
{
    memset(HDX_I2C_STUB(obj)->init, 0xff, sizeof(HDX_I2C_STUB(obj)->init));
}

static const TypeInfo hdx_i2c_stub_info = {
    .name          = TYPE_HDX_I2C_STUB,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(HdxI2cStub),
    .instance_init = hdx_i2c_stub_instance_init,
    .class_init    = hdx_i2c_stub_class_init,
};

static void hdx_i2c_stub_register(void)
{
    type_register_static(&hdx_i2c_stub_info);
}
type_init(hdx_i2c_stub_register)

/*
 * Declara la orientacion del panel en el EDID.
 *
 * El EDID base tiene cuatro descriptores de 18 bytes en 0x36, 0x48, 0x5a y
 * 0x6c.  El que lleva la etiqueta 0x00 es el "display descriptor", y su byte
 * 0x0f (bits 2:0) dice como esta montado el monitor:
 *
 *   0 = normal, 1 = 90° antihorario, 2 = 180°, 3 = 270° antihorario
 *
 * Es el mecanismo estandar por el que un monitor declara que esta girado, y
 * lo que el driver lee para llamar a drm_connector_set_panel_orientation().
 */
static void hdx_edid_set_orientation(uint8_t *edid, uint32_t orientation)
{
    uint8_t *d = edid + 0x6c;    /* el cuarto descriptor */
    unsigned int i;

    if (orientation > 3) {
        return;
    }

    d[0] = 0x00;                 /* reloj de pixel 0: no es un timing */
    d[1] = 0x00;
    d[2] = 0x00;
    d[3] = 0x00;
    d[4] = 0x00;                 /* etiqueta 0x00: display descriptor */
    for (i = 5; i < 0x10; i++) {
        d[i] = 0x00;
    }
    d[0x0f] = orientation & 0x07;
    d[0x10] = 0x00;
    d[0x11] = 0x00;              /* checksum del descriptor: 0 */

    /* checksum del bloque: la suma de los 128 bytes tiene que dar 0 */
    {
        unsigned int sum = 0;

        for (i = 0; i < 127; i++) {
            sum += edid[i];
        }
        edid[127] = (uint8_t)(0x100 - (sum & 0xff));
    }
}

/*
 * La ROM EDID del monitor, detras del Drake.
 *
 * En el HDX real la DDC de las tomas DVI-I no cuelga de ningun bus del SoC:
 * el Drake (0x59, canal 3 del PCA9544) la encamina al canal 3 segun su
 * registro 0x03 (DDC_CTRL): 1 = la DDC del monitor de MON1, 4 = la del de
 * MON2, 0 = ninguna, y entonces nadie contesta en 0x50 (medido en el
 * equipo, 2026-10-21).  El firmware y el driver ofdrm escriben
 * "ruta | (viejo & 0xb0)", leen el EDID y restauran el registro.
 *
 * Los EDID los genera qemu_edid_generate() (hw/display/edid-generate.c), el
 * mismo monitor que emulan los displays estandar de QEMU.  El modo
 * preferido es el que el driver programa en el 9450 de esa fuente, asi que
 * tiene que ser un modo que el 9450 conozca.
 */
#define TYPE_HDX_DRAKE_DDC "hdx-drake-ddc"
OBJECT_DECLARE_SIMPLE_TYPE(HdxDrakeDdc, HDX_DRAKE_DDC)

#define HDX_DRAKE_REG_DDC_CTRL  0x03
#define HDX_DRAKE_DDC_MON1      0x01
#define HDX_DRAKE_DDC_MON2      0x04

struct HdxDrakeDdc {
    I2CSlave parent_obj;
    HdxI2cVideo *drake;         /* el crossbar que encamina la DDC */
    int mon;                    /* el monitor de la transferencia en curso */
    uint8_t ptr;
    bool firstbyte;
};

/* El monitor cuya DDC encamina el Drake ahora (-1 = ninguno) */
static int hdx_drake_ddc_route(HdxDrakeDdc *s)
{
    switch (s->drake->regs[HDX_DRAKE_REG_DDC_CTRL] & 0x0f) {
    case HDX_DRAKE_DDC_MON1:
        return 0;
    case HDX_DRAKE_DDC_MON2:
        return 1;
    default:
        return -1;
    }
}

static int hdx_drake_ddc_event(I2CSlave *i2c, enum i2c_event event)
{
    HdxDrakeDdc *s = HDX_DRAKE_DDC(i2c);

    switch (event) {
    case I2C_START_SEND:
    case I2C_START_SEND_ASYNC:
    case I2C_START_RECV:
        s->mon = hdx_drake_ddc_route(s);
        if (s->mon < 0) {
            return -1;          /* sin ruta, la ROM no esta en el bus: NACK */
        }
        if (!hdx_monitor[s->mon].connected ||
            !hdx_monitor[s->mon].edid_len) {
            /*
             * Ruta hacia una toma sin monitor: del otro lado del cable no
             * hay ROM, nadie hace ACK en 0x50 (como el equipo real con la
             * toma vacia).
             */
            trace_hdx_monitor_ddc_nack(s->mon + 1);
            s->mon = -1;
            return -1;
        }
        if (event != I2C_START_RECV) {
            s->firstbyte = true;
        }
        break;
    default:
        break;
    }
    return 0;
}

static uint8_t hdx_drake_ddc_recv(I2CSlave *i2c)
{
    HdxDrakeDdc *s = HDX_DRAKE_DDC(i2c);
    uint8_t v;

    if (s->mon < 0) {
        return 0xff;
    }
    v = hdx_monitor[s->mon].edid[s->ptr % hdx_monitor[s->mon].edid_len];
    s->ptr++;
    return v;
}

static int hdx_drake_ddc_send(I2CSlave *i2c, uint8_t data)
{
    HdxDrakeDdc *s = HDX_DRAKE_DDC(i2c);

    if (s->firstbyte) {
        s->ptr = data;          /* el offset del EDID */
        s->firstbyte = false;
    }
    return 0;                   /* la ROM ignora el resto de escrituras */
}

static void hdx_drake_ddc_reset(DeviceState *dev)
{
    HdxDrakeDdc *s = HDX_DRAKE_DDC(dev);

    s->mon = -1;
    s->ptr = 0;
    s->firstbyte = false;
}

static void hdx_drake_ddc_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = hdx_drake_ddc_event;
    k->recv = hdx_drake_ddc_recv;
    k->send = hdx_drake_ddc_send;
    device_class_set_legacy_reset(DEVICE_CLASS(klass), hdx_drake_ddc_reset);
}

static const TypeInfo hdx_drake_ddc_info = {
    .name          = TYPE_HDX_DRAKE_DDC,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(HdxDrakeDdc),
    .class_init    = hdx_drake_ddc_class_init,
};

static void hdx_drake_ddc_register(void)
{
    type_register_static(&hdx_drake_ddc_info);
}
type_init(hdx_drake_ddc_register)

/* El checksum de un bloque de 128 bytes del EDID (la suma da 0) */
static void hdx_edid_checksum(uint8_t *blk)
{
    unsigned int sum = 0;

    for (unsigned int i = 0; i < 127; i++) {
        sum += blk[i];
    }
    blk[127] = (uint8_t)(0x100 - (sum & 0xff));
}

/*
 * Genera el EDID de un monitor con su modo preferido y su orientacion.
 * refresh_mhz = 0 es el de qemu_edid_generate (75 Hz).  analog: la entrada
 * de video del monitor es analogica (byte 20 bit 7 = 0), como el LG de MON1
 * del equipo real (byte 20 = 0x6a, salida-video-hdx-real).
 */
static void hdx_edid_monitor(uint8_t *edid, size_t size, uint32_t prefw,
                             uint32_t prefh, uint32_t refresh_mhz,
                             bool analog, const char *name,
                             uint32_t orientation)
{
    qemu_edid_info info = {
        .prefx = prefw,
        .prefy = prefh,
        .refresh_rate = refresh_mhz,
        .name = name,
    };

    qemu_edid_generate(edid, size, &info);
    if (analog) {
        edid[20] = 0x6a;        /* analogica, 0.7 V, sync separado y en verde */
        edid[24] = 0x0e;        /* RGB color, sRGB, timing preferido */
        hdx_edid_checksum(edid);
    }
    hdx_edid_set_orientation(edid, orientation);
}

/*
 * Carga el EDID del monitor de la salida "out" segun "spec":
 *   NULL                  el monitor de fabrica del emulador (MON1 1920x1080,
 *                         MON2 1024x768, digitales, como siempre)
 *   "WxH[@Hz][-analog|-digital]"  un monitor generado con ese modo
 *                         preferido (60 Hz si no se dice)
 *   "base64:<datos>"      el EDID tal cual (128 o 256 bytes)
 *   cualquier otra cosa   un fichero con el EDID (128 o 256 bytes)
 * La orientacion de output-rotation se declara en los EDID generados.
 */
static bool hdx_monitor_load_edid(unsigned int out, const char *spec,
                                  Error **errp)
{
    HdxMonitor *m = &hdx_monitor[out];
    uint8_t buf[HDX_EDID_MAX] = { 0 };
    g_autofree uint8_t *raw = NULL;
    size_t len = 0;
    unsigned int w, h, hz = 60;
    char tail[16] = "";
    int n;

    if (out == HDX_OUT_MON3) {
        if (spec && *spec) {
            error_setg(errp, "MON3 (RCA) has no DDC: it has no EDID");
            return false;
        }
        m->edid_len = 0;
        return true;
    }
    if (!spec || !*spec) {
        /*
         * A 60 Hz, como un monitor de verdad y como "WxH" sin "@Hz": con 0
         * qemu_edid_generate() pone el preferido a 75 Hz, ofdrm lo descarta
         * (solo deja 59-61 Hz) y hdx-mixer, sin preferido, toma el modo mas
         * grande del EDID (1920x1080) tambien en MON2: una segunda pantalla
         * 1080p que un monitor 1024x768 de verdad no pide, y con la que el
         * HDX emulado se quedaba sin RAM (make emulate, 2026-12-02).
         */
        hdx_edid_monitor(buf, 128, out == HDX_OUT_MON1 ? 1920 : 1024,
                         out == HDX_OUT_MON1 ? 1080 : 768, 60000, false, NULL,
                         hdx_output_rotation[out]);
        len = 128;
    } else if (g_str_has_prefix(spec, "base64:")) {
        raw = g_base64_decode(spec + 7, &len);
        if (len != 128 && len != 256) {
            error_setg(errp, "EDID of MON%u: %zu bytes (must be 128 or 256)",
                       out + 1, len);
            return false;
        }
        memcpy(buf, raw, len);
    } else if ((n = sscanf(spec, "%ux%u%15s", &w, &h, tail)) >= 2 &&
               g_ascii_isdigit(spec[0])) {
        const char *t = tail;
        bool analog = false;
        g_autofree char *name = NULL;

        if (*t == '@') {
            char *end;

            hz = strtoul(t + 1, &end, 10);
            t = end;
        }
        if (!strcmp(t, "-analog") || !strcmp(t, "-a")) {
            analog = true;
        } else if (*t && strcmp(t, "-digital") && strcmp(t, "-d")) {
            error_setg(errp, "EDID of MON%u: '%s' is not "
                       "WxH[@Hz][-analog|-digital]", out + 1, spec);
            return false;
        }
        if (w < 320 || h < 200 || w > 4095 || h > 4095 || hz < 24 ||
            hz > 240) {
            error_setg(errp, "EDID of MON%u: mode %ux%u@%u out of range",
                       out + 1, w, h, hz);
            return false;
        }
        name = g_strdup_printf("HDX %ux%u%s", w, h, analog ? " A" : "");
        hdx_edid_monitor(buf, 128, w, h, hz * 1000, analog, name,
                         hdx_output_rotation[out]);
        len = 128;
    } else {
        g_autoptr(GError) gerr = NULL;
        gchar *data = NULL;

        if (!g_file_get_contents(spec, &data, &len, &gerr)) {
            error_setg(errp, "EDID of MON%u: %s", out + 1, gerr->message);
            return false;
        }
        raw = (uint8_t *)data;
        if (len != 128 && len != 256) {
            error_setg(errp, "EDID of MON%u: '%s' has %zu bytes (must be 128 "
                       "or 256)", out + 1, spec, len);
            return false;
        }
        memcpy(buf, raw, len);
    }
    if (memcmp(buf, "\x00\xff\xff\xff\xff\xff\xff\x00", 8)) {
        error_setg(errp, "EDID of MON%u: no EDID header", out + 1);
        return false;
    }
    memcpy(m->edid, buf, sizeof(m->edid));
    m->edid_len = len;
    g_free(m->edid_spec);
    m->edid_spec = spec && *spec ? g_strdup(spec) : NULL;
    return true;
}

/*
 * Los chips I2C del HDX 7000 (CHURCHILL), donde estan MEDIDOS en el equipo
 * real con i2cdetect bajo Linux 6.12 (2026-10-21).  El device tree del
 * equipo (kerneltest/linux612/hdx-real.dts) los describe igual:
 *
 *   i2c@3000 (6.12: i2c-1): 0x50 (la EEPROM de placa), nada mas
 *   i2c@3100 (6.12: i2c-0): 0x3f, 0x48, 0x49 (LM75), 0x56 (IDPROM),
 *                           0x68 (DS1672), 0x70 (el mux PCA9544)
 *     canal 0 (i2c-2): nada
 *     canal 1 (i2c-3): Gipper 0x58, Knute 0x5a, 0x4b
 *     canal 2 (i2c-4): CH7303 0x75 (MON1) / 0x76 (MON2), THS7303 0x2c
 *                      (MON1) / 0x2d (MON2) -los amplificadores RGB de las
 *                      tomas DVI-I-, FS453 0x6a (MON3)
 *     canal 3 (i2c-5): Drake 0x59, y la ROM EDID 0x50 solo cuando el Drake
 *                      encamina la DDC de un monitor (reg 0x03 = 1 / 4)
 *
 * No hay ADV7171 (0x2a) ni ADV7401 (0x20/0x21) en ningun bus, ni AD9889.
 * El barrido viejo (captura-2026-10-15-buses.txt, kernel 2.6) veia el Drake
 * en el padre y los chips del canal 2 tambien en el canal 3: eran lecturas
 * fantasma del ultimo canal seleccionado (catalogo/18, E5).
 *
 * El firmware (i2c-vcfg-legacy / avc) abre "/dev/i2c-%d" con el segmento
 * de bus + 2, o sea segmento N = canal N del mux.  Sus tablas kSystemDesc
 * listan para churchill la tarjeta de monitor como {CH7303, bus 2},
 * {THS7303, bus 2}, {FPGA_DRAKE, bus 3}, {DDC_ROM_VOPC, bus 3}: coincide
 * con lo medido.  Lo que esas tablas dicen de otras placas (rsvlt/truman/
 * jfk/ike) no se modela: esta maquina es el HDX 7000.
 *
 * Nota sobre el mux: el driver Linux "pca954x" hace la transferencia en el
 * bus padre con el canal seleccionado, asi que los dispositivos del padre
 * se ven desde todos los canales (igual que en el HDX real).
 */
typedef struct {
    uint8_t addr;
    HdxVideoChipKind kind;
    const char *name;
} HdxVideoDev;

/* Canal 1 (i2c-3): el crossbar de las fuentes y el de la entrada */
static const HdxVideoDev hdx_video_ch1[] = {
    { 0x58, HDX_VIDEO_GIPPER,       "GIPPER"       },
    { 0x5a, HDX_VIDEO_KNUTE,        "KNUTE"        },
    { 0, 0, NULL },
};

/*
 * Canal 2 (i2c-4): los transmisores y amplificadores de las tomas DVI-I y
 * el FS453 de la RCA.  (El ADV7171 de la RCA no contesta en ningun bus.)
 */
static const HdxVideoDev hdx_video_ch2[] = {
    { 0x6a, HDX_VIDEO_FS453,        "FS453"        },
    { 0, 0, NULL },
};

static void hdx_i2c_create_video(I2CBus *bus, const HdxVideoDev *devs,
                                 const char *what)
{
    for (const HdxVideoDev *d = devs; d->name; d++) {
        I2CSlave *dev;

        qemu_log_mask(LOG_UNIMP,
                      "hdx-i2c: %s: %s en 0x%02x (segmento de bus)\n",
                      what, d->name, d->addr);
        dev = hdx_i2c_video_create(bus, d->addr, d->kind, d->name);
        if (d->kind == HDX_VIDEO_GIPPER) {
            mpc83xx.gipper = HDX_I2C_VIDEO(dev);
        }
    }
}

/* Un sensor de temperatura del ventilador (formato LM75) */
static void hdx_temp_sensor_create(I2CBus *bus, uint8_t addr)
{
    I2CSlave *idp = i2c_slave_create_simple(bus, TYPE_HDX_I2C_STUB, addr);
    HdxI2cStub *st = HDX_I2C_STUB(idp);

    /*
     * The firmware reads them with two I2C messages (write the register,
     * read two bytes), like the LM75 family does, so the guest's lm75
     * driver finds them.  The value is a plausible room temperature: the
     * LM75 format is 9 bits with 0.5 degree C per LSB, 0x2800 = 40 C.
     */
    memset(st->init, 0xff, sizeof(st->init));
    st->init[0] = 0x28;         /* temperature: 0x2800 = 40 C */
    st->init[1] = 0x00;
    st->init[2] = 0x00;         /* configuration register */
    device_cold_reset(DEVICE(idp));
}

static void hdx_i2c_create(I2CBus *bus, int controller)
{
    Mpc83xxState *s = &mpc83xx;
    I2CSlave *mux;
    I2CBus *cb;

    if (controller == 0) {
        /*
         * i2c@3000: solo la EEPROM de placa (0x50).  Su contenido no se ha
         * leido del equipo: se modela en blanco (0xff), como una EEPROM
         * sin programar, para que el barrido coincida.
         */
        i2c_slave_create_simple(bus, TYPE_HDX_I2C_STUB, 0x50);
        return;
    }
    s->i2c1 = bus;
    mux = i2c_slave_create_simple(bus, TYPE_PCA9544, 0x70);
    i2c_slave_create_simple(bus, "ds1672", 0x68);
    i2c_slave_create_simple(bus, TYPE_HDX_I2C_STUB, 0x3F);  /* DDC_MUX_SEL */
    /* Fan temperature sensors at 0x48 and 0x49 (the third is on channel 1) */
    hdx_temp_sensor_create(bus, 0x48);
    hdx_temp_sensor_create(bus, 0x49);
    /*
     * IDPROM_BRUTUS: Polycom's U-Boot reads its first 6 bytes to name
     * the DSP module ("hdamid"). This unit's environment says
     * DAVINCI_QTY3, which U-Boot's table matches as bytes 2-3 = 62 27
     * and byte 1 high nibble 0. Inferred from U-Boot, not read off the
     * chip (single reads on the real I2C-1 time out); rest left at 0,
     * as the partial read showed.
     */
    {
        I2CSlave *idp = i2c_slave_create_simple(bus, TYPE_HDX_I2C_STUB, 0x56);
        HdxI2cStub *st = HDX_I2C_STUB(idp);

        memset(st->init, 0, sizeof(st->init));
        st->init[2] = 0x62;
        st->init[3] = 0x27;
        device_cold_reset(DEVICE(idp));
    }

    /* Canal 0 (i2c-2): no contesta nadie. */

    /*
     * Canal 1 (i2c-3): Gipper y Knute, y 0x4b, que el firmware lee como el
     * tercer sensor de temperatura del ventilador (chip sin identificar).
     */
    cb = pca954x_i2c_get_bus(mux, 1);
    hdx_i2c_create_video(cb, hdx_video_ch1, "i2c-3");
    hdx_temp_sensor_create(cb, 0x4b);

    /* Canal 2 (i2c-4): las tomas DVI-I (MON1, MON2) y la RCA (MON3) */
    cb = pca954x_i2c_get_bus(mux, 2);
    s->ch7303[0] = HDX_I2C_VIDEO(hdx_i2c_video_create(cb, 0x75,
                                     HDX_VIDEO_MON_DVI, "CH7303 MON1"));
    s->ch7303[1] = HDX_I2C_VIDEO(hdx_i2c_video_create(cb, 0x76,
                                     HDX_VIDEO_MON_DVI, "CH7303 MON2"));
    s->ths7303[0] = HDX_I2C_VIDEO(hdx_i2c_video_create(cb, 0x2c,
                                     HDX_VIDEO_GENERIC, "THS7303 MON1"));
    s->ths7303[1] = HDX_I2C_VIDEO(hdx_i2c_video_create(cb, 0x2d,
                                     HDX_VIDEO_GENERIC, "THS7303 MON2"));
    hdx_i2c_create_video(cb, hdx_video_ch2, "i2c-4");

    /*
     * Canal 3 (i2c-5): el Drake, y detras de el la DDC de los monitores de
     * MON1 y MON2 (la RCA no tiene DDC).  El EDID lleva el modo preferido
     * y la orientacion de cada monitor.
     */
    cb = pca954x_i2c_get_bus(mux, 3);
    s->drake = HDX_I2C_VIDEO(hdx_i2c_video_create(cb, 0x59, HDX_VIDEO_DRAKE,
                                                  "DRAKE"));
    {
        I2CSlave *rom = i2c_slave_new(TYPE_HDX_DRAKE_DDC, 0x50);
        HdxDrakeDdc *ddc = HDX_DRAKE_DDC(rom);

        ddc->drake = s->drake;
        /*
         * Los EDID se (re)generan aqui porque la orientacion
         * (output-rotation) puede haberse dado despues del monitor.
         */
        for (unsigned int i = 0; i < HDX_NUM_OUTPUTS; i++) {
            g_autofree char *spec = g_strdup(hdx_monitor[i].edid_spec);

            hdx_monitor_load_edid(i, spec, &error_fatal);
        }
        i2c_slave_realize_and_unref(rom, cb, &error_abort);
    }
}


static void mpc83xx_init(MachineState *ms)
{
    Mpc83xxState *s = &mpc83xx;
    MemoryRegion *sysmem = get_system_memory();
    Mpc83xxBootInfo *bi;
    PowerPCCPU *cpu;
    CPUPPCState *env;
    DeviceState *ipic;
    HdxMsgUnitState *msg_unit;
    void *fdt = NULL;
    int fdt_size = 0;
    hwaddr kernel_end, initrd_base = 0, initrd_size = 0;
    int i;

    if (ms->ram_size > 2 * GiB) {
        error_report("RAM size more than 2 GiB is not supported");
        exit(1);
    }

    cpu = POWERPC_CPU(cpu_create(ms->cpu_type));
    env = &cpu->env;
    if (PPC_INPUT(env) != PPC_FLAGS_INPUT_6xx) {
        error_report("incompatible CPU, only 6xx bus (e300) supported");
        exit(1);
    }
    cpu_ppc_tb_init(env, TB_FREQ_HZ);
    qemu_register_reset(mpc83xx_cpu_reset, cpu);

    memory_region_add_subregion(sysmem, 0, ms->ram);

    s->firmware = !ms->kernel_filename && drive_get(IF_PFLASH, 0, 0);

    /* Device tree first: it tells us where IMMR lives */
    if (s->firmware) {
        /* U-Boot passes the device tree; nothing to prepare here */
    } else if (ms->dtb) {
        fdt = load_device_tree(ms->dtb, &fdt_size);
        if (!fdt) {
            error_report("could not load device tree '%s'", ms->dtb);
            exit(1);
        }
    } else if (ms->kernel_filename) {
        fdt = mpc83xx_create_fdt(ms, &fdt_size);
    }
    if (s->firmware) {
        s->immr_base = MPC83XX_IMMR_BASE_RESET;
    } else {
        s->immr_base = fdt ? mpc83xx_fdt_immr_base(fdt)
                           : MPC83XX_IMMR_BASE_DEFAULT;
    }

    /*
     * IMMR: registers we don't model read back what was written (firmware
     * programs LAWs, LBC, DDR... and checks them) and show up in -d unimp.
     */
    memory_region_init(&s->immr, NULL, "immr", MPC83XX_IMMR_SIZE);
    memory_region_add_subregion_overlap(sysmem, s->immr_base, &s->immr, 1);
    s->immr_regs = g_new0(uint32_t, MPC83XX_IMMR_SIZE / 4);
    memory_region_init_io(&s->immr_regs_mr, NULL, &immr_regs_ops, s,
                          "immr-regs", MPC83XX_IMMR_SIZE);
    memory_region_add_subregion_overlap(&s->immr, 0, &s->immr_regs_mr, -1000);

    /*
     * Outside IMMR: PCI windows and local bus chip selects (flash, CF,
     * FPGAs...) depend on the board; log them so they can be identified.
     */
    create_unimplemented_device("bus", 0x70000000, 0x90000000);

    if (s->firmware) {
        DriveInfo *di = drive_get(IF_PFLASH, 0, 0);

        /*
         * 16-bit Intel-style (command set 0001) CFI flash, 128 KiB blocks:
         * the HDX kernel only has the Intel CFI driver, and its 128 KiB
         * UBOOTENV partition is one block. IDs: Intel 28F640J3 (8 MiB),
         * with its 32-byte write buffer (Polycom's U-Boot 1.2.0 can't
         * program through QEMU's default 2 KiB one).
         */
        DeviceState *fl = qdev_new(TYPE_PFLASH_CFI01);

        if (di) {
            qdev_prop_set_drive(fl, "drive", blk_by_legacy_dinfo(di));
        }
        qdev_prop_set_uint32(fl, "num-blocks", FLASH_SIZE / FLASH_SECTOR_SIZE);
        qdev_prop_set_uint64(fl, "sector-length", FLASH_SECTOR_SIZE);
        qdev_prop_set_uint8(fl, "width", 2);
        qdev_prop_set_bit(fl, "big-endian", true);
        qdev_prop_set_uint16(fl, "id0", 0x0089);
        qdev_prop_set_uint16(fl, "id1", 0x0017);
        qdev_prop_set_uint8(fl, "writeblock-log2", 5);
        qdev_prop_set_string(fl, "name", "flash");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(fl), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(fl), 0, FLASH_BASE);
        memory_region_init_ram(&s->init_ram, NULL, "init-ram", INIT_RAM_SIZE,
                               &error_fatal);
        memory_region_add_subregion(sysmem, INIT_RAM_BASE, &s->init_ram);
        memory_region_init_ram(&s->init_ram_polycom, NULL, "init-ram-polycom",
                               INIT_RAM_SIZE, &error_fatal);
        memory_region_add_subregion(sysmem, INIT_RAM_POLYCOM,
                                    &s->init_ram_polycom);
    }

    memory_region_init_io(&s->sysconf, NULL, &sysconf_ops, s, "sysconf",
                          IMMR_SYSCONF_SIZE);
    memory_region_add_subregion(&s->immr, IMMR_SYSCONF, &s->sysconf);

    memory_region_init_io(&s->reset, NULL, &reset_ops, s, "reset",
                          IMMR_RESET_SIZE);
    memory_region_add_subregion(&s->immr, IMMR_RESET, &s->reset);

    /* System watchdog at IMMR+0x200 */
    s->wdt_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mpc83xx_wdt_expired, s);
    memory_region_init_io(&s->wdt, NULL, &wdt_ops, s, "mpc83xx-wdt", 0x10);
    memory_region_add_subregion(&s->immr, 0x200, &s->wdt);

    /* Real Time Clock at IMMR+0x300 */
    memory_region_init_io(&s->rtc, NULL, &rtc_ops, s, "mpc83xx-rtc", 0x18);
    memory_region_add_subregion(&s->immr, 0x300, &s->rtc);

    memory_region_init_io(&s->gpio1, NULL, &gpio1_ops, s, "gpio1",
                          IMMR_GPIO_SIZE);
    memory_region_add_subregion(&s->immr, IMMR_GPIO1, &s->gpio1);

    ipic = qdev_new(TYPE_FSL_IPIC);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(ipic), &error_fatal);
    memory_region_add_subregion(&s->immr, IMMR_IPIC,
                                sysbus_mmio_get_region(SYS_BUS_DEVICE(ipic), 0));
    sysbus_connect_irq(SYS_BUS_DEVICE(ipic), 0,
                       qdev_get_gpio_in(DEVICE(cpu), PPC6xx_INPUT_INT));

    /*
     * The message unit of the SoC (IMMR + 0x8068): the doorbell a DSP
     * rings to tell the host "I have data for you".  It raises the IPIC
     * vector 69, the one the firmware's ipc.ko registers
     * [re/out/ipc.c:260-268].
     */
    {
        DeviceState *mu = qdev_new(TYPE_HDX_MSG_UNIT);
        SysBusDevice *mub = SYS_BUS_DEVICE(mu);

        sysbus_realize_and_unref(mub, &error_fatal);
        memory_region_add_subregion(&s->immr, IMMR_MSG_UNIT,
                                    sysbus_mmio_get_region(mub, 0));
        sysbus_connect_irq(mub, 0, qdev_get_gpio_in(ipic,
                                                     IPIC_VEC_MSG_UNIT));
        msg_unit = HDX_MSG_UNIT(mu);
    }

    /*
     * The two interrupts the board's simple devices raise: the GPIO1
     * cascade (the factory restore button is GPIO1[6]) and the control
     * FPGA (which multiplexes the infrared receiver on the external
     * interrupt 1).
     */
    s->gpio1_irq = qdev_get_gpio_in(ipic, IPIC_VEC_GPIO1);
    s->fpga_ir_irq = qdev_get_gpio_in(ipic, IPIC_VEC_FPGA);

    for (i = 0; i < 2; i++) {
        if (serial_hd(i)) {
            serial_mm_init(&s->immr, i ? IMMR_DUART1 : IMMR_DUART0, 0,
                           qdev_get_gpio_in(ipic, i ? IPIC_VEC_UART2
                                                    : IPIC_VEC_UART1),
                           CSB_FREQ_HZ / 16, serial_hd(i), DEVICE_BIG_ENDIAN);
        }
    }

    for (i = 0; i < 2; i++) {
        DeviceState *dev = qdev_new(TYPE_ETSEC_COMMON);
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
        int vec = i ? IPIC_VEC_TSEC2_TX : IPIC_VEC_TSEC1_TX;
        int j;

        qemu_configure_nic_device(dev, true, NULL);
        /*
         * One PHY per TSEC; TSEC1's is at MII address 1 on the HDX (the
         * board's U-Boot patches the DTB's "reg" to 1, see the fixup).
         */
        qdev_prop_set_int32(dev, "phy-address", i + HDX_TSEC1_PHY_ADDR);
        /*
         * The real unit's PHY ID: Micrel 0x00221430 (read over MDIO on an
         * HDX 7000; our U-Boot patch adds it to the tsec driver's table).
         */
        qdev_prop_set_uint32(dev, "phy-id", HDX_PHY_ID);
        sysbus_realize_and_unref(sbd, &error_fatal);
        s->tsec[i] = ETSEC_COMMON(dev);
        memory_region_add_subregion(&s->immr, i ? IMMR_TSEC2 : IMMR_TSEC1,
                                    sysbus_mmio_get_region(sbd, 0));
        for (j = 0; j < 3; j++) {       /* tx, rx, err */
            sysbus_connect_irq(sbd, j, qdev_get_gpio_in(ipic, vec + j));
        }
    }

    {
        DriveInfo *di = drive_get(IF_IDE, 0, 0);

        if (di) {
            DeviceState *dev = qdev_new(TYPE_MMIO_IDE);
            SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

            qdev_prop_set_uint32(dev, "shift", 1);
            /* mmio-ide latches its IRQ at realize time: connect it first */
            sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(ipic, IPIC_VEC_IRQ7));
            sysbus_realize_and_unref(sbd, &error_fatal);
            memory_region_add_subregion_overlap(sysmem, LBC_CF_BASE,
                                                sysbus_mmio_get_region(sbd, 0),
                                                1);
            memory_region_add_subregion_overlap(sysmem, LBC_CF_CTL,
                                                sysbus_mmio_get_region(sbd, 1),
                                                1);
            mmio_ide_init_drives(dev, di, NULL);
        }
    }

    /* PCI1 */
    {
        DeviceState *dev = qdev_new(TYPE_MPC83XX_PCI_HOST);
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
        PCIBus *bus;
        MemoryRegion *win;

        sysbus_realize_and_unref(sbd, &error_fatal);
        memory_region_add_subregion(&s->immr, IMMR_PCI1_CFG,
                                    sysbus_mmio_get_region(sbd, 0));
        memory_region_add_subregion(&s->immr, IMMR_PCI1_CFG + 4,
                                    sysbus_mmio_get_region(sbd, 1));

        win = g_new(MemoryRegion, 3);
        memory_region_init_alias(&win[0], NULL, "pci-mem-win",
                                 sysbus_mmio_get_region(sbd, 2),
                                 PCI_MEM_BASE, PCI_MEM_SIZE);
        memory_region_add_subregion(sysmem, PCI_MEM_BASE, &win[0]);
        memory_region_init_alias(&win[1], NULL, "pci-pmem-win",
                                 sysbus_mmio_get_region(sbd, 2),
                                 PCI_PMEM_BASE, PCI_PMEM_SIZE);
        memory_region_add_subregion(sysmem, PCI_PMEM_BASE, &win[1]);
        /*
         * The I/O space of the bus is not reachable from the core: there
         * is no PCILAW for it (see no_law_ops).  The space itself is still
         * there for the BARs that the firmware assigns.
         */
        memory_region_init_io(&win[2], NULL, &no_law_ops,
                              (void *)"pci-io-win", "pci-io-win-no-law",
                              PCI_IOWIN_SIZE);
        memory_region_add_subregion(sysmem, PCI_IOWIN_BASE, &win[2]);

        /*
         * The PCI interrupts of the board: external IRQ6 of the IPIC, the
         * vector 22, which is the one the board's device tree maps the
         * INTA of the PCI hierarchy to
         * (interrupt-map = <0x8000 0x00 0x00 0x01 0x01 0x16 0x08>;
         * kerneltest/linux612/g3-fb.dts, and dtb/g3.dtb, the tree the HDX
         * ships).
         *
         * On a PCI bus every slot shares the INTA#..INTD# nets, so the
         * board has a single PCI interrupt: the four lines of the root
         * complex (which the model swizzles by slot, see
         * mpc83xx_pci_map_irq()) all end up in that one vector.  They
         * have to be OR'ed among themselves: a qemu_irq input keeps the
         * last level it was given, it does not add the lines up.
         */
        {
            HdxPciIrqHub *hub = g_new0(HdxPciIrqHub, 1);

            hub->s = s;
            hub->out = qdev_get_gpio_in(ipic, IPIC_VEC_IRQ6);
            for (i = 0; i < HDX_PCI_NR_INT_LINES; i++) {
                HdxPciIrqLine *line = g_new0(HdxPciIrqLine, 1);

                line->hub = hub;
                line->n = i;
                sysbus_connect_irq(sbd, i,
                                   qemu_allocate_irq(hdx_pci_irq_line, line,
                                                     1));
            }
        }

        bus = PCI_HOST_BRIDGE(dev)->bus;
        hdx_pci_create(s, bus, msg_unit);
    }

    /*
     * The RS-232 UARTs of the FPGAs.  The registers of the eight ports of
     * the control FPGA (the main camera, the three PTZ cameras and the four
     * standard serial ports) are in the BAR0 of that FPGA, where the
     * vendor's fpgaserial_mod.ko looks for them.  The two ports of the
     * Brio FPGA have a window of their own.
     */
    {
        DeviceState *uart = qdev_new(TYPE_HDX_FPGA_UART);
        SysBusDevice *usbd = SYS_BUS_DEVICE(uart);

        if (mpc83xx_camera_family) {
            qdev_prop_set_string(uart, "camera-family",
                                 mpc83xx_camera_family);
        }
        if (mpc83xx_camera_bad_length) {
            object_property_set_bool(OBJECT(uart), "camera-bad-length",
                                     true, &error_abort);
        }

        sysbus_realize_and_unref(usbd, &error_fatal);
        memory_region_add_subregion_overlap(
            pci_ram_stub_bar_mr(PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]), 0), 0,
            sysbus_mmio_get_region(usbd, 0), 1);
        memory_region_add_subregion(sysmem, HDX_FPGA_UART_BRIO_BASE,
                                    sysbus_mmio_get_region(usbd, 1));
        sysbus_connect_irq(usbd, 0,
                           qdev_get_gpio_in(ipic, IPIC_VEC_FPGA_UART));
    }

    /* I2C */
    for (i = 0; i < 2; i++) {
        DeviceState *dev = qdev_new("mpc-i2c");
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        sysbus_realize_and_unref(sbd, &error_fatal);
        memory_region_add_subregion(&s->immr, i ? IMMR_I2C1 : IMMR_I2C0,
                                    sysbus_mmio_get_region(sbd, 0));
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(ipic, i ? IPIC_VEC_I2C1
                                                            : IPIC_VEC_I2C0));
        hdx_i2c_create(I2C_BUS(qdev_get_child_bus(dev, "i2c")), i);
    }

    /* SPI: PGA2320 volume control and the front panel microcontroller */
    {
        DeviceState *dev = qdev_new(TYPE_MPC83XX_SPI);
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        sysbus_realize_and_unref(sbd, &error_fatal);
        memory_region_add_subregion(&s->immr, IMMR_SPI,
                                    sysbus_mmio_get_region(sbd, 0));
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(ipic, IPIC_VEC_SPI));
        s->spi = MPC83XX_SPI(dev);
        {
            DeviceState *micro = ssi_create_peripheral(s->spi->bus,
                                                       TYPE_HDX_MICRO);

            s->micro_cs = qdev_get_gpio_in_named(micro, SSI_GPIO_CS, 0);
            qemu_set_irq(s->micro_cs, 1);       /* deselected */
        }
    }

    /* DMA controller: ipc.ko flushes fb0 with it */
    {
        DeviceState *dev = qdev_new(TYPE_FSL_ELO_DMA);
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

        sysbus_realize_and_unref(sbd, &error_fatal);
        memory_region_add_subregion(&s->immr, IMMR_DMA,
                                    sysbus_mmio_get_region(sbd, 0));
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(ipic, IPIC_VEC_DMA));
    }

    /*
     * Display: las TRES salidas de monitor del HDX (MON1, MON2, MON3).
     *
     * Cada consola ve la fuente que el crossbar le asigna, que es lo que
     * programa el driver ofdrm (el registro MONx del Drake): MON1 ve MAIN
     * (el OSD0, que es el BAR2 de la FPGA de control), MON2 ve SEC (el OSD1,
     * el BAR3) y MON3 (la salida SD) ve SEC tambien.  Cada consola compone
     * su superficie con la rotacion que declare el monitor en su EDID.
     */
    s->ddr_fb_reserved = ms->ram_size >= FB_BASE + FB_WIDTH * FB_HEIGHT * 4;
    if (s->fb_source_ddr) {
        /* modo de depuración: la consola mira el frame buffer en DDR */
        if (s->ddr_fb_reserved) {
            uint8_t *ddr_fb = (uint8_t *)memory_region_get_ram_ptr(ms->ram) +
                              FB_BASE;

            s->src_ptr[0] = ddr_fb;
            s->src_ptr[1] = ddr_fb;
        } else {
            warn_report("RAM < 256 MiB: no DDR frame buffer at 0x%" PRIx64
                        ", display disabled", (uint64_t)FB_BASE);
        }
    } else {
        /*
         * MON1 = BAR2 (0x70000000): la fuente MAIN (adonde va ipc.ko con
         * offset=0, lo que dibuja el initrd de prueba), asi la ventana
         * principal tiene contenido.
         * MON2 = BAR3 (0x71000000) y MON3 = BAR3: la fuente SEC (el dispmon
         * de U-Boot).  MON2 ve SEC porque es lo que programa el crossbar
         * (el driver pone MON2 en la fuente SEC), de modo que las dos
         * fuentes se ven en consolas distintas.
         */
        /*
         * La memoria OSD de cada plano, detras de su BAR: la ventana de
         * 8 MB paginada por OSD0ctrl/OSD1ctrl y la otra mitad lineal (ver
         * hdx_osd_page_offset()).  Lo que escanea el 9450 es esta memoria.
         */
        for (i = 0; i < 2; i++) {
            MemoryRegion *bar = pci_ram_stub_bar_mr(
                PCI_RAM_STUB(s->pci_fn[HDX_FPGA_FN]), HDX_FPGA_VIDEO_BAR + i);
            g_autofree char *n = g_strdup_printf("hdx-fpga-osd%u", i);
            g_autofree char *nw = g_strdup_printf("hdx-fpga-osd%u-page", i);
            g_autofree char *nh = g_strdup_printf("hdx-fpga-osd%u-hi", i);

            memory_region_init_ram(&s->osd_mem[i], NULL, n,
                                   HDX_FPGA_OSD_SIZE, &error_fatal);
            memory_region_init_alias(&s->osd_win[i], NULL, nw, &s->osd_mem[i],
                                     hdx_osd_page_offset(s->osd_ctrl[i]),
                                     HDX_FPGA_OSD_WIN);
            memory_region_init_alias(&s->osd_hi[i], NULL, nh, &s->osd_mem[i],
                                     HDX_FPGA_OSD_WIN,
                                     HDX_FPGA_OSD_SIZE - HDX_FPGA_OSD_WIN);
            memory_region_add_subregion_overlap(bar, 0, &s->osd_win[i], 3);
            memory_region_add_subregion_overlap(bar, HDX_FPGA_OSD_WIN,
                                                &s->osd_hi[i], 3);
            s->src_ptr[i] = memory_region_get_ram_ptr(&s->osd_mem[i]);
        }
        s->osd_paged = true;
    }
    /*
     * Las tres consolas cuelgan de la FPGA de control, cada una con su
     * "head".  La salida principal se crea la primera, para que sea la
     * consola 0 (la que sale por el screendump del QMP y la primera del VNC).
     */
    for (int pass = 0; pass < 2; pass++) {
        for (i = 0; i < ARRAY_SIZE(s->out); i++) {
            bool primary = (i == hdx_primary_output);

            if ((pass == 0) != primary) {
                continue;
            }
            s->out[i].s = s;
            s->out[i].index = i;
            /*
             * La fuente de cada salida es la que le asigna el crossbar (el
             * driver ofdrm programa el registro MONx del Drake): MON1 ve
             * MAIN (OSD0 = BAR2, el 9450 #0) y MON2 y MON3 ven la SEC
             * (OSD1 = BAR3, el 9450 #1).
             */
            s->out[i].src = (i == HDX_OUT_MON1) ? 0 : 1;
            s->out[i].fb_ptr = s->src_ptr[s->out[i].src];
            if (!s->out[i].fb_ptr) {
                continue;
            }
            s->out[i].rotation = hdx_output_rotation[i] & 3;
            s->out[i].con = qemu_graphic_console_create(
                                DEVICE(s->pci_fn[HDX_FPGA_FN]), i,
                                &mpc83xx_fb_ops, &s->out[i]);
            if (s->out[i].rotation) {
                info_report("mpc83xx: la salida MON%u se presenta girada "
                            "%u grados", i + 1, s->out[i].rotation * 90);
            }
        }
    }

    if (s->firmware) {
        return;                 /* U-Boot does the rest */
    }
    if (!ms->kernel_filename) {
        error_report("no -kernel and no flash (-drive if=pflash) given");
        exit(1);
    }

    /* Emulate U-Boot's bootm */
    bi = g_new0(Mpc83xxBootInfo, 1);
    env->load_info = bi;
    kernel_end = mpc83xx_load_kernel(ms, bi);

    if (ms->initrd_filename) {
        ssize_t sz;

        initrd_base = ROUND_UP(kernel_end, 64 * KiB);
        sz = load_image_targphys(ms->initrd_filename, initrd_base,
                                 ms->ram_size - initrd_base, &error_fatal);
        initrd_size = sz;
        kernel_end = initrd_base + initrd_size;
    }

    mpc83xx_fixup_fdt(ms, fdt, initrd_base, initrd_size);
    fdt_pack(fdt);
    fdt_size = fdt_totalsize(fdt);

    bi->dtb_addr = ROUND_UP(kernel_end + 64 * KiB, 64 * KiB);
    bi->stack = bi->dtb_addr - 16;
    if (bi->dtb_addr + fdt_size > BOOTMAP_SIZE) {
        warn_report("DTB at 0x%" HWADDR_PRIx " is beyond the first %d MiB; "
                    "the kernel may not be able to reach it",
                    bi->dtb_addr, (int)(BOOTMAP_SIZE / MiB));
    }
    rom_add_blob_fixed("dtb", fdt, fdt_size, bi->dtb_addr);

    /* for 'dumpdtb' */
    g_free(ms->fdt);
    ms->fdt = fdt;
}

static void pci_fw_cfg(PCIDevice *d, uint32_t addr, uint32_t val, int len)
{
    pci_host_config_write_common(d, addr, pci_config_size(d), val, len);
}

static void pci_fw_set_bar(PCIDevice *d, int bar, uint32_t addr)
{
    pci_host_config_write_common(d, PCI_BASE_ADDRESS_0 + bar * 4,
                                 pci_config_size(d), addr, 4);
}

/* What U-Boot leaves behind: BARs assigned, memory decoding + mastering on */
static void mpc83xx_machine_reset(MachineState *ms, ResetType type)
{
    Mpc83xxState *s = &mpc83xx;

    qemu_devices_reset(type);

    s->reset_regs[0] = RCWL_DEFAULT;        /* RCWLR */
    s->reset_regs[1] = RCWH_DEFAULT;        /* RCWHR */
    s->immr_regs[IMMR_CLK_SPMR / 4] = SPMR_DEFAULT;
    memset(s->gpio1_regs, 0, sizeof(s->gpio1_regs));
    s->gpio1_last_pins = gpio1_pins(s);
    s->fpga_ir_reg = 0;
    s->fpga_ir_pending = false;
    if (s->firmware) {
        s->immr_base = MPC83XX_IMMR_BASE_RESET;
        memory_region_set_address(&s->immr, s->immr_base);
    } else {
        /*
         * Direct kernel boot: leave what Polycom's U-Boot leaves behind, as
         * read off a real HDX 7000 (docs/hdx-fisico).
         */
        static const struct { uint32_t off, val; } hdx_uboot_regs[] = {
            { 0x0020, 0xFF800000 }, { 0x0024, 0x80000016 },  /* LBLAW0 flash */
            { 0x0028, 0xF0000000 }, { 0x002C, 0x80000010 },  /* LBLAW1 CF */
            { 0x0060, 0x80000000 }, { 0x0064, 0x8000001D },  /* PCILAW0 */
            { 0x0068, 0x70000000 }, { 0x006C, 0x8000001B },  /* PCILAW1 */
            /* PCI outbound windows: memory, I/O (1 MiB), memory */
            { 0x8400, 0x00080000 }, { 0x8408, 0x00080000 },  /* POTAR0/POBAR0 */
            { 0x8410, 0xA00C0000 },                          /* POCMR0 */
            { 0x8418, 0x00000000 }, { 0x8420, 0x000E2000 },  /* POTAR1/POBAR1 */
            { 0x8428, 0xC00FF000 },                          /* POCMR1 */
            { 0x8430, 0x00070000 }, { 0x8438, 0x00070000 },  /* POTAR2/POBAR2 */
            { 0x8440, 0x800F0000 },                          /* POCMR2 */
            { 0x00A0, 0x00000000 }, { 0x00A4, 0x8000001B },  /* DDRLAW0 */
            { 0x0A04, 0xF0F00002 },                          /* OCCR */
            { 0x0A08, 0xFFFFFFFF },                          /* SCCR */
            { 0x5000, 0xFF801001 }, { 0x5004, 0xFF806FF7 },  /* BR0/OR0 */
            { 0x5008, 0xF0001081 }, { 0x500C, 0xFFFFC100 },  /* BR1/OR1 */
            { 0x5010, 0xF00110A1 }, { 0x5014, 0xFFFFC100 },  /* BR2/OR2 */
            { 0x50D4, 0x80010004 },                          /* LCRR */
        };

        /*
         * Polycom's U-Boot leaves the I2C mux on channel 0 (control 0x04):
         * the HDX kernel's pca954x driver skips the first selection of
         * channel 0 (seen tracing the mux), so FPGA_DRAKE at 0x59 is only
         * reachable if it's already selected, as on the real unit.
         */
        if (!i2c_start_send(s->i2c1, 0x70)) {
            i2c_send(s->i2c1, 0x04);
            i2c_end_transfer(s->i2c1);
        }

        for (int i = 0; i < ARRAY_SIZE(hdx_uboot_regs); i++) {
            uint32_t off = hdx_uboot_regs[i].off;

            if (off < IMMR_SYSCONF_SIZE) {
                s->sysconf_regs[off / 4] = hdx_uboot_regs[i].val;
            } else {
                s->immr_regs[off / 4] = hdx_uboot_regs[i].val;
            }
        }
    }

    for (int i = 0; i < ARRAY_SIZE(hdx_pci_bridges); i++) {
        const HdxPciBridge *b = &hdx_pci_bridges[i];
        PCIDevice *d = s->pci_bridge[i];

        pci_fw_cfg(d, PCI_PRIMARY_BUS, 0, 1);
        pci_fw_cfg(d, PCI_SECONDARY_BUS, b->secondary, 1);
        pci_fw_cfg(d, PCI_SUBORDINATE_BUS, b->secondary, 1);
        pci_fw_cfg(d, PCI_IO_BASE, ((b->io_base >> 8) & 0xf0) | 1, 1);
        pci_fw_cfg(d, PCI_IO_LIMIT, ((b->io_limit >> 8) & 0xf0) | 1, 1);
        pci_fw_cfg(d, PCI_IO_BASE_UPPER16, b->io_base >> 16, 2);
        pci_fw_cfg(d, PCI_IO_LIMIT_UPPER16, b->io_limit >> 16, 2);
        pci_fw_cfg(d, PCI_MEMORY_BASE, (b->mem_base >> 16) & 0xfff0, 2);
        pci_fw_cfg(d, PCI_MEMORY_LIMIT, (b->mem_limit >> 16) & 0xfff0, 2);
        pci_fw_cfg(d, PCI_PREF_MEMORY_BASE,
                   ((b->pref_base >> 16) & 0xfff0) | 1, 2);
        pci_fw_cfg(d, PCI_PREF_MEMORY_LIMIT,
                   ((b->pref_limit >> 16) & 0xfff0) | 1, 2);
        pci_fw_cfg(d, PCI_PREF_BASE_UPPER32, 0, 4);
        pci_fw_cfg(d, PCI_PREF_LIMIT_UPPER32, 0, 4);
        pci_fw_cfg(d, PCI_COMMAND, PCI_COMMAND_IO | PCI_COMMAND_MEMORY |
                   PCI_COMMAND_MASTER, 2);
    }
    for (int i = 0; i < ARRAY_SIZE(hdx_pci_fns); i++) {
        const HdxPciFn *f = &hdx_pci_fns[i];
        bool has_io = false;

        for (int b = 0; b < 6; b++) {
            if (f->bar[b].size) {
                pci_fw_set_bar(s->pci_fn[i], b, f->bar[b].addr);
                has_io |= f->bar[b].flags & HDX_BAR_IO;
            }
        }
        pci_fw_cfg(s->pci_fn[i], PCI_COMMAND,
                   (has_io ? PCI_COMMAND_IO : 0) | PCI_COMMAND_MEMORY |
                   PCI_COMMAND_MASTER, 2);
    }
}

/*
 * La rotacion de cada salida de video, en grados antihorarios (0, 90, 180 o
 * 270), con el formato "MON1:MON2:MON3" (por defecto "0:0:0").
 *
 * El HDX no tiene hardware de rotacion: esto es lo que el emulador hace con
 * la superficie de cada consola, y lo que el monitor declara en su EDID (el
 * driver lo lee y lo publica como la propiedad "panel orientation").
 */
static char *hdx_rotation_get(Object *obj, Error **errp)
{
    return g_strdup_printf("%u:%u:%u",
                            hdx_output_rotation[HDX_OUT_MON1] * 90,
                            hdx_output_rotation[HDX_OUT_MON2] * 90,
                            hdx_output_rotation[HDX_OUT_MON3] * 90);
}

static void hdx_rotation_set(Object *obj, const char *value, Error **errp)
{
    unsigned int deg[HDX_NUM_OUTPUTS] = { 0, 0, 0 };
    int i;

    if (sscanf(value, "%u:%u:%u", &deg[0], &deg[1], &deg[2]) !=
        HDX_NUM_OUTPUTS) {
        error_setg(errp, "output-rotation must be 'MON1:MON2:MON3' in degrees");
        return;
    }
    for (i = 0; i < HDX_NUM_OUTPUTS; i++) {
        if (deg[i] % 90 || deg[i] / 90 > 3) {
            error_setg(errp, "output-rotation must be 0, 90, 180 or 270");
            return;
        }
        hdx_output_rotation[i] = deg[i] / 90;
    }
}

/*
 * Los monitores de las salidas: "monN" (on/off: enchufado o no) y
 * "monN-edid" (el monitor que es, ver hdx_monitor_load_edid).  Se pueden
 * cambiar en caliente con qom-set: es enchufar, desenchufar o cambiar el
 * monitor de la toma (tools/hdx-monitor.py).
 */
static void hdx_monitor_get_connected(Object *obj, Visitor *v,
                                      const char *name, void *opaque,
                                      Error **errp)
{
    HdxMonitor *m = opaque;
    bool value = m->connected;

    visit_type_bool(v, name, &value, errp);
}

static void hdx_monitor_set_connected(Object *obj, Visitor *v,
                                      const char *name, void *opaque,
                                      Error **errp)
{
    HdxMonitor *m = opaque;
    bool value;

    if (!visit_type_bool(v, name, &value, errp)) {
        return;
    }
    m->connected = value;
    trace_hdx_monitor_set(m - hdx_monitor + 1, value,
                          m->edid_spec ? m->edid_spec : "default");
}

static void hdx_monitor_get_edid(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    HdxMonitor *m = opaque;
    g_autofree char *value = g_strdup(m->edid_spec ? m->edid_spec : "");

    visit_type_str(v, name, &value, errp);
}

static void hdx_monitor_set_edid(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    HdxMonitor *m = opaque;
    g_autofree char *value = NULL;

    if (!visit_type_str(v, name, &value, errp)) {
        return;
    }
    if (hdx_monitor_load_edid(m - hdx_monitor, value, errp)) {
        trace_hdx_monitor_set(m - hdx_monitor + 1, m->connected,
                              m->edid_spec ? m->edid_spec : "default");
    }
}

static void hdx_monitor_add_properties(ObjectClass *oc)
{
    for (unsigned int i = 0; i < HDX_NUM_OUTPUTS; i++) {
        g_autofree char *on = g_strdup_printf("mon%u", i + 1);
        g_autofree char *edid = g_strdup_printf("mon%u-edid", i + 1);
        g_autofree char *d1 = g_strdup_printf(
            "A monitor is plugged into MON%u (%s). Can be changed at run "
            "time (qom-set): unplugged, the DDC does not answer and the "
            "head shows nothing", i + 1, i < 2 ? "DVI-I" : "RCA");

        object_class_property_add(oc, on, "bool", hdx_monitor_get_connected,
                                  hdx_monitor_set_connected, NULL,
                                  &hdx_monitor[i]);
        object_class_property_set_description(oc, on, d1);
        if (i == HDX_OUT_MON3) {
            continue;           /* la RCA no tiene DDC */
        }
        object_class_property_add(oc, edid, "str", hdx_monitor_get_edid,
                                  hdx_monitor_set_edid, NULL,
                                  &hdx_monitor[i]);
        object_class_property_set_description(oc, edid,
            "The monitor plugged into this output: 'WxH[@Hz][-analog]' "
            "(a generated EDID with that preferred mode, 60 Hz), "
            "'base64:<EDID>' or a file with the EDID (128/256 bytes); "
            "empty = the default monitor. Can be changed at run time");
    }
}

static char *hdx_primary_output_get(Object *obj, Error **errp)
{
    return g_strdup_printf("%u", hdx_primary_output + 1);
}

static void hdx_primary_output_set(Object *obj, const char *value, Error **errp)
{
    unsigned long v = 0;
    const char *end;

    if (qemu_strtoul(value, &end, 10, &v) != 0 || *end ||
        v < 1 || v > HDX_NUM_OUTPUTS) {
        error_setg(errp, "primary-output must be 1, 2 or 3");
        return;
    }
    hdx_primary_output = v - 1;
}

static char *mpc83xx_get_fb_source(Object *obj, Error **errp)
{
    return g_strdup(mpc83xx.fb_source_ddr ? "ddr" : "video");
}

static void mpc83xx_set_fb_source(Object *obj, const char *value,
                                  Error **errp)
{
    if (!strcmp(value, "ddr")) {
        mpc83xx.fb_source_ddr = true;
    } else if (!strcmp(value, "video")) {
        mpc83xx.fb_source_ddr = false;
    } else {
        error_setg(errp, "fb-source must be 'video' or 'ddr'");
    }
}

static char *mpc83xx_get_camera_family(Object *obj, Error **errp)
{
    return g_strdup(mpc83xx_camera_family ? mpc83xx_camera_family : "none");
}

static void mpc83xx_set_camera_family(Object *obj, const char *value,
                                       Error **errp)
{
    g_free(mpc83xx_camera_family);
    mpc83xx_camera_family = g_strdup(value);
}

static bool mpc83xx_get_camera_bad_length(Object *obj, Error **errp)
{
    return mpc83xx_camera_bad_length;
}

static void mpc83xx_set_camera_bad_length(Object *obj, bool value,
                                           Error **errp)
{
    mpc83xx_camera_bad_length = value;
}

static bool mpc83xx_get_restore_button(Object *obj, Error **errp)
{
    return mpc83xx.restore_button;
}

static void mpc83xx_set_restore_button(Object *obj, bool value, Error **errp)
{
    mpc83xx.restore_button = value;
    gpio1_update_irq(&mpc83xx);
}

static bool mpc83xx_get_service_console(Object *obj, Error **errp)
{
    return mpc83xx.service_console;
}

static void mpc83xx_set_service_console(Object *obj, bool value,
                                        Error **errp)
{
    mpc83xx.service_console = value;
    gpio1_update_irq(&mpc83xx);
}

/*
 * Press a key of the infrared remote: the control FPGA puts the key code
 * in its IR register and raises the interrupt the guest waits for.
 */
static void mpc83xx_press_ir_key(Mpc83xxState *s)
{
    uint32_t reg = s->fpga_ir_reg;

    if (s->ir_key > HDX_IR_KEY_MASK >> 8) {
        warn_report("mpc83xx: IR key code %u is not a 6 bit code (0-63)",
                    s->ir_key);
        return;
    }

    reg &= HDX_IR_SYSTEM_MASK;            /* keep the system code */
    reg |= (s->ir_key << 8) & HDX_IR_KEY_MASK;
    if (s->ir_repeat) {
        reg |= HDX_IR_REPEAT;
    }
    s->fpga_ir_reg = reg;
    s->fpga_ir_pending = true;
    trace_hdx_ir_press(s->ir_key, reg);
    if (s->fpga_ir_irq) {
        qemu_set_irq(s->fpga_ir_irq, 1);
    }
}

static bool mpc83xx_get_ir_press(Object *obj, Error **errp)
{
    return false;
}

static void mpc83xx_set_ir_press(Object *obj, bool value, Error **errp)
{
    if (value) {
        mpc83xx_press_ir_key(&mpc83xx);
    }
}

static bool mpc83xx_get_ir_repeat(Object *obj, Error **errp)
{
    return mpc83xx.ir_repeat;
}

static void mpc83xx_set_ir_repeat(Object *obj, bool value, Error **errp)
{
    mpc83xx.ir_repeat = value;
}

static void mpc83xx_machine_init(MachineClass *mc)
{
    ObjectClass *oc = OBJECT_CLASS(mc);

    mc->desc = "Freescale MPC83xx (minimal, e300 core)";
    mc->init = mpc83xx_init;
    mc->reset = mpc83xx_machine_reset;
    mc->default_cpu_type = POWERPC_CPU_TYPE_NAME("e300c1");    /* MPC8349E */
    mc->default_ram_size = 256 * MiB;
    mc->default_ram_id = "ram";
    mc->block_default_type = IF_IDE;

    object_class_property_add_str(oc, "output-rotation", hdx_rotation_get,
                                  hdx_rotation_set);
    object_class_property_add_str(oc, "primary-output",
                                  hdx_primary_output_get,
                                  hdx_primary_output_set);
    object_class_property_set_description(oc, "primary-output",
        "Which video output is the first console (1 = MON1, 2 = MON2, "
        "3 = MON3): it is the one the QMP screendump and the VNC show "
        "first");
    object_class_property_set_description(oc, "output-rotation",
        "Rotation of each video output, 'MON1:MON2:MON3' in degrees "
        "(0, 90, 180 or 270, counter-clockwise): the monitor declares it "
        "in its EDID and the emulator rotates the surface accordingly");

    hdx_monitor_add_properties(oc);

    object_class_property_add_str(oc, "fb-source", mpc83xx_get_fb_source,
                                  mpc83xx_set_fb_source);
    object_class_property_set_description(oc, "fb-source",
        "What the display shows: 'video' (video memory written by the fb0 "
        "DMA flush, like the monitor) or 'ddr' (the CPU frame buffer)");
    object_class_property_add_str(oc, "camera-family",
                                  mpc83xx_get_camera_family,
                                  mpc83xx_set_camera_family);
    object_class_property_set_description(oc, "camera-family",
        "The family of the camera that is behind the camera ports of the "
        "FPGAs: 'none' (nobody, the default), 'jvc' (the MPTZ-6, MPTZ-8 "
        "and MPTZ-9, which speak JCCP+), 'plcm' (the PLCM JCCP+), "
        "'rabbiteye' or 'sony' (the VISCA cameras)");

    object_class_property_add_bool(oc, "camera-bad-length",
                                   mpc83xx_get_camera_bad_length,
                                   mpc83xx_set_camera_bad_length);
    object_class_property_set_description(oc, "camera-bad-length",
        "The camera answers the GetType with a length that is neither 26 "
        "nor 22, so that the driver falls back to the template of the "
        "firmware");

    object_class_property_add_bool(oc, "restore-button",
                                   mpc83xx_get_restore_button,
                                   mpc83xx_set_restore_button);
    object_class_property_set_description(oc, "restore-button",
        "Hold the front restore button (GPIO1[6]): Polycom's U-Boot then "
        "runs the factory restore. Can be changed at run time (qom-set)");
    object_class_property_add_bool(oc, "service-console",
                                   mpc83xx_get_service_console,
                                   mpc83xx_set_service_console);
    object_class_property_set_description(oc, "service-console",
        "Pull the console strap (GPIO1[11]) low: Polycom's U-Boot sets "
        "consolenable=1");
    object_class_property_add_uint32_ptr(oc, "ir-key", &mpc83xx.ir_key,
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_set_description(oc, "ir-key",
        "Key code (0-63) of the infrared remote to press: the control FPGA "
        "puts it in its IR register and interrupts the guest. Press it with "
        "the ir-press property");
    object_class_property_add_bool(oc, "ir-press", mpc83xx_get_ir_press,
                                   mpc83xx_set_ir_press);
    object_class_property_set_description(oc, "ir-press",
        "Press the key given in ir-key on the infrared remote");
    object_class_property_add_bool(oc, "ir-repeat", mpc83xx_get_ir_repeat,
                                   mpc83xx_set_ir_repeat);
    object_class_property_set_description(oc, "ir-repeat",
        "The next key pressed with ir-press is a key repeat");
}

DEFINE_MACHINE("mpc83xx", mpc83xx_machine_init)
