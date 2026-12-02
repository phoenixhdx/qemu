/*
 * Model of the TI TMS320DM642 of the Polycom HDX (PCI ID 104c:9065).
 *
 * The HDX 7000 has four of them, behind the first PCI-to-PCI bridge
 * (01:00.0 to 01:03.0).  They are the DSPs de vídeo: el firmware de
 * fábrica les carga el programa (v0.image, un COFF) por la ventana de
 * memoria (BAR0) con el vload de TI, y habla con ellos por la ventana de
 * registros (BAR1) y por el espacio de E/S (BAR2).
 *
 * Lo que el chip es (y lo que este modelo implementa)
 * ---------------------------------------------------
 *
 *   BAR0   4 MiB  prefetchable: la ventana sobre la SDRAM del DSP.  La
 *                  página que se ve la elige el registro DSPP (4 MiB de
 *                  página, el índice va en los bits 31..22).
 *   BAR1   8 MiB  la ventana de los registros mapeados en memoria del DSP.
 *                  El offset del host es el offset del DSP menos
 *                  0x01800000.
 *   BAR2  16 B    de E/S: los registros I/O del host (HSR, HDCR, DSPP).
 *
 * El motor de DMA es el del propio DSP (DSPMA, PCIMA, PCIMC): la
 * dirección de destino (PCIMA) es una dirección **del bus PCI**, así que
 * el DM642 puede escribir en el BAR2 de la FPGA de control (0x70000000,
 * la memoria de vídeo) sin que la CPU del host copies un solo byte.
 *
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642_pci.h:44,
 *  :48-55, :138-206;
 *  docs/hdx-fisico/referencias/SPRS200N-dm642-periferia.txt:7449-7473]
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_DM642_H
#define HW_MISC_HDX_DM642_H

#include "hw/misc/hdx-davinci.h"
#include "hw/misc/hdx-ipc.h"
#include "hw/pci/pci_device.h"
#include "qemu/units.h"
#include "qom/object.h"

#define TYPE_HDX_DM642 "hdx-dm642"
OBJECT_DECLARE_SIMPLE_TYPE(HdxDm642State, HDX_DM642)

/* The BARs of the DM642, as they are on a real HDX 7000 */
#define HDX_DM642_BAR_MEM   0       /* 4 MiB: the window on the SDRAM */
#define HDX_DM642_BAR_MMIO  1       /* 8 MiB: the register window */
#define HDX_DM642_BAR_IO    2       /* 16 B:  the I/O registers */

/* The size of the window on the SDRAM */
#define HDX_DM642_MEM_SIZE  (4 * MiB)

/* The size of the window of the registers */
#define HDX_DM642_MMIO_SIZE (8 * MiB)

/* The size of the I/O space */
#define HDX_DM642_IO_SIZE   16

/*
 * The SDRAM of the DSP (the CE0 of the EMIFA).  The TI example reads and
 * writes it at the DSP address 0x80000000
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/apps/mem.c:62-65].
 */
#define HDX_DM642_SDRAM_SIZE (128 * MiB)   /* CE0 of the HDX: mem_ranges_g3 */
/* the internal RAM (L2), at the DSP address 0: page 0 of the window */
#define HDX_DM642_SRAM_SIZE  (256 * KiB)
#define HDX_DM642_SDRAM_BASE 0x80000000ULL

/*
 * The page of the window: 4 MiB, and the register DSPP holds its index
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642_pci.h:161-166].
 */
#define HDX_DM642_PAGE_SHIFT 22
#define HDX_DM642_PAGE_SIZE  (1ULL << HDX_DM642_PAGE_SHIFT)

/*
 * The base of the register window: the DSP maps it at 0x01800000, so the
 * offset of the host is (direccion del DSP - 0x01800000)
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642_pci.h:173-180].
 */
#define HDX_DM642_MMR_BASE   0x01800000ULL

/*
 * The block of la EMIFA (the DSP address 0x01800000 + 4*n).  The factory
 * programs nine words (GBLCTL, CECTL1, CECTL0, reservado, CECTL2, CECTL3,
 * SDCTL, SDTIM, SDEXT) and four more (los "CESEC", los controles
 * secundarios) en los offsets 0x44, 0x48, 0x50 y 0x54, así que el modelo
 * guarda el bloque entero, tal cual.
 * [fuente: re/out/avc-dsp/dsp_ipc.c:1498-1521;
 *  docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642_pci.h:211-221]
 */
enum HdxDm642Emif {
    HDX_DM642_EMIF_GBLCTL   = 0x00,
    HDX_DM642_EMIF_CECTL1   = 0x04,
    HDX_DM642_EMIF_CECTL0   = 0x08,
    HDX_DM642_EMIF_RESERVED = 0x0c,
    HDX_DM642_EMIF_CECTL2   = 0x10,
    HDX_DM642_EMIF_CECTL3   = 0x14,
    HDX_DM642_EMIF_SDCTL    = 0x18,
    HDX_DM642_EMIF_SDTIM    = 0x1c,
    HDX_DM642_EMIF_SDEXT    = 0x20,
    HDX_DM642_EMIF_CESEC1   = 0x44,
    HDX_DM642_EMIF_CESEC0   = 0x48,
    HDX_DM642_EMIF_CESEC2   = 0x50,
    HDX_DM642_EMIF_CESEC3   = 0x54,
};

/* the size of the block: 0x00 to 0x54 */
#define HDX_DM642_EMIF_SIZE   0x58

struct HdxDm642State {
    PCIDevice parent_obj;

    MemoryRegion sdram;       /* the SDRAM of the DSP (CE0) */
    MemoryRegion mem;         /* BAR0: the window on the SDRAM */
    MemoryRegion mmio;        /* BAR1: the register window */
    MemoryRegion io;          /* BAR2: the I/O space */

    /* the EMIFA (the DSP address 0x01800000) */
    uint32_t emif[HDX_DM642_EMIF_SIZE / 4];
    /* the register at the DSP address 0x01840000 (the "enable") */
    uint32_t cfg_enable;

    /* the module of the PCI (the DSP address 0x01C00000) */
    uint32_t rsts_src;        /* RSTSRC  (0x00) */
    uint32_t pciis;           /* PCIIS   (0x08) */
    uint32_t pciien;          /* PCIIEN  (0x0c) */
    uint32_t dspma;           /* DSPMA   (0x10) */
    uint32_t pcima;           /* PCIMA   (0x14) */
    uint32_t pcimc;           /* PCIMC   (0x18) */
    uint32_t cdspa;           /* CDSPA   (0x1c) */
    uint32_t cpcia;           /* CPCIA   (0x20) */
    uint32_t ccnt;            /* CCNT    (0x24) */
    uint32_t halt;            /* HALT    (0x28) */

    /* the registers of the host (the DSP address 0x01C1FFF0) */
    uint32_t hsr;             /* HSR  */
    uint32_t dspp;            /* DSPP */

    /* the state of the DSP that the host can read back */
    bool dsp_in_reset;        /* the host has not released the DSP yet */
    bool dsp_running;         /* the DSP runs (the host wrote DSPINT) */
    bool irq_level;           /* the state of the INTx line */

    /* the page of the window that DSPP points at */
    uint32_t page;

    /* the counters of the model */
    uint64_t dma_bytes;       /* the bytes the DMA of the DSP moved */
    uint64_t cpu_bytes;       /* the bytes the host CPU moved (BAR0) */
    uint32_t dma_errors;      /* the transfers that failed */
    uint32_t dma_xfers;       /* the transfers that worked */

    /*
     * The way a DSP tells the host that it has data: it writes the
     * message unit of the SoC (IMMR + 0x8068), which raises the IRQ 69
     * of the host [re/out/ipc.c:53-54, 260-268].
     */
    qemu_irq host_message;

    char *name;               /* for the trace and the dump */

    /* the internal RAM (the boot vector of the COFF lands here) */
    uint8_t *sram;
    /* the model of Polycom's firmware (hdx-dm642-fw.c) */
    struct HdxDm642Fw *fw;
    uint32_t boot_ms;         /* DSPINT -> the printf handshake */
};

typedef struct HdxDm642Fw HdxDm642Fw;

/* the memory of the DSP by its own address (SRAM or SDRAM), or NULL */
uint8_t *hdx_dm642_dsp_ptr(HdxDm642State *s, uint32_t addr, uint32_t len);

/* hdx-dm642-fw.c */
void hdx_dm642_fw_init(HdxDm642State *s);
void hdx_dm642_fw_reset(HdxDm642State *s);
void hdx_dm642_fw_dspint(HdxDm642State *s, bool was_running);
/*
 * The frame that the VideoOutChan of the firmware shows on the video port
 * (the input DSPn of the Gipper), in the format of the VPIF of the DM6467
 * (Y plane + CbCr 4:2:2), or false.  Valid until the next main loop turn.
 */
bool hdx_dm642_vport_frame(HdxDm642State *s, HdxDavinciVpifFrame *f);

#endif /* HW_MISC_HDX_DM642_H */
