/*
 * Model of the TI TMS320DM642 of the Polycom HDX (PCI ID 104c:9065).
 *
 * The HDX 7000 has four of them, behind the first PCI-to-PCI bridge
 * (01:00.0 to 01:03.0).  They are the DSPs de video: the factory firmware
 * loads the program of the DSP (v0.image, a COFF) into them with the vload
 * of TI, through the window of memory (BAR0), and talks to them through
 * the window of registers (BAR1) and the I/O space (BAR2).
 *
 * What the chip is
 * ---------------
 *
 * The three windows are the ones of the datasheet of the driver of TI
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642_pci.h:44,
 *  :48-55]:
 *
 *   BAR0   4 MiB  prefetchable: the window on the SDRAM of the DSP.  The
 *                  page that is visible is the one the register DSPP points
 *                  at (a page is 4 MiB, and DSPP holds its index).
 *   BAR1   8 MiB  the memory mapped registers of the DSP.  The DSP maps
 *                  this window at 0x01800000, so the offset of the host is
 *                  (address of the DSP - 0x01800000).
 *   BAR2  16 B    of I/O: the I/O registers of the host (HSR, HDCR, DSPP).
 *
 * The DMA engine is the one of the DSP itself (DSPMA, PCIMA, PCIMC): the
 * destination (PCIMA) is an address **of the PCI bus**, so the DM642 can
 * write in the BAR2 of the control FPGA (0x70000000, the video memory)
 * without the host CPU copying a single byte
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642.c:91-99].
 *
 * The map of the registers
 * ------------------------
 *
 * The registers of the module of the PCI and the three of the host are the
 * ones of the datasheet of the chip
 * [fuente: docs/hdx-fisico/referencias/SPRS200N-dm642-periferia.txt:7449-7473]:
 *
 *   host offset   address of the DSP   register
 *   0x000000      0x01800000           the EMIFA (GBLCTL, CECTL1, CECTL0,
 *                                        reserved, CECTL2, CECTL3, SDCTL,
 *                                        SDTIM, SDEXT)
 *   0x040000      0x01840000           the register the factory enables
 *                                        with |= 0x300
 *   0x400000      0x01C00000           RSTSRC, PCIIS, PCIIEN, DSPMA,
 *                                        PCIMA, PCIMC, CDSPA, CPCIA, CCNT
 *   0x41FFF0      0x01C1FFF0           HSR, HDCR, DSPP
 *
 * and the same HSR, HDCR and DSPP are also in the I/O space (BAR2), in the
 * offsets 0, 4 and 8
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642_pci.h:138-142].
 *
 * The endianness
 * --------------
 *
 * The bus of the DSP is little endian and the host of the HDX is big
 * endian, so the host has to swap every value it writes and reads (that is
 * what the factory firmware does: vfrob_write_reg() byte swaps before the
 * store [fuente: re/out/vload.c:765-772]).  The model reads the window as
 * little endian, so what it sees is exactly what the DSP would see: the
 * swap of the driver and the one of the model cancel out.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/hdx-dm642.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_bus.h"
#include "hw/pci/pci_ids.h"
#include "hw/pci/pci_regs.h"
#include "monitor/hmp.h"
#include "monitor/monitor.h"
#include "qobject/qdict.h"
#include "system/memory.h"
#include "trace.h"

/*
 * The DM642s of the machine, in the order in which they are created (the
 * order of the enumeration of ipc.ko: the four of the bus 1).  The list is
 * what the HMP command uses to tell one from the other.
 */
#define HDX_DM642_MAX_DEVICES 8
static HdxDm642State *hdx_dm642_devices[HDX_DM642_MAX_DEVICES];
static unsigned hdx_dm642_nr_devices;

static char *hdx_dm642_get_dump(Object *obj, Error **errp);

/* ---------------------------------------------------------------------- */
/* The registers                                                            */
/* ---------------------------------------------------------------------- */

/*
 * The offset of the EMIFA in the window of the registers.  The real one is
 * the 0: the DSP maps the window at 0x01800000 and the EMIFA is the first
 * thing there
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/mem.c:169-175;
 *  docs/hdx-fisico/referencias/dm642-pci/linux/apps/mem.c:42-52].
 *
 * The factory firmware, on the other hand, names the EMIFA with the
 * address of the DSP (0x01800000) and not with the offset of the host
 * [fuente: re/out/avc-dsp/dsp_ipc.c:1498-1520], and the model also accepts
 * the block there, so that a driver that programs it either way works.
 * [NO VERIFICADO]: which of the two the real chip decodes.
 */
#define HDX_DM642_EMIF_OFF      0x000000
#define HDX_DM642_EMIF_ALIAS    0x1800000

/* The register the factory enables with |= 0x300 (0x01840000) */
#define HDX_DM642_ENABLE_OFF    0x040000
#define HDX_DM642_ENABLE_ALIAS  0x1840000

/* The module of the PCI (0x01C00000) */
#define HDX_DM642_PCI_OFF       0x400000
#define HDX_DM642_PCI_SIZE      0x2c

/* The three registers of the host (0x01C1FFF0) */
#define HDX_DM642_HOST_OFF      0x41fff0

/* The offsets inside the module of the PCI */
enum HdxDm642PciReg {
    HDX_DM642_RSTSRC = 0x00,
    HDX_DM642_PMDCSR = 0x04,
    HDX_DM642_PCIIS  = 0x08,
    HDX_DM642_PCIIEN = 0x0c,
    HDX_DM642_DSPMA  = 0x10,
    HDX_DM642_PCIMA  = 0x14,
    HDX_DM642_PCIMC  = 0x18,
    HDX_DM642_CDSPA  = 0x1c,
    HDX_DM642_CPCIA  = 0x20,
    HDX_DM642_CCNT   = 0x24,
    HDX_DM642_HALT   = 0x28,
};

/* The bits of the HSR */
#define HDX_HSR_INTSRC   0x01    /* the interrupt source (the host clears it) */
#define HDX_HSR_INTAVAL  0x02    /* an interrupt is available (read only) */
#define HDX_HSR_INTAM    0x04    /* the mask of the host */
#define HDX_HSR_CFGERR   0x08    /* (read only) */
#define HDX_HSR_EEREAD   0x10    /* (read only) */

/* The bits of the HDCR */
#define HDX_HDCR_WARMRESET 0x01  /* the warm reset of the DSP */
#define HDX_HDCR_DSPINT    0x02  /* the interrupt to the DSP */
#define HDX_HDCR_PCIBOOT   0x04  /* the DSP booted from the PCI (read only) */

/* The bits of the DSPP */
#define HDX_DSPP_MAP      (1u << 10)     /* (read only) */

/* The bits of the PCIIS and of the PCIIEN */
#define HDX_PCIIS_DSP      0x08   /* the DSP raised the interrupt */
#define HDX_PCIIS_DMA      0x20   /* a transfer of the DMA finished */

/* The abort of the master (lo mira el driver: "PCIIS & 0x3") */
#define HDX_PCIIS_ABORT    0x02

/* The bits of the RSTSRC */
#define HDX_RSTSRC_INTREQ  0x08   /* the DSP asks for an interrupt */
#define HDX_RSTSRC_INTRST  0x10   /* the host arms the next interrupt */

/*
 * The bits of the PCIMC.  The command says in which direction the master
 * of the DSP moves the bytes; the reference driver of TI names them from
 * the point of view of the master ("read" = the master reads its own
 * memory, "write" = the master writes to it) [dm642_pci.h:200-206], and
 * the new driver of the kernel names them from the point of view of the
 * destination ("write" = the master writes to the bus) [the doc 16].  The
 * two conventions are the opposite one of the other, so the model does the
 * transfer of the project (the SDRAM of the DSP -> the bus) for all the
 * start bits, and says so in the trace.
 */
#define HDX_PCIMC_CMD_MASK     0x7
#define HDX_PCIMC_FLUSH        0
#define HDX_PCIMC_START_WRITE  1
#define HDX_PCIMC_START_READP  2
#define HDX_PCIMC_START_READNP 3
#define HDX_PCIMC_CNT_SHIFT    16

/* The bits of the register at 0x01840000 that the factory sets */
#define HDX_CFG_ENABLE_BITS  0x300

/* ---------------------------------------------------------------------- */
/* The window on the SDRAM (BAR0)                                           */
/* ---------------------------------------------------------------------- */

/*
 * The window is a *view* of the SDRAM: the page that DSPP points at is
 * the one that the host sees, and the bytes that the host writes go
 * straight to the SDRAM (there is no copy of the page, so there is nothing
 * to copy back: the window IS the memory of the DSP).
 */
static uint64_t hdx_dm642_page_base(HdxDm642State *s)
{
    return (uint64_t)s->page << HDX_DM642_PAGE_SHIFT;
}

uint8_t *hdx_dm642_dsp_ptr(HdxDm642State *s, uint32_t addr, uint32_t len)
{
    uint64_t end = (uint64_t)addr + len;

    if (end <= HDX_DM642_SRAM_SIZE) {
        return s->sram + addr;
    }
    if (addr >= HDX_DM642_SDRAM_BASE &&
        end <= HDX_DM642_SDRAM_BASE + HDX_DM642_SDRAM_SIZE) {
        return (uint8_t *)memory_region_get_ram_ptr(&s->sdram) +
               (addr - HDX_DM642_SDRAM_BASE);
    }
    return NULL;
}

static bool hdx_dm642_page_valid(HdxDm642State *s)
{
    uint64_t base = hdx_dm642_page_base(s);

    if (s->page == 0) {
        return true;            /* the internal RAM */
    }

    return base >= HDX_DM642_SDRAM_BASE &&
           base - HDX_DM642_SDRAM_BASE + HDX_DM642_PAGE_SIZE <=
           HDX_DM642_SDRAM_SIZE;
}

static uint64_t hdx_dm642_mem_read(void *opaque, hwaddr addr, unsigned size)
{
    HdxDm642State *s = opaque;
    const uint8_t *p;
    uint64_t val = 0;
    uint64_t off;
    unsigned i;

    trace_hdx_dm642_mem(s->name, addr, 0);

    if (!hdx_dm642_page_valid(s)) {
        return 0;
    }

    off = hdx_dm642_page_base(s) + addr;
    p = hdx_dm642_dsp_ptr(s, off, size);
    if (!p) {
        return 0;
    }

    /*
     * The memory of the DSP is little endian, so the word that the model
     * sees is the little endian one of the bytes that are there.
     */
    for (i = 0; i < size; i++) {
        val |= (uint64_t)p[i] << (8 * i);
    }

    /*
     * These are the bytes that the host CPU moves: the metric of the
     * project is that they are zero in the path of the video.
     */
    s->cpu_bytes += size;
    return val;
}

static void hdx_dm642_mem_write(void *opaque, hwaddr addr, uint64_t val,
                                unsigned size)
{
    HdxDm642State *s = opaque;
    uint8_t *p;
    uint64_t off;
    unsigned i;

    trace_hdx_dm642_mem(s->name, addr, val);

    if (!hdx_dm642_page_valid(s)) {
        return;
    }

    off = hdx_dm642_page_base(s) + addr;
    p = hdx_dm642_dsp_ptr(s, off, size);
    if (!p) {
        return;
    }

    for (i = 0; i < size; i++) {
        p[i] = (val >> (8 * i)) & 0xff;
    }
    s->cpu_bytes += size;
}

static const MemoryRegionOps hdx_dm642_mem_ops = {
    .read = hdx_dm642_mem_read,
    .write = hdx_dm642_mem_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* ---------------------------------------------------------------------- */
/* The interrupt                                                            */
/* ---------------------------------------------------------------------- */

static void hdx_dm642_update_irq(HdxDm642State *s)
{
    bool pending = (s->pciis & s->pciien) != 0;
    bool masked = (s->hsr & HDX_HSR_INTAM) != 0;
    bool level = pending && !masked;

    if (pending) {
        s->hsr |= HDX_HSR_INTSRC | HDX_HSR_INTAVAL;
    } else {
        s->hsr &= ~(HDX_HSR_INTSRC | HDX_HSR_INTAVAL);
    }

    if (level != s->irq_level) {
        s->irq_level = level;
        trace_hdx_dm642_irq(s->name, level);
        pci_set_irq(&s->parent_obj, level);
    }
}

/*
 * The DSP tells the host that it has data: it writes the message unit of
 * the SoC (IMMR + 0x8068), which raises the IRQ 69 of the host
 * [fuente: re/out/ipc.c:53-54, 260-268].
 */
static void hdx_dm642_raise_host_int(HdxDm642State *s, uint32_t source)
{
    s->pciis |= source;
    s->rsts_src |= HDX_RSTSRC_INTREQ;
    hdx_dm642_update_irq(s);
    hdx_dsp_host_message(s->host_message);
}

/* ---------------------------------------------------------------------- */
/* The registers of the host (HSR, HDCR, DSPP)                              */
/* ---------------------------------------------------------------------- */

static uint32_t hdx_dm642_hsr_read(HdxDm642State *s)
{
    uint32_t val = s->hsr & (HDX_HSR_INTSRC | HDX_HSR_INTAM);

    if (s->pciis & s->pciien) {
        val |= HDX_HSR_INTAVAL;
    }
    return val;
}

static void hdx_dm642_hsr_write(HdxDm642State *s, uint32_t val)
{
    /*
     * The host acknowledges the interrupt: it writes the INTSRC bit, and
     * the sources of the PCIIS go down with it
     * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642.c:70-78].
     */
    if (val & HDX_HSR_INTSRC) {
        s->pciis = 0;
        s->hsr &= ~HDX_HSR_INTSRC;
        s->rsts_src &= ~HDX_RSTSRC_INTREQ;
    }
    if (val & HDX_HSR_INTAM) {
        s->hsr |= HDX_HSR_INTAM;
    } else {
        s->hsr &= ~HDX_HSR_INTAM;
    }
    trace_hdx_dm642_reg(s->name, "HSR", hdx_dm642_hsr_read(s));
    hdx_dm642_update_irq(s);
}

static void hdx_dm642_hdcr_write(HdxDm642State *s, uint32_t val)
{
    bool was_running = s->dsp_running;

    if (val & HDX_HDCR_WARMRESET) {
        /* the warm reset of the DSP */
        hdx_dm642_fw_reset(s);
        was_running = false;
        s->dsp_in_reset = true;
        s->dsp_running = false;
        s->pciis = 0;
        s->hsr &= ~(HDX_HSR_INTSRC | HDX_HSR_INTAVAL);
        s->dspma = 0;
        s->pcima = 0;
        s->pcimc = 0;
        s->cdspa = 0;
        s->cpcia = 0;
        s->ccnt = 0;
        s->halt = 0;
        trace_hdx_dm642_bell(s->name, "warm reset");
    }
    if (val & HDX_HDCR_DSPINT) {
        /*
         * The host interrupts the DSP, which also takes it out of the
         * reset: that is what the factory does when it "runs" the DSP
         * (vfrob_run() writes the 2 of the DSPINT)
         * [fuente: re/out/vload.c:655-663].
         */
        s->dsp_in_reset = false;
        s->dsp_running = true;
        trace_hdx_dm642_bell(s->name, was_running ? "doorbell" :
                             "release from reset");
        hdx_dm642_fw_dspint(s, was_running);
    }
    hdx_dm642_update_irq(s);
}

static uint32_t hdx_dm642_hdcr_read(HdxDm642State *s)
{
    uint32_t val = 0;

    if (s->dsp_in_reset) {
        val |= HDX_HDCR_WARMRESET;
    }
    if (s->dsp_running) {
        val |= HDX_HDCR_DSPINT;
    }
    /* the DSP of the HDX boots from the PCI port (the vload loads it) */
    val |= HDX_HDCR_PCIBOOT;
    return val;
}

static void hdx_dm642_dspp_write(HdxDm642State *s, uint32_t val)
{
    /*
     * The page is the index of the 4 MiB page (ten bits: the whole
     * address space of the DSP is 1024 pages) and the bit of the MAP is
     * only of reading.
     */
    uint32_t page = val & 0x3ff;

    s->dspp = page;
    s->page = page;
    trace_hdx_dm642_page(s->name, page);
    if (!hdx_dm642_page_valid(s)) {
        /*
         * The page is out of the SDRAM of the DSP: the window shows
         * nothing.  The model says so instead of showing the wrong page.
         */
        trace_hdx_dm642_error(s->name, "the page is out of the SDRAM",
                              (uint64_t)page << HDX_DM642_PAGE_SHIFT);
    }
}

static uint32_t hdx_dm642_dspp_read(HdxDm642State *s)
{
    return (s->dspp & 0x3ff) | HDX_DSPP_MAP;
}

/* ---------------------------------------------------------------------- */
/* The window of the registers (BAR1)                                       */
/* ---------------------------------------------------------------------- */

static uint32_t hdx_dm642_pci_read(HdxDm642State *s, unsigned reg)
{
    switch (reg) {
    case HDX_DM642_RSTSRC:
        return s->rsts_src;
    case HDX_DM642_PMDCSR:
        return 0;
    case HDX_DM642_PCIIS:
        return s->pciis;
    case HDX_DM642_PCIIEN:
        return s->pciien;
    case HDX_DM642_DSPMA:
        return s->dspma;
    case HDX_DM642_PCIMA:
        return s->pcima;
    case HDX_DM642_PCIMC:
        return s->pcimc;
    case HDX_DM642_CDSPA:
        return s->cdspa;
    case HDX_DM642_CPCIA:
        return s->cpcia;
    case HDX_DM642_CCNT:
        return s->ccnt;
    case HDX_DM642_HALT:
        return s->halt;
    default:
        return 0;
    }
}

/*
 * The address of the DSP that the DMA uses: either the absolute address
 * (0x80000000 is where the SDRAM of the DM642 is
 * [fuente: firmware/3.0.2.1-17007/filesystem/polycom/bin/avc, symbol
 *  mem_ranges_g3 @0x10add030]) or the offset inside the SDRAM.
 */
static bool hdx_dm642_dsp_offset(HdxDm642State *s, uint32_t dsp_addr,
                                 uint32_t len, uint64_t *off)
{
    uint64_t base = HDX_DM642_SDRAM_BASE;

    if ((uint64_t)dsp_addr >= base &&
        (uint64_t)dsp_addr - base + len <= HDX_DM642_SDRAM_SIZE) {
        *off = (uint64_t)dsp_addr - base;
        return true;
    }
    if ((uint64_t)dsp_addr + len <= HDX_DM642_SDRAM_SIZE) {
        *off = dsp_addr;
        return true;
    }
    return false;
}

/*
 * The address of the bus that the DMA writes to: the model looks for the
 * device of the bus whose BAR covers it and dispatches the write in its
 * MemoryRegion, the same way the host bridge does.  If no BAR covers the
 * address (the whole transfer, not only its first byte), the transfer
 * fails (and the model says so): there is no write to the void.
 */
static bool hdx_dm642_scan_bus(PCIBus *bus, uint64_t addr, uint32_t len,
                                MemoryRegion **mr, uint64_t *off)
{
    PCIBus *child;
    int devfn;

    for (devfn = 0; devfn < PCI_SLOT_MAX * PCI_FUNC_MAX; devfn++) {
        PCIDevice *dev = bus->devices[devfn];
        int bar;

        if (!dev) {
            continue;
        }
        for (bar = 0; bar < PCI_NUM_REGIONS; bar++) {
            PCIIORegion *r = &dev->io_regions[bar];
            uint64_t base, size;

            if (!r->size || !r->memory) {
                continue;
            }
            if (r->type & PCI_BASE_ADDRESS_SPACE_IO) {
                continue;       /* the I/O space is not the memory of the bus */
            }
            base = r->addr;
            size = r->size;
            if (base == PCI_BAR_UNMAPPED) {
                continue;
            }
            if (addr >= base && addr - base < size &&
                addr - base + len <= size) {
                *mr = r->memory;
                *off = addr - base;
                return true;
            }
        }
    }

    QLIST_FOREACH(child, &bus->child, sibling) {
        if (hdx_dm642_scan_bus(child, addr, len, mr, off)) {
            return true;
        }
    }
    return false;
}

static bool hdx_dm642_find_bar(HdxDm642State *s, uint64_t addr, uint32_t len,
                                MemoryRegion **mr, uint64_t *off)
{
    PCIBus *bus = pci_get_bus(&s->parent_obj);

    /* up to the root of the hierarchy */
    while (bus->parent_dev) {
        bus = pci_get_bus(bus->parent_dev);
    }
    return hdx_dm642_scan_bus(bus, addr, len, mr, off);
}

/*
 * The copy of a block of bytes: the same bytes, in the same order (the
 * DMA of the DSP moves words, and the bus of the DSP and its memory have
 * the same endianness, so the bytes of the memory arrive as they were).
 */
static void hdx_dm642_copy_out(MemoryRegion *mr, uint64_t off,
                                const uint8_t *src, uint32_t len)
{
    uint32_t i;

    if (memory_region_is_ram(mr)) {
        uint8_t *dst = (uint8_t *)memory_region_get_ram_ptr(mr) + off;

        memcpy(dst, src, len);
        return;
    }
    for (i = 0; i + 4 <= len; i += 4) {
        uint32_t v = src[i] | (src[i + 1] << 8) | (src[i + 2] << 16) |
                     ((uint32_t)src[i + 3] << 24);

        memory_region_dispatch_write(mr, off + i, v, MO_32,
                                     MEMTXATTRS_UNSPECIFIED);
    }
    for (; i < len; i++) {
        memory_region_dispatch_write(mr, off + i, src[i], MO_8,
                                     MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * A transfer that could not be made: the model does not write anything,
 * it counts the error, it puts the abort of the master in the PCIIS (el
 * driver lo mira: "if (readl(PCIIS) & 0x3) return -EIO") and it deja los
 * bits del arranque a cero, para que el driver no se quede esperando.
 */
static void hdx_dm642_dma_failed(HdxDm642State *s)
{
    s->dma_errors++;
    s->pcimc &= ~HDX_PCIMC_CMD_MASK;
    s->pciis |= HDX_PCIIS_ABORT;
    hdx_dm642_raise_host_int(s, HDX_PCIIS_ABORT);
}

/*
 * The engine of the DMA: when the host writes the PCIMC with the bit of
 * the start, the bytes move for real, from the SDRAM of the DSP to the
 * address of the bus
 * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642.c:91-109].
 */
static void hdx_dm642_run_dma(HdxDm642State *s)
{
    uint32_t cmd = s->pcimc & HDX_PCIMC_CMD_MASK;
    uint32_t count = s->pcimc >> HDX_PCIMC_CNT_SHIFT;
    uint64_t dsp_off;
    MemoryRegion *mr = NULL;
    uint64_t pci_off = 0;
    uint8_t *buf;

    if (cmd == HDX_PCIMC_FLUSH) {
        /* the flush of the current transfer: there is nothing to flush */
        return;
    }

    if (!count) {
        trace_hdx_dm642_error(s->name, "the transfer has no bytes", 0);
        hdx_dm642_dma_failed(s);
        return;
    }

    if (!hdx_dm642_dsp_offset(s, s->dspma, count, &dsp_off)) {
        trace_hdx_dm642_error(s->name, "the address of the DSP is out of "
                              "the SDRAM", s->dspma);
        hdx_dm642_dma_failed(s);
        return;
    }

    if (!hdx_dm642_find_bar(s, s->pcima, count, &mr, &pci_off)) {
        trace_hdx_dm642_error(s->name, "no BAR of the bus covers the "
                              "address", s->pcima);
        hdx_dm642_dma_failed(s);
        return;
    }

    buf = g_malloc(count);
    /*
     * The transfer of the project: the master of the DSP reads its own
     * memory and writes the bus (the frame goes to the video memory of the
     * FPGA without the CPU).  The model does it for all the start bits,
     * because the two conventions of the name of the bits (the reference
     * driver of TI and the new driver of the kernel) are the opposite one
     * of the other.
     */
    memcpy(buf, memory_region_get_ram_ptr(&s->sdram) + dsp_off, count);
    hdx_dm642_copy_out(mr, pci_off, buf, count);
    g_free(buf);

    /* the start bits go back to zero when the transfer is over */
    s->pcimc &= ~HDX_PCIMC_CMD_MASK;

    /* the registers of the progress */
    s->cdspa = s->dspma + count;
    s->cpcia = s->pcima + count;
    s->ccnt = count;
    s->dma_bytes += count;
    s->dma_xfers++;

    trace_hdx_dm642_xfer(s->name, s->dspma, s->pcima, count, "dsp to bus");

    /* the transfer finished: the DSP tells the host */
    hdx_dm642_raise_host_int(s, HDX_PCIIS_DMA);
}

static void hdx_dm642_pci_write(HdxDm642State *s, unsigned reg, uint32_t val)
{
    switch (reg) {
    case HDX_DM642_RSTSRC:
        if (val & HDX_RSTSRC_INTRST) {
            /*
             * The host arms the next interrupt: the request of the DSP
             * goes down.
             */
            s->rsts_src &= ~(HDX_RSTSRC_INTREQ | HDX_RSTSRC_INTRST);
            s->pciis &= ~HDX_PCIIS_DSP;
            hdx_dm642_update_irq(s);
            return;
        }
        s->rsts_src = val;
        if (val & HDX_RSTSRC_INTREQ) {
            /*
             * The DSP raises the interrupt to the host: that is what the
             * driver of TI does with the RSTSRC
             * [fuente: docs/hdx-fisico/referencias/dm642-pci/linux/driver/dm642.c:47-50].
             */
            hdx_dm642_raise_host_int(s, HDX_PCIIS_DSP);
        }
        return;
    case HDX_DM642_PCIIS:
        /* the sources are "write 1 clears" */
        s->pciis &= ~val;
        hdx_dm642_update_irq(s);
        return;
    case HDX_DM642_PCIIEN:
        s->pciien = val;
        hdx_dm642_update_irq(s);
        return;
    case HDX_DM642_DSPMA:
        s->dspma = val;
        return;
    case HDX_DM642_PCIMA:
        s->pcima = val;
        return;
    case HDX_DM642_PCIMC:
        s->pcimc = val;
        if (val & HDX_PCIMC_CMD_MASK) {
            hdx_dm642_run_dma(s);
        }
        return;
    case HDX_DM642_CDSPA:
        s->cdspa = val;
        return;
    case HDX_DM642_CPCIA:
        s->cpcia = val;
        return;
    case HDX_DM642_CCNT:
        s->ccnt = val;
        return;
    case HDX_DM642_HALT:
        s->halt = val;
        return;
    default:
        return;
    }
}

static uint64_t hdx_dm642_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    HdxDm642State *s = opaque;

    trace_hdx_dm642_write(s->name, addr, 0);

    /* the EMIFA (and its alias) */
    if (addr < HDX_DM642_EMIF_SIZE) {
        return s->emif[addr / 4];
    }
    if (addr >= HDX_DM642_EMIF_ALIAS &&
        addr < HDX_DM642_EMIF_ALIAS + HDX_DM642_EMIF_SIZE) {
        return s->emif[(addr - HDX_DM642_EMIF_ALIAS) / 4];
    }

    /* the register the factory enables */
    if (addr == HDX_DM642_ENABLE_OFF || addr == HDX_DM642_ENABLE_ALIAS) {
        return s->cfg_enable;
    }

    /* the module of the PCI */
    if (addr >= HDX_DM642_PCI_OFF &&
        addr < HDX_DM642_PCI_OFF + HDX_DM642_PCI_SIZE) {
        return hdx_dm642_pci_read(s, addr - HDX_DM642_PCI_OFF);
    }

    /* the three registers of the host */
    if (addr >= HDX_DM642_HOST_OFF && addr <= HDX_DM642_HOST_OFF + 8) {
        switch (addr - HDX_DM642_HOST_OFF) {
        case 0:
            return hdx_dm642_hsr_read(s);
        case 4:
            return hdx_dm642_hdcr_read(s);
        case 8:
            return hdx_dm642_dspp_read(s);
        default:
            break;
        }
    }

    trace_hdx_dm642_error(s->name, "the read of an unknown register", addr);
    return 0;
}

static void hdx_dm642_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    HdxDm642State *s = opaque;

    trace_hdx_dm642_write(s->name, addr, val);

    /* the EMIFA (and its alias) */
    if (addr < HDX_DM642_EMIF_SIZE) {
        s->emif[addr / 4] = val;
        return;
    }
    if (addr >= HDX_DM642_EMIF_ALIAS &&
        addr < HDX_DM642_EMIF_ALIAS + HDX_DM642_EMIF_SIZE) {
        s->emif[(addr - HDX_DM642_EMIF_ALIAS) / 4] = val;
        return;
    }

    /* the register the factory enables */
    if (addr == HDX_DM642_ENABLE_OFF || addr == HDX_DM642_ENABLE_ALIAS) {
        s->cfg_enable = val;
        if (val & HDX_CFG_ENABLE_BITS) {
            trace_hdx_dm642_bell(s->name, "the configuration is enabled");
        }
        return;
    }

    /* the module of the PCI */
    if (addr >= HDX_DM642_PCI_OFF &&
        addr < HDX_DM642_PCI_OFF + HDX_DM642_PCI_SIZE) {
        hdx_dm642_pci_write(s, addr - HDX_DM642_PCI_OFF, val);
        return;
    }

    /* the three registers of the host */
    if (addr >= HDX_DM642_HOST_OFF && addr <= HDX_DM642_HOST_OFF + 8) {
        switch (addr - HDX_DM642_HOST_OFF) {
        case 0:
            hdx_dm642_hsr_write(s, val);
            return;
        case 4:
            hdx_dm642_hdcr_write(s, val);
            return;
        case 8:
            hdx_dm642_dspp_write(s, val);
            return;
        default:
            break;
        }
    }

    trace_hdx_dm642_error(s->name, "the write of an unknown register", addr);
}

static const MemoryRegionOps hdx_dm642_mmio_ops = {
    .read = hdx_dm642_mmio_read,
    .write = hdx_dm642_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* ---------------------------------------------------------------------- */
/* The I/O space (BAR2): HSR, HDCR and DSPP                                 */
/* ---------------------------------------------------------------------- */

static uint64_t hdx_dm642_io_read(void *opaque, hwaddr addr, unsigned size)
{
    HdxDm642State *s = opaque;
    uint32_t val;

    trace_hdx_dm642_io(s->name, addr, 0);

    switch (addr & ~3u) {
    case 0x00:
        val = hdx_dm642_hsr_read(s);
        break;
    case 0x04:
        val = hdx_dm642_hdcr_read(s);
        break;
    case 0x08:
        val = hdx_dm642_dspp_read(s);
        break;
    default:
        trace_hdx_dm642_error(s->name, "the read of an unknown I/O register",
                              addr);
        return 0;
    }
    return val;
}

static void hdx_dm642_io_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
    HdxDm642State *s = opaque;

    trace_hdx_dm642_io(s->name, addr, val);

    switch (addr & ~3u) {
    case 0x00:
        hdx_dm642_hsr_write(s, val);
        return;
    case 0x04:
        hdx_dm642_hdcr_write(s, val);
        return;
    case 0x08:
        hdx_dm642_dspp_write(s, val);
        return;
    default:
        trace_hdx_dm642_error(s->name, "the write of an unknown I/O register",
                              addr);
        return;
    }
}

static const MemoryRegionOps hdx_dm642_io_ops = {
    .read = hdx_dm642_io_read,
    .write = hdx_dm642_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* ---------------------------------------------------------------------- */
/* The way of injecting data in the SDRAM of the DSP and of launching its DMA */
/* ---------------------------------------------------------------------- */

/*
 * The pattern of the test: the eight bars of colour, in the order of the
 * memory of the OSD of the FPGA, that is A, R, G, B
 * [fuente: qemu/hw/ppc/mpc83xx.c:1080-1090 (el OSD guarda A, R, G, B)].
 */
static const uint8_t hdx_dm642_bars[8][3] = {
    { 0x00, 0x00, 0x00 },
    { 0xff, 0xff, 0xff },
    { 0xff, 0xff, 0x00 },
    { 0x00, 0xff, 0xff },
    { 0x00, 0xff, 0x00 },
    { 0xff, 0x00, 0xff },
    { 0xff, 0x00, 0x00 },
    { 0x00, 0x00, 0xff },
};

/*
 * The commands of the injection (the property "inject-dm642" of the
 * device):
 *
 *   fill <dsp_addr> <len> <byte>        fill the SDRAM of the DSP
 *   poke <dsp_addr> <bytes in hex>      write bytes in the SDRAM
 *   dma <dsp_addr> <pci_addr> <len>     program the DMA and launch it
 *   frame <dsp_addr> <pci_addr> <w> <h> draw the bars of colour and launch
 *                                       the DMA with them
 */
static bool hdx_dm642_num(const char *str, uint64_t *out)
{
    char *end = NULL;
    uint64_t val;

    if (!str || !*str) {
        return false;
    }
    val = g_ascii_strtoull(str, &end, 0);
    if (!end || *end) {
        return false;
    }
    *out = val;
    return true;
}

static uint8_t *hdx_dm642_sdram_ptr(HdxDm642State *s, uint64_t dsp_addr,
                                    uint64_t len)
{
    uint64_t off;

    if (!hdx_dm642_dsp_offset(s, dsp_addr, len, &off)) {
        return NULL;
    }
    return (uint8_t *)memory_region_get_ram_ptr(&s->sdram) + off;
}

/* The DMA of the DSP, in pieces of the size that the PCIMC can hold */
static uint32_t hdx_dm642_launch_dma(HdxDm642State *s, uint32_t dsp_addr,
                                      uint32_t pci_addr, uint32_t len)
{
    uint32_t done = 0;
    uint32_t before_errors = s->dma_errors;

    while (done < len) {
        uint32_t chunk = len - done;

        if (chunk > 0xffff) {
            chunk = 0xffff;
        }
        s->dspma = dsp_addr + done;
        s->pcima = pci_addr + done;
        s->pcimc = (chunk << HDX_PCIMC_CNT_SHIFT) | HDX_PCIMC_START_WRITE;
        hdx_dm642_run_dma(s);
        if (s->dma_errors != before_errors) {
            break;
        }
        done += chunk;
    }
    return done;
}

static void hdx_dm642_do_fill(HdxDm642State *s, uint64_t addr, uint64_t len,
                              uint64_t byte)
{
    uint8_t *p = hdx_dm642_sdram_ptr(s, addr, len);

    if (!p) {
        trace_hdx_dm642_error(s->name, "the address is out of the SDRAM",
                              addr);
        return;
    }
    memset(p, byte & 0xff, len);
    trace_hdx_dm642_inject(s->name, "fill");
}

static void hdx_dm642_do_poke(HdxDm642State *s, uint64_t addr,
                              const char *hex)
{
    char *bytes = g_strstrip(g_strdup(hex));
    gsize n;
    uint8_t *p;

    if (strlen(bytes) % 2) {
        g_free(bytes);
        trace_hdx_dm642_error(s->name, "the bytes are not in pairs", 0);
        return;
    }
    n = strlen(bytes) / 2;
    p = hdx_dm642_sdram_ptr(s, addr, n);
    if (!p) {
        g_free(bytes);
        trace_hdx_dm642_error(s->name, "the address is out of the SDRAM",
                              addr);
        return;
    }
    for (gsize i = 0; i < n; i++) {
        char b[3] = { bytes[2 * i], bytes[2 * i + 1], 0 };

        p[i] = (uint8_t)strtoul(b, NULL, 16);
    }
    g_free(bytes);
    trace_hdx_dm642_inject(s->name, "poke");
}

static void hdx_dm642_do_dma(HdxDm642State *s, uint32_t dsp, uint32_t pci,
                             uint32_t len)
{
    uint32_t done = hdx_dm642_launch_dma(s, dsp, pci, len);

    trace_hdx_dm642_inject(s->name, "dma");
    trace_hdx_dm642_xfer(s->name, dsp, pci, done, "dsp to bus");
}

static void hdx_dm642_do_frame(HdxDm642State *s, uint32_t dsp, uint32_t pci,
                               uint32_t w, uint32_t h)
{
    uint8_t *p = hdx_dm642_sdram_ptr(s, dsp, (uint64_t)w * h * 4);
    uint32_t x, y;
    uint32_t done;

    if (!p || !w || !h) {
        trace_hdx_dm642_error(s->name, "the frame does not fit in the SDRAM",
                              dsp);
        return;
    }
    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            const uint8_t *c = hdx_dm642_bars[(x * 8) / w];
            uint8_t *px = p + ((size_t)y * w + x) * 4;

            px[0] = 0xff;             /* the alpha */
            px[1] = c[0];             /* the red */
            px[2] = c[1];             /* the green */
            px[3] = c[2];             /* the blue */
        }
    }
    done = hdx_dm642_launch_dma(s, dsp, pci, w * h * 4);
    trace_hdx_dm642_inject(s->name, "frame");
    trace_hdx_dm642_xfer(s->name, dsp, pci, done, "dsp to bus");
}

static void hdx_dm642_inject(HdxDm642State *s, const char *cmd)
{
    g_auto(GStrv) tok = NULL;
    uint64_t addr = 0, addr2 = 0, len = 0, val = 0;

    tok = g_strsplit(cmd, " ", -1);
    if (!tok[0] || !tok[1]) {
        trace_hdx_dm642_error(s->name, "the injection needs a command", 0);
        return;
    }

    if (!g_strcmp0(tok[0], "fill") && tok[2] && tok[3] &&
        hdx_dm642_num(tok[1], &addr) && hdx_dm642_num(tok[2], &len) &&
        hdx_dm642_num(tok[3], &val)) {
        hdx_dm642_do_fill(s, addr, len, val);
        return;
    }

    if (!g_strcmp0(tok[0], "poke") && tok[2] && hdx_dm642_num(tok[1], &addr)) {
        hdx_dm642_do_poke(s, addr, tok[2]);
        return;
    }

    if (!g_strcmp0(tok[0], "dma") && tok[2] && tok[3] &&
        hdx_dm642_num(tok[1], &addr) && hdx_dm642_num(tok[2], &addr2) &&
        hdx_dm642_num(tok[3], &len)) {
        hdx_dm642_do_dma(s, addr, addr2, len);
        return;
    }

    if (!g_strcmp0(tok[0], "frame") && tok[2] && tok[3] && tok[4] &&
        hdx_dm642_num(tok[1], &addr) && hdx_dm642_num(tok[2], &addr2) &&
        hdx_dm642_num(tok[3], &len) && hdx_dm642_num(tok[4], &val)) {
        hdx_dm642_do_frame(s, addr, addr2, len, val);
        return;
    }

    trace_hdx_dm642_error(s->name, "the injection command is not known", 0);
}

/*
 * The HMP command: the way of talking to the DSPs without a guest that
 * runs code on them (the "hdx_dm642" command).
 *
 *   hdx_dm642 <n> dump
 *   hdx_dm642 <n> fill <dsp_addr> <len> <byte>
 *   hdx_dm642 <n> dma <dsp_addr> <pci_addr> <len>
 *   hdx_dm642 <n> frame <dsp_addr> <pci_addr> <w> <h>
 */
void hmp_hdx_dm642(Monitor *mon, const QDict *qdict)
{
    int64_t index = qdict_get_int(qdict, "index");
    const char *cmd = qdict_get_str(qdict, "cmd");
    HdxDm642State *s;
    Error *err = NULL;
    int64_t a1, a2, a3, a4;
    bool has_a1, has_a2, has_a3, has_a4;

    if (index < 0 || index >= (int64_t)hdx_dm642_nr_devices) {
        monitor_printf(mon, "hdx_dm642: there is no DM642 %" PRId64 "\n",
                       index);
        return;
    }
    s = hdx_dm642_devices[index];

    /* the optional arguments are missing when they are negative */
    a1 = qdict_get_try_int(qdict, "a1", -1);
    a2 = qdict_get_try_int(qdict, "a2", -1);
    a3 = qdict_get_try_int(qdict, "a3", -1);
    a4 = qdict_get_try_int(qdict, "a4", -1);
    has_a1 = a1 >= 0;
    has_a2 = a2 >= 0;
    has_a3 = a3 >= 0;
    has_a4 = a4 >= 0;

    if (!g_strcmp0(cmd, "dump")) {
        char *dump = hdx_dm642_get_dump(OBJECT(s), &err);

        if (err) {
            hmp_handle_error(mon, err);
            return;
        }
        monitor_printf(mon, "%s\n", dump);
        g_free(dump);
        return;
    }

    if (!g_strcmp0(cmd, "fill") && has_a1 && has_a2 && has_a3) {
        hdx_dm642_do_fill(s, a1, a2, a3);
    } else if (!g_strcmp0(cmd, "dma") && has_a1 && has_a2 && has_a3) {
        hdx_dm642_do_dma(s, a1, a2, a3);
    } else if (!g_strcmp0(cmd, "frame") && has_a1 && has_a2 && has_a3 &&
               has_a4) {
        hdx_dm642_do_frame(s, a1, a2, a3, a4);
    } else {
        monitor_printf(mon, "hdx_dm642: the command \"%s\" needs its "
                       "arguments\n", cmd);
        return;
    }

    {
        char *dump = hdx_dm642_get_dump(OBJECT(s), &err);

        if (err) {
            hmp_handle_error(mon, err);
            return;
        }
        monitor_printf(mon, "%s\n", dump);
        g_free(dump);
    }
}

/* ---------------------------------------------------------------------- */
/* The device                                                              */
/* ---------------------------------------------------------------------- */

static void hdx_dm642_reset(DeviceState *dev)
{
    HdxDm642State *s = HDX_DM642(dev);

    memset(s->emif, 0, sizeof(s->emif));
    s->cfg_enable = 0;

    s->rsts_src = 0;
    s->pciis = 0;
    s->pciien = 0;
    s->dspma = 0;
    s->pcima = 0;
    s->pcimc = 0;
    s->cdspa = 0;
    s->cpcia = 0;
    s->ccnt = 0;
    s->halt = 0;

    s->hsr = 0;
    s->dspp = 0;
    s->page = 0;

    s->dsp_in_reset = true;
    s->dsp_running = false;

    s->irq_level = false;
    hdx_dm642_fw_reset(s);
}

static void hdx_dm642_realize(PCIDevice *pdev, Error **errp)
{
    HdxDm642State *s = HDX_DM642(pdev);

    memory_region_init_ram(&s->sdram, OBJECT(s), "hdx-dm642.sdram",
                           HDX_DM642_SDRAM_SIZE, errp);
    if (*errp) {
        return;
    }
    s->sram = g_malloc0(HDX_DM642_SRAM_SIZE);
    hdx_dm642_fw_init(s);
    memory_region_init_io(&s->mem, OBJECT(s), &hdx_dm642_mem_ops, s,
                          "hdx-dm642.mem", HDX_DM642_MEM_SIZE);
    memory_region_init_io(&s->mmio, OBJECT(s), &hdx_dm642_mmio_ops, s,
                          "hdx-dm642.mmio", HDX_DM642_MMIO_SIZE);
    memory_region_init_io(&s->io, OBJECT(s), &hdx_dm642_io_ops, s,
                          "hdx-dm642.io", HDX_DM642_IO_SIZE);

    pci_register_bar(pdev, HDX_DM642_BAR_MEM, PCI_BASE_ADDRESS_MEM_PREFETCH,
                     &s->mem);
    pci_register_bar(pdev, HDX_DM642_BAR_MMIO, 0, &s->mmio);
    pci_register_bar(pdev, HDX_DM642_BAR_IO, PCI_BASE_ADDRESS_SPACE_IO,
                     &s->io);

    /* the device raises its INTx line */
    pci_set_byte(pdev->config + PCI_INTERRUPT_PIN, 1);

    /*
     * The doorbell that the DSP rings to write the message unit of the
     * host (IMMR + 0x8068), which is connected in the board to the
     * message unit of the SoC.
     */
    qdev_init_gpio_out_named(DEVICE(pdev), &s->host_message,
                              HDX_DSP_GPIO_HOST_MESSAGE, 1);

    /* the list of the DSPs of the machine (for the HMP command) */
    if (hdx_dm642_nr_devices < HDX_DM642_MAX_DEVICES) {
        hdx_dm642_devices[hdx_dm642_nr_devices++] = s;
    }
}

static char *hdx_dm642_get_dump(Object *obj, Error **errp)
{
    HdxDm642State *s = HDX_DM642(obj);
    GString *out = g_string_new(NULL);

    g_string_append_printf(out, "%s: page=%u (0x%08x)%s", s->name, s->page,
                            s->page << HDX_DM642_PAGE_SHIFT,
                            hdx_dm642_page_valid(s) ? "" : " (out of the SDRAM)");
    g_string_append_printf(out, " emif=[0x%08x 0x%08x 0x%08x 0x%08x"
                            " 0x%08x 0x%08x 0x%08x 0x%08x 0x%08x]",
                            s->emif[0], s->emif[1], s->emif[2], s->emif[3],
                            s->emif[4], s->emif[5], s->emif[6], s->emif[7],
                            s->emif[8]);
    g_string_append_printf(out, " cfg=0x%08x", s->cfg_enable);
    g_string_append_printf(out, " hsr=0x%08x hdcr=0x%08x dspp=0x%08x",
                            hdx_dm642_hsr_read(s), hdx_dm642_hdcr_read(s),
                            hdx_dm642_dspp_read(s));
    g_string_append_printf(out, " rsts_src=0x%08x pciis=0x%08x pciien=0x%08x",
                            s->rsts_src, s->pciis, s->pciien);
    g_string_append_printf(out, " dspma=0x%08x pcima=0x%08x pcimc=0x%08x",
                            s->dspma, s->pcima, s->pcimc);
    g_string_append_printf(out, " cdspa=0x%08x cpcia=0x%08x ccnt=%u",
                            s->cdspa, s->cpcia, s->ccnt);
    g_string_append_printf(out, " dsp=%s irq=%d",
                            s->dsp_in_reset ? "in reset" :
                            (s->dsp_running ? "running" : "stopped"),
                            s->irq_level);
    g_string_append_printf(out, " dma_bytes=%llu dma_xfers=%u dma_errors=%u"
                            " cpu_bytes=%llu",
                            (unsigned long long)s->dma_bytes, s->dma_xfers,
                            s->dma_errors, (unsigned long long)s->cpu_bytes);

    return g_string_free(out, FALSE);
}

/*
 * The way of injecting data in the SDRAM of the DSP and of launching its
 * DMA, the same way the other devices of the HDX do it (the property
 * "inject-message" of the DaVinci and of the message unit).
 */
static void hdx_dm642_set_inject(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    HdxDm642State *s = HDX_DM642(obj);
    char *cmd = NULL;

    if (!visit_type_str(v, name, &cmd, errp)) {
        return;
    }
    hdx_dm642_inject(s, cmd);
    g_free(cmd);
}

static void hdx_dm642_instance_init(Object *obj)
{
    HdxDm642State *s = HDX_DM642(obj);

    s->name = g_strdup("hdx-dm642");
}

static const Property hdx_dm642_properties[] = {
    DEFINE_PROP_STRING("name", HdxDm642State, name),
    DEFINE_PROP_UINT32("boot-ms", HdxDm642State, boot_ms, 1500),
};

static void hdx_dm642_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = hdx_dm642_realize;
    k->vendor_id = 0x104c;
    k->device_id = 0x9065;
    k->class_id = HDX_DSP_CLASS_ID;
    device_class_set_legacy_reset(dc, hdx_dm642_reset);
    dc->desc = "TI TMS320DM642 video DSP (Polycom HDX)";
    device_class_set_props(dc, hdx_dm642_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);

    object_class_property_add_str(klass, "dump", hdx_dm642_get_dump, NULL);
    object_class_property_add(klass, "inject-dm642", "w", NULL,
                               hdx_dm642_set_inject, NULL, NULL);
}

static const TypeInfo hdx_dm642_types[] = {
    {
        .name          = TYPE_HDX_DM642,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(HdxDm642State),
        .instance_init = hdx_dm642_instance_init,
        .class_init    = hdx_dm642_class_init,
        .interfaces    = (const InterfaceInfo[]) {
            { INTERFACE_CONVENTIONAL_PCI_DEVICE },
            { },
        },
    },
};

DEFINE_TYPES(hdx_dm642_types)
