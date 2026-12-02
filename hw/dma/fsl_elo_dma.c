/*
 * Freescale "Elo" DMA controller of the MPC83xx (4 channels, IMMR + 0x8100)
 *
 * Minimal model: direct and basic chaining mode, transfers are done
 * synchronously when CS (channel start) is set, then EOCDI is raised.
 *
 * Per channel (stride 0x80): MR 0x00, SR 0x04, CDAR 0x08, SAR 0x10,
 * DAR 0x18, BCR 0x20, NDAR 0x24. Global status DMAGSR at 0x1A8.
 *
 * Link descriptor (32 bytes): source +0x00, destination +0x08, next
 * descriptor +0x10 (bit 0 = end of list), byte count +0x18.
 *
 * BYTE ORDER.  The eLo DMA of the e300 is the little-endian member of the
 * family (the e500/e85xx one is big-endian): its registers and its link
 * descriptors hold the fields in little-endian order, which is what Linux's
 * "fsldma" driver does for the "fsl,elo-dma" compatible of the 83xx
 * (FSL_DMA_IP_83XX | FSL_DMA_LITTLE_ENDIAN: out_le32()/in_le32() for the
 * registers and cpu_to_le32() for the descriptors,
 * linux/drivers/dma/fsldma.c:1273-1277).
 *
 * That is also the byte order of the descriptors that the vendor's driver
 * (ipc.ko) writes in the real HDX: it stores every 32-bit field of the
 * descriptor byte-swapped (bswap32()), i.e. little-endian in memory
 * (re/ipc.dis, setDesc @0x3f9c; docs/hdx-fisico/catalogo/
 * 03-framebuffer-dma-scanout.md §7.5).
 *
 * The 64-bit registers (CDAR/SAR/DAR/NDAR) are split in two 32-bit halves:
 * the *low* half is at the lower offset (that is where the 32-bit address
 * of the 83xx lives) and the high half (the attributes and the extended
 * address bits, always 0 here) at offset+4.
 *
 * Not modelled: bandwidth/priority control, attributes, segment/list
 * interrupts other than end-of-chain, external (DREQ) mode.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/dma/fsl_elo_dma.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "migration/vmstate.h"
#include "trace.h"

#define CH_STRIDE   0x80
#define CH_MR       0x00
#define CH_SR       0x04
/*
 * CDAR/SAR/DAR/NDAR are 64-bit registers split in two 32-bit words: the low
 * word (the 32-bit address) at the lower offset, the high word (the transfer
 * attributes and the extended address bits) at offset+4.  On the MPC834x the
 * attribute word is 0 for a plain DDR<->local/PCI transfer, so we track only
 * the address (low word).
 */
#define CH_CDAR     0x08
#define CH_CDAR_HI  0x0c
#define CH_SAR      0x10
#define CH_SAR_HI   0x14
#define CH_DAR      0x18
#define CH_DAR_HI   0x1c
#define CH_BCR      0x20
#define CH_NDAR     0x24
#define CH_NDAR_HI  0x28
#define DMAGSR      0x1a8

#define MR_CS       (1u << 0)   /* channel start */
#define MR_CC       (1u << 1)   /* channel continue */
#define MR_CTM      (1u << 2)   /* channel transfer mode: 1 = direct */
#define MR_EIE      (1u << 6)   /* error interrupt enable */
#define MR_EOTIE    (1u << 7)   /* end of transfer interrupt enable */

#define SR_EOCDI    (1u << 0)   /* end of chain/direct interrupt */
#define SR_EOSI     (1u << 1)   /* end of segment interrupt */
#define SR_CB       (1u << 2)   /* channel busy */
#define SR_TE       (1u << 7)   /* transfer error */

#define DESC_EOL    (1u << 0)
#define DESC_ADDR_MASK (~0x1fu)

/* Guard against looping descriptor lists */
#define MAX_DESCRIPTORS 65536

static void elo_dma_update_irq(FslEloDMAState *s)
{
    bool level = false;

    for (int i = 0; i < FSL_ELO_DMA_CHANNELS; i++) {
        FslEloDMAChannel *c = &s->ch[i];

        if (((c->sr & SR_EOCDI) && (c->mr & MR_EOTIE)) ||
            ((c->sr & SR_TE) && (c->mr & MR_EIE))) {
            level = true;
        }
    }
    qemu_set_irq(s->irq, level);
}

/* Copy len bytes physical -> physical. Returns false on a bus error. */
static bool elo_dma_copy(FslEloDMAState *s, uint32_t src, uint32_t dst,
                         uint32_t len)
{
    uint8_t buf[4096];

    while (len) {
        uint32_t n = MIN(len, sizeof(buf));

        if (dma_memory_read(&address_space_memory, src, buf, n,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
            dma_memory_write(&address_space_memory, dst, buf, n,
                             MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
        src += n;
        dst += n;
        len -= n;
    }
    return true;
}

static void elo_dma_run(FslEloDMAState *s, int n)
{
    FslEloDMAChannel *c = &s->ch[n];
    bool ok = true;

    if (c->mr & MR_CTM) {
        trace_fsl_elo_dma_direct(n, c->sar, c->dar, c->bcr);
        ok = elo_dma_copy(s, c->sar, c->dar, c->bcr);
        if (ok) {
            c->sar += c->bcr;
            c->dar += c->bcr;
            c->bcr = 0;
        }
    } else {
        uint32_t desc = (c->cdar ? c->cdar : c->ndar) & DESC_ADDR_MASK;
        int count = 0;

        for (;;) {
            uint32_t d[8];

            if (dma_memory_read(&address_space_memory, desc, d, sizeof(d),
                                MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                ok = false;
                break;
            }
            c->cdar = desc;
            /*
             * Link descriptor of the e300 (fsldma / MPC834x): each of
             * src/dst/next is a 64-bit field with the attributes in the high
             * word and the 32-bit address in the low word, and every field
             * is stored little-endian (the driver uses cpu_to_le32()).
             *   d[0]=src_lo d[1]=src_hi d[2]=dst_lo d[3]=dst_hi
             *   d[4]=next_lo d[5]=next_hi d[6]=count
             */
            c->sar = le32_to_cpu(d[0]);
            c->dar = le32_to_cpu(d[2]);
            c->ndar = le32_to_cpu(d[4]);
            c->bcr = le32_to_cpu(d[6]);
            trace_fsl_elo_dma_desc(n, desc, c->sar, c->dar, c->bcr, c->ndar);
            if (!elo_dma_copy(s, c->sar, c->dar, c->bcr)) {
                ok = false;
                break;
            }
            c->bcr = 0;
            if ((c->ndar & DESC_EOL) || ++count >= MAX_DESCRIPTORS) {
                if (count >= MAX_DESCRIPTORS) {
                    qemu_log_mask(LOG_GUEST_ERROR,
                                  "fsl-elo-dma: ch%d descriptor list too long\n",
                                  n);
                }
                break;
            }
            desc = c->ndar & DESC_ADDR_MASK;
        }
    }

    c->sr &= ~SR_CB;
    c->sr |= ok ? SR_EOCDI : SR_TE;
    c->mr &= ~MR_CS;
    elo_dma_update_irq(s);
}

static uint64_t elo_dma_read(void *opaque, hwaddr addr, unsigned size)
{
    FslEloDMAState *s = opaque;
    int n = addr / CH_STRIDE;
    FslEloDMAChannel *c;
    uint32_t gsr = 0;

    if (addr == DMAGSR) {
        /* one status byte per channel, channel 0 in the MSB */
        for (int i = 0; i < FSL_ELO_DMA_CHANNELS; i++) {
            gsr |= (s->ch[i].sr & 0xff) << (24 - 8 * i);
        }
        return gsr;
    }
    if (n >= FSL_ELO_DMA_CHANNELS) {
        return 0;
    }
    c = &s->ch[n];
    switch (addr % CH_STRIDE) {
    case CH_MR:   return c->mr;
    case CH_SR:   return c->sr;
    case CH_CDAR: return c->cdar;
    case CH_SAR:  return c->sar;
    case CH_DAR:  return c->dar;
    case CH_BCR:  return c->bcr;
    case CH_NDAR: return c->ndar;
    /* high words: attributes + extended address (0 on MPC834x) */
    case CH_CDAR_HI:
    case CH_SAR_HI:
    case CH_DAR_HI:
    case CH_NDAR_HI:
        return 0;
    default:
        qemu_log_mask(LOG_UNIMP, "fsl-elo-dma: read @0x%" HWADDR_PRIx "\n",
                      addr);
        return 0;
    }
}

static void elo_dma_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    FslEloDMAState *s = opaque;
    int n = addr / CH_STRIDE;
    FslEloDMAChannel *c;

    if (n >= FSL_ELO_DMA_CHANNELS) {
        return;
    }
    c = &s->ch[n];
    switch (addr % CH_STRIDE) {
    case CH_MR: {
        bool start = (val & MR_CS) && !(c->mr & MR_CS);

        c->mr = val;
        if (start) {
            c->sr |= SR_CB;
            elo_dma_run(s, n);
        }
        break;
    }
    case CH_SR:
        c->sr &= ~(val & (SR_EOCDI | SR_EOSI | SR_TE));   /* w1c */
        elo_dma_update_irq(s);
        break;
    case CH_CDAR: c->cdar = val; break;
    case CH_SAR:  c->sar = val;  break;
    case CH_DAR:  c->dar = val;  break;
    case CH_BCR:  c->bcr = val;  break;
    case CH_NDAR: c->ndar = val; break;
    /* high words: attributes + extended address, ignored (0 on MPC834x) */
    case CH_CDAR_HI:
    case CH_SAR_HI:
    case CH_DAR_HI:
    case CH_NDAR_HI:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "fsl-elo-dma: write @0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", addr, val);
        break;
    }
}

static const MemoryRegionOps elo_dma_ops = {
    .read = elo_dma_read,
    .write = elo_dma_write,
    /* The eLo DMA of the e300 is the little-endian member of the family:
     * the Linux driver (fsldma, "fsl,elo-dma") accesses its registers with
     * out_le32()/in_le32() (FSL_DMA_LITTLE_ENDIAN). */
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void elo_dma_reset(DeviceState *dev)
{
    FslEloDMAState *s = FSL_ELO_DMA(dev);

    memset(s->ch, 0, sizeof(s->ch));
    elo_dma_update_irq(s);
}

static void elo_dma_init(Object *obj)
{
    FslEloDMAState *s = FSL_ELO_DMA(obj);

    memory_region_init_io(&s->mmio, obj, &elo_dma_ops, s, "fsl-elo-dma",
                          FSL_ELO_DMA_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_elo_dma_channel = {
    .name = "fsl-elo-dma-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(mr, FslEloDMAChannel),
        VMSTATE_UINT32(sr, FslEloDMAChannel),
        VMSTATE_UINT32(cdar, FslEloDMAChannel),
        VMSTATE_UINT32(sar, FslEloDMAChannel),
        VMSTATE_UINT32(dar, FslEloDMAChannel),
        VMSTATE_UINT32(bcr, FslEloDMAChannel),
        VMSTATE_UINT32(ndar, FslEloDMAChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_elo_dma = {
    .name = TYPE_FSL_ELO_DMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ch, FslEloDMAState, FSL_ELO_DMA_CHANNELS, 1,
                             vmstate_elo_dma_channel, FslEloDMAChannel),
        VMSTATE_END_OF_LIST()
    }
};

static void elo_dma_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, elo_dma_reset);
    dc->vmsd = &vmstate_elo_dma;
}

static const TypeInfo elo_dma_types[] = {
    {
        .name          = TYPE_FSL_ELO_DMA,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(FslEloDMAState),
        .instance_init = elo_dma_init,
        .class_init    = elo_dma_class_init,
    },
};

DEFINE_TYPES(elo_dma_types)
