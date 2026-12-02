/*
 * Freescale/NXP MPC83xx IPIC (Integrated Programmable Interrupt Controller)
 *
 * Minimal model, sufficient for the Linux driver (arch/powerpc/sysdev/ipic.c):
 *  - input lines are indexed by IPIC interrupt vector number
 *  - internal sources are level sensitive, external IRQ0..7 can be edge
 *  - SIVCR returns the lowest-numbered pending+unmasked vector
 *  - priority registers are stored but not used for arbitration
 *  - only the /int output is modelled (no /cint or /smi)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/intc/fsl_ipic.h"
#include "migration/vmstate.h"
#include "trace.h"

#define IPIC_SICFR      0x00
#define IPIC_SIVCR      0x04
#define IPIC_SIPNR_H    0x08
#define IPIC_SIPNR_L    0x0C
#define IPIC_SIPRR_A    0x10
#define IPIC_SIPRR_D    0x1C
#define IPIC_SIMSR_H    0x20
#define IPIC_SIMSR_L    0x24
#define IPIC_SICNR      0x28
#define IPIC_SEPNR      0x2C
#define IPIC_SMPRR_A    0x30
#define IPIC_SMPRR_B    0x34
#define IPIC_SEMSR      0x38
#define IPIC_SECNR      0x3C
#define IPIC_SERSR      0x40
#define IPIC_SERMR      0x44
#define IPIC_SERCR      0x48
#define IPIC_SIFCR_H    0x50
#define IPIC_SIFCR_L    0x54
#define IPIC_SEFCR      0x58
#define IPIC_SERFR      0x5C
#define IPIC_SCVCR      0x60
#define IPIC_SMVCR      0x64

typedef enum {
    SRC_NONE,
    SRC_INT_H,      /* SIPNR_H / SIMSR_H */
    SRC_INT_L,      /* SIPNR_L / SIMSR_L */
    SRC_EXT,        /* SEPNR / SEMSR */
} IpicSrcKind;

/*
 * Vector -> (register group, bit) mapping, same as ipic_info[] in Linux.
 * "bit" uses big-endian numbering: mask = 1 << (31 - bit).
 */
static IpicSrcKind ipic_src(unsigned vec, unsigned *bit)
{
    if (vec >= 1 && vec <= 16) {
        *bit = vec + 15;
        return SRC_INT_H;
    }
    if (vec >= 17 && vec <= 23) {       /* IRQ1..IRQ7 */
        *bit = vec - 16;
        return SRC_EXT;
    }
    if (vec >= 32 && vec <= 47) {
        *bit = vec - 32;
        return SRC_INT_H;
    }
    if (vec == 48) {                    /* IRQ0 */
        *bit = 0;
        return SRC_EXT;
    }
    if (vec >= 64 && vec <= 95) {
        *bit = vec - 64;
        return SRC_INT_L;
    }
    return SRC_NONE;
}

static inline uint32_t bebit(unsigned bit)
{
    return 1u << (31 - bit);
}

static bool ipic_level(FslIpicState *s, unsigned vec)
{
    return s->level[vec / 32] & (1u << (vec % 32));
}

/* External IRQn is edge-triggered when its EDIn bit in SECNR is set. */
static bool ipic_ext_is_edge(FslIpicState *s, unsigned bit)
{
    return s->secnr & (1u << (15 - bit));
}

static uint32_t ipic_sipnr(FslIpicState *s, IpicSrcKind kind)
{
    uint32_t v = 0;
    unsigned vec, bit;

    for (vec = 0; vec < FSL_IPIC_NUM_IRQS; vec++) {
        if (ipic_src(vec, &bit) == kind && ipic_level(s, vec)) {
            v |= bebit(bit);
        }
    }
    return v | (kind == SRC_INT_H ? s->sifcr_h : s->sifcr_l);
}

static uint32_t ipic_sepnr(FslIpicState *s)
{
    uint32_t v = s->sepnr;
    unsigned vec, bit;

    for (vec = 0; vec < FSL_IPIC_NUM_IRQS; vec++) {
        if (ipic_src(vec, &bit) == SRC_EXT && !ipic_ext_is_edge(s, bit) &&
            ipic_level(s, vec)) {
            v |= bebit(bit);
        }
    }
    return v | s->sefcr;
}

static bool ipic_vec_active(FslIpicState *s, unsigned vec)
{
    unsigned bit;

    switch (ipic_src(vec, &bit)) {
    case SRC_INT_H:
        return ipic_sipnr(s, SRC_INT_H) & s->simsr_h & bebit(bit);
    case SRC_INT_L:
        return ipic_sipnr(s, SRC_INT_L) & s->simsr_l & bebit(bit);
    case SRC_EXT:
        return ipic_sepnr(s) & s->semsr & bebit(bit);
    default:
        return false;
    }
}

static unsigned ipic_highest(FslIpicState *s)
{
    unsigned vec;

    for (vec = 1; vec < FSL_IPIC_NUM_IRQS; vec++) {
        if (ipic_vec_active(s, vec)) {
            return vec;
        }
    }
    return 0;
}

static void ipic_update(FslIpicState *s)
{
    qemu_set_irq(s->out, ipic_highest(s) != 0);
}

static void ipic_set_irq(void *opaque, int vec, int level)
{
    FslIpicState *s = opaque;
    unsigned bit;
    bool old = ipic_level(s, vec);

    trace_fsl_ipic_set_irq(vec, level);

    if (level) {
        s->level[vec / 32] |= 1u << (vec % 32);
    } else {
        s->level[vec / 32] &= ~(1u << (vec % 32));
    }

    if (ipic_src(vec, &bit) == SRC_EXT && ipic_ext_is_edge(s, bit) &&
        level && !old) {
        s->sepnr |= bebit(bit);
    }
    ipic_update(s);
}

static uint64_t ipic_read(void *opaque, hwaddr addr, unsigned size)
{
    FslIpicState *s = opaque;

    switch (addr) {
    case IPIC_SICFR:
        return s->sicfr;
    case IPIC_SIVCR: {
        unsigned vec = ipic_highest(s);
        /* IVECx (bits 0-5, coded) is not modelled; IVEC is bits 25-31 */
        return vec & 0x7f;
    }
    case IPIC_SIPNR_H:
        return ipic_sipnr(s, SRC_INT_H);
    case IPIC_SIPNR_L:
        return ipic_sipnr(s, SRC_INT_L);
    case IPIC_SIPRR_A ... IPIC_SIPRR_D:
        return s->siprr[(addr - IPIC_SIPRR_A) / 4];
    case IPIC_SIMSR_H:
        return s->simsr_h;
    case IPIC_SIMSR_L:
        return s->simsr_l;
    case IPIC_SICNR:
        return s->sicnr;
    case IPIC_SEPNR:
        return ipic_sepnr(s);
    case IPIC_SMPRR_A:
    case IPIC_SMPRR_B:
        return s->smprr[(addr - IPIC_SMPRR_A) / 4];
    case IPIC_SEMSR:
        return s->semsr;
    case IPIC_SECNR:
        return s->secnr;
    case IPIC_SERSR:
        return s->sersr;
    case IPIC_SERMR:
        return s->sermr;
    case IPIC_SERCR:
        return s->sercr;
    case IPIC_SIFCR_H:
        return s->sifcr_h;
    case IPIC_SIFCR_L:
        return s->sifcr_l;
    case IPIC_SEFCR:
        return s->sefcr;
    case IPIC_SERFR:
    case IPIC_SCVCR:
    case IPIC_SMVCR:
        return 0;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "fsl-ipic: bad read @0x%" HWADDR_PRIx
                      "\n", addr);
        return 0;
    }
}

static void ipic_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    FslIpicState *s = opaque;

    trace_fsl_ipic_write(addr, val);

    switch (addr) {
    case IPIC_SICFR:
        s->sicfr = val;
        break;
    case IPIC_SIPRR_A ... IPIC_SIPRR_D:
        s->siprr[(addr - IPIC_SIPRR_A) / 4] = val;
        break;
    case IPIC_SIMSR_H:
        s->simsr_h = val;
        break;
    case IPIC_SIMSR_L:
        s->simsr_l = val;
        break;
    case IPIC_SICNR:
        s->sicnr = val;
        break;
    case IPIC_SEPNR:
        /* write-1-to-clear for latched edges */
        s->sepnr &= ~val;
        break;
    case IPIC_SMPRR_A:
    case IPIC_SMPRR_B:
        s->smprr[(addr - IPIC_SMPRR_A) / 4] = val;
        break;
    case IPIC_SEMSR:
        s->semsr = val;
        break;
    case IPIC_SECNR:
        s->secnr = val;
        break;
    case IPIC_SERSR:
        s->sersr &= ~val;
        break;
    case IPIC_SERMR:
        s->sermr = val;
        break;
    case IPIC_SERCR:
        s->sercr = val;
        break;
    case IPIC_SIFCR_H:
        s->sifcr_h = val;
        break;
    case IPIC_SIFCR_L:
        s->sifcr_l = val;
        break;
    case IPIC_SEFCR:
        s->sefcr = val;
        break;
    case IPIC_SIVCR:
    case IPIC_SIPNR_H:
    case IPIC_SIPNR_L:
    case IPIC_SERFR:
    case IPIC_SCVCR:
    case IPIC_SMVCR:
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "fsl-ipic: bad write @0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", addr, val);
        return;
    }
    ipic_update(s);
}

static const MemoryRegionOps ipic_ops = {
    .read = ipic_read,
    .write = ipic_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void ipic_reset(DeviceState *dev)
{
    FslIpicState *s = FSL_IPIC(dev);

    /*
     * The state of the input lines belongs to the devices that drive them,
     * and a machine reset resets those too, so the pending levels must go.
     * Leaving them behind would make the controller raise an interrupt
     * that nothing can acknowledge any more.
     */
    memset(s->level, 0, sizeof(s->level));
    s->sicfr = 0;
    memset(s->siprr, 0, sizeof(s->siprr));
    s->simsr_h = s->simsr_l = 0;
    s->sicnr = 0;
    s->sepnr = 0;
    memset(s->smprr, 0, sizeof(s->smprr));
    s->semsr = 0;
    s->secnr = 0;
    s->sersr = 0;
    s->sermr = 0xff000000;
    s->sercr = 0;
    s->sifcr_h = s->sifcr_l = s->sefcr = 0;
    ipic_update(s);
}

static void ipic_init(Object *obj)
{
    FslIpicState *s = FSL_IPIC(obj);

    memory_region_init_io(&s->mmio, obj, &ipic_ops, s, "fsl-ipic",
                          FSL_IPIC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->out);
    qdev_init_gpio_in(DEVICE(obj), ipic_set_irq, FSL_IPIC_NUM_IRQS);
}

static const VMStateDescription vmstate_fsl_ipic = {
    .name = TYPE_FSL_IPIC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(level, FslIpicState, FSL_IPIC_NUM_IRQS / 32),
        VMSTATE_UINT32(sicfr, FslIpicState),
        VMSTATE_UINT32_ARRAY(siprr, FslIpicState, 4),
        VMSTATE_UINT32(simsr_h, FslIpicState),
        VMSTATE_UINT32(simsr_l, FslIpicState),
        VMSTATE_UINT32(sicnr, FslIpicState),
        VMSTATE_UINT32(sepnr, FslIpicState),
        VMSTATE_UINT32_ARRAY(smprr, FslIpicState, 2),
        VMSTATE_UINT32(semsr, FslIpicState),
        VMSTATE_UINT32(secnr, FslIpicState),
        VMSTATE_UINT32(sersr, FslIpicState),
        VMSTATE_UINT32(sermr, FslIpicState),
        VMSTATE_UINT32(sercr, FslIpicState),
        VMSTATE_UINT32(sifcr_h, FslIpicState),
        VMSTATE_UINT32(sifcr_l, FslIpicState),
        VMSTATE_UINT32(sefcr, FslIpicState),
        VMSTATE_END_OF_LIST()
    }
};

static void ipic_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, ipic_reset);
    dc->vmsd = &vmstate_fsl_ipic;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo ipic_types[] = {
    {
        .name = TYPE_FSL_IPIC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(FslIpicState),
        .instance_init = ipic_init,
        .class_init = ipic_class_init,
    },
};

DEFINE_TYPES(ipic_types)
