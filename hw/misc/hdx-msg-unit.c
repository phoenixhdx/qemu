/*
 * The message unit of the MPC83xx, the way a DSP of the Polycom HDX tells the
 * host "I have data for you".
 *
 * The register is at IMMR + 0x8068 (the CCSR of the MPC8343E).  The only
 * client in the real system is `ipc.ko`, which
 *
 *   - maps it once:  IMMR_MU = ioremap(get_immrbase() + 0x8068, 4)
 *     [re/out/ipc.c:53-54; re/ipc.dis, ipc_init_one @0x514-0x524]
 *   - installs the handler of IRQ 69 the first time a DSP appears:
 *     irq_create_mapping(0, 0x45) -> request_threaded_irq(..., "ipc", ...)
 *     [re/out/ipc.c:260-268; re/ipc.dis, ipc_init_one @0x5d8-0x600]
 *   - reads the register with a byte reversed 32 bit access and writes it
 *     back the same way, which acknowledges the message:
 *     lwbrx r31,0,r9 @0x8c0 / stwbrx r31,0,r11 @0x8d4
 *     [re/ipc.dis, ipc_interrupt_handler]
 *
 * The value the handler works with is a bitmap:
 *
 *   bit 0      -> "check the global semaphores" (the control FPGA's 0x14)
 *   bit 1 + i -> "the DSP *i* has data", ipc_info[i], in the order in which
 *                ipc.ko enumerates the DSPs: TriMedia, then the C64x, then
 *                the DaVinci-HD [re/out/ipc.c:3038-3083].
 *
 * [fuente: re/out/ipc.c:306-371; docs/hdx-fisico/catalogo/04-dsp-e-ipc.md §4.1]
 *
 * Byte order: the driver accesses the register with `lwbrx`/`stwbrx`, that is,
 * it reads and writes it *little endian* even though the host is big endian.
 * The register is therefore modelled little endian, so that the value the
 * driver sees is the bitmap it expects.
 *
 * The interrupt is an IPIC "internal low" source (SIIL_MU in the U-Boot
 * register map, u-boot-1.2.0/include/asm-ppc/immap_83xx.h:356), that is, the
 * SIMSR_L bit 5, which is the IPIC vector 64 + 5 = 69: exactly the vector the
 * firmware asks for.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/qapi-visit.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "hw/misc/hdx-msg-unit.h"
#include "trace.h"

/*
 * The interrupt is raised while there is a message the host has not
 * acknowledged yet, and only if the source that raised it is enabled in the
 * mask.
 */
static void hdx_msg_unit_update_irq(HdxMsgUnitState *s)
{
    bool level = (s->message & s->mask) != 0;

    if (level != s->irq_level) {
        s->irq_level = level;
        trace_hdx_msg_unit_irq(level);
        qemu_set_irq(s->out, level);
    }
}

/* A DSP writes the message unit: it has data for the host. */
static void hdx_msg_unit_set_dsp(void *opaque, int n, int level)
{
    HdxMsgUnitState *s = opaque;

    if (n < 0 || n >= HDX_MSG_UNIT_NR_DSP) {
        return;
    }

    /*
     * The message is a *latched* register: the bit stays up until the host
     * acknowledges it (the EOI, the write of the message register).  The
     * DSP pulses its line, so only the rising edge means anything.
     */
    if (level) {
        s->message |= HDX_MSG_DSP(n);
        trace_hdx_msg_unit_msg(s->message);
    }
    hdx_msg_unit_update_irq(s);
}

static uint64_t hdx_msg_unit_read(void *opaque, hwaddr addr, unsigned size)
{
    HdxMsgUnitState *s = opaque;
    uint64_t val;

    switch (addr) {
    case HDX_MSG_UNIT_MSG:
        val = s->message;
        break;
    case HDX_MSG_UNIT_MASK:
        val = s->mask;
        break;
    default:
        val = 0;
        break;
    }

    trace_hdx_msg_unit_read(addr, val);
    return val;
}

static void hdx_msg_unit_write(void *opaque, hwaddr addr, uint64_t val,
                                unsigned size)
{
    HdxMsgUnitState *s = opaque;

    trace_hdx_msg_unit_write(addr, val);

    switch (addr) {
    case HDX_MSG_UNIT_MSG:
        /*
         * The EOI: the driver writes the message it has read back, and the
         * hardware takes it as "the message has been served"
         * [re/ipc.dis, ipc_interrupt_handler @0x8d4].
         */
        s->message = 0;
        break;
    case HDX_MSG_UNIT_MASK:
        s->mask = val;
        break;
    default:
        break;
    }
    hdx_msg_unit_update_irq(s);
}

static const MemoryRegionOps hdx_msg_unit_ops = {
    .read = hdx_msg_unit_read,
    .write = hdx_msg_unit_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void hdx_msg_unit_reset(DeviceState *dev)
{
    HdxMsgUnitState *s = HDX_MSG_UNIT(dev);

    s->message = 0;
    s->mask = 0xffffffff;
    s->irq_level = false;
}

static void hdx_msg_unit_realize(DeviceState *dev, Error **errp)
{
    HdxMsgUnitState *s = HDX_MSG_UNIT(dev);

    memory_region_init_io(&s->mmio, OBJECT(s), &hdx_msg_unit_ops, s,
                          TYPE_HDX_MSG_UNIT, HDX_MSG_UNIT_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->out);

    /*
     * One input per DSP: the input number is the index of the DSP in
     * ipc_info[], which is the order in which ipc.ko enumerates them.
     */
    qdev_init_gpio_in(dev, hdx_msg_unit_set_dsp, HDX_MSG_UNIT_NR_DSP);
}

static char *hdx_msg_unit_get_dump(Object *obj, Error **errp)
{
    HdxMsgUnitState *s = HDX_MSG_UNIT(obj);

    return g_strdup_printf("message 0x%08x mask 0x%08x irq=%d",
                            s->message, s->mask, s->irq_level);
}

/*
 * The emulator's way of making a DSP announce itself: the message that goes
 * into the message unit, as the DSP would write it.
 */
static void hdx_msg_unit_set_inject(Object *obj, Visitor *v, const char *name,
                                     void *opaque, Error **errp)
{
    HdxMsgUnitState *s = HDX_MSG_UNIT(obj);
    uint32_t message;

    if (!visit_type_uint32(v, name, &message, errp)) {
        return;
    }

    s->message |= message;
    trace_hdx_msg_unit_msg(s->message);
    hdx_msg_unit_update_irq(s);
}

static void hdx_msg_unit_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = hdx_msg_unit_realize;
    device_class_set_legacy_reset(dc, hdx_msg_unit_reset);
    dc->desc = "Message unit of the MPC83xx (the DSP doorbell of the HDX)";

    object_class_property_add_str(klass, "dump", hdx_msg_unit_get_dump, NULL);
    object_class_property_add(klass, "inject-message", "w", NULL,
                              hdx_msg_unit_set_inject, NULL, NULL);
}

static const TypeInfo hdx_msg_unit_types[] = {
    {
        .name          = TYPE_HDX_MSG_UNIT,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(HdxMsgUnitState),
        .class_init    = hdx_msg_unit_class_init,
    },
};

DEFINE_TYPES(hdx_msg_unit_types)
