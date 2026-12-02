/*
 * The IPC plumbing of the Polycom HDX.
 *
 * The global semaphore of the control FPGA: ipc.ko serialises the access to
 * the structures it shares with the DSPs with a register of the FPGA, not
 * with a software lock:
 *
 *   get_master_semaphore():  write_fpga_reg(0x14, 1)   (ask for the lock)
 *                            read_fpga_reg(0x14) == 1   (the lock is ours)
 *   release_semaphore():     write_fpga_reg(0x14, 0)   (give it back)
 *
 * [re/out/ipc.c:1994-2027, 2074, 2176, 2216;
 *  docs/hdx-fisico/catalogo/04-dsp-e-ipc.md §5]
 *
 * write_fpga_reg()/read_fpga_reg() work on the control FPGA's BAR0
 * (0123:0001, 0x7CB00000) and byte-swap the value, because the FPGA's
 * registers are little-endian and the host is big-endian
 * [re/out/fpga.c:35-64].  The semaphore is therefore at BAR0 + 0x14.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/qdev.h"
#include "hw/misc/hdx-ipc.h"
#include "system/memory.h"
#include "trace.h"

struct HdxIpcSemaphore {
    DeviceState parent_obj;

    MemoryRegion mr;       /* the register, to overlay on the control FPGA */
    bool locked;           /* the host holds the lock */
};

static uint64_t hdx_ipc_semaphore_read(void *opaque, hwaddr addr,
                                        unsigned size)
{
    HdxIpcSemaphore *s = opaque;

    /*
     * The FPGA's registers are little-endian and the host reads them back
     * byte-swapped, so the guest sees the plain value.  The region is
     * DEVICE_LITTLE_ENDIAN, so the swap is done by the memory API.
     */
    return s->locked ? 1 : 0;
}

static void hdx_ipc_semaphore_write(void *opaque, hwaddr addr, uint64_t val,
                                     unsigned size)
{
    HdxIpcSemaphore *s = opaque;
    uint32_t host_val = val;    /* DEVICE_LITTLE_ENDIAN: already swapped */

    switch (host_val) {
    case 0:
        /* the host gives the lock back */
        s->locked = false;
        break;
    case 1:
        /* the host asks for the lock; it is the only owner in the model */
        s->locked = true;
        break;
    default:
        warn_report("hdx-ipc: bogus value 0x%08x written to the global "
                    "semaphore", host_val);
        break;
    }

    trace_hdx_ipc_semaphore(s->locked);
}

static const MemoryRegionOps hdx_ipc_semaphore_ops = {
    .read = hdx_ipc_semaphore_read,
    .write = hdx_ipc_semaphore_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

MemoryRegion *hdx_ipc_semaphore_mr(HdxIpcSemaphore *s)
{
    return &s->mr;
}

static void hdx_ipc_semaphore_reset(DeviceState *dev)
{
    HdxIpcSemaphore *s = HDX_IPC_SEMAPHORE(dev);

    s->locked = false;
}

static void hdx_ipc_semaphore_realize(DeviceState *dev, Error **errp)
{
    HdxIpcSemaphore *s = HDX_IPC_SEMAPHORE(dev);

    memory_region_init_io(&s->mr, OBJECT(s), &hdx_ipc_semaphore_ops, s,
                          TYPE_HDX_IPC_SEMAPHORE, 4);
}

static char *hdx_ipc_semaphore_get_dump(Object *obj, Error **errp)
{
    HdxIpcSemaphore *s = HDX_IPC_SEMAPHORE(obj);

    return g_strdup_printf("global semaphore: %s",
                            s->locked ? "locked" : "free");
}

static void hdx_ipc_semaphore_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = hdx_ipc_semaphore_realize;
    device_class_set_legacy_reset(dc, hdx_ipc_semaphore_reset);
    dc->desc = "Global IPC semaphore of the Polycom HDX control FPGA";

    object_class_property_add_str(klass, "dump", hdx_ipc_semaphore_get_dump,
                                  NULL);
}

static const TypeInfo hdx_ipc_semaphore_types[] = {
    {
        .name          = TYPE_HDX_IPC_SEMAPHORE,
        .parent        = TYPE_DEVICE,
        .instance_size = sizeof(HdxIpcSemaphore),
        .class_init    = hdx_ipc_semaphore_class_init,
    },
};

DEFINE_TYPES(hdx_ipc_semaphore_types)
