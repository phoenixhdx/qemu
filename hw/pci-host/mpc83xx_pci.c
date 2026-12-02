/*
 * Freescale/NXP MPC83xx conventional PCI host controller (minimal)
 *
 * Only what Linux' fsl_pci/indirect_pci driver needs on MPC834x:
 *  - indirect configuration access: CONFIG_ADDRESS at +0x0 and
 *    CONFIG_DATA at +0x4, both little-endian (IMMR + 0x8300 for PCI1)
 *  - one root bus; outbound windows are mapped 1:1 by the board
 *  - INTA..INTD of every slot are swizzled onto 4 output lines
 *
 * Inbound/outbound ATMU registers (IMMR + 0x8400..) are not modelled:
 * the board maps the windows the firmware would have programmed.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pci_host.h"
#include "hw/pci-host/mpc83xx_pci.h"

static int mpc83xx_pci_map_irq(PCIDevice *pci_dev, int irq_num)
{
    return (irq_num + PCI_SLOT(pci_dev->devfn)) & 3;
}

static void mpc83xx_pci_set_irq(void *opaque, int irq_num, int level)
{
    Mpc83xxPCIState *s = opaque;

    qemu_set_irq(s->irqs[irq_num], level);
}

static void mpc83xx_pci_realize(DeviceState *dev, Error **errp)
{
    Mpc83xxPCIState *s = MPC83XX_PCI_HOST(dev);
    PCIHostState *phb = PCI_HOST_BRIDGE(dev);

    phb->bus = pci_register_root_bus(dev, NULL, mpc83xx_pci_set_irq,
                                     mpc83xx_pci_map_irq, s, &s->pci_mem,
                                     &s->pci_io, PCI_DEVFN(1, 0), 4,
                                     TYPE_PCI_BUS);
}

static void mpc83xx_pci_init(Object *obj)
{
    Mpc83xxPCIState *s = MPC83XX_PCI_HOST(obj);
    PCIHostState *phb = PCI_HOST_BRIDGE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    /* PCI bus address spaces; the board aliases the CPU windows into them */
    memory_region_init(&s->pci_mem, obj, "pci-mem", 4 * GiB);
    /* 16 MiB of I/O space, like the CPU window on the HDX (0xE2000000) */
    memory_region_init(&s->pci_io, obj, "pci-io", 16 * MiB);

    memory_region_init_io(&phb->conf_mem, obj, &pci_host_conf_le_ops, obj,
                          "pci-conf-addr", 4);
    memory_region_init_io(&phb->data_mem, obj, &pci_host_data_le_ops, obj,
                          "pci-conf-data", 4);
    sysbus_init_mmio(sbd, &phb->conf_mem);     /* 0: CONFIG_ADDRESS */
    sysbus_init_mmio(sbd, &phb->data_mem);     /* 1: CONFIG_DATA */
    sysbus_init_mmio(sbd, &s->pci_mem);        /* 2: PCI memory space */
    sysbus_init_mmio(sbd, &s->pci_io);         /* 3: PCI I/O space */

    for (int i = 0; i < ARRAY_SIZE(s->irqs); i++) {
        sysbus_init_irq(sbd, &s->irqs[i]);     /* INTA..INTD after swizzle */
    }
}

static void mpc83xx_pci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = mpc83xx_pci_realize;
    dc->fw_name = "pci";
    dc->user_creatable = false;
}

static const TypeInfo mpc83xx_pci_types[] = {
    {
        .name          = TYPE_MPC83XX_PCI_HOST,
        .parent        = TYPE_PCI_HOST_BRIDGE,
        .instance_size = sizeof(Mpc83xxPCIState),
        .instance_init = mpc83xx_pci_init,
        .class_init    = mpc83xx_pci_class_init,
    },
};

DEFINE_TYPES(mpc83xx_pci_types)
