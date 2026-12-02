/*
 * Generic PCI stand-in device with RAM-backed BARs
 *
 * Lets a board expose a PCI function with a given vendor/device ID and
 * memory BARs of given sizes, so that drivers that just look the device
 * up, enable it and map its BARs can load.  Reads return what was last
 * written; nothing else is emulated.
 *
 *   -device pci-ram-stub,vendor-id=0x104c,device-id=0x9065,bar0-size=8M
 *
 * prefetch-mask / io-mask: bit n set = BAR n prefetchable / I/O space.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/pci/pci_device.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/pci-ram-stub.h"

#define PCI_RAM_STUB_BARS 6

struct PciRamStubState {
    PCIDevice parent_obj;

    uint16_t vendor_id;
    uint16_t device_id;
    uint32_t class_id;
    uint8_t revision;
    uint64_t bar_size[PCI_RAM_STUB_BARS];
    uint8_t prefetch_mask;
    uint8_t io_mask;

    MemoryRegion bar[PCI_RAM_STUB_BARS];
};

static void pci_ram_stub_realize(PCIDevice *pdev, Error **errp)
{
    PciRamStubState *s = PCI_RAM_STUB(pdev);
    int i;

    pci_set_word(pdev->config + PCI_VENDOR_ID, s->vendor_id);
    pci_set_word(pdev->config + PCI_DEVICE_ID, s->device_id);
    pci_set_byte(pdev->config + PCI_REVISION_ID, s->revision);
    pci_set_byte(pdev->config + PCI_CLASS_PROG, s->class_id & 0xff);
    pci_set_word(pdev->config + PCI_CLASS_DEVICE, s->class_id >> 8);
    pci_set_byte(pdev->config + PCI_INTERRUPT_PIN, 1);

    for (i = 0; i < PCI_RAM_STUB_BARS; i++) {
        uint8_t type = (s->io_mask & (1 << i)) ? PCI_BASE_ADDRESS_SPACE_IO
                                               : PCI_BASE_ADDRESS_SPACE_MEMORY;
        g_autofree char *name = NULL;

        if (!s->bar_size[i]) {
            continue;
        }
        if (!is_power_of_2(s->bar_size[i]) || s->bar_size[i] < 4) {
            error_setg(errp, "bar%d-size must be a power of 2 >= 4", i);
            return;
        }
        name = g_strdup_printf("%s.bar%d", object_get_typename(OBJECT(s)), i);
        memory_region_init_ram(&s->bar[i], OBJECT(s), name, s->bar_size[i],
                               errp);
        if (*errp) {
            return;
        }
        if (!(s->io_mask & (1 << i)) && (s->prefetch_mask & (1 << i))) {
            type |= PCI_BASE_ADDRESS_MEM_PREFETCH;
        }
        pci_register_bar(pdev, i, type, &s->bar[i]);
    }
}

void *pci_ram_stub_bar_ptr(PciRamStubState *s, int bar)
{
    if (bar < 0 || bar >= PCI_RAM_STUB_BARS || !s->bar_size[bar]) {
        return NULL;
    }
    return memory_region_get_ram_ptr(&s->bar[bar]);
}

MemoryRegion *pci_ram_stub_bar_mr(PciRamStubState *s, int bar)
{
    return &s->bar[bar];
}

static const Property pci_ram_stub_properties[] = {
    DEFINE_PROP_UINT16("vendor-id", PciRamStubState, vendor_id, 0x1234),
    DEFINE_PROP_UINT16("device-id", PciRamStubState, device_id, 0x0001),
    DEFINE_PROP_UINT32("class-id", PciRamStubState, class_id, 0x058000),
    DEFINE_PROP_UINT8("revision", PciRamStubState, revision, 0),
    DEFINE_PROP_SIZE("bar0-size", PciRamStubState, bar_size[0], 0),
    DEFINE_PROP_SIZE("bar1-size", PciRamStubState, bar_size[1], 0),
    DEFINE_PROP_SIZE("bar2-size", PciRamStubState, bar_size[2], 0),
    DEFINE_PROP_SIZE("bar3-size", PciRamStubState, bar_size[3], 0),
    DEFINE_PROP_SIZE("bar4-size", PciRamStubState, bar_size[4], 0),
    DEFINE_PROP_SIZE("bar5-size", PciRamStubState, bar_size[5], 0),
    DEFINE_PROP_UINT8("prefetch-mask", PciRamStubState, prefetch_mask, 0),
    DEFINE_PROP_UINT8("io-mask", PciRamStubState, io_mask, 0),
};

static void pci_ram_stub_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = pci_ram_stub_realize;
    /* real IDs come from the properties, written at realize time */
    k->vendor_id = 0x1234;
    k->device_id = 0x0001;
    k->class_id = PCI_CLASS_OTHERS;
    device_class_set_props(dc, pci_ram_stub_properties);
    dc->desc = "PCI device with RAM-backed BARs (driver stand-in)";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo pci_ram_stub_types[] = {
    {
        .name          = TYPE_PCI_RAM_STUB,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(PciRamStubState),
        .class_init    = pci_ram_stub_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { INTERFACE_CONVENTIONAL_PCI_DEVICE },
            { },
        },
    },
};

DEFINE_TYPES(pci_ram_stub_types)
