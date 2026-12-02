/*
 * Freescale/NXP MPC83xx conventional PCI host controller (minimal)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_PCI_HOST_MPC83XX_PCI_H
#define HW_PCI_HOST_MPC83XX_PCI_H

#include "hw/pci/pci_host.h"
#include "qom/object.h"

#define TYPE_MPC83XX_PCI_HOST "mpc83xx-pci-host"
OBJECT_DECLARE_SIMPLE_TYPE(Mpc83xxPCIState, MPC83XX_PCI_HOST)

struct Mpc83xxPCIState {
    PCIHostState parent_obj;

    MemoryRegion pci_mem;
    MemoryRegion pci_io;
    qemu_irq irqs[4];
};

#endif
