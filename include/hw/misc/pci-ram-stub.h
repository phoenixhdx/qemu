/*
 * Generic PCI stand-in device with RAM-backed BARs
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_PCI_RAM_STUB_H
#define HW_MISC_PCI_RAM_STUB_H

#include "qom/object.h"

#define TYPE_PCI_RAM_STUB "pci-ram-stub"
OBJECT_DECLARE_SIMPLE_TYPE(PciRamStubState, PCI_RAM_STUB)

/* Host pointer to the RAM behind a BAR (NULL if the BAR is not present) */
void *pci_ram_stub_bar_ptr(PciRamStubState *s, int bar);

/* The BAR's memory region, to overlay modelled registers on top of the RAM */
MemoryRegion *pci_ram_stub_bar_mr(PciRamStubState *s, int bar);

#endif
