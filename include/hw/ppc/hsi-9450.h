/*
 * HSI transport and Gennum 9450 output scaler of the Polycom HDX
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_PPC_HSI_9450_H
#define HW_PPC_HSI_9450_H

#include "qom/object.h"
#include "system/memory.h"

#define TYPE_HSI_9450 "hsi-9450"
OBJECT_DECLARE_SIMPLE_TYPE(Hsi9450State, HSI_9450)

/*
 * The window with the HSI comm registers (the control FPGA's BAR1).  It is
 * meant to be mapped over the RAM the PCI stand-in gives to that BAR.
 */
MemoryRegion *hsi_9450_mr(Hsi9450State *s);

#endif /* HW_PPC_HSI_9450_H */
