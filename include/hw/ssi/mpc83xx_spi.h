/*
 * Freescale MPC83xx SPI controller (CPU mode)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_MPC83XX_SPI_H
#define HW_SSI_MPC83XX_SPI_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_MPC83XX_SPI "mpc83xx-spi"
OBJECT_DECLARE_SIMPLE_TYPE(Mpc83xxSpiState, MPC83XX_SPI)

struct Mpc83xxSpiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    SSIBus *bus;

    uint32_t mode;
    uint32_t event;
    uint32_t mask;
    uint32_t rx;
};

#endif
