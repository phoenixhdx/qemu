/*
 * Freescale/NXP MPC83xx IPIC (Integrated Programmable Interrupt Controller)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_INTC_FSL_IPIC_H
#define HW_INTC_FSL_IPIC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_FSL_IPIC "fsl-ipic"
OBJECT_DECLARE_SIMPLE_TYPE(FslIpicState, FSL_IPIC)

/* Input lines are indexed by IPIC interrupt vector (0..127). */
#define FSL_IPIC_NUM_IRQS 128
#define FSL_IPIC_MMIO_SIZE 0x100

struct FslIpicState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq out;               /* to the core's /int */

    uint32_t level[FSL_IPIC_NUM_IRQS / 32];  /* raw input levels */

    /* registers */
    uint32_t sicfr;
    uint32_t siprr[4];
    uint32_t simsr_h;
    uint32_t simsr_l;
    uint32_t sicnr;
    uint32_t sepnr;             /* latched external edges */
    uint32_t smprr[2];
    uint32_t semsr;
    uint32_t secnr;
    uint32_t sersr;
    uint32_t sermr;
    uint32_t sercr;
    uint32_t sifcr_h;
    uint32_t sifcr_l;
    uint32_t sefcr;
};

#endif
