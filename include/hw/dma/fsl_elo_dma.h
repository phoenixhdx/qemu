/*
 * Freescale "Elo" DMA controller of the MPC83xx
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DMA_FSL_ELO_DMA_H
#define HW_DMA_FSL_ELO_DMA_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_FSL_ELO_DMA "fsl-elo-dma"
OBJECT_DECLARE_SIMPLE_TYPE(FslEloDMAState, FSL_ELO_DMA)

#define FSL_ELO_DMA_CHANNELS  4
#define FSL_ELO_DMA_MMIO_SIZE 0x200     /* IMMR + 0x8100 .. 0x82FF */

typedef struct FslEloDMAChannel {
    uint32_t mr, sr, cdar, sar, dar, bcr, ndar;
} FslEloDMAChannel;

struct FslEloDMAState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;
    FslEloDMAChannel ch[FSL_ELO_DMA_CHANNELS];
};

#endif
