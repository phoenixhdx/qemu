/*
 * The message unit of the MPC83xx (the HDX host's SoC), at IMMR + 0x8068.
 *
 * On the real HDX 7000 a DSP (TriMedia, C64x or DaVinci-HD) does not use its
 * PCI INTx line to tell the host "I have data for you": it writes the
 * *message unit* of the MPC83xx, a 32 bit register in the CCSR, and the host
 * gets the **IRQ 69**.
 *
 * The firmware's driver is `ipc.ko`, which maps the register once
 * [re/out/ipc.c:53-54: `IMMR_MU = ioremap(get_immrbase() + 0x8068, 4)`] and
 * installs the handler of IRQ 69 the first time a DSP shows up
 * [re/out/ipc.c:260-268: `irq_create_mapping(0, 0x45)` = 69].
 *
 * The handler reads the register with a *byte reversed* 32 bit access
 * [re/ipc.dis, ipc_interrupt_handler @0x8c0: `lwbrx r31,0,r9`] and writes it
 * back with the same access [@0x8d4: `stwbrx r31,0,r11`], which is how the
 * hardware acknowledges (EOI) the message.  The value the handler works with
 * is a bitmap:
 *
 *   bit 0      -> "look at the global semaphores" (the FPGA's register 0x14)
 *   bit 1 + i -> "the DSP *i* has data" (ipc_info[i], in the order in which
 *                ipc.ko enumerates them: TriMedia, then the C64x, then the
 *                DaVinci-HD)
 *
 * [fuente: re/out/ipc.c:306-371; docs/hdx-fisico/catalogo/04-dsp-e-ipc.md §4.1]
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_MSG_UNIT_H
#define HW_MISC_HDX_MSG_UNIT_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_HDX_MSG_UNIT "hdx-msg-unit"
OBJECT_DECLARE_SIMPLE_TYPE(HdxMsgUnitState, HDX_MSG_UNIT)

/*
 * The number of DSPs the message unit can announce.  ipc.ko has room for 20
 * (`ipc_info[]` is 20 entries of 0x2D0 bytes, and the firmware asserts
 * "numProcs < 20"), so the bitmap has 20 DSP bits plus the semaphore flag.
 */
#define HDX_MSG_UNIT_NR_DSP    20

/* The registers of the message unit (offsets from IMMR + 0x8068) */
#define HDX_MSG_UNIT_MSG       0x00    /* the message register (4 bytes) */
#define HDX_MSG_UNIT_MASK      0x04    /* the source mask (4 bytes) */

/* The size of the message unit's register block */
#define HDX_MSG_UNIT_SIZE      0x08

/* The bits of the message */
#define HDX_MSG_SEMAPHORE      (1u << 0)   /* "check the global semaphores" */
#define HDX_MSG_DSP(i)         (1u << (1 + (i)))

struct HdxMsgUnitState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq out;                   /* to the IPIC (vector 69) */

    uint32_t message;               /* the latched message */
    uint32_t mask;                  /* the sources that may raise the IRQ */
    bool irq_level;                 /* the state of the interrupt line */
};

#endif /* HW_MISC_HDX_MSG_UNIT_H */
