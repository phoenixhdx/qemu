/*
 * IPC plumbing of the Polycom HDX: the doorbell the host rings to talk to a
 * DSP, and the global semaphore that serialises the access to the shared
 * structures.
 *
 * The HDX host (the MPC8343E) talks to its DSPs (TriMedia, C64x and
 * DaVinci-HD) through two mechanisms:
 *
 *  - a doorbell: a register the host writes at the end of every transfer to
 *    an IPC channel, which tells the DSP "there is something for you"
 *    [re/out/ipc.c:769, 1159, 1326];
 *  - a global semaphore, which is not a software lock but a register of the
 *    control FPGA (BAR0 + 0x14): the host writes 1 to take it and 0 to
 *    release it [re/out/ipc.c:1994-2027, 2074, 2176, 2216;
 *    docs/hdx-fisico/catalogo/04-dsp-e-ipc.md §5].
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_IPC_H
#define HW_MISC_HDX_IPC_H

#include "hw/core/irq.h"
#include "qom/object.h"

/*
 * The doorbell of a DSP and the answer it leaves behind.
 */
typedef struct HdxDspMailbox {
    uint32_t doorbell;     /* the last value the host rang */
    uint32_t answer;       /* what the DSP answered */
    bool     ringing;      /* the doorbell has not been served yet */
} HdxDspMailbox;

static inline void hdx_dsp_mailbox_reset(HdxDspMailbox *mb)
{
    mb->doorbell = 0;
    mb->answer = 0;
    mb->ringing = false;
}

static inline void hdx_dsp_mailbox_ring(HdxDspMailbox *mb, uint32_t val)
{
    mb->doorbell = val;
    mb->ringing = true;
}

/*
 * The doorbell a DSP rings to tell the host "I have data for you": in the
 * real hardware the DSP writes the *message unit* of the SoC (IMMR + 0x8068),
 * a 32 bit register of the MPC83xx, and the host gets the IRQ 69
 * [re/out/ipc.c:53-54, 260-268, 306-371;
 * docs/hdx-fisico/catalogo/04-dsp-e-ipc.md §4.1].
 *
 * The board connects this output to the input of the message unit that
 * belongs to the DSP, so the bit the host reads in the message is the one of
 * this DSP in ipc_info[].
 */
#define HDX_DSP_GPIO_HOST_MESSAGE "host-message"

static inline void hdx_dsp_host_message(qemu_irq irq)
{
    if (!irq) {
        return;
    }
    qemu_set_irq(irq, 1);
    qemu_set_irq(irq, 0);
}

/*
 * The global semaphore of the control FPGA.  It is not a PCI device: the
 * board overlays its 4-byte register on BAR0 + 0x14 of the control FPGA
 * (0123:0001).
 */
#define TYPE_HDX_IPC_SEMAPHORE "hdx-ipc-semaphore"
OBJECT_DECLARE_SIMPLE_TYPE(HdxIpcSemaphore, HDX_IPC_SEMAPHORE)

/* The memory region with the semaphore register */
MemoryRegion *hdx_ipc_semaphore_mr(HdxIpcSemaphore *s);

/*
 * The class code of the DSPs.  The class code of the real devices is not
 * known, so it is the one the RAM stand-in they replace used: 0x058000, a
 * memory controller (class 0x05, subclass 0x80, programming interface 0x00).
 */
#define HDX_DSP_CLASS_ID    0x0580

#endif /* HW_MISC_HDX_IPC_H */
