/*
 * HSI transport and Gennum 9450 output scaler of the Polycom HDX
 *
 * The control FPGA of the HDX (PCI 0123:0001) bridges the CPU to the two
 * Gennum 9450 output scalers over HSI (Hyper Serial Interface).  The CPU
 * side of that bridge is the "comm" register file in the FPGA's BAR1 (4 KiB
 * at 0x7cc00000 on a real unit), with one set of registers per scaler:
 *
 *   offset (channel 0)   register
 *   0xfc                  MasterTop   host -> 9450 packet
 *   0xb4                  MasterCA    write 0x1000000 to send the packet
 *   0x7c                  SlaveTop    9450 -> host packet
 *   0x34                  SlaveCA     bit 0x1000000: an answer is waiting
 *
 * Channel 1 (the second scaler) repeats the same registers at +0x100.
 *
 * A packet is a header word, len payload words and a checksum word, all 16
 * bits wide.  The header is ((len - 1) << 12) | opcode and the checksum is
 * the negated sum of the header and the payload.  The HSI bus is 16 bits
 * wide but the registers are 32, so every word travels byte swapped inside
 * its register:
 *
 *     out_be32(p, ((v & 0xff00) << 8) | ((v & 0xff) << 24))
 *
 * The host writes the packet downwards from MasterTop and reads the answer
 * downwards from SlaveTop (what vhad.ko does, and what the mainline ofdrm
 * driver does).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "system/memory.h"
#include "hw/ppc/hsi-9450.h"
#include "hw/core/qdev.h"
#include "trace.h"

#define HSI_9450_BAR_SIZE      4096
#define HSI_9450_CHANNELS      2
#define HSI_9450_CHAN_STRIDE   0x100

/* comm registers, offsets inside the BAR (channel 0) */
#define HSI_9450_SLAVE_CA      0x34
#define HSI_9450_SLAVE_TOP     0x7c
#define HSI_9450_MASTER_CA     0xb4
#define HSI_9450_MASTER_TOP    0xfc

/* MasterCA/SlaveCA: the bit means "send the packet"/"an answer is ready" */
#define HSI_9450_READY         0x01000000

/* a packet is a header, at most this many payload words and a checksum */
#define HSI_9450_MAX_PAYLOAD   16

/* opcodes we know about */
#define HSI_9450_OP_INIT_HL    0x11d    /* HSI_Init_HL / parametros (0x11d [sub, ...]) */
#define HSI_9450_OP_SET_FB     0x104    /* SetFrameBuffer */
#define HSI_9450_OP_SET_MODE   0x406    /* SetMode */
#define HSI_9450_OP_OUT_CFREE  0x51d    /* OutCFree */
#define HSI_9450_OP_INIT       0x100    /* init */
#define HSI_9450_OP_10F        0x10f    /* init */
#define HSI_9450_OP_110        0x110    /* init */
#define HSI_9450_OP_10D        0x10d    /* init/input */

typedef struct Hsi9450Channel {
    bool detected;              /* the 9450 answered the detection */
    uint16_t fb_width;          /* SetFrameBuffer: active width */
    uint16_t fb_height;         /* SetFrameBuffer: frame buffer height */
    uint16_t mode_code;         /* SetMode: video mode code */
} Hsi9450Channel;

struct Hsi9450State {
    DeviceState parent_obj;

    MemoryRegion iomem;         /* the FPGA's BAR1 window */
    uint32_t regs[HSI_9450_BAR_SIZE / 4];

    Hsi9450Channel ch[HSI_9450_CHANNELS];
};

/*
 * The HSI bus is 16 bits wide and the comm registers are 32: the 9450 sees
 * every word byte swapped inside its register.
 */
static uint16_t hsi_9450_get_word(uint32_t v)
{
    return (v >> 24) | ((v >> 8) & 0xff00);
}

static uint32_t hsi_9450_put_word(uint16_t v)
{
    return ((v & 0xff00) << 8) | ((v & 0x00ff) << 24);
}

/*
 * Run the command the host just sent to the 9450 of channel "ch" and leave
 * the answer in the slave registers.
 */
static void hsi_9450_exec(Hsi9450State *s, int ch)
{
    uint32_t base = ch * HSI_9450_CHAN_STRIDE;
    uint16_t hw[HSI_9450_MAX_PAYLOAD + 2] = { 0 };
    uint16_t resp[3];
    uint16_t op, len, status = 0;
    uint32_t sum = 0;
    unsigned i;

    /* the header is the first word the host wrote, at MasterTop */
    hw[0] = hsi_9450_get_word(s->regs[(base + HSI_9450_MASTER_TOP) / 4]);
    op = hw[0] & 0x0fff;
    len = (hw[0] >> 12) + 1;

    if (len > HSI_9450_MAX_PAYLOAD) {
        warn_report("hsi-9450: ch%d: bogus packet length %u (op 0x%03x)",
                    ch, len, op);
        len = HSI_9450_MAX_PAYLOAD;
    }

    /* the payload and the checksum follow, downwards */
    for (i = 1; i <= len + 1; i++) {
        hw[i] = hsi_9450_get_word(
            s->regs[(base + HSI_9450_MASTER_TOP - 4 * i) / 4]);
    }

    for (i = 0; i <= len; i++) {
        sum += hw[i];
    }
    if ((sum + hw[len + 1]) & 0xffff) {
        warn_report("hsi-9450: ch%d: bad checksum on op 0x%03x (sum 0x%04x)",
                    ch, op, sum);
    }

    if (op != HSI_9450_OP_INIT_HL && !s->ch[ch].detected) {
        warn_report("hsi-9450: ch%d: op 0x%03x sin escalador detectado",
                    ch, op);
    }

    switch (op) {
    case HSI_9450_OP_INIT_HL:
        /*
         * El 0x11d sin argumentos es la deteccion; con argumentos, los
         * parametros de la salida (ventanas, OSD, capas: los compone la
         * maquina, ver hdx_hsi_shadow_param() en mpc83xx.c).
         */
        if (!s->ch[ch].detected) {
            info_report("hsi-9450: ch%d: escalador 9450 detectado "
                        "(HSI_Init_HL)", ch);
        }
        s->ch[ch].detected = true;
        break;
    case HSI_9450_OP_SET_FB:
        if (len < 2) {
            warn_report("hsi-9450: ch%d: SetFrameBuffer sin payload", ch);
            break;
        }
        s->ch[ch].fb_width = hw[1];
        s->ch[ch].fb_height = hw[2];
        break;
    case HSI_9450_OP_SET_MODE:
        if (len < 2) {
            warn_report("hsi-9450: ch%d: SetMode sin payload", ch);
            break;
        }
        s->ch[ch].mode_code = hw[2];
        info_report("hsi-9450: ch%d: escalador 9450: modo 0x%02x "
                    "(fb %ux%u)", ch, hw[2], s->ch[ch].fb_width,
                    s->ch[ch].fb_height);
        break;
    case HSI_9450_OP_OUT_CFREE:
    case HSI_9450_OP_INIT:
    case HSI_9450_OP_10F:
    case HSI_9450_OP_110:
    case HSI_9450_OP_10D:
        break;
    default:
        warn_report("hsi-9450: ch%d: unknown opcode 0x%03x", ch, op);
        status = 0xffff;
        break;
    }

    /*
     * The answer: header, one status word and the checksum, written
     * downwards from SlaveTop like the real scaler does.  The header of a
     * one word payload has no length bits, so it is the opcode itself.
     */
    resp[0] = op;
    resp[1] = status;
    resp[2] = (uint16_t)-(uint16_t)(resp[0] + resp[1]);
    for (i = 0; i < 3; i++) {
        s->regs[(base + HSI_9450_SLAVE_TOP - 4 * i) / 4] =
            hsi_9450_put_word(resp[i]);
    }

    /* and tell the host the answer is there */
    s->regs[(base + HSI_9450_SLAVE_CA) / 4] = HSI_9450_READY;

    trace_hsi_9450_packet(ch, op, len, status, resp[2]);
}

static uint64_t hsi_9450_read(void *opaque, hwaddr addr, unsigned size)
{
    Hsi9450State *s = opaque;

    return s->regs[addr / 4];
}

static void hsi_9450_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    Hsi9450State *s = opaque;
    unsigned ch;

    s->regs[addr / 4] = val;

    for (ch = 0; ch < HSI_9450_CHANNELS; ch++) {
        uint32_t base = ch * HSI_9450_CHAN_STRIDE;

        if (addr == base + HSI_9450_MASTER_CA && (val & HSI_9450_READY)) {
            /* the bit is a trigger: it is gone once the packet is sent */
            s->regs[addr / 4] = 0;
            hsi_9450_exec(s, ch);
        }
    }
}

static const MemoryRegionOps hsi_9450_ops = {
    .read = hsi_9450_read,
    .write = hsi_9450_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

MemoryRegion *hsi_9450_mr(Hsi9450State *s)
{
    return &s->iomem;
}

static void hsi_9450_realize(DeviceState *dev, Error **errp)
{
    Hsi9450State *s = HSI_9450(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &hsi_9450_ops, s,
                          TYPE_HSI_9450, HSI_9450_BAR_SIZE);
}

static void hsi_9450_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = hsi_9450_realize;
    dc->desc = "HSI transport and Gennum 9450 output scaler (Polycom HDX)";
}

static const TypeInfo hsi_9450_types[] = {
    {
        .name          = TYPE_HSI_9450,
        .parent        = TYPE_DEVICE,
        .instance_size = sizeof(Hsi9450State),
        .class_init    = hsi_9450_class_init,
    },
};

DEFINE_TYPES(hsi_9450_types)
