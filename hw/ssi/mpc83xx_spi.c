/*
 * Freescale MPC83xx SPI controller, CPU mode (IMMR + 0x7000)
 *
 * What Linux's spi_mpc8xxx driver uses: it writes one character to SPITD
 * and waits for the "receive not empty" event (SPIE[NE]) and its interrupt,
 * reads SPIRD and clears the event (write 1 to clear). Characters are 4 to
 * 16 bits (SPMODE[LEN] = bits - 1) or 32 (LEN = 0); data sits in the low
 * bits of SPITD/SPIRD. The transfer completes at once. Chip selects are
 * not part of the controller (boards drive them with GPIOs).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/mpc83xx_spi.h"
#include "migration/vmstate.h"
#include "trace.h"

#define SPI_MODE        0x20
#define SPI_EVENT       0x24
#define SPI_MASK        0x28
#define SPI_COMMAND     0x2c
#define SPI_TRANSMIT    0x30
#define SPI_RECEIVE     0x34
#define SPI_REGS_SIZE   0x1000

#define SPMODE_ENABLE   (1u << 24)
#define SPMODE_LEN(m)   (((m) >> 20) & 0xf)

#define SPIE_NE         (1u << 9)       /* receive not empty */
#define SPIE_NF         (1u << 8)       /* transmit not full */

static void mpc83xx_spi_update_irq(Mpc83xxSpiState *s)
{
    qemu_set_irq(s->irq, !!(s->event & s->mask));
}

static int mpc83xx_spi_bits(Mpc83xxSpiState *s)
{
    int len = SPMODE_LEN(s->mode);

    return len ? len + 1 : 32;
}

static void mpc83xx_spi_transmit(Mpc83xxSpiState *s, uint32_t val)
{
    int bits = mpc83xx_spi_bits(s);
    uint32_t mask = bits == 32 ? 0xffffffffu : (1u << bits) - 1;
    uint32_t rx;

    if (!(s->mode & SPMODE_ENABLE)) {
        qemu_log_mask(LOG_GUEST_ERROR, "mpc83xx-spi: transmit while disabled\n");
        return;
    }
    rx = ssi_transfer(s->bus, val & mask) & mask;
    trace_mpc83xx_spi_xfer(bits, val & mask, rx);
    s->rx = rx;
    s->event |= SPIE_NE;
    mpc83xx_spi_update_irq(s);
}

static uint64_t mpc83xx_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    Mpc83xxSpiState *s = opaque;

    switch (addr) {
    case SPI_MODE:
        return s->mode;
    case SPI_EVENT:
        return s->event | SPIE_NF;      /* the transmitter is never busy */
    case SPI_MASK:
        return s->mask;
    case SPI_RECEIVE:
        return s->rx;
    default:
        return 0;
    }
}

static void mpc83xx_spi_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    Mpc83xxSpiState *s = opaque;

    switch (addr) {
    case SPI_MODE:
        s->mode = val;
        break;
    case SPI_EVENT:
        s->event &= ~val;
        break;
    case SPI_MASK:
        s->mask = val;
        break;
    case SPI_TRANSMIT:
        mpc83xx_spi_transmit(s, val);
        return;
    case SPI_COMMAND:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "mpc83xx-spi: write 0x%" PRIx64 " at 0x%"
                      HWADDR_PRIx "\n", val, addr);
        break;
    }
    mpc83xx_spi_update_irq(s);
}

static const MemoryRegionOps mpc83xx_spi_ops = {
    .read = mpc83xx_spi_read,
    .write = mpc83xx_spi_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mpc83xx_spi_reset(DeviceState *dev)
{
    Mpc83xxSpiState *s = MPC83XX_SPI(dev);

    s->mode = 0;
    s->event = 0;
    s->mask = 0;
    s->rx = 0;
    mpc83xx_spi_update_irq(s);
}

static void mpc83xx_spi_realize(DeviceState *dev, Error **errp)
{
    Mpc83xxSpiState *s = MPC83XX_SPI(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &mpc83xx_spi_ops, s,
                          TYPE_MPC83XX_SPI, SPI_REGS_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->bus = ssi_create_bus(dev, "spi");
}

static const VMStateDescription vmstate_mpc83xx_spi = {
    .name = TYPE_MPC83XX_SPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(mode, Mpc83xxSpiState),
        VMSTATE_UINT32(event, Mpc83xxSpiState),
        VMSTATE_UINT32(mask, Mpc83xxSpiState),
        VMSTATE_UINT32(rx, Mpc83xxSpiState),
        VMSTATE_END_OF_LIST()
    }
};

static void mpc83xx_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = mpc83xx_spi_realize;
    device_class_set_legacy_reset(dc, mpc83xx_spi_reset);
    dc->vmsd = &vmstate_mpc83xx_spi;
}

static const TypeInfo mpc83xx_spi_types[] = {
    {
        .name          = TYPE_MPC83XX_SPI,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Mpc83xxSpiState),
        .class_init    = mpc83xx_spi_class_init,
    },
};

DEFINE_TYPES(mpc83xx_spi_types)
