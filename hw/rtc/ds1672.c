/*
 * Dallas/Maxim DS1672 I2C real-time counter
 *
 * A 32-bit seconds counter (registers 0-3, least significant byte first),
 * a control register (4: bit 7 EOSC = oscillator disabled) and a trickle
 * charger register (5). The register pointer auto-increments. The counter
 * follows QEMU's RTC clock (-rtc base=...), offset by whatever the guest
 * writes into it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "system/rtc.h"
#include "qom/object.h"

#define TYPE_DS1672 "ds1672"
OBJECT_DECLARE_SIMPLE_TYPE(DS1672State, DS1672)

#define DS1672_NREGS    6
#define DS1672_CTRL     4
#define DS1672_TRICKLE  5

struct DS1672State {
    I2CSlave parent_obj;

    int64_t offset;             /* guest time - QEMU RTC time, seconds */
    uint8_t regs[DS1672_NREGS];
    uint8_t ptr;
    bool addr_byte;
    bool counter_written;
};

static uint32_t ds1672_now(DS1672State *s)
{
    struct tm tm;

    qemu_get_timedate(&tm, 0);
    return (uint32_t)(mktimegm(&tm) + s->offset);
}

/* Latch the counter: reads see a consistent value for the whole transfer */
static void ds1672_capture(DS1672State *s)
{
    uint32_t t = ds1672_now(s);

    for (int i = 0; i < 4; i++) {
        s->regs[i] = t >> (8 * i);
    }
}

static int ds1672_event(I2CSlave *i2c, enum i2c_event event)
{
    DS1672State *s = DS1672(i2c);

    switch (event) {
    case I2C_START_RECV:
        ds1672_capture(s);
        break;
    case I2C_START_SEND:
        ds1672_capture(s);
        s->addr_byte = true;
        s->counter_written = false;
        break;
    case I2C_FINISH:
        if (s->counter_written) {
            struct tm tm;
            uint32_t t = s->regs[0] | s->regs[1] << 8 | s->regs[2] << 16 |
                         (uint32_t)s->regs[3] << 24;

            qemu_get_timedate(&tm, 0);
            s->offset = (int64_t)t - mktimegm(&tm);
            s->counter_written = false;
        }
        break;
    default:
        break;
    }
    return 0;
}

static uint8_t ds1672_recv(I2CSlave *i2c)
{
    DS1672State *s = DS1672(i2c);
    uint8_t v = s->ptr < DS1672_NREGS ? s->regs[s->ptr] : 0xff;

    s->ptr = (s->ptr + 1) % DS1672_NREGS;
    return v;
}

static int ds1672_send(I2CSlave *i2c, uint8_t data)
{
    DS1672State *s = DS1672(i2c);

    if (s->addr_byte) {
        s->ptr = data;
        s->addr_byte = false;
        return 0;
    }
    if (s->ptr < DS1672_NREGS) {
        s->regs[s->ptr] = data;
        if (s->ptr < 4) {
            s->counter_written = true;
        }
    }
    s->ptr = (s->ptr + 1) % DS1672_NREGS;
    return 0;
}

static void ds1672_reset(DeviceState *dev)
{
    DS1672State *s = DS1672(dev);

    /* oscillator running, trickle charger as on a battery-backed board */
    s->regs[DS1672_CTRL] = 0x00;
    s->regs[DS1672_TRICKLE] = 0xa5;
    s->ptr = 0;
    s->addr_byte = false;
    s->counter_written = false;
}

static const VMStateDescription vmstate_ds1672 = {
    .name = TYPE_DS1672,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, DS1672State),
        VMSTATE_INT64(offset, DS1672State),
        VMSTATE_UINT8_ARRAY(regs, DS1672State, DS1672_NREGS),
        VMSTATE_UINT8(ptr, DS1672State),
        VMSTATE_BOOL(addr_byte, DS1672State),
        VMSTATE_BOOL(counter_written, DS1672State),
        VMSTATE_END_OF_LIST()
    }
};

static void ds1672_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = ds1672_event;
    k->recv = ds1672_recv;
    k->send = ds1672_send;
    device_class_set_legacy_reset(dc, ds1672_reset);
    dc->vmsd = &vmstate_ds1672;
}

static const TypeInfo ds1672_types[] = {
    {
        .name          = TYPE_DS1672,
        .parent        = TYPE_I2C_SLAVE,
        .instance_size = sizeof(DS1672State),
        .class_init    = ds1672_class_init,
    },
};

DEFINE_TYPES(ds1672_types)
