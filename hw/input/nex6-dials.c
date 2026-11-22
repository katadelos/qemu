/* Sony CXD4132 pulse counters for the two NEX-6 rotary encoders.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "qemu/module.h"

#define TYPE_NEX6_DIALS "nex6-dials"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6Dials, NEX6_DIALS)

struct Nex6Dials {
    SysBusDevice parent_obj;
    MemoryRegion io;
    uint16_t reg[2][12];
};

static uint64_t dial_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Dials *s = opaque;
    unsigned reg = off & 0xff;
    return reg <= 0x2c && !(reg & 3) ? s->reg[off >> 8][reg / 4] : 0;
}

static void dial_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    Nex6Dials *s = opaque;
    unsigned reg = off & 0xff;
    if (reg <= 0x2c && !(reg & 3)) {
        s->reg[off >> 8][reg / 4] = value;
    }
}

static const MemoryRegionOps dial_ops = {
    .read = dial_read, .write = dial_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
};

static void dial_step(void *opaque, int n, int level)
{
    Nex6Dials *s = opaque;
    unsigned bank = n / 2;
    /* LIRO c3595d14 divides encoder 0 by four and encoder 1 by one. */
    int ticks = bank ? 1 : 4;
    if (level && (s->reg[bank][0x2c / 4] & 1)) {
        s->reg[bank][0x14 / 4] += n & 1 ? ticks : -ticks;
    }
}

static void dial_init(Object *obj)
{
    Nex6Dials *s = NEX6_DIALS(obj);
    memory_region_init_io(&s->io, obj, &dial_ops, s, TYPE_NEX6_DIALS, 0x200);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
    qdev_init_gpio_in_named(DEVICE(s), dial_step, "step", 4);
}

static void dial_reset(DeviceState *dev)
{
    Nex6Dials *s = NEX6_DIALS(dev);
    memset(s->reg, 0, sizeof(s->reg));
}

static void dial_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), dial_reset);
}

static const TypeInfo dial_type = {
    .name = TYPE_NEX6_DIALS, .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6Dials), .instance_init = dial_init,
    .class_init = dial_class_init,
};

static void dial_register(void)
{
    type_register_static(&dial_type);
}
type_init(dial_register)
