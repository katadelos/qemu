/*
 * NEX-6 digital front-end interrupt routing.
 *
 * av-cam.bin registers its callbacks at 0xc34bdbd0 and unregisters them
 * at 0xc34bdcbe. These routines program a source route and set or clear
 * its enable bit. The two serial command sequencers signal sources 18/19.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "qemu/bitops.h"
#include "qemu/timer.h"

#define TYPE_NEX6_DFE "nex6-dfe"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6Dfe, NEX6_DFE)

typedef struct Nex6DfeSerial {
    MemoryRegion mmio;
    Nex6Dfe *dfe;
    unsigned source;
    uint32_t regs[0x610 / 4];
    QEMUTimer *timer;
    unsigned length;
} Nex6DfeSerial;

struct Nex6Dfe {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    qemu_irq int_n;
    Nex6DfeSerial serial[2];
    uint32_t pending;
    uint32_t mask;
    uint32_t route[32];
};

static void dfe_update(Nex6Dfe *s)
{
    qemu_set_irq(s->int_n, !(s->mask & s->pending));
}

static uint64_t serial_read(void *opaque, hwaddr addr, unsigned size)
{
    Nex6DfeSerial *port = opaque;

    return port->regs[addr / 4];
}

static void serial_complete(void *opaque)
{
    Nex6DfeSerial *port = opaque;
    Nex6Dfe *s = port->dfe;

    port->regs[0x600 / 4] |= 1;
    if (port->regs[0x608 / 4] & 1) {
        s->pending |= 1U << port->source;
        dfe_update(s);
    }
}

static void serial_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Nex6DfeSerial *port = opaque;
    uint32_t old = port->regs[addr / 4];

    /* The interrupt bank uses bit 0 for transfer end, W1C at +4. */
    if (addr == 0x604) {
        port->regs[0x600 / 4] &= ~value;
        return;
    }
    port->regs[addr / 4] = value;
    if (addr >= 0x40 && addr < 0x240) {
        port->length = (addr - 0x40) / 4 + 1;
    }
    /* The AV driver loads up to 128 bytes and pulses the serial strobe. */
    if (addr == 0x508 && !(old & 1) && (value & 1) && port->length &&
        (port->regs[0] & 1)) {
        /* av-cam.bin +0x3a216 budgets nine serial clocks per byte. */
        unsigned divider = MAX(1, port->regs[0x8 / 4] & 7);
        uint64_t clocks = 9 * divider * port->length;
        timer_mod(port->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  DIV_ROUND_UP(clocks * NANOSECONDS_PER_SECOND, 54000000));
        port->length = 0;
    }
}

static const MemoryRegionOps serial_ops = {
    .read = serial_read,
    .write = serial_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint64_t dfe_read(void *opaque, hwaddr addr, unsigned size)
{
    Nex6Dfe *s = opaque;

    if (addr >= 0x100 && addr < 0x180) {
        return s->route[(addr - 0x100) / 4];
    }
    if (addr == 0xf00 && (s->mask & s->pending)) {
        return s->route[ctz32(s->mask & s->pending)];
    }
    if (addr == 0x10) {
        return s->mask;
    }
    return 0;
}

static void dfe_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Nex6Dfe *s = opaque;

    if (addr >= 0x100 && addr < 0x180) {
        s->route[(addr - 0x100) / 4] = value;
    } else if (addr == 0x10) {
        s->mask |= value;
    } else if (addr == 0x14) {
        s->mask &= ~value;
    } else if (addr == 0xf00 && value == 1 && (s->mask & s->pending)) {
        s->pending &= ~(1U << ctz32(s->mask & s->pending));
    }
    dfe_update(s);
}

static const MemoryRegionOps dfe_ops = {
    .read = dfe_read,
    .write = dfe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void dfe_reset(DeviceState *dev)
{
    Nex6Dfe *s = NEX6_DFE(dev);

    s->pending = 0;
    s->mask = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(s->serial); i++) {
        memset(s->serial[i].regs, 0, sizeof(s->serial[i].regs));
        s->serial[i].length = 0;
        timer_del(s->serial[i].timer);
    }
    dfe_update(s);
    memset(s->route, 0, sizeof(s->route));
}

static void dfe_init(Object *obj)
{
    Nex6Dfe *s = NEX6_DFE(obj);

    memory_region_init_io(&s->mmio, obj, &dfe_ops, s, TYPE_NEX6_DFE, 0xf04);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->int_n);
    for (unsigned i = 0; i < ARRAY_SIZE(s->serial); i++) {
        Nex6DfeSerial *port = &s->serial[i];
        port->dfe = s;
        port->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, serial_complete, port);
        port->source = 18 + i;
        memory_region_init_io(&port->mmio, obj, &serial_ops, port,
                              "nex6.dfe-serial", sizeof(port->regs));
        sysbus_init_mmio(SYS_BUS_DEVICE(s), &port->mmio);
    }
}

static void dfe_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), dfe_reset);
}

static const TypeInfo dfe_info = {
    .name = TYPE_NEX6_DFE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6Dfe),
    .instance_init = dfe_init,
    .class_init = dfe_class_init,
};

static void dfe_register_types(void)
{
    type_register_static(&dfe_info);
}

type_init(dfe_register_types)
