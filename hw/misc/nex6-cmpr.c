/*
 * Sony CXD4132 CMPR core interface. See mach-cxd4132/include/mach/cmpr.h
 * and the AV interrupt handlers starting at 0xc34b8c02.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"

#define TYPE_NEX6_CMPR "nex6-cmpr"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6Cmpr, NEX6_CMPR)

enum {
    CMPR_CLOCK = 0, CMPR_RUN = 4, CMPR_PROGRAM = 8,
    CMPR_RAW = 0x100, CMPR_STATUS = 0x104, CMPR_ENABLE = 0x108,
    CMPR_MAILBOX = 0x110, CMPR_END = 0x120,
};

struct Nex6Cmpr {
    SysBusDevice parent_obj;
    MemoryRegion io;
    qemu_irq irq;
    uint32_t regs[CMPR_END / 4];
};

static uint64_t cmpr_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Cmpr *s = opaque;
    return s->regs[off / 4];
}

static void cmpr_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    Nex6Cmpr *s = opaque;
    switch (off) {
    case CMPR_STATUS:
        s->regs[CMPR_RAW / 4] &= ~value;
        s->regs[CMPR_STATUS / 4] &= ~value;
        break;
    case CMPR_RUN:
        if ((value & 1) && !(s->regs[CMPR_RUN / 4] & 1) &&
            (s->regs[CMPR_CLOCK / 4] & 1) && s->regs[CMPR_PROGRAM / 4]) {
            /*
             * The coprocessor program is unsupported. Report an unsuccessful
             * terminal factor: LIRO maps factor 2 to error 0x2d2. Factor 1
             * would claim the requested output buffer was produced.
             */
            s->regs[CMPR_RAW / 4] |= 2;
            s->regs[CMPR_STATUS / 4] |= 2;
        }
        s->regs[CMPR_RUN / 4] = value;
        break;
    case CMPR_PROGRAM:
    case CMPR_CLOCK:
    case CMPR_ENABLE:
    case CMPR_MAILBOX ... CMPR_END - 4:
        s->regs[off / 4] = value;
        break;
    default:
        return;
    }
    qemu_set_irq(s->irq, !!(s->regs[CMPR_STATUS / 4] &
                            s->regs[CMPR_ENABLE / 4]));
}

static const MemoryRegionOps cmpr_ops = {
    .read = cmpr_read, .write = cmpr_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void cmpr_reset(DeviceState *dev)
{
    Nex6Cmpr *s = NEX6_CMPR(dev);
    memset(s->regs, 0, sizeof(s->regs));
    qemu_irq_lower(s->irq);
}

static void cmpr_init(Object *obj)
{
    Nex6Cmpr *s = NEX6_CMPR(obj);
    memory_region_init_io(&s->io, obj, &cmpr_ops, s, TYPE_NEX6_CMPR, CMPR_END);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
}

static void cmpr_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), cmpr_reset);
}

static const TypeInfo cmpr_info = {
    .name = TYPE_NEX6_CMPR,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6Cmpr),
    .instance_init = cmpr_init,
    .class_init = cmpr_class_init,
};

static void cmpr_register_types(void)
{
    type_register_static(&cmpr_info);
}
type_init(cmpr_register_types)
