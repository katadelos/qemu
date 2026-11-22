/*
 * Sony NEX-6 external memory controller chip-select multiplexer.
 * Stock unidrv1.ko multiplexer_switch/nand_probe share the 128 KiB
 * OneNAND register window between two independent chips.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/block/nex6-nand.h"

struct Nex6NandMux {
    SysBusDevice parent_obj;
    DeviceState *flash[2];
    MemoryRegion window, alias[2];
    qemu_irq irq;
    bool inactive[2], irq_level[2];
    int selected;
};

static void mux_update_irq(Nex6NandMux *s)
{
    qemu_set_irq(s->irq, s->selected >= 0 && s->flash[s->selected] &&
                 s->irq_level[s->selected]);
}

static void mux_set_bank(Nex6NandMux *s, int bank)
{
    if (s->selected == bank) {
        return;
    }
    memory_region_transaction_begin();
    for (int i = 0; i < 2; i++) {
        if (s->flash[i]) {
            memory_region_set_enabled(&s->alias[i], i == bank);
        }
    }
    s->selected = bank;
    memory_region_transaction_commit();
    mux_update_irq(s);
}

static void mux_chip_select(void *opaque, int i, int level)
{
    Nex6NandMux *s = opaque;
    s->inactive[i] = level;
    if (s->inactive[0] && s->inactive[1]) {
        mux_set_bank(s, -1);
    } else if (s->inactive[0] != s->inactive[1]) {
        mux_set_bank(s, s->inactive[0] ? 1 : 0);
    }
}

static void mux_chip_irq(void *opaque, int i, int level)
{
    Nex6NandMux *s = opaque;
    s->irq_level[i] = level;
    mux_update_irq(s);
}

DeviceState *nex6_nand_selected_chip(Nex6NandMux *s)
{
    return s->selected >= 0 ? s->flash[s->selected] : NULL;
}

static void mux_reset(DeviceState *dev)
{
    Nex6NandMux *s = NEX6_NAND_MUX(dev);
    s->inactive[0] = false;
    s->inactive[1] = true;
    mux_set_bank(s, 0);
    mux_update_irq(s);
}

static void mux_realize(DeviceState *dev, Error **errp)
{
    Nex6NandMux *s = NEX6_NAND_MUX(dev);
    if (!s->flash[0]) {
        error_setg(errp, "NEX-6 requires a boot OneNAND chip");
        return;
    }
    s->selected = -1;
    memory_region_init(&s->window, OBJECT(s), "nex6.nand.bus", 0x20000);
    for (int i = 0; i < 2; i++) {
        if (s->flash[i]) {
            MemoryRegion *chip = sysbus_mmio_get_region(SYS_BUS_DEVICE(s->flash[i]), 0);
            memory_region_init_alias(&s->alias[i], OBJECT(s),
                                     i ? "nex6.nand.b" : "nex6.nand.a",
                                     chip, 0, 0x20000);
            memory_region_set_enabled(&s->alias[i], false);
            memory_region_add_subregion_overlap(&s->window, 0, &s->alias[i], i);
        }
    }
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->window);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    qdev_init_gpio_in_named(dev, mux_chip_select, "chip-select", 2);
    qdev_init_gpio_in_named(dev, mux_chip_irq, "flash-irq", 2);
    mux_reset(dev);
}

static const Property mux_props[] = {
    DEFINE_PROP_LINK("bank-a", Nex6NandMux, flash[0], "onenand", DeviceState *),
    DEFINE_PROP_LINK("bank-b", Nex6NandMux, flash[1], "onenand", DeviceState *),
};

static void mux_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = mux_realize;
    device_class_set_legacy_reset(dc, mux_reset);
    device_class_set_props(dc, mux_props);
}

static const TypeInfo mux_type = {
    .name = TYPE_NEX6_NAND_MUX,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6NandMux),
    .class_init = mux_class_init,
};

static void mux_register_types(void)
{
    type_register_static(&mux_type);
}

type_init(mux_register_types)
