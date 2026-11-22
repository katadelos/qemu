/*
 * Sony CXD4132 SCD USB core with an unplugged B connector.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/usb/dwc2-regs.h"

#define TYPE_NEX6_SCD "nex6-scd"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6SCD, NEX6_SCD)

struct Nex6SCD {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    uint32_t registers[(PCGCTL + 4) / 4];
};

static void scd_reset(DeviceState *dev)
{
    Nex6SCD *s = NEX6_SCD(dev);
    memset(s->registers, 0, sizeof(s->registers));
    s->registers[DCTL / 4] = DCTL_SFTDISCON;
}

static uint64_t scd_read(void *opaque, hwaddr offset, unsigned size)
{
    Nex6SCD *s = opaque;

    switch (offset) {
    case GOTGCTL:
        /* Floating ID and no VBUS/session. */
        return GOTGCTL_CONID_B;
    case GRSTCTL:
        return GRSTCTL_AHBIDLE;
    case GHWCFG2:
        return (4 << GHWCFG2_NUM_DEV_EP_SHIFT) | GHWCFG2_DYNAMIC_FIFO |
               (GHWCFG2_INT_DMA_ARCH << GHWCFG2_ARCHITECTURE_SHIFT);
    case GHWCFG3:
        /* Sony SCD uses a 19-bit maximum transfer count. */
        return (2048U << GHWCFG3_DFIFO_DEPTH_SHIFT) | 8;
    case GHWCFG4:
        return (4U << GHWCFG4_NUM_IN_EPS_SHIFT) | GHWCFG4_DED_FIFO_EN;
    default:
        return offset < sizeof(s->registers) ? s->registers[offset / 4] : 0;
    }
}

static void scd_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    Nex6SCD *s = opaque;

    switch (offset) {
    case GRSTCTL:
        if (value & GRSTCTL_CSFTRST) {
            scd_reset(DEVICE(s));
        }
        break;
    case GAHBCFG:
    case GUSBCFG:
    case GINTMSK:
    case GRXFSIZ:
    case GNPTXFSIZ:
    case DCFG:
    case DCTL:
    case DIEPMSK:
    case DOEPMSK:
    case DAINTMSK:
    case PCGCTL:
        s->registers[offset / 4] = value;
        break;
    }
}

static const MemoryRegionOps scd_ops = {
    .read = scd_read,
    .write = scd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void scd_init(Object *obj)
{
    Nex6SCD *s = NEX6_SCD(obj);
    memory_region_init_io(&s->mmio, obj, &scd_ops, s, TYPE_NEX6_SCD, 0x40000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static void scd_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), scd_reset);
}

static const TypeInfo scd_info = {
    .name = TYPE_NEX6_SCD,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6SCD),
    .instance_init = scd_init,
    .class_init = scd_class_init,
};

static void scd_register_types(void)
{
    type_register_static(&scd_info);
}
type_init(scd_register_types)
