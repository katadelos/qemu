/* Sony CXD4132 12-channel ADC used by the NEX-6 controls and thermistor.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "qemu/bitops.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_NEX6_ADC "nex6-adc"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6ADC, NEX6_ADC)

struct Nex6ADC {
    SysBusDevice parent_obj;
    MemoryRegion io;
    qemu_irq irq;
    QEMUTimer conversion;
    uint16_t channels, control, timing;
    uint16_t sample[12];
    uint16_t contacts;
    bool imager_thermistor;
};

enum {
    ADC_START = 1, ADC_SCAN = 2, ADC_READY = 4, ADC_ACK = 8,
    ADC_IRQ_ENABLE = 1 << 10,
};

static void adc_irq(Nex6ADC *s)
{
    qemu_set_irq(s->irq, (s->control & (ADC_READY | ADC_IRQ_ENABLE)) ==
                         (ADC_READY | ADC_IRQ_ENABLE));
}

static uint16_t adc_sample(Nex6ADC *s, unsigned ch)
{
    /* unidrv2's NEX-6 switch rows specify five disjoint voltage ranges. */
    static const uint16_t voltages[] = { 0x30, 0xb0, 0x160, 0x208, 0x2e0 };
    unsigned closed = ch == 1 ? s->contacts & 0x1f :
                      ch == 0 ? s->contacts >> 5 : 0;

    if (s->imager_thermistor && ch == 11) {
        /* 10 kOhm NTC at 25 C with a 4.7 kOhm pull-up (LIRO c357d048). */
        return 696;
    }
    return closed ? voltages[ctz32(closed)] : 0x3ff;
}

static void adc_complete(void *opaque)
{
    Nex6ADC *s = opaque;

    for (unsigned ch = 0; ch < ARRAY_SIZE(s->sample); ch++) {
        if (s->channels & (1 << ch)) {
            s->sample[ch] = adc_sample(s, ch);
        }
    }
    s->control &= ~ADC_START;
    s->control |= ADC_READY;
    adc_irq(s);
}

static void adc_contact(void *opaque, int n, int level)
{
    Nex6ADC *s = opaque;
    s->contacts = deposit32(s->contacts, n, 1, !!level);
}

static uint64_t adc_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6ADC *s = opaque;
    if (off >= 8 && off < 0x38 && !(off & 3)) {
        return s->sample[(off - 8) / 4];
    }
    switch (off) {
    case 0:
        return s->channels;
    case 4:
        return s->control;
    case 0x38:
        return s->timing;
    default:
        return 0;
    }
}

static void adc_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    Nex6ADC *s = opaque;
    switch (off) {
    case 0:
        s->channels = val & 0xfff;
        break;
    case 4:
        s->control = (s->control & ADC_READY) | (val & (ADC_START |
                      ADC_SCAN | ADC_IRQ_ENABLE));
        if (val & ADC_ACK) {
            s->control &= ~ADC_READY;
        }
        if (val & ADC_START) {
            timer_mod(&s->conversion, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                      100000);
        }
        adc_irq(s);
        break;
    case 0x38:
        s->timing = val;
        break;
    }
}

static const MemoryRegionOps adc_ops = {
    .read = adc_read, .write = adc_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 2, .max_access_size = 4 },
};

static void adc_reset(DeviceState *dev)
{
    Nex6ADC *s = NEX6_ADC(dev);
    s->channels = s->control = s->timing = s->contacts = 0;
    for (unsigned i = 0; i < ARRAY_SIZE(s->sample); i++) {
        s->sample[i] = adc_sample(s, i);
    }
    timer_del(&s->conversion);
    adc_irq(s);
}

static void adc_init(Object *obj)
{
    Nex6ADC *s = NEX6_ADC(obj);
    timer_init_ns(&s->conversion, QEMU_CLOCK_VIRTUAL, adc_complete, s);
    memory_region_init_io(&s->io, obj, &adc_ops, s, TYPE_NEX6_ADC, 0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
    qdev_init_gpio_in_named(DEVICE(s), adc_contact, "contact", 8);
}

static void adc_finalize(Object *obj)
{
    QEMUTimer *timer = &NEX6_ADC(obj)->conversion;
    timer_del(timer);
    timer_deinit(timer);
}

static const Property adc_props[] = {
    DEFINE_PROP_BOOL("imager-thermistor", Nex6ADC, imager_thermistor, false),
};

static void adc_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_props(DEVICE_CLASS(klass), adc_props);
    device_class_set_legacy_reset(DEVICE_CLASS(klass), adc_reset);
}

static const TypeInfo adc_type = {
    .name = TYPE_NEX6_ADC, .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6ADC), .instance_init = adc_init,
    .instance_finalize = adc_finalize, .class_init = adc_class_init,
};

static void adc_register(void)
{
    type_register_static(&adc_type);
}
type_init(adc_register)
