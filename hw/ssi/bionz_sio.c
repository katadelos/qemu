/* QEMU model of the Sony BIONZ synchronous serial peripheral (sio)
 * Based on the corresponding ma1co/qemu BIONZ peripheral.
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/ssi/ssi.h"
#include "hw/core/sysbus.h"

#define SIO_CS 0x00
#define SIO_M 0x04
#define SIO_EN 0x10
#define SIO_BGC0 0x14
#define SIO_BGC1 0x18
#define SIO_SA 0x08
#define SIO_N  0x0c

#define SIO_CS_SIOST (1 << 5)
#define SIO_CS_ICL   (1 << 7)

#define TYPE_BIONZ_SIO "bionz_sio"
#define BIONZ_SIO(obj) OBJECT_CHECK(SioState, (obj), TYPE_BIONZ_SIO)

typedef struct SioState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    MemoryRegion bufram;

    qemu_irq intr;
    SSIBus *ssi;
    QEMUTimer complete;

    uint8_t config[7];
    uint8_t reg_cs;
    uint8_t reg_sa;
    uint8_t reg_n;
} SioState;

static void sio_complete(void *opaque)
{
    SioState *s = opaque;
    int i;
    uint8_t *buf = memory_region_get_ram_ptr(&s->bufram);
    for (i = 0; i <= s->reg_n; i++) {
        uint8_t index = s->reg_sa + i;
        buf[index] = ssi_transfer(s->ssi, buf[index]);
    }
    s->reg_cs &= ~SIO_CS_SIOST;
    qemu_irq_raise(s->intr);
}

static uint64_t sio_read(void *opaque, hwaddr offset, unsigned size)
{
    SioState *s = BIONZ_SIO(opaque);
    uint32_t value;

    switch (offset) {
        case SIO_CS:
            value = s->reg_cs;
            break;

        case SIO_M:
        case SIO_EN:
        case SIO_BGC0:
        case SIO_BGC1:
            value = s->config[offset / 4];
            break;

        case SIO_SA:
            value = s->reg_sa;
            break;

        case SIO_N:
            value = s->reg_n;
            break;

        default:
            qemu_log_mask(LOG_UNIMP, "%s: unimplemented read @ 0x%" HWADDR_PRIx "\n", __func__, offset);
            value = 0;
    }

    return value << 24;
}

static void sio_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    SioState *s = BIONZ_SIO(opaque);
    value >>= 24;

    switch (offset) {
        case SIO_CS:
            if (value & SIO_CS_ICL) {
                qemu_irq_lower(s->intr);
            }
            if ((value & SIO_CS_SIOST) && (s->config[SIO_EN / 4] & 1)) {
                if (!(s->reg_cs & SIO_CS_SIOST)) {
                    unsigned divider = s->config[SIO_BGC0 / 4] |
                                       (s->config[SIO_BGC1 / 4] << 8);
                    /* Eight bits per byte; assume a 48 MHz peripheral clock. */
                    int64_t ns = (uint64_t)(s->reg_n + 1) * 8 *
                                 (divider + 1) * 1000 / 48;
                    timer_mod(&s->complete,
                              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
                }
            } else {
                timer_del(&s->complete);
                value &= ~SIO_CS_SIOST;
            }
            s->reg_cs = value & 0x7f;
            break;

        case SIO_M:
        case SIO_BGC0:
        case SIO_BGC1:
            s->config[offset / 4] = value;
            break;

        case SIO_EN:
            s->config[offset / 4] = value;
            if (!(value & 1)) {
                timer_del(&s->complete);
                s->reg_cs &= ~SIO_CS_SIOST;
                qemu_irq_lower(s->intr);
            }
            break;

        case SIO_SA:
            s->reg_sa = value;
            break;

        case SIO_N:
            s->reg_n = value;
            break;

        default:
            qemu_log_mask(LOG_UNIMP, "%s: unimplemented write @ 0x%" HWADDR_PRIx ": 0x%" PRIx64 "\n", __func__, offset, value);
    }
}

static const struct MemoryRegionOps sio_ops = {
    .read = sio_read,
    .write = sio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void sio_reset(DeviceState *dev)
{
    SioState *s = BIONZ_SIO(dev);

    memset(s->config, 0, sizeof(s->config));
    timer_del(&s->complete);
    qemu_irq_lower(s->intr);
    s->reg_cs = 0;
    s->reg_sa = 0;
    s->reg_n = 0;
}

static void sio_realize(DeviceState *dev, Error **errp)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    SioState *s = BIONZ_SIO(dev);

    timer_init_ns(&s->complete, QEMU_CLOCK_VIRTUAL, sio_complete, s);
    memory_region_init_io(&s->mmio, OBJECT(dev), &sio_ops, s, TYPE_BIONZ_SIO ".mmio", 0x100);
    sysbus_init_mmio(sbd, &s->mmio);

    memory_region_init_ram_flags_nomigrate(&s->bufram, OBJECT(dev), TYPE_BIONZ_SIO ".buf", 0x100, 0, &error_fatal);
    sysbus_init_mmio(sbd, &s->bufram);

    sysbus_init_irq(sbd, &s->intr);
    s->ssi = ssi_create_bus(dev, "sio");
}

static void sio_unrealize(DeviceState *dev)
{
    SioState *s = BIONZ_SIO(dev);

    timer_del(&s->complete);
    timer_deinit(&s->complete);
}

static void sio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = sio_realize;
    dc->unrealize = sio_unrealize;
    device_class_set_legacy_reset(dc, sio_reset);
}

static const TypeInfo sio_info = {
    .name          = TYPE_BIONZ_SIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SioState),
    .class_init    = sio_class_init,
};

static void sio_register_type(void)
{
    type_register_static(&sio_info);
}

type_init(sio_register_type)
