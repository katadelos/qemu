/* CXD4132 DMA, adapted from ma1co/qemu's BIONZ DMA controller.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/bitops.h"
#include "qapi/error.h"
#include "exec/cpu-common.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/misc/nex6-ldec.h"
#include "qemu/log.h"

#define MAX_CHANNEL 8

#define TYPE_BIONZ_DMA "bionz_dma"
#define BIONZ_DMA(obj) OBJECT_CHECK(DmaState, (obj), TYPE_BIONZ_DMA)

typedef struct LinkedListItem {
    uint32_t src;
    uint32_t dst;
    uint32_t next_lli;
    uint32_t ctrl;
} LinkedListItem;

typedef struct DmaState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    qemu_irq intr[MAX_CHANNEL + 1];

    Nex6Ldec *ldec;
    bool active;
    uint32_t num_channel;

    uint32_t int_reg;
    LinkedListItem regs[MAX_CHANNEL];
    uint32_t conf_reg[MAX_CHANNEL];
    uint32_t lli_reg[MAX_CHANNEL];
} DmaState;

static void dma_update_irq(DmaState *s)
{
    int i;
    for (i = 0; i < s->num_channel; i++) {
        qemu_set_irq(s->intr[i], s->int_reg & (1 << i));
    }
    qemu_set_irq(s->intr[s->num_channel], s->int_reg);
}

static void dma_transfer_mem2mem(DmaState *s, uint32_t src, uint32_t dst, uint32_t size)
{
    void *buffer;

    buffer = g_malloc(size);
    cpu_physical_memory_read(src, buffer, size);
    cpu_physical_memory_write(dst, buffer, size);
    g_free(buffer);
}

static void dma_transfer_mem2peripheral(DmaState *s, uint32_t src, uint32_t dst, uint32_t size)
{
    unsigned char *buffer;
    size_t i, sz;

    buffer = g_malloc(size);
    cpu_physical_memory_read(src, buffer, size);
    for (i = 0; i < size; i += 4) {
        sz = MIN(size - i, 4);
        cpu_physical_memory_write(dst, buffer + i, sz);
    }
    g_free(buffer);
}

static void dma_transfer_peripheral2mem(DmaState *s, uint32_t src, uint32_t dst, uint32_t size)
{
    unsigned char *buffer;
    size_t i, sz;

    buffer = g_malloc(size);
    for (i = 0; i < size; i += 4) {
        sz = MIN(size - i, 4);
        cpu_physical_memory_read(src, buffer + i, sz);
    }
    cpu_physical_memory_write(dst, buffer, size);
    g_free(buffer);
}

static void dma_read_item(DmaState *s, unsigned ch, uint32_t address)
{
    LinkedListItem *item = &s->regs[ch];
    cpu_physical_memory_read(address & ~3U, item, sizeof(*item));
    le32_to_cpus(&item->src);
    le32_to_cpus(&item->dst);
    le32_to_cpus(&item->next_lli);
    le32_to_cpus(&item->ctrl);
}

static void dma_run(DmaState *s, unsigned ch)
{
    LinkedListItem *item = &s->regs[ch];

    for (unsigned n = 0; s->conf_reg[ch] & 1; n++) {
        uint32_t cfg = s->conf_reg[ch];
        unsigned flow = extract32(cfg, 11, 3);
        uint32_t length, width;

        if (cfg & BIT(25)) {
            dma_read_item(s, ch, s->lli_reg[ch]);
            s->conf_reg[ch] &= ~BIT(25);
        }
        width = extract32(item->ctrl, 23, 3);
        if (n == 65536 || width > 3 ||
            width != extract32(item->ctrl, 26, 3) ||
            extract32(item->ctrl, 29, 2) != 3) {
            qemu_log_mask(LOG_GUEST_ERROR, "nex6-dma: unsupported descriptor on channel %u ctrl=%08x src=%08x dst=%08x cfg=%08x\n", ch, item->ctrl, item->src, item->dst, cfg);
            s->conf_reg[ch] &= ~1U;
            return;
        }
        length = extract32(item->ctrl, 0, 19);
        length = (length ? length : 0x80000) << width;

        if (flow == 0) {
            if (!(ch == 3 && s->ldec &&
                  nex6_ldec_dma(s->ldec, item->src, length,
                                !(item->next_lli & ~3U)))) {
                dma_transfer_mem2mem(s, item->src, item->dst, length);
            }
        } else if (flow == 1 && extract32(cfg, 6, 4) == 6) {
            dma_transfer_mem2peripheral(s, item->src, item->dst, length);
        } else if (flow == 2 && extract32(cfg, 1, 4) == 7) {
            uint32_t ctrl;
            cpu_physical_memory_read(item->src & ~0x7fffU, &ctrl, sizeof(ctrl));
            if (!(le32_to_cpu(ctrl) & 2)) {
                return;
            }
            dma_transfer_peripheral2mem(s, item->src, item->dst, length);
        } else {
            qemu_log_mask(LOG_UNIMP, "nex6-dma: unsupported flow %u on channel %u\n", flow, ch);
            s->conf_reg[ch] &= ~1U;
            return;
        }
        item->ctrl &= ~0x7ffffU;
        if (item->ctrl & BIT(31)) {
            s->int_reg |= BIT(ch);
            dma_update_irq(s);
        }
        if (item->next_lli & ~3U) {
            dma_read_item(s, ch, item->next_lli);
        } else {
            s->conf_reg[ch] &= ~1U;
        }
    }
}

static void dma_run_all(DmaState *s)
{
    if (s->active) {
        return;
    }
    s->active = true;
    for (unsigned ch = 0; ch < s->num_channel; ch++) {
        dma_run(s, ch);
    }
    s->active = false;
}

static uint64_t dma_ch_read(void *opaque, unsigned ch, hwaddr offset, unsigned size)
{
    DmaState *s = BIONZ_DMA(opaque);

    switch (offset) {
        case 0x00:
            return s->regs[ch].src;

        case 0x04:
            return s->regs[ch].dst;

        case 0x08:
            return s->regs[ch].next_lli;

        case 0x0c:
            return s->regs[ch].ctrl;

        case 0x10:
            return s->conf_reg[ch];

        case 0x14:
            return s->lli_reg[ch];

        default:
            qemu_log_mask(LOG_UNIMP, "%s: unimplemented channel read @ 0x%" HWADDR_PRIx "\n", __func__, offset);
            return 0;
    }
}

static void dma_ch_write(void *opaque, unsigned ch, hwaddr offset, uint64_t value, unsigned size)
{
    DmaState *s = BIONZ_DMA(opaque);

    switch (offset) {
        case 0x00:
            s->regs[ch].src = value;
            break;

        case 0x04:
            s->regs[ch].dst = value;
            break;

        case 0x08:
            s->regs[ch].next_lli = value;
            break;

        case 0x0c:
            s->regs[ch].ctrl = value;
            break;

        case 0x10:
            // channel configuration register
            s->conf_reg[ch] = value;
            if (value & 1) {
                dma_run_all(s);
            }
            break;

        case 0x14:
            // channel linked list item register
            s->lli_reg[ch] = value;
            break;

        default:
            qemu_log_mask(LOG_UNIMP, "%s: unimplemented channel write @ 0x%" HWADDR_PRIx ": 0x%" PRIx64 "\n", __func__, offset, value);
    }
}

static uint64_t dma_read(void *opaque, hwaddr offset, unsigned size)
{
    DmaState *s = BIONZ_DMA(opaque);

    if (offset >= 0x100 && offset < 0x100 + (s->num_channel << 5)) {
        return dma_ch_read(s, (offset - 0x100) >> 5, offset & 0x1f, size);
    } else {
        switch (offset) {
            case 0x00:
            case 0x04:
                // interrupt status register
                return s->int_reg;

            case 0x0c:
                // error status register
                return 0;

            default:
                qemu_log_mask(LOG_UNIMP, "%s: unimplemented read @ 0x%" HWADDR_PRIx "\n", __func__, offset);
                return 0;
        }
    }
}

static void dma_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    DmaState *s = BIONZ_DMA(opaque);

    if (offset >= 0x100 && offset < 0x100 + (s->num_channel << 5)) {
        return dma_ch_write(s, (offset - 0x100) >> 5, offset & 0x1f, value, size);
    } else {
        switch (offset) {
            case 0x08:
                // interrupt clear register
                s->int_reg &= ~value;
                dma_update_irq(s);
                break;

            case 0x10:
                // error clear register
                break;

            default:
                qemu_log_mask(LOG_UNIMP, "%s: unimplemented write @ 0x%" HWADDR_PRIx ": 0x%" PRIx64 "\n", __func__, offset, value);
        }
    }
}

static const struct MemoryRegionOps dma_ops = {
    .read = dma_read,
    .write = dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void dma_reset(DeviceState *dev)
{
    int i;
    DmaState *s = BIONZ_DMA(dev);

    s->int_reg = 0;
    for (i = 0; i < s->num_channel; i++) {
        memset(&s->regs[i], 0, sizeof(s->regs[i]));
        s->conf_reg[i] = 0;
        s->lli_reg[i] = 0;
    }
    dma_update_irq(s);
}

static void dma_realize(DeviceState *dev, Error **errp)
{
    int i;
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    DmaState *s = BIONZ_DMA(dev);

    if (s->num_channel < 1 || s->num_channel > MAX_CHANNEL) {
        error_setg(errp, "unsupported BIONZ DMA configuration");
        return;
    }
    memory_region_init_io(&s->mmio, OBJECT(dev), &dma_ops, s, TYPE_BIONZ_DMA, 0x1000);
    sysbus_init_mmio(sbd, &s->mmio);

    for (i = 0; i < s->num_channel + 1; i++) {
        sysbus_init_irq(sbd, &s->intr[i]);
    }
}

static const Property dma_properties[] = {
    DEFINE_PROP_LINK("ldec", DmaState, ldec, TYPE_NEX6_LDEC, Nex6Ldec *),
    DEFINE_PROP_UINT32("num-channel", DmaState, num_channel, 0),
};

static void dma_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = dma_realize;
    device_class_set_props(dc, dma_properties);
    device_class_set_legacy_reset(dc, dma_reset);
}

static const TypeInfo dma_info = {
    .name          = TYPE_BIONZ_DMA,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(DmaState),
    .class_init    = dma_class_init,
};

static void dma_register_type(void)
{
    type_register_static(&dma_info);
}

type_init(dma_register_type)
