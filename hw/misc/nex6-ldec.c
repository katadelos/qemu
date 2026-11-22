/*
 * Sony CXD4132 FSP LDEC. The stock unidrv1 ldec_ioctl feeds scattered
 * compressed bytes through FSP DMA channel 3, then waits for IRQ 181.
 * LZ77 block format from Sony's lib/lz77/lz77_inflate.c.
 * SPDX-License-Identifier: GPL-2.0-only
 */
#include "qemu/osdep.h"
#include "hw/misc/nex6-ldec.h"
#include "hw/core/irq.h"
#include "qemu/bswap.h"
#include "qemu/units.h"
#include "system/address-spaces.h"

#define BLOCK_BYTES 4096
#define MAX_TRANSFER (16 * MiB)

struct Nex6Ldec {
    SysBusDevice parent_obj;
    MemoryRegion io;
    qemu_irq irq;
    GByteArray *input;
    uint32_t reg[0x38 / 4];
    bool active;
    bool input_failed;
};

bool bionz_lz77_block(const uint8_t **source, size_t *size, uint8_t *dst,
                      size_t capacity, size_t *written)
{
    static const uint8_t lengths[] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 12,
                                      13, 14, 15, 16, 32, 64 };
    const uint8_t *src = *source;
    size_t in = 1, out = 0;

    if (!*size) {
        return false;
    }
    if (*src == 0x0f) {
        if (*size < 4) {
            return false;
        }
        out = lduw_le_p(src + 2);
        if (out > *size - 4 || out > capacity) {
            return false;
        }
        memcpy(dst, src + 4, out);
        in = 4 + out;
    } else if (*src == 0xf0) {
        bool end = false;
        while (!end && in < *size) {
            unsigned flags = src[in++];
            for (unsigned bit = 0; bit < 8; bit++, flags >>= 1) {
                if (flags & 1) {
                    if (*size - in < 2) {
                        return false;
                    }
                    unsigned count = lengths[src[in] >> 4];
                    unsigned back = ((src[in] & 15) << 8) | src[in + 1];
                    in += 2;
                    if (!back) {
                        end = true;
                        break;
                    }
                    if (back > out || count > capacity - out) {
                        return false;
                    }
                    while (count--) {
                        dst[out] = dst[out - back];
                        out++;
                    }
                } else {
                    if (in >= *size || out >= capacity) {
                        return false;
                    }
                    dst[out++] = src[in++];
                }
            }
        }
        if (!end) {
            return false;
        }
    } else {
        return false;
    }
    *written = out;
    *source += in;
    *size -= in;
    return out != 0;
}

static void ldec_update_irq(Nex6Ldec *s)
{
    qemu_set_irq(s->irq, s->reg[0x34 / 4] & s->reg[0x28 / 4]);
}

static bool ldec_output(Nex6Ldec *s)
{
    unsigned blocks = s->reg[0x0c / 4];
    uint32_t dest = s->reg[0x10 / 4];
    size_t remaining = s->input->len, total = 0;
    const uint8_t *src = s->input->data;

    if (!blocks || blocks > MAX_TRANSFER / BLOCK_BYTES ||
        dest < 0x80000000 || dest >= 0xa0000000) {
        return false;
    }
    g_autofree uint8_t *output = g_malloc(blocks * BLOCK_BYTES);
    for (unsigned i = 0; i < blocks; i++) {
        size_t written;
        if (!bionz_lz77_block(&src, &remaining, output + total, BLOCK_BYTES,
                              &written)) {
            return false;
        }
        total += written;
    }
    return total <= 0xa0000000 - dest &&
           address_space_write(&address_space_memory, dest,
                               MEMTXATTRS_UNSPECIFIED, output, total) == MEMTX_OK;
}

bool nex6_ldec_dma(Nex6Ldec *s, uint32_t src, size_t size, bool last)
{
    unsigned old = s->input->len;
    if (!s->active) {
        return false;
    }
    if (src < 0x80000000 || src >= 0xa0000000 ||
        size > 0xa0000000 - src || size > MAX_TRANSFER - old) {
        s->input_failed = true;
    }
    if (!s->input_failed) {
        g_byte_array_set_size(s->input, old + size);
        s->input_failed = address_space_read(&address_space_memory, src,
                                             MEMTXATTRS_UNSPECIFIED,
                                             s->input->data + old,
                                             size) != MEMTX_OK;
    }
    if (last) {
        s->reg[0x34 / 4] = !s->input_failed && ldec_output(s) ? 1 : 2;
        s->active = false;
        ldec_update_irq(s);
    }
    return true;
}

static uint64_t ldec_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Ldec *s = opaque;
    return s->reg[off / 4];
}

static void ldec_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    Nex6Ldec *s = opaque;
    if (off == 0x34) {
        return;
    }
    s->reg[off / 4] = value;
    if (off == 4) {
        s->active = !(value & 1);
        s->input_failed = false;
        g_byte_array_set_size(s->input, 0);
    } else if (off == 0x30) {
        s->reg[0x34 / 4] &= ~value;
    }
    ldec_update_irq(s);
}

static const MemoryRegionOps ldec_ops = {
    .read = ldec_read, .write = ldec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void ldec_init(Object *obj)
{
    Nex6Ldec *s = NEX6_LDEC(obj);
    s->input = g_byte_array_new();
    memory_region_init_io(&s->io, obj, &ldec_ops, s, TYPE_NEX6_LDEC,
                          sizeof(s->reg));
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->io);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
}

static void ldec_reset(DeviceState *dev)
{
    Nex6Ldec *s = NEX6_LDEC(dev);
    memset(s->reg, 0, sizeof(s->reg));
    s->active = false;
    s->input_failed = false;
    g_byte_array_set_size(s->input, 0);
    ldec_update_irq(s);
}

static void ldec_finalize(Object *obj)
{
    g_byte_array_unref(NEX6_LDEC(obj)->input);
}

static void ldec_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), ldec_reset);
}

static const TypeInfo ldec_type = {
    .name = TYPE_NEX6_LDEC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6Ldec),
    .instance_init = ldec_init,
    .instance_finalize = ldec_finalize,
    .class_init = ldec_class_init,
};

static void ldec_register_types(void)
{
    type_register_static(&ldec_type);
}
type_init(ldec_register_types)
