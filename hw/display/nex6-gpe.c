/*
 * Sony CXD4132 graphics engine. The register names are from the
 * stock libObj.so GPE diagnostic table at image offset 0xc9dc10.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "qemu/bswap.h"
#include "system/address-spaces.h"
#include "trace.h"

#define TYPE_NEX6_GPE "nex6-gpe"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6GPE, NEX6_GPE)

struct Nex6GPE {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    qemu_irq irq;
    uint32_t regs[0x400 / 4];
    uint32_t indirect[1024];
    unsigned cursor;
    unsigned pending;
    unsigned scursor;
    unsigned spending;
    bool saddress;
    uint32_t window[5];
    bool window_packet;
    uint32_t sprite[3];
    unsigned sprite_left;
    uint32_t blit[4];
    unsigned blit_left;
};

/* libObj +0x50e694 splits a DDR offset into a 64 MiB bank and an
 * offset tagged with one of four bank selector register indices. */
static hwaddr gpe_surface(Nex6GPE *s, uint32_t addr)
{
    unsigned selector = (addr >> 26) & 3;
    uint64_t bank = s->regs[0x204 / 4 + selector];
    return 0x80000000ULL + (bank << 26) + (addr & 0x3ffffff);
}

static void gpe_fill(Nex6GPE *s)
{
    uint32_t format = s->indirect[9];
    uint32_t start = s->indirect[0x311], end = s->indirect[0x312];
    unsigned stride = format >> 16, x = start >> 16, y = start & 0xffff;
    unsigned right = end >> 16, bottom = end & 0xffff;
    hwaddr base = gpe_surface(s, s->indirect[1]);
    uint16_t line[2048];

    if ((format & 0xffff) != 3 || s->indirect[0x310] != 0 ||
        right >= stride || right >= ARRAY_SIZE(line) || right < x ||
        bottom >= 2048 || bottom < y ||
        base + 2ULL * (bottom * stride + right + 1) > 0xa0000000) {
        return;
    }
    for (unsigned i = 0; i <= right - x; i++) {
        line[i] = cpu_to_le16(s->indirect[0xf8]);
    }
    for (; y <= bottom; y++) {
        if (address_space_write(&address_space_memory, base + 2 * (y * stride + x),
                                MEMTXATTRS_UNSPECIFIED, line, 2 * (right - x + 1))) {
            break;
        }
    }
}

/* Both RGBA formats put alpha in the least significant component. */
static uint32_t gpe_source_over(uint32_t fg, uint32_t bg, unsigned bits)
{
    unsigned mask = (1U << bits) - 1;
    unsigned src_alpha = fg & mask, dst_alpha = bg & mask;
    unsigned sw = src_alpha * mask, dw = dst_alpha * (mask - src_alpha);
    unsigned weight = sw + dw;

    if (!src_alpha) {
        return bg;
    }
    if (!dw) {
        return fg;
    }
    uint32_t pixel = (weight + mask / 2) / mask;
    for (unsigned shift = bits; shift < 4 * bits; shift += bits) {
        unsigned sc = (fg >> shift) & mask, dc = (bg >> shift) & mask;
        pixel |= ((sc * sw + dc * dw + weight / 2) / weight) << shift;
    }
    return pixel;
}

static void gpe_blit(Nex6GPE *s)
{
    uint32_t geometry = s->blit[0];
    unsigned width = (geometry & 0x7ff) + 1;
    unsigned height = ((geometry >> 12) & 0x7ff) + 1;
    unsigned op = geometry >> 24;
    /* libObj +0x510bba chooses separate format tables for copy and blend.
     * Opcode 4 means RGBA4444 for copy and RGBA8888 for blend. */
    bool blend = s->indirect[0xf8] == 1;
    unsigned src_bpp = (op == 12 || (op == 4 && !blend)) ? 2 : 4;
    /* Opcode 0x28 copies the Android RGBA8888 surface to the RGBA4444 OSD. */
    bool pack4444 = op == 0x28;
    unsigned dst_bpp = pack4444 ? 2 : src_bpp;
    unsigned src_row = src_bpp * width;
    unsigned dst_row = dst_bpp * width;
    unsigned src_stride = src_row + src_bpp * (s->blit[1] & 0x7ff);
    unsigned dst_stride = dst_row + dst_bpp * ((s->blit[1] >> 16) & 0x7ff);
    hwaddr src = gpe_surface(s, s->blit[2]);
    hwaddr dst = gpe_surface(s, s->blit[3]);

    if ((op != 12 && op != 4 && op != 0 && !pack4444) ||
        (pack4444 && blend) || width > 2048 || height > 2048 ||
        src + (height - 1) * (uint64_t)src_stride + src_row > 0xa0000000 ||
        dst + (height - 1) * (uint64_t)dst_stride + dst_row > 0xa0000000) {
        return;
    }
    g_autofree uint8_t *pixels = g_malloc(src_row * height);
    for (unsigned y = 0; y < height; y++) {
        if (address_space_read(&address_space_memory, src + y * src_stride,
                               MEMTXATTRS_UNSPECIFIED, pixels + y * src_row, src_row)) {
            return;
        }
    }
    uint8_t dest_line[2048 * sizeof(uint32_t)];
    for (unsigned y = 0; y < height; y++) {
        uint8_t *line = pixels + y * src_row;
        if (pack4444) {
            for (unsigned x = 0; x < width; x++) {
                uint32_t rgba = ldl_le_p(line + 4 * x);
                uint16_t packed = ((rgba >> 16) & 0xf000) |
                                  ((rgba >> 12) & 0x0f00) |
                                  ((rgba >> 8) & 0x00f0) |
                                  ((rgba >> 4) & 0x000f);
                stw_le_p(line + 2 * x, packed);
            }
        } else if (blend) {
            if (address_space_read(&address_space_memory, dst + y * dst_stride,
                                   MEMTXATTRS_UNSPECIFIED, dest_line, dst_row)) {
                return;
            }
            for (unsigned x = 0; x < dst_row; x += dst_bpp) {
                if (dst_bpp == 2) {
                    stw_le_p(line + x, gpe_source_over(lduw_le_p(line + x),
                                           lduw_le_p(dest_line + x), 4));
                } else {
                    stl_le_p(line + x, gpe_source_over(ldl_le_p(line + x),
                                           ldl_le_p(dest_line + x), 8));
                }
            }
        }
        if (address_space_write(&address_space_memory, dst + y * dst_stride,
                                MEMTXATTRS_UNSPECIFIED, line, dst_row)) {
            return;
        }
    }
}

/* The GRM font renderer supplies an A8 coverage texture and a constant
 * RGBA8888 ink color, and draws a rectangle into the RGBA4444 OSD. */
static void gpe_sprite(Nex6GPE *s)
{
    uint32_t fmt = s->indirect[9], ink = s->indirect[0x309];
    unsigned stride = fmt >> 16, pitch = s->indirect[0x1cb];
    unsigned x = extract32(s->sprite[0], 0, 11);
    unsigned y = extract32(s->sprite[0], 16, 11);
    unsigned width = extract32(s->sprite[1], 0, 11) + 1;
    unsigned height = extract32(s->sprite[1], 16, 11) + 1;
    unsigned left = MAX(x, extract32(s->window[3], 0, 11));
    unsigned top = MAX(y, extract32(s->window[3], 16, 11));
    unsigned right = MIN(x + width, extract32(s->window[4], 0, 11) + 1);
    unsigned bottom = MIN(y + height, extract32(s->window[4], 16, 11) + 1);
    hwaddr src = gpe_surface(s, s->indirect[0x1c1]);
    hwaddr dst = gpe_surface(s, s->indirect[1]);
    uint16_t rgb = ((ink >> 16) & 0xf000) | ((ink >> 12) & 0xf00) |
                   ((ink >> 8) & 0xf0);
    uint8_t coverage[2048], line[4096];

    if ((fmt & 0xffff) != 3 || s->indirect[0x1c3] != 0x40 ||
        s->indirect[0x308] != 0xe || s->sprite[2] ||
        width > pitch || right > stride || left >= right || top >= bottom ||
        src + (uint64_t)(height - 1) * pitch + width > 0xa0000000 ||
        dst + 2ULL * ((bottom - 1) * stride + right) > 0xa0000000) {
        return;
    }

    for (unsigned row = top; row < bottom; row++) {
        hwaddr out = dst + 2ULL * (row * stride + left);
        unsigned count = right - left;
        if (address_space_read(&address_space_memory,
                               src + (uint64_t)(row - y) * pitch + left - x,
                               MEMTXATTRS_UNSPECIFIED, coverage, count) ||
            address_space_read(&address_space_memory, out, MEMTXATTRS_UNSPECIFIED,
                               line, 2 * count)) {
            break;
        }
        for (unsigned i = 0; i < count; i++) {
            unsigned scale = 255 * 17;
            unsigned alpha = (coverage[i] * (ink & 255) + scale / 2) / scale;
            uint8_t *pixel = line + 2 * i;
            stw_le_p(pixel, gpe_source_over(rgb | alpha, lduw_le_p(pixel), 4));
        }
        if (address_space_write(&address_space_memory, out, MEMTXATTRS_UNSPECIFIED,
                                line, 2 * count)) {
            break;
        }
    }
}

static void gpe_indirect_write(Nex6GPE *s, unsigned reg, uint32_t value)
{
    s->indirect[reg] = value;
    if (reg == 0x313 && value == 1) {
        gpe_fill(s);
    }
    /* GRM enables interrupt 24, writes the fence, then reads /dev/uio0. */
    if (reg == 0x22 && (value & 1)) {
        s->regs[0x14 / 4] |= 1 << 24;
    }
}

static uint64_t gpe_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6GPE *s = opaque;

    switch (off) {
    case 0x00: /* GT_CFIFO_STAT, available command FIFO words */
    case 0x60: /* GT_SFIFO_STAT, available secondary FIFO words */
        return 0x100;
    default:
        return off < sizeof(s->regs) ? s->regs[off / 4] : 0;
    }
}

static void gpe_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    Nex6GPE *s = opaque;

    trace_nex6_gpe_write(off, value);
    if (off == 0) {
        if (s->pending) {
            unsigned reg = s->cursor++ & 0x3ff;
            gpe_indirect_write(s, reg, value);
            s->pending--;
        } else if ((value >> 24) == 0x48) {
            s->cursor = (value >> 12) & 0x3ff;
            s->pending = value & 0xfff;
        }
    } else if (off == 0x60) {
        /* Secondary FIFO batches register/value pairs. The first word
         * contains the initial register and the count of additional pairs. */
        if (s->sprite_left) {
            s->sprite[3 - s->sprite_left--] = value;
            if (!s->sprite_left) {
                gpe_sprite(s);
            }
        } else if (s->blit_left) {
            s->blit[4 - s->blit_left--] = value;
            if (!s->blit_left) {
                gpe_blit(s);
            }
        } else if (s->spending) {
            if (s->saddress) {
                s->scursor = (value >> 16) & 0x3ff;
            } else {
                if (!s->window_packet) {
                    gpe_indirect_write(s, s->scursor, value);
                } else if (s->scursor < ARRAY_SIZE(s->window)) {
                    s->window[s->scursor] = value;
                }
                s->spending--;
            }
            s->saddress = !s->saddress;
        } else if (value == 0xf003) {
            s->blit_left = 4;
        } else if (value == 0x1000) {
            s->sprite_left = 3;
        } else if ((value & 0xf000) == 0xe000 || (value & 0xf000) == 0xb000) {
            s->window_packet = (value & 0xf000) == 0xb000;
            s->scursor = (value >> 16) & 0x3ff;
            s->spending = 1 + (value & 0xfff);
            s->saddress = false;
        }
    } else if (off == 0x10) { /* GT_INTR_CLEAR */
        s->regs[0x14 / 4] &= ~value;
    } else if (off == 0x220) {
        s->regs[off / 4] &= ~value;
    } else if (off < sizeof(s->regs)) {
        s->regs[off / 4] = value;
        if (off == 0x200 && (value & (1 << 27))) {
            /* The grm_gpe worker requests idle, polls +0x220, then acks. */
            s->regs[0x220 / 4] |= 1;
        }
    }
    qemu_set_irq(s->irq, (s->regs[0x0c / 4] & s->regs[0x14 / 4]) ||
                 ((s->regs[0x200 / 4] & (1 << 27)) && s->regs[0x220 / 4]));
}

static const MemoryRegionOps gpe_ops = {
    .read = gpe_read,
    .write = gpe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void gpe_reset(DeviceState *dev)
{
    Nex6GPE *s = NEX6_GPE(dev);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->indirect, 0, sizeof(s->indirect));
    s->pending = 0;
    s->cursor = 0;
    s->spending = 0;
    s->blit_left = 0;
    s->sprite_left = 0;
    memset(s->window, 0, sizeof(s->window));
    qemu_irq_lower(s->irq);
}

static void gpe_init(Object *obj)
{
    Nex6GPE *s = NEX6_GPE(obj);
    memory_region_init_io(&s->mmio, obj, &gpe_ops, s, TYPE_NEX6_GPE, 0x10000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void gpe_class_init(ObjectClass *oc, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(oc), gpe_reset);
}

static const TypeInfo gpe_info = {
    .name = TYPE_NEX6_GPE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6GPE),
    .instance_init = gpe_init,
    .class_init = gpe_class_init,
};

static void gpe_register_types(void)
{
    type_register_static(&gpe_info);
}

type_init(gpe_register_types)
