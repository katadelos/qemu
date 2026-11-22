/*
 * Sony NEX-6 rear-panel video and on-screen display.
 *
 * The AV firmware's "vph show uosd panel" handler (0xc37c7c4e) gets the
 * current panel descriptor from the object at 0xc3c7751c. The setter at
 * 0xc38e260a copies 56 bytes at +0x114. UpdateOsdPrmGen at 0xc391b4a6
 * copies the address, source size and target rectangle from the
 * OsdImageSize record produced by dataflowInfraFramework.so. Kernel PAGE_OFFSET
 * maps this AV image 0x40000000 above physical DDR.
 *
 * The matching panel video descriptor lives at object offset +4. Its
 * registered camera surface is composed beneath the RGBA4444 overlay.
 * The captured A5 warm image has
 * a 640x480 panel descriptor at PA 0x83170854 and its 0x96000-byte buffer
 * allocation at PA 0x8333aaf4. The active buffer is outside the saved image.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/nex6-sync.h"
#include "hw/display/nex6-color.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "ui/console.h"
#include "framebuffer.h"

#define TYPE_NEX6_PANEL "nex6-panel"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6Panel, NEX6_PANEL)

enum {
    PANEL_PERIOD_NS = NANOSECONDS_PER_SECOND / 50,
    OSD_WIDTH = 640,
    PANEL_HEIGHT = 480,
    /* Present the 16:9 rear LCD on a square-pixel host display. */
    LCD_WIDTH = 854,
    OSD_STRIDE = OSD_WIDTH * sizeof(uint16_t),
};

#define VPH_OBJECT_PA   0x83c7751cU
#define VPH_VTABLE_VA   0xc3a3cc80U
#define VPH_PANEL_UYUV  (VPH_OBJECT_PA + 4)
#define VPH_PANEL_UOSD  (VPH_OBJECT_PA + 0x114)

/*
 * The stock SSYC ImageSizeInfo carries a 1024x684 aperture, 1088-pixel
 * canvas, YcCompress=1 and StripWidth=64. VPH selects one of three
 * 0x134000-spaced surfaces. The model represents luminance linearly within
 * the published 0xc0000-byte allocation. Chroma stays in the model until
 * the native compressed strip representation is implemented.
 */
enum {
    YC_WIDTH = 1024,
    YC_HEIGHT = 684,
    YC_STRIDE = 1088,
    CAMERA_CROP_HEIGHT = 428,
    CAMERA_CROP_TOP = (NEX6_CAMERA_HEIGHT - CAMERA_CROP_HEIGHT) / 2,
    YC_RING_BASE = 0x8cc00000U,
    YC_RING_STEP = 0x134000,
    YC_RING_COUNT = 3,
};

typedef struct Nex6VideoSlot {
    uint64_t revision;
    uint8_t *chroma;
} Nex6VideoSlot;

struct Nex6Panel {
    SysBusDevice parent_obj;
    MemoryRegion timing;
    MemoryRegion field_status;
    MemoryRegion output;
    uint32_t output_regs[0x6400 / 4];
    QemuConsole *console;
    Nex6Sync *imager;
    Nex6VideoSlot slots[YC_RING_COUNT];
    uint8_t *canvas;
    uint8_t *chroma;
    uint8_t *scan_luma;
    const uint8_t *scan_chroma;
    const uint8_t *osd_start;
    uint64_t input_seq, revision;
    int16_t matrix[9];
    unsigned draw_width, draw_height;
    unsigned draw_left, draw_top;
    uint32_t video_addr;
    bool scene_visible, monochrome;
    MemoryRegionSection pixels;
    uint32_t base;
    qemu_irq sysv;
    qemu_irq output_tick[2];
    uint32_t frame;
    int64_t frame_start;
    bool redraw;
};

/* ITU-R BT.601 studio-range YCbCr, as requested from the host producer. */
static void yc_to_rgb(int y, int cb, int cr, int *r, int *g, int *b)
{
    int v = 298 * (y - 16);
    cb -= 128;
    cr -= 128;
    *r = CLAMP((v + 409 * cr + 128) >> 8, 0, 255);
    *g = CLAMP((v - 100 * cb - 208 * cr + 128) >> 8, 0, 255);
    *b = CLAMP((v + 516 * cb + 128) >> 8, 0, 255);
}

static void nex6_convert_camera(Nex6Panel *s, const uint8_t *frame)
{
    uint8_t luma[NEX6_CAMERA_WIDTH];

    if (!s->canvas) {
        s->canvas = g_malloc0(YC_STRIDE * YC_HEIGHT);
        s->chroma = g_malloc(NEX6_CAMERA_WIDTH * CAMERA_CROP_HEIGHT);
        s->scan_luma = g_malloc(YC_STRIDE * YC_HEIGHT);
    }
    for (unsigned y = 0; y < CAMERA_CROP_HEIGHT; ++y) {
        const uint8_t *p = frame + (y + CAMERA_CROP_TOP) * NEX6_CAMERA_STRIDE;
        uint8_t *uv = s->chroma + y * NEX6_CAMERA_WIDTH;
        for (unsigned x = 0; x < NEX6_CAMERA_WIDTH; x += 2, p += 4) {
            int cb = 0, cr = 0;
            for (unsigned i = 0; i < 2; ++i) {
                int r, g, b;
                yc_to_rgb(p[2 * i], p[1], p[3], &r, &g, &b);
                nex6_color_apply(s->matrix, &r, &g, &b);
                luma[x + i] = 16 + ((66 * r + 129 * g + 25 * b + 128) >> 8);
                cb += -38 * r - 74 * g + 112 * b;
                cr += 112 * r - 94 * g - 18 * b;
            }
            uv[x] = s->monochrome ? 128 : 128 + ((cb + 256) >> 9);
            uv[x + 1] = s->monochrome ? 128 : 128 + ((cr + 256) >> 9);
        }
        unsigned first = DIV_ROUND_UP(y * YC_HEIGHT, CAMERA_CROP_HEIGHT);
        unsigned end = DIV_ROUND_UP((y + 1) * YC_HEIGHT, CAMERA_CROP_HEIGHT);
        for (unsigned row = first; row < end; ++row) {
            uint8_t *dst = s->canvas + row * YC_STRIDE;
            for (unsigned x = 0; x < YC_WIDTH; ++x) {
                dst[x] = luma[x * NEX6_CAMERA_WIDTH / YC_WIDTH];
            }
        }
    }
    s->revision++;
}

static bool nex6_video_slot_address(uint32_t addr)
{
    uint32_t delta = addr - YC_RING_BASE;
    return delta % YC_RING_STEP == 0 && delta / YC_RING_STEP < YC_RING_COUNT;
}

/*
 * SystemCmdPinSend (0xc38e1a58) publishes the VDF camera frame independently
 * of rear-panel presentation. Validate the native pin and ImageSizeInfo before
 * supplying pixels: playback and still capture use different packet shapes.
 */
static uint32_t nex6_vdf_surface(void)
{
    uint8_t pin[28], header[0x78];
    uint32_t metadata, base;
    if (address_space_read(&address_space_memory, 0x83c808cc,
                           MEMTXATTRS_UNSPECIFIED, pin, sizeof(pin)) ||
        ldl_le_p(pin) != 0x05032001 || ldl_le_p(pin + 4) != 0x10018) {
        return 0;
    }
    metadata = ldl_le_p(pin + 20);
    base = ldl_le_p(pin + 24);
    if ((metadata != 0x8ee7a400 && metadata != 0x8ee7ac00) ||
        !nex6_video_slot_address(base) ||
        address_space_read(&address_space_memory, metadata,
                           MEMTXATTRS_UNSPECIFIED, header, sizeof(header)) ||
        memcmp(header, "SSYC", 4) || ldl_le_p(header + 0x10) != 0x20 ||
        memcmp(header + 0x20, "ETRY", 4) || ldl_le_p(header + 0x24) != 0 ||
        ldl_le_p(header + 0x2c) != 0x40 ||
        lduw_le_p(header + 0x58) != YC_STRIDE ||
        lduw_le_p(header + 0x5a) != YC_HEIGHT ||
        lduw_le_p(header + 0x68) != YC_WIDTH ||
        lduw_le_p(header + 0x6a) != YC_HEIGHT ||
        header[0x6f] != 1 || lduw_le_p(header + 0x74) != 64) {
        return 0;
    }
    return base;
}

static Nex6VideoSlot *nex6_supply_surface(Nex6Panel *s, uint32_t addr)
{
    Nex6VideoSlot *slot = &s->slots[(addr - YC_RING_BASE) / YC_RING_STEP];

    if (slot->revision != s->revision) {
        if (address_space_write(&address_space_memory, addr,
                                MEMTXATTRS_UNSPECIFIED, s->canvas,
                                YC_STRIDE * YC_HEIGHT)) {
            return NULL;
        }
        if (!slot->chroma) {
            slot->chroma = g_malloc(NEX6_CAMERA_WIDTH * CAMERA_CROP_HEIGHT);
        }
        memcpy(slot->chroma, s->chroma, NEX6_CAMERA_WIDTH * CAMERA_CROP_HEIGHT);
        slot->revision = s->revision;
    }
    return slot;
}

static bool nex6_video_frame(Nex6Panel *s)
{
    uint8_t d[0x88];
    int16_t matrix[9];
    bool monochrome;
    uint32_t input, addr = 0;
    uint64_t seq;
    Nex6VideoSlot *slot;
    const uint8_t *frame = nex6_camera_frame(s->imager, &seq);

    if (!frame) {
        return false;
    }
    input = nex6_vdf_surface();
    if (!address_space_read(&address_space_memory, VPH_PANEL_UYUV,
                            MEMTXATTRS_UNSPECIFIED, d, sizeof(d)) &&
        nex6_video_slot_address(ldl_le_p(d)) &&
        lduw_le_p(d + 4) == YC_STRIDE && lduw_le_p(d + 6) == YC_HEIGHT &&
        lduw_le_p(d + 12) == YC_WIDTH && lduw_le_p(d + 14) == YC_HEIGHT) {
        addr = ldl_le_p(d);
    }
    if ((!addr && !input) || !nex6_color_matrix(matrix, &monochrome)) {
        return false;
    }
    if (seq != s->input_seq || s->monochrome != monochrome ||
        memcmp(matrix, s->matrix, sizeof(matrix))) {
        s->monochrome = monochrome;
        memcpy(s->matrix, matrix, sizeof(matrix));
        nex6_convert_camera(s, frame);
        s->input_seq = seq;
    }
    if (input && input != addr) {
        nex6_supply_surface(s, input);
    }
    if (!addr) {
        return false;
    }
    slot = nex6_supply_surface(s, addr);
    if (!slot) {
        return false;
    }
    /* Stock VPH stores the panel rectangle at +0x68..+0x6e in OSD units. */
    unsigned left = lduw_le_p(d + 0x68), top = lduw_le_p(d + 0x6a);
    unsigned width = lduw_le_p(d + 0x6c), height = lduw_le_p(d + 0x6e);
    if (!width || !height || left + width > OSD_WIDTH ||
        top + height > PANEL_HEIGHT) {
        return false;
    }
    s->draw_left = left * LCD_WIDTH / OSD_WIDTH;
    s->draw_top = top;
    s->draw_width = width * LCD_WIDTH / OSD_WIDTH;
    s->draw_height = height;
    s->scan_chroma = slot->chroma;
    s->video_addr = addr;
    return true;
}

static void nex6_panel_draw_line(void *opaque, uint8_t *dst, const uint8_t *src,
                                 int width, int pitch)
{
    Nex6Panel *s = opaque;
    unsigned row = (src - s->osd_start) / OSD_STRIDE;
    unsigned sy = row - s->draw_top;
    bool scene = s->scene_visible && sy < s->draw_height;
    for (int x = 0; x < width; x++) {
        unsigned sample = x * OSD_WIDTH / LCD_WIDTH;
        uint16_t rgba = lduw_le_p(src + sample * sizeof(uint16_t));
        unsigned alpha = rgba & 15;
        unsigned r = ((rgba >> 12) & 15) * 17 * alpha / 15;
        unsigned g = ((rgba >> 8) & 15) * 17 * alpha / 15;
        unsigned b = ((rgba >> 4) & 15) * 17 * alpha / 15;

        unsigned sx = x - s->draw_left;
        if (scene && sx < s->draw_width && alpha < 15) {
            unsigned vx = sx * YC_WIDTH / s->draw_width;
            unsigned vy = sy * YC_HEIGHT / s->draw_height;
            unsigned uv = (vy * CAMERA_CROP_HEIGHT / YC_HEIGHT) * NEX6_CAMERA_WIDTH +
                          ((vx * NEX6_CAMERA_WIDTH / YC_WIDTH) & ~1u);
            int vr, vg, vb;
            yc_to_rgb(s->scan_luma[vy * YC_STRIDE + vx], s->scan_chroma[uv],
                      s->scan_chroma[uv + 1], &vr, &vg, &vb);
            r += vr * (15 - alpha) / 15;
            g += vg * (15 - alpha) / 15;
            b += vb * (15 - alpha) / 15;
        }
        stl_he_p(dst, (r << 16) | (g << 8) | b);
        dst += pitch;
    }
}

static uint32_t nex6_panel_buffer(void)
{
    uint8_t vtable[4], desc[16];
    uint32_t base;

    if (address_space_read(&address_space_memory, VPH_OBJECT_PA,
                           MEMTXATTRS_UNSPECIFIED, vtable, sizeof(vtable)) ||
        ldl_le_p(vtable) != VPH_VTABLE_VA) {
        return 0;
    }
    if (address_space_read(&address_space_memory, VPH_PANEL_UOSD,
                           MEMTXATTRS_UNSPECIFIED, desc, sizeof(desc)) ||
        lduw_le_p(desc + 4) != OSD_WIDTH ||
        lduw_le_p(desc + 6) != PANEL_HEIGHT ||
        lduw_le_p(desc + 8) != 0 || lduw_le_p(desc + 10) != 0 ||
        lduw_le_p(desc + 12) != OSD_WIDTH ||
        lduw_le_p(desc + 14) != PANEL_HEIGHT) {
        return 0;
    }
    base = ldl_le_p(desc);
    if (base < 0x80000000 || base > 0xa0000000 - OSD_STRIDE * PANEL_HEIGHT) {
        return 0;
    }
    return base;
}

static void nex6_panel_release(Nex6Panel *s)
{
    if (s->pixels.mr) {
        memory_region_set_log(s->pixels.mr, false, DIRTY_MEMORY_VGA);
        memory_region_unref(s->pixels.mr);
        s->pixels.mr = NULL;
    }
}

static void nex6_panel_update(void *opaque)
{
    Nex6Panel *s = opaque;
    DisplaySurface *surface = qemu_console_surface(s->console);
    uint32_t base = nex6_panel_buffer();
    int first = 0, last = 0;

    if (base != s->base) {
        nex6_panel_release(s);
        if (base) {
            framebuffer_update_memory_section(&s->pixels, get_system_memory(),
                                              base, PANEL_HEIGHT, OSD_STRIDE);
        }
        s->base = base;
        s->redraw = true;
    }

    if (!s->pixels.mr) {
        if (s->redraw) {
            memset(surface_data(surface), 0,
                   surface_stride(surface) * surface_height(surface));
            dpy_gfx_update_full(s->console);
        }
    } else {
        s->osd_start = memory_region_get_ram_ptr(s->pixels.mr) +
                       s->pixels.offset_within_region;
        bool scene = s->video_addr && !address_space_read(
            &address_space_memory, s->video_addr, MEMTXATTRS_UNSPECIFIED,
            s->scan_luma, YC_STRIDE * YC_HEIGHT);
        s->redraw |= scene || s->scene_visible;
        s->scene_visible = scene;
        framebuffer_update_display(surface, &s->pixels, LCD_WIDTH,
                                   PANEL_HEIGHT, OSD_STRIDE,
                                   surface_stride(surface), 4, s->redraw,
                                   nex6_panel_draw_line, s, &first, &last);
        if (first >= 0) {
            dpy_gfx_update(s->console, 0, first, LCD_WIDTH, last - first + 1);
        }
    }
    s->redraw = false;
}

static void nex6_panel_invalidate(void *opaque)
{
    Nex6Panel *s = opaque;
    s->redraw = true;
}

static const GraphicHwOps nex6_panel_ops = {
    .gfx_update = nex6_panel_update,
    .invalidate = nex6_panel_invalidate,
};

/*
 * Stock AV configures these output registers using read/modify/write, e.g.
 * c352b312 preserves the upper half of register 0x38. The panel source
 * and output dimensions are programmed at 0x428/42c and 0x448/44c.
 */
static uint64_t nex6_output_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Panel *s = opaque;
    return s->output_regs[off >> 2];
}

static void nex6_output_write(void *opaque, hwaddr off, uint64_t value,
                              unsigned size)
{
    Nex6Panel *s = opaque;
    s->output_regs[off >> 2] = value;
}

static const MemoryRegionOps nex6_output_ops = {
    .read = nex6_output_read,
    .write = nex6_output_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* c3689bda samples frame, line, then frame again across a rollover. */
static uint64_t nex6_panel_time_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Panel *s = opaque;
    int64_t delta = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->frame_start;

    return off == 4 ? s->frame :
           MIN(delta * PANEL_HEIGHT / PANEL_PERIOD_NS, PANEL_HEIGHT - 1);
}

static const MemoryRegionOps nex6_panel_time_ops = {
    .read = nex6_panel_time_read,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* AV samples bit 0 with the VFC and compares it with imaging field parity. */
static uint64_t nex6_panel_field_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Panel *s = opaque;
    return s->frame & 1;
}

static const MemoryRegionOps nex6_panel_field_ops = {
    .read = nex6_panel_field_read,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* AV's SYSV worker enables GIC ID 82 through LIRO ena_int. Its IRQ
 * handler feeds the display-timing event to the VDF and VPH workers.
 */
static void nex6_panel_sysv(void *opaque, int n, int level)
{
    Nex6Panel *s = opaque;

    if (!level) {
        return;
    }
    if (!nex6_video_frame(s)) {
        s->video_addr = 0;
    }
    s->frame++;
    s->frame_start = nex6_sync_sysv_time(s->imager);
    qemu_irq_pulse(s->sysv);
    /* LIRO switches its output worker from field interrupt 86 to 87
     * when it selects the second timing channel at f5040108. */
    qemu_irq_pulse(s->output_tick[0]);
    if (s->output_regs[0x108 / 4] & (1u << 4)) {
        qemu_irq_pulse(s->output_tick[1]);
    }
}

static void nex6_panel_realize(DeviceState *dev, Error **errp)
{
    Nex6Panel *s = NEX6_PANEL(dev);

    memory_region_init_io(&s->timing, OBJECT(s), &nex6_panel_time_ops, s,
                          "nex6.sysv-counters", 8);
    memory_region_set_readonly(&s->timing, true);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->timing);
    memory_region_init_io(&s->output, OBJECT(s), &nex6_output_ops, s,
                          "nex6.video-output", sizeof(s->output_regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->output);
    memory_region_init_io(&s->field_status, OBJECT(s), &nex6_panel_field_ops, s,
                          "nex6.sysv-field", 4);
    memory_region_set_readonly(&s->field_status, true);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->field_status);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->sysv);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->output_tick[0]);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->output_tick[1]);
    qdev_init_gpio_in_named(dev, nex6_panel_sysv, "sysv", 1);
    s->console = graphic_console_init(dev, 0, &nex6_panel_ops, s);
    qemu_console_resize(s->console, LCD_WIDTH, PANEL_HEIGHT);
    s->redraw = true;
}

static void nex6_panel_unrealize(DeviceState *dev)
{
    Nex6Panel *s = NEX6_PANEL(dev);

    nex6_panel_release(s);
    graphic_console_close(s->console);
    for (unsigned i = 0; i < YC_RING_COUNT; i++) {
        g_free(s->slots[i].chroma);
    }
    g_free(s->scan_luma);
    g_free(s->canvas);
    g_free(s->chroma);
}

static void nex6_panel_reset(DeviceState *dev)
{
    Nex6Panel *s = NEX6_PANEL(dev);

    memset(s->output_regs, 0, sizeof(s->output_regs));
    s->video_addr = 0;
    s->input_seq = 0;
    s->frame = 0;
    s->frame_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->redraw = true;
}

static const Property nex6_panel_props[] = {
    DEFINE_PROP_LINK("imager", Nex6Panel, imager, TYPE_NEX6_SYNC, Nex6Sync *),
};

static void nex6_panel_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Sony NEX-6 rear panel";
    device_class_set_props(dc, nex6_panel_props);
    device_class_set_legacy_reset(dc, nex6_panel_reset);
    dc->realize = nex6_panel_realize;
    dc->unrealize = nex6_panel_unrealize;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
}

static const TypeInfo nex6_panel_info = {
    .name = TYPE_NEX6_PANEL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6Panel),
    .class_init = nex6_panel_class_init,
};

static void nex6_panel_register_types(void)
{
    type_register_static(&nex6_panel_info);
}

type_init(nex6_panel_register_types)
