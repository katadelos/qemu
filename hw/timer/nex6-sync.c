/* Sony NEX-6 imaging timing interrupt controller. */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/timer/nex6-sync.h"
#include "chardev/char-fe.h"
#include "qemu/module.h"
#include "qemu/timer.h"


enum {
    STATUS = 0x04,
    ACK = 0x08,
    MASK = 0x0c,
    ENABLE = 0x10,
    CAPTURE = 0x20,
    SOURCE = 0x40,
    COUNTER = 0xe0,
    COMPARE_STATUS = 0xf4,
    COMPARE_ENABLE = 0xf8,
    COMPARE_ACK = 0xfc,
    COMPARE_MASK = 0x100,
    COMPARE_CONTROL = 0x110,
    COMPARE_CHANNELS = 10,
    TICK_NS = 500,
    SENSOR_FRAME_TICKS = 40000,  /* NEX-6 PAL still-monitoring mode */
    SENSOR_VD = 2,
    CAM_OUT_V = 11,
    DUMMY_CAM_OUT_V = 5,
    CHANNELS = 8,
};

typedef struct Nex6Compare {
    Nex6Sync *sync;
    unsigned index;
    QEMUTimer *timer;
} Nex6Compare;

struct Nex6Sync {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    MemoryRegion output_delay;
    MemoryRegion sysv_delay;
    MemoryRegion sgc;
    qemu_irq irq;
    qemu_irq compare_irq;
    qemu_irq sysv;
    CharFrontend camera;
    uint8_t *receiving, *ready, *latched;
    size_t received;
    bool frame_ready;
    uint64_t sequence, frames_received;
    bool active;
    Nex6Compare compare[COMPARE_CHANNELS];
    QEMUTimer *timer;
    QEMUTimer *output_timer;
    QEMUTimer *sysv_timer;
    uint32_t delay_cycles;
    uint32_t sysv_control;
    uint32_t sgc_period;
    uint32_t sgc_position;
    int64_t frame_start;
    int64_t sysv_time;
    int64_t output_time;
    uint32_t regs[0x200 / 4];
};

static void update_irq(Nex6Sync *s)
{
    qemu_set_irq(s->irq, !!(s->regs[STATUS / 4] & s->regs[ENABLE / 4] &
                            ~s->regs[MASK / 4]));
    qemu_set_irq(s->compare_irq, !!(s->regs[COMPARE_STATUS / 4] &
                                  s->regs[COMPARE_ENABLE / 4] &
                                  ~s->regs[COMPARE_MASK / 4]));
}

static uint32_t counter(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / TICK_NS;
}

static void compare_hit(void *opaque)
{
    Nex6Compare *c = opaque;
    c->sync->regs[COMPARE_STATUS / 4] |= 1u << c->index;
    update_irq(c->sync);
}

static void arm_compare(Nex6Sync *s, unsigned index)
{
    unsigned control = COMPARE_CONTROL / 4 + 2 * index;
    Nex6Compare *c = &s->compare[index];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int32_t ticks = s->regs[control + 1] - (uint32_t)(now / TICK_NS);

    /* AV supplies an absolute 32-bit timestamp in 2 MHz ticks. */
    if (s->regs[control]) {
        timer_mod(c->timer, now + (int64_t)MAX(ticks, 0) * TICK_NS);
    } else {
        timer_del(c->timer);
    }
}

static void emit_source(Nex6Sync *s, unsigned source, int64_t edge_time)
{
    uint32_t captured = edge_time / TICK_NS;
    for (int i = 0; i < CHANNELS; i++) {
        if (s->regs[SOURCE / 4 + i] == source) {
            s->regs[CAPTURE / 4 + i] = captured;
            s->regs[STATUS / 4] |= s->regs[ENABLE / 4] & (1u << i);
        }
    }
    update_irq(s);
}

static void output_edge(void *opaque)
{
    Nex6Sync *s = opaque;
    emit_source(s, DUMMY_CAM_OUT_V, s->output_time);
}

static void sysv_edge(void *opaque)
{
    Nex6Sync *s = opaque;
    qemu_irq_pulse(s->sysv);
}

int64_t nex6_sync_sysv_time(Nex6Sync *s)
{
    return s->sysv_time;
}

const uint8_t *nex6_camera_frame(Nex6Sync *s, uint64_t *sequence)
{
    *sequence = s->sequence;
    return s->active ? s->latched : NULL;
}

static int camera_can_receive(void *opaque)
{
    Nex6Sync *s = opaque;
    return NEX6_CAMERA_BYTES - s->received;
}

static void camera_receive(void *opaque, const uint8_t *buf, int size)
{
    Nex6Sync *s = opaque;

    memcpy(s->receiving + s->received, buf, size);
    s->received += size;
    if (s->received == NEX6_CAMERA_BYTES) {
        uint8_t *old_ready = s->ready;
        s->ready = s->receiving;
        s->receiving = old_ready;
        s->received = 0;
        s->frame_ready = true;
        s->frames_received++;
    }
}

static void camera_event(void *opaque, QEMUChrEvent event)
{
    Nex6Sync *s = opaque;
    if (event == CHR_EVENT_CLOSED) {
        s->received = 0;
        s->frame_ready = false;
        s->active = false;
    }
}

static void frame(void *opaque)
{
    Nex6Sync *s = opaque;
    int64_t period = SENSOR_FRAME_TICKS * TICK_NS;
    /* c34ca994 packs a signed SYStem V offset in 54 MHz cycles. */
    int64_t phase = (int64_t)(s->sysv_control & 0x1fffff) * 1000 / 54;

    /* Keep the oscillator phase even when the main loop delivers a tick late. */
    s->frame_start += period;
    if (s->sysv_control & (1u << 28)) {
        phase = -phase;
    }

    if (s->frame_ready) {
        uint8_t *old_frame = s->latched;
        s->latched = s->ready;
        s->ready = old_frame;
        s->frame_ready = false;
        s->sequence++;
        s->active = true;
    }
    emit_source(s, SENSOR_VD, s->frame_start);
    if (s->active) {
        emit_source(s, CAM_OUT_V, s->frame_start);
    }
    /* AV's dummy_camout_v delay is expressed in 54 MHz cycles. */
    if (s->delay_cycles) {
        s->output_time = s->frame_start + (uint64_t)s->delay_cycles * 1000 / 54;
        timer_mod(s->output_timer, s->output_time);
    }
    s->sysv_time = s->frame_start + (phase % period + period) % period;
    timer_mod(s->sysv_timer, s->sysv_time);
    timer_mod(s->timer, s->frame_start + period);
}

static uint64_t delay_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Sync *s = opaque;
    return s->delay_cycles;
}

static void delay_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    Nex6Sync *s = opaque;
    s->delay_cycles = val;
}

static const MemoryRegionOps delay_ops = {
    .read = delay_read,
    .write = delay_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t sysv_delay_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Sync *s = opaque;
    return s->sysv_control;
}

static void sysv_delay_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    Nex6Sync *s = opaque;
    s->sysv_control = val;
}

static const MemoryRegionOps sysv_delay_ops = {
    .read = sysv_delay_read,
    .write = sysv_delay_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* SGC0 latches the two counters together. AV c34e8bd8 programs the
 * horizontal and vertical periods minus one, each in a 14-bit field. */
static uint64_t sgc_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Sync *s = opaque;

    switch (off) {
    case 0x04:
        return s->sgc_position;
    case 0x0c:
        return s->sgc_period;
    default:
        return 0;
    }
}

static void sgc_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    Nex6Sync *s = opaque;

    if (off == 0x0c) {
        s->sgc_period = value & 0x3fff3fff;
    } else if (off == 0 && (value & 1)) {
        uint32_t width = (s->sgc_period >> 16) + 1;
        uint32_t height = (s->sgc_period & 0x3fff) + 1;
        uint64_t frame_ns = SENSOR_FRAME_TICKS * TICK_NS;
        uint64_t phase = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->frame_start;
        uint64_t pixel = (phase % frame_ns) * width * height / frame_ns;

        /* c395674e recognizes 0x3fff as the idle vertical count. */
        s->sgc_position = s->sgc_period ?
            ((pixel % width) << 16) | (pixel / width) : 0x3fff;
    }
}

static const MemoryRegionOps sgc_ops = {
    .read = sgc_read,
    .write = sgc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t sync_read(void *opaque, hwaddr off, unsigned size)
{
    Nex6Sync *s = opaque;
    return off == COUNTER ? counter() : s->regs[off / 4];
}

static void sync_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    Nex6Sync *s = opaque;
    switch (off) {
    case COUNTER:
    case COMPARE_STATUS:
    case STATUS:
        return;
    case COMPARE_ACK:
        s->regs[COMPARE_STATUS / 4] &= ~val;
        break;
    case ACK:
        s->regs[STATUS / 4] &= ~val;
        break;
    default:
        s->regs[off / 4] = val;
        if (off >= COMPARE_CONTROL &&
            off < COMPARE_CONTROL + 8 * COMPARE_CHANNELS &&
            (off - COMPARE_CONTROL) % 8 == 0) {
            arm_compare(s, (off - COMPARE_CONTROL) / 8);
        }
        break;
    }
    update_irq(s);
}

static const MemoryRegionOps ops = {
    .read = sync_read,
    .write = sync_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void sync_reset(DeviceState *dev)
{
    Nex6Sync *s = NEX6_SYNC(dev);
    memset(s->regs, 0, sizeof(s->regs));
    s->delay_cycles = 0;
    s->sysv_control = 0;
    s->sgc_period = 0;
    s->sgc_position = 0x3fff;
    s->frame_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->sysv_time = s->frame_start;
    s->output_time = s->frame_start;
    timer_del(s->output_timer);
    timer_del(s->sysv_timer);
    s->regs[MASK / 4] = 0xff;
    s->regs[COMPARE_MASK / 4] = (1u << COMPARE_CHANNELS) - 1;
    for (unsigned i = 0; i < COMPARE_CHANNELS; i++) {
        timer_del(s->compare[i].timer);
    }
    update_irq(s);
    timer_mod(s->timer, s->frame_start + SENSOR_FRAME_TICKS * TICK_NS);
}

static void sync_init(Object *obj)
{
    Nex6Sync *s = NEX6_SYNC(obj);
    object_property_add_uint64_ptr(obj, "frames-received", &s->frames_received,
                                   OBJ_PROP_FLAG_READ);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, frame, s);
    s->output_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, output_edge, s);
    s->sysv_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sysv_edge, s);
    for (unsigned i = 0; i < COMPARE_CHANNELS; i++) {
        Nex6Compare *c = &s->compare[i];
        c->index = i;
        c->sync = s;
        c->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, compare_hit, c);
    }
    memory_region_init_io(&s->mmio, obj, &ops, s, TYPE_NEX6_SYNC,
                          sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    memory_region_init_io(&s->output_delay, obj, &delay_ops, s,
                          "nex6-dummy-camout-delay", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->output_delay);
    memory_region_init_io(&s->sysv_delay, obj, &sysv_delay_ops, s,
                          "nex6-sysv-delay", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->sysv_delay);
    memory_region_init_io(&s->sgc, obj, &sgc_ops, s,
                          "nex6-sgc0-counters", 0x10);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->sgc);
    qdev_init_gpio_out_named(DEVICE(obj), &s->sysv, "sysv", 1);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->compare_irq);
}

static void sync_finalize(Object *obj)
{
    Nex6Sync *s = NEX6_SYNC(obj);
    for (unsigned i = 0; i < COMPARE_CHANNELS; i++) {
        timer_free(s->compare[i].timer);
    }
    g_free(s->receiving);
    g_free(s->ready);
    g_free(s->latched);
    timer_free(s->timer);
    timer_free(s->output_timer);
    timer_free(s->sysv_timer);
}

static const Property sync_properties[] = {
    DEFINE_PROP_CHR("camera", Nex6Sync, camera),
};

static void sync_realize(DeviceState *dev, Error **errp)
{
    Nex6Sync *s = NEX6_SYNC(dev);

    if (qemu_chr_fe_backend_connected(&s->camera)) {
        s->receiving = g_malloc(NEX6_CAMERA_BYTES);
        s->ready = g_malloc(NEX6_CAMERA_BYTES);
        s->latched = g_malloc(NEX6_CAMERA_BYTES);
        qemu_chr_fe_set_handlers(&s->camera, camera_can_receive, camera_receive,
                                 camera_event, NULL, s, NULL, true);
    }
}

static void sync_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = sync_realize;
    device_class_set_props(dc, sync_properties);
    device_class_set_legacy_reset(dc, sync_reset);
}

static const TypeInfo sync_type = {
    .name = TYPE_NEX6_SYNC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Nex6Sync),
    .instance_init = sync_init,
    .instance_finalize = sync_finalize,
    .class_init = sync_class_init,
};

static void register_types(void)
{
    type_register_static(&sync_type);
}
type_init(register_types)
