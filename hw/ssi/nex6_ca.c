/*
 * Sony NEX-6 CA power-controller boot interface.
 *
 * The NEX-6's BK2 power IC selector (0x510001) is 4. Loader2's CA
 * transport at +0x8a82 reads an eight-byte header followed by the
 * 24-byte power register packet. It acknowledges that packet and sends
 * later FRAM and power commands in the opposite direction.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "system/rtc.h"
#include "system/runstate.h"
#include "trace.h"
#include "ui/input.h"

#define TYPE_NEX6_CA "bionz_ca"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6CA, NEX6_CA)

typedef enum CAPhase {
    CA_REGISTER_HEADER,
    CA_REGISTER_DATA,
    CA_COMMAND_HEADER,
    CA_COMMAND_DATA,
    CA_STATUS_HEADER,
    CA_STATUS_DATA,
    CA_STATUS_IDLE,
} CAPhase;

struct Nex6CA {
    SSIPeripheral parent_obj;
    qemu_irq req;
    qemu_irq dir;
    qemu_irq navigation[8];
    qemu_irq dial[4];
    qemu_irq shutter[2];
    QEMUTimer request_timer;
    QEMUTimer rtc_tick;
    QemuInputHandlerState *keyboard;
    CAPhase phase;
    bool battery_setup_pending;
    bool playback_wake;
    bool rtc_valid;
    bool runtime;
    bool power_line_high, powered_off;
    uint8_t next_wake_edge, boot_wake_edge;
    bool half_down, full_down;
    uint8_t front_down;
    bool keys_pending;
    uint8_t header[8];
    uint8_t status[40]; /* RTC, front inputs and imaging status. */
    uint16_t length;
    uint16_t position;
};

static void ca_request(void *opaque)
{
    Nex6CA *s = opaque;
    qemu_irq_raise(s->req);
}

static void ca_next_phase(Nex6CA *s, CAPhase phase);

/* The next RTC sample also gives LIRO a fresh controller status report. */
static void ca_rtc_tick(void *opaque)
{
    Nex6CA *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (s->phase == CA_STATUS_IDLE) {
        ca_next_phase(s, CA_STATUS_HEADER);
        return;
    }
    qemu_irq_lower(s->req);
    timer_mod(&s->request_timer, now + 100000);
    timer_mod(&s->rtc_tick, now + NANOSECONDS_PER_SECOND);
}

static void ca_next_phase(Nex6CA *s, CAPhase phase)
{
    if ((phase == CA_COMMAND_HEADER || phase == CA_STATUS_IDLE) &&
        s->runtime && s->keys_pending) {
        phase = CA_STATUS_HEADER;
    }
    s->phase = phase;
    s->position = 0;
    if (phase == CA_STATUS_HEADER || phase == CA_STATUS_IDLE) {
        timer_mod(&s->rtc_tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                NANOSECONDS_PER_SECOND);
    } else {
        timer_del(&s->rtc_tick);
    }
    qemu_set_irq(s->dir, phase == CA_COMMAND_HEADER || phase == CA_COMMAND_DATA);
    qemu_irq_lower(s->req);
    if (phase == CA_STATUS_IDLE) {
        timer_del(&s->request_timer);
    } else {
        timer_mod(&s->request_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100000);
    }
}

/* Linux asserts XPOWER_OFF on GPIO0.10 from the SRAM suspend code. */
static void ca_power_line(void *opaque, int n, int level)
{
    Nex6CA *s = opaque;

    if (s->runtime && s->power_line_high && !level) {
        s->powered_off = true;
    }
    s->power_line_high = level;
}

static void ca_key_event(DeviceState *dev, QemuConsole *src, InputEvent *evt)
{
    static const QKeyCode navigation[] = {
        Q_KEY_CODE_RET, Q_KEY_CODE_UP, Q_KEY_CODE_LEFT, Q_KEY_CODE_DOWN,
        Q_KEY_CODE_RIGHT, Q_KEY_CODE_B, Q_KEY_CODE_A, Q_KEY_CODE_F,
    };
    static const QKeyCode dial[] = {
        Q_KEY_CODE_BRACKET_LEFT, Q_KEY_CODE_BRACKET_RIGHT,
        Q_KEY_CODE_COMMA, Q_KEY_CODE_DOT,
    };
    Nex6CA *s = NEX6_CA(dev);
    InputKeyEvent *key = evt->u.key.data;
    QKeyCode code = qemu_input_key_value_to_qcode(key->key);
    unsigned bit;

    if (s->powered_off) {
        if (key->down) {
            /* CA row/column at boot: RELEASE_APO = 46, PLAY_APO = 24. */
            if (code == Q_KEY_CODE_H || code == Q_KEY_CODE_SPC) {
                s->next_wake_edge = 0x56;
            } else if (code == Q_KEY_CODE_P) {
                s->next_wake_edge = 0x30;
            } else {
                return;
            }
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        }
        return;
    }

    for (unsigned i = 0; i < ARRAY_SIZE(navigation); i++) {
        if (code == navigation[i]) {
            qemu_set_irq(s->navigation[i], key->down);
            return;
        }
    }
    for (unsigned i = 0; i < ARRAY_SIZE(dial); i++) {
        if (code == dial[i]) {
            if (key->down) {
                qemu_irq_pulse(s->dial[i]);
            }
            return;
        }
    }
    if (code == Q_KEY_CODE_H || code == Q_KEY_CODE_SPC) {
        if (code == Q_KEY_CODE_H) {
            s->half_down = key->down;
        } else {
            s->full_down = key->down;
        }
        qemu_set_irq(s->shutter[0], !(s->half_down || s->full_down));
        qemu_set_irq(s->shutter[1], !s->full_down);
        return;
    }
    switch (code) {
    case Q_KEY_CODE_P:
        bit = 0;
        break;
    case Q_KEY_CODE_R:
        bit = 1;
        break;
    case Q_KEY_CODE_MENU:
    case Q_KEY_CODE_M:
        bit = 2;
        break;
    default:
        return;
    }
    if (((s->front_down >> bit) & 1) != key->down) {
        s->front_down = deposit32(s->front_down, bit, 1, key->down);
        s->keys_pending = true;
        trace_nex6_ca_button(bit, key->down, s->phase, s->position);
        if (s->runtime && s->phase == CA_STATUS_IDLE) {
            ca_next_phase(s, CA_STATUS_HEADER);
        }
    }
}

static const QemuInputHandler ca_keyboard = {
    .name = "NEX-6 rear buttons",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = ca_key_event,
};

static uint32_t ca_transfer(SSIPeripheral *peripheral, uint32_t value)
{
    Nex6CA *s = NEX6_CA(peripheral);
    static const uint8_t reg_header[8] = { 0xf0, 1, 0, 0, 24 };
    static const uint8_t status_header[8] = {
        0xf0, 5, 2, 0, sizeof(s->status)
    };
    /*
     * Loader2 copies this register bank to BK2[0xfa0018]. The stock
     * NEX-6 A5 image preserves it at 0x80005064, alongside the CA IC
     * selector (4) and OneNAND boot source (1).
     */
    static const uint8_t register_data[24] = {
        0x00, 0x42, 0x0e, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xfe, 0xff, 0x00, 0xff, 0xff, 0xff, 0xff,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    uint8_t result = 0;

    switch (s->phase) {
    case CA_REGISTER_HEADER:
        result = reg_header[s->position++];
        if (s->position == sizeof(reg_header)) {
            trace_nex6_ca_header("CA->SoC", 1, 0, 24);
            ca_next_phase(s, CA_REGISTER_DATA);
        }
        break;
    case CA_REGISTER_DATA:
        result = register_data[s->position];
        /* Loader2 +0x349e tests this CA status bit before handing off UDATE. */
        if (s->position == 1 && !s->rtc_valid) {
            result &= ~0x40;
        }
        /* upm.ko decodes row 3, column 0 as BF_KEY_PLAY_APO. */
        if (s->position == 3 && s->boot_wake_edge) {
            result = (result & 8) | s->boot_wake_edge;
        }
        s->position++;
        if (s->position == sizeof(register_data)) {
            ca_next_phase(s, CA_COMMAND_HEADER);
        }
        break;
    case CA_COMMAND_HEADER:
        s->header[s->position++] = value;
        if (s->position == sizeof(s->header)) {
            s->length = s->header[4] | (s->header[5] << 8);
            trace_nex6_ca_header("SoC->CA", s->header[1], s->header[2],
                                 s->length);
            ca_next_phase(s, s->length ? CA_COMMAND_DATA : CA_COMMAND_HEADER);
        }
        break;
    case CA_COMMAND_DATA:
        if (++s->position == s->length) {
            /*
             * Loader2's battery-in sequence (+0x8fb6) uploads FRAM then
             * samples the power-on registers a second time. A later FRAM
             * upload by LIRO is an ordinary outbound command.
             */
            CAPhase next = CA_COMMAND_HEADER;
            if (s->header[1] == 1 && s->header[2] == 2) {
                if (s->battery_setup_pending) {
                    s->battery_setup_pending = false;
                    next = CA_REGISTER_HEADER;
                } else {
                    s->runtime = true;
                    next = CA_STATUS_HEADER;
                }
            } else if (s->header[1] == 1 && s->header[2] == 3) {
                /*
                 * Loader2's power command hands the bus to LIRO. At startup
                 * LIRO samples REQ and DIR before enabling its SIO interrupt.
                 * Present the controller's pending status in that interval.
                 */
                s->runtime = true;
                next = CA_STATUS_HEADER;
            } else if (s->header[1] == 5 && s->header[2] == 3) {
                /* LIRO returns its output banks, including the clock echo. */
                next = CA_STATUS_IDLE;
            }
            ca_next_phase(s, next);
        }
        break;
    case CA_STATUS_HEADER:
        result = status_header[s->position++];
        if (s->position == sizeof(status_header)) {
            struct tm now;

            trace_nex6_ca_header("CA->SoC", 5, 2, sizeof(s->status));
            /* LIRO c34bcb7c unpacks banks; c3571d20 decodes RTC bank 5. */
            qemu_get_timedate(&now, 0);
            s->status[0] = 5;
            s->status[1] = 8;
            s->status[4] = CLAMP(now.tm_year - 100, 0, UINT8_MAX);
            s->status[5] = now.tm_mon + 1;
            s->status[6] = now.tm_mday;
            s->status[7] = now.tm_hour;
            s->status[8] = now.tm_min;
            s->status[9] = now.tm_sec;
            s->status[10] = s->rtc_valid ? 1 : 0;
            /* unidrv2 port 0x6000 bits 24..26 are active-low buttons. */
            s->status[12] = 8;
            s->status[13] = 16;
            s->status[19] = 0x07 & ~s->front_down;
            /* Port 0x6001 bit 9 is another active-low input. */
            s->status[21] = 0x02;
            /*
             * LIRO c34bceae reads bit 5 of bank 8 byte 12 as the
             * vertical-grip shutter contact. 4043 reports its idle level.
             */
            s->status[24] = 0x20;
            /* Captured CA bank 7 at A5 physical 0x83383590. The AV
             * shutdown handler (c34bcf38) tests its first payload bit. */
            s->status[32] = 7;
            s->status[33] = 4;
            s->status[36] = 1;
            s->status[37] = 0xe0;
            s->keys_pending = false;
            ca_next_phase(s, CA_STATUS_DATA);
        }
        break;
    case CA_STATUS_DATA:
        result = s->status[s->position++];
        if (s->position == sizeof(s->status)) {
            ca_next_phase(s, CA_COMMAND_HEADER);
        }
        break;
    case CA_STATUS_IDLE:
        break;
    }
    return result;
}

static void ca_reset(DeviceState *dev)
{
    Nex6CA *s = NEX6_CA(dev);

    s->battery_setup_pending = true;
    s->runtime = false;
    s->powered_off = false;
    s->power_line_high = false;
    s->boot_wake_edge = s->next_wake_edge ? s->next_wake_edge :
                        (s->playback_wake ? 0x30 : 0);
    s->next_wake_edge = 0;
    s->front_down = 0;
    s->half_down = s->full_down = false;
    for (unsigned i = 0; i < ARRAY_SIZE(s->navigation); i++) {
        qemu_irq_lower(s->navigation[i]);
    }
    qemu_irq_raise(s->shutter[0]);
    qemu_irq_raise(s->shutter[1]);
    s->keys_pending = false;
    ca_next_phase(s, CA_REGISTER_HEADER);
}

static void ca_realize(SSIPeripheral *peripheral, Error **errp)
{
    Nex6CA *s = NEX6_CA(peripheral);

    qdev_init_gpio_in_named(DEVICE(s), ca_power_line, "xpower-off", 1);
    qdev_init_gpio_out_named(DEVICE(s), s->dial, "dial", ARRAY_SIZE(s->dial));
    qdev_init_gpio_out_named(DEVICE(s), s->shutter, "shutter", 2);
    qdev_init_gpio_out_named(DEVICE(s), s->navigation, "navigation",
                             ARRAY_SIZE(s->navigation));
    qdev_init_gpio_out_named(DEVICE(s), &s->req, "req", 1);
    qdev_init_gpio_out_named(DEVICE(s), &s->dir, "dir", 1);
    timer_init_ns(&s->rtc_tick, QEMU_CLOCK_VIRTUAL, ca_rtc_tick, s);
    timer_init_ns(&s->request_timer, QEMU_CLOCK_VIRTUAL, ca_request, s);
    s->keyboard = qemu_input_handler_register(DEVICE(s), &ca_keyboard);
}

static void ca_unrealize(DeviceState *dev)
{
    Nex6CA *s = NEX6_CA(dev);

    qemu_input_handler_unregister(s->keyboard);
    timer_del(&s->rtc_tick);
    timer_deinit(&s->rtc_tick);
    timer_del(&s->request_timer);
    timer_deinit(&s->request_timer);
}

static const Property ca_props[] = {
    DEFINE_PROP_BOOL("playback-wake", Nex6CA, playback_wake, false),
    DEFINE_PROP_BOOL("rtc-valid", Nex6CA, rtc_valid, true),
};

static void ca_class_init(ObjectClass *klass, const void *data)
{
    SSIPeripheralClass *sc = SSI_PERIPHERAL_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    sc->realize = ca_realize;
    sc->transfer = ca_transfer;
    sc->cs_polarity = SSI_CS_NONE;
    device_class_set_props(dc, ca_props);
    device_class_set_legacy_reset(dc, ca_reset);
    dc->unrealize = ca_unrealize;
}

static const TypeInfo ca_info = {
    .name = TYPE_NEX6_CA,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(Nex6CA),
    .class_init = ca_class_init,
};

static void ca_register_types(void)
{
    type_register_static(&ca_info);
}
type_init(ca_register_types)
