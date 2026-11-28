/* Kobo Touch 2.0 and Glo HD (Netronix E60Q9X rev A10, i.MX6SL).
 * Wiring: KoboLabs imx6sl-e60q9x board-mx6sl_ntx.c and flash_header.E60Q90.S.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/arm/boot.h"
#include "hw/arm/fsl-imx6.h"
#include "hw/arm/machines-qom.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-properties.h"
#include "hw/display/imx_epdc.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/zforce.h"
#include "hw/misc/imx6sll_ocotp.h"
#include "hw/misc/imx6sl_iomuxc.h"
#include "hw/misc/imx6sl_mmdc.h"
#include "hw/misc/imx6sl_pxp.h"
#include "hw/misc/imx_rngc.h"
#include "hw/sd/sd.h"
#include "hw/usb/imx-usb-misc.h"
#include "net/net.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "system/block-backend.h"
#include "system/dma.h"
#include "system/reset.h"

#define E60Q9X_RAM_BASE 0x80000000
#define E60Q9X_SDMA_SIZE 0x1000
#define E60Q9X_SDMA_C0PTR 0x00
#define E60Q9X_SDMA_INTR 0x04
#define E60Q9X_SDMA_START 0x0c
#define E60Q9X_SDMA_RESET 0x24
#define E60Q9X_DCP_SIZE 0x4000
#define E60Q9X_DCP_CTRL 0x000
#define E60Q9X_DCP_SFTRST BIT(31)
#define E60Q9X_DCP_CLKGATE BIT(30)
#define TYPE_E60Q9X_MACHINE "kobo-e60q9x"
OBJECT_DECLARE_TYPE(E60Q9XMachineState, E60Q9XMachineClass, E60Q9X_MACHINE)

struct E60Q9XMachineClass {
    MachineClass parent_class;
    uint16_t width, height;
    bool has_frontlight;
};

struct E60Q9XMachineState {
    MachineState parent_obj;
    FslIMX6State *soc;
    MemoryRegion sdma_iomem;
    uint32_t sdma[E60Q9X_SDMA_SIZE / 4];
    qemu_irq sdma_irq;
    MemoryRegion dcp_iomem;
    uint32_t dcp[E60Q9X_DCP_SIZE / 4];
    uint32_t entry;
};

static void e60q9x_sdma_complete_channel0(E60Q9XMachineState *rms)
{
    uint32_t ccb_addr = rms->sdma[E60Q9X_SDMA_C0PTR / 4];
    uint32_t bd_addr;
    uint32_t mode;

    /* Complete the channel-zero host command descriptor synchronously. */
    if (dma_memory_read(&address_space_memory, ccb_addr + 4, &bd_addr,
                        sizeof(bd_addr), MEMTXATTRS_UNSPECIFIED) == MEMTX_OK) {
        bd_addr = le32_to_cpu(bd_addr);
        if (bd_addr &&
            dma_memory_read(&address_space_memory, bd_addr, &mode,
                            sizeof(mode), MEMTXATTRS_UNSPECIFIED) == MEMTX_OK) {
            mode = cpu_to_le32(le32_to_cpu(mode) & ~BIT(16));
            dma_memory_write(&address_space_memory, bd_addr, &mode,
                             sizeof(mode), MEMTXATTRS_UNSPECIFIED);
        }
    }

    rms->sdma[E60Q9X_SDMA_INTR / 4] |= BIT(0);
    qemu_set_irq(rms->sdma_irq, 1);
}

static uint64_t e60q9x_sdma_read(void *opaque, hwaddr offset, unsigned size)
{
    E60Q9XMachineState *rms = opaque;

    return rms->sdma[offset / 4];
}

static void e60q9x_sdma_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    E60Q9XMachineState *rms = opaque;

    switch (offset) {
    case E60Q9X_SDMA_INTR:
        rms->sdma[offset / 4] &= ~(uint32_t)value;
        qemu_set_irq(rms->sdma_irq, rms->sdma[offset / 4] != 0);
        break;
    case E60Q9X_SDMA_START:
        if (value & BIT(0)) {
            e60q9x_sdma_complete_channel0(rms);
        }
        break;
    case E60Q9X_SDMA_RESET:
        memset(rms->sdma, 0, sizeof(rms->sdma));
        qemu_set_irq(rms->sdma_irq, 0);
        break;
    default:
        rms->sdma[offset / 4] = value;
        break;
    }
}

static const MemoryRegionOps e60q9x_sdma_ops = {
    .read = e60q9x_sdma_read,
    .write = e60q9x_sdma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t e60q9x_dcp_read(void *opaque, hwaddr offset, unsigned size)
{
    E60Q9XMachineState *rms = opaque;

    return rms->dcp[offset / 4];
}

static void e60q9x_dcp_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    E60Q9XMachineState *rms = opaque;
    hwaddr base = offset & ~0xfULL;
    unsigned alias = (offset & 0xc) >> 2;
    uint32_t current = rms->dcp[base / 4];

    switch (alias) {
    case 0: current = value; break;
    case 1: current |= value; break;
    case 2: current &= ~(uint32_t)value; break;
    case 3: current ^= value; break;
    }
    if (base == E60Q9X_DCP_CTRL && (current & E60Q9X_DCP_SFTRST)) {
        memset(rms->dcp, 0, sizeof(rms->dcp));
        current = E60Q9X_DCP_SFTRST | E60Q9X_DCP_CLKGATE;
    }
    rms->dcp[base / 4] = current;
}

static const MemoryRegionOps e60q9x_dcp_ops = {
    .read = e60q9x_dcp_read,
    .write = e60q9x_dcp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4,
               .unaligned = false },
};
static void e60q9x_reset(void *opaque)
{
    E60Q9XMachineState *s = opaque;
    memset(s->sdma, 0, sizeof(s->sdma));
    memset(s->dcp, 0, sizeof(s->dcp));
    s->dcp[0] = E60Q9X_DCP_CLKGATE;
    qemu_set_irq(s->sdma_irq, 0);
    cpu_reset(CPU(&s->soc->cpu[0]));
    cpu_set_pc(CPU(&s->soc->cpu[0]), s->entry);
}

static void e60q9x_load_firmware(E60Q9XMachineState *s, MachineState *ms)
{
    g_autofree uint8_t *image = NULL;
    gsize size;
    uint32_t self, entry;
    if (!ms->firmware ||
        !g_file_get_contents(ms->firmware, (char **)&image, &size, NULL) ||
        size < 0x20 || size > MiB || ldl_le_p(image) != 0x402000d1) {
        error_report("E60Q9X requires a U-Boot .imx image (-bios)");
        exit(EXIT_FAILURE);
    }
    entry = ldl_le_p(image + 4);
    self = ldl_le_p(image + 0x14);
    if (self < E60Q9X_RAM_BASE || self + size > E60Q9X_RAM_BASE + ms->ram_size ||
        entry < self || entry >= self + size) {
        error_report("E60Q9X U-Boot IVT points outside its RAM image");
        exit(EXIT_FAILURE);
    }
    /* Reproduce the Boot ROM copy. DDR is already initialized in QEMU. */
    rom_add_blob_fixed("e60q9x.uboot", image, size, self);
    s->entry = entry;
}

static void e60q9x_init(MachineState *ms)
{
    E60Q9XMachineState *f = E60Q9X_MACHINE(ms);
    E60Q9XMachineClass *board = E60Q9X_MACHINE_GET_CLASS(ms);
    MachineClass *mc = MACHINE_CLASS(board);
    FslIMX6State *s = FSL_IMX6(object_new(TYPE_FSL_IMX6));
    DeviceState *dev, *pxp;
    DriveInfo *di;

    if (ms->ram_size != mc->default_ram_size) {
        error_report("%s requires %" PRIu64 " MiB RAM",
                     mc->desc, mc->default_ram_size / MiB);
        exit(EXIT_FAILURE);
    }
    f->soc = s;
    object_property_add_child(OBJECT(ms), "soc", OBJECT(s));
    object_property_set_bool(OBJECT(s), "sololite", true, &error_fatal);
    object_property_set_bool(OBJECT(s), "has-el3", false, &error_fatal);
    object_property_set_uint(OBJECT(&s->usb[0]), "gadget-host-autosuspend-ms",
                             2000, &error_fatal);
    object_property_set_bool(OBJECT(&s->usdhc[1]), "defer-data-transfer",
                             false, &error_fatal);
    for (int i = 1; i <= 2; i++) {
        object_property_set_bool(OBJECT(&s->usdhc[i]),
                                 "preserve-interrupt-enables-on-reset",
                                 true, &error_fatal);
    }
    object_property_set_uint(OBJECT(&s->src), "sbmr1", 0x860, &error_fatal);
    /* I2C pull-ups, released keys and open cover; EPDC power good. */
    for (int i = 0; i < FSL_IMX6_NUM_GPIOS; i++) {
        object_property_set_uint(OBJECT(&s->gpio[i]), "reset-psr",
                                 0xffffffff, &error_fatal);
    }
    /* Boot GPIOs select SD (GPIO2_26:25=10), on physical USDHC2
     * (GPIO3_0:GPIO2_31=01). U-Boot exposes the selected card as mmc 0. */
    object_property_set_uint(OBJECT(&s->gpio[1]), "reset-psr",
                             0xfdffffff, &error_fatal);
    object_property_set_uint(OBJECT(&s->gpio[2]), "reset-psr",
                             0xfffffffe, &error_fatal);
    qdev_realize(DEVICE(s), NULL, &error_fatal);
    dev = qdev_new(TYPE_IMX_USB_MISC);
    qdev_prop_set_bit(dev, "imx6-layout", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, 0x02184800, 2);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in_named(DEVICE(&s->usb[0]), "wakeup", 0));
    qdev_connect_gpio_out_named(DEVICE(&s->usb[0]), "resume", 0,
                                qdev_get_gpio_in(dev, 0));
    memory_region_add_subregion(get_system_memory(), E60Q9X_RAM_BASE, ms->ram);

    f->sdma_irq = qdev_get_gpio_in(DEVICE(&s->a9mpcore), FSL_IMX6_SDMA_IRQ);
    memory_region_init_io(&f->sdma_iomem, OBJECT(ms), &e60q9x_sdma_ops,
                          f, "e60q9x.sdma", E60Q9X_SDMA_SIZE);
    memory_region_add_subregion(get_system_memory(), FSL_IMX6_SDMA_ADDR,
                                &f->sdma_iomem);
    memory_region_init_io(&f->dcp_iomem, OBJECT(ms), &e60q9x_dcp_ops,
                          f, "e60q9x.dcp", E60Q9X_DCP_SIZE);
    memory_region_add_subregion(get_system_memory(), 0x020fc000, &f->dcp_iomem);

    sysbus_create_simple(TYPE_IMX_RNGC, 0x021b4000,
                         qdev_get_gpio_in(DEVICE(&s->a9mpcore), 5));
    pxp = sysbus_create_simple(TYPE_IMX6SL_PXP, 0x020f0000,
                              qdev_get_gpio_in(DEVICE(&s->a9mpcore), 98));
    dev = qdev_new(TYPE_IMX_EPDC);
    object_property_add_child(OBJECT(ms), "epdc", OBJECT(dev));
    object_property_set_link(OBJECT(dev), "pxp", OBJECT(pxp), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x020f4000);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                      qdev_get_gpio_in(DEVICE(&s->a9mpcore), 97));
    dev = sysbus_create_simple(TYPE_IMX6SLL_OCOTP,
                               FSL_IMX6_OCOTPCTRL_ADDR, NULL);
    /* ANA1: counts 1520 at 25 C and 1370 at 100 C, matching ANATOP's
     * nominal sample and both vendor temperature-calibration formulas. */
    imx6sll_ocotp_set_fuse(IMX6SLL_OCOTP(dev), 1, 6, 0x5f055a64);
    dev = qdev_new(TYPE_IMX6SL_MMDC);
    qdev_prop_set_uint64(dev, "ram-size", ms->ram_size);
    qdev_prop_set_bit(dev, "second-chip-select", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, 0x021b0000);
    sysbus_create_simple(TYPE_IMX6SL_IOMUXC, 0x020e0000, NULL);

    di = drive_get(IF_SD, 0, 0);
    dev = qdev_new(TYPE_SD_CARD);
    qdev_prop_set_drive_err(dev, "drive", di ? blk_by_legacy_dinfo(di) : NULL,
                            &error_fatal);
    qdev_realize_and_unref(dev,
                           qdev_get_child_bus(DEVICE(&s->usdhc[1]), "sd-bus"),
                           &error_fatal);

    dev = qdev_new(TYPE_BCM43362_SDIO);
    /* The driver rescans on power changes. The soldered radio has no slot CD. */
    qdev_prop_set_bit(dev, "non-removable", true);
    /* E60Q90 WC121A2 firmware signals software OOB on GPIO4_31's falling edge. */
    qdev_prop_set_bit(dev, "software-oob-active-low", true);
    qemu_configure_nic_device(dev, true, "bcm43362");
    qdev_realize(dev,
                 qdev_get_child_bus(DEVICE(&s->usdhc[2]), "sd-bus"),
                 &error_fatal);
    qdev_connect_gpio_out(DEVICE(&s->gpio[4]), 0,
                          qdev_get_gpio_in_named(dev, "power", 0));
    qdev_connect_gpio_out_named(dev, "irq", 0,
        qdev_get_gpio_in_named(DEVICE(&s->usdhc[2]), "sdio-irq", 0));
    qdev_connect_gpio_out_named(dev, "oob-irq", 0,
        qdev_get_gpio_in(DEVICE(&s->gpio[3]), 31));
    object_unref(OBJECT(dev));

    dev = DEVICE(i2c_slave_create_simple(s->i2c[2].bus, "forma-ricoh619", 0x32));
    qdev_connect_gpio_out(dev, 0, qdev_get_gpio_in(DEVICE(&s->gpio[4]), 11));
    if (board->has_frontlight) {
        i2c_slave_create_simple(s->i2c[0].bus, TYPE_KOBOTOUCH_MSP430, 0x43);
    }
    dev = DEVICE(i2c_slave_create_simple(s->i2c[1].bus, TYPE_TPS65185, 0x68));
    qdev_connect_gpio_out_named(dev, "pwrgood", 0,
        qdev_get_gpio_in(DEVICE(&s->gpio[1]), 13));
    qdev_connect_gpio_out_named(dev, "irq", 0,
        qdev_get_gpio_in(DEVICE(&s->gpio[1]), 9));
    qdev_connect_gpio_out(DEVICE(&s->gpio[1]), 7,
        qdev_get_gpio_in_named(dev, "powerup", 0));
    qdev_connect_gpio_out(DEVICE(&s->gpio[1]), 8,
        qdev_get_gpio_in_named(dev, "power-enable", 0));

    dev = qdev_new(TYPE_ZFORCE3);
    qdev_prop_set_uint8(dev, "address", 0x50);
    qdev_prop_set_uint16(dev, "width", board->width);
    qdev_prop_set_uint16(dev, "height", board->height);
    qdev_realize(dev, BUS(s->i2c[1].bus), &error_fatal);
    qdev_connect_gpio_out(dev, 0, qdev_get_gpio_in(DEVICE(&s->gpio[4]), 6));
    qdev_connect_gpio_out(DEVICE(&s->gpio[4]), 9, qdev_get_gpio_in(dev, 0));
    object_unref(OBJECT(dev));
    dev = qdev_new("forma-buttons");
    qdev_realize(dev, NULL, &error_fatal);
    qdev_connect_gpio_out(dev, 2, qdev_get_gpio_in(DEVICE(&s->gpio[4]), 8));
    object_unref(OBJECT(dev));
    e60q9x_load_firmware(f, ms);
    qemu_register_reset(e60q9x_reset, f);
}

static void e60q9x_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = e60q9x_init;
    mc->max_cpus = mc->default_cpus = 1;
    mc->ignore_memory_transaction_failures = true;
    mc->auto_create_sdcard = false;
}

static void glohd_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    E60Q9XMachineClass *board = E60Q9X_MACHINE_CLASS(oc);

    mc->desc = "Kobo Glo HD (Netronix E60Q9X, i.MX6SL)";
    mc->default_ram_size = 512 * MiB;
    mc->default_ram_id = "glo-hd.ram";
    board->width = 1072;
    board->height = 1448;
    board->has_frontlight = true;
}

static void touch2_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    E60Q9XMachineClass *board = E60Q9X_MACHINE_CLASS(oc);

    mc->desc = "Kobo Touch 2.0 (Netronix E60Q9X, i.MX6SL)";
    mc->default_ram_size = 256 * MiB;
    mc->default_ram_id = "touch-2.ram";
    board->width = 600;
    board->height = 800;
}

static const TypeInfo e60q9x_types[] = {
    {
        .name = TYPE_E60Q9X_MACHINE,
        .parent = TYPE_MACHINE,
        .abstract = true,
        .instance_size = sizeof(E60Q9XMachineState),
        .class_size = sizeof(E60Q9XMachineClass),
        .class_init = e60q9x_class_init,
        .interfaces = arm_machine_interfaces,
    }, {
        .name = MACHINE_TYPE_NAME("imx6sl-kobo-glo-hd"),
        .parent = TYPE_E60Q9X_MACHINE,
        .class_init = glohd_class_init,
    }, {
        .name = MACHINE_TYPE_NAME("imx6sl-kobo-touch-2"),
        .parent = TYPE_E60Q9X_MACHINE,
        .class_init = touch2_class_init,
    },
};
DEFINE_TYPES(e60q9x_types)
