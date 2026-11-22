/*
 * Sony NEX-6, CXD4132. Peripheral layout follows Sony's kernel and
 * the CXD4132 model in ma1co/qemu. The camera ROM owns reset and boot.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "system/address-spaces.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "system/system.h"
#include "system/reset.h"
#include "hw/arm/machines-qom.h"
#include "hw/char/pl011.h"
#include "hw/block/nex6-nand.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/cpu/arm11mpcore.h"
#include "hw/misc/unimp.h"
#include "target/arm/cpu.h"

#define NEX6_DDR_SIZE (512 * MiB)
#define NEX6_ROM_BASE 0xffff0000
#define NEX6_ROM_SIZE 0x6000

/* The pin and clock controllers expose 16-byte DATA/SET/CLR banks. */
typedef struct Nex6Registers {
    MemoryRegion mmio;
    uint32_t words[256];
    bool has_fcs;
} Nex6Registers;

static uint64_t bank_read(void *opaque, hwaddr offset, unsigned size)
{
    Nex6Registers *regs = opaque;
    static const unsigned av_clock_ctrl[] = { 0x000, 0x030, 0x080 };
    unsigned bank = offset >> 4;
    uint32_t value = regs->words[bank];

    /* AV clock sequencing at c35197d6 waits for each ungate and release. */
    if (regs->has_fcs && bank >= 0x26 && bank <= 0x28) {
        unsigned i = bank - 0x26;
        uint32_t gate = regs->words[av_clock_ctrl[i] >> 4];
        uint32_t reset = regs->words[0x40 + i];

        value = (value & ~0x101) | (~reset & 0x100) | (~gate & 1);
    }
    return value >> ((offset & 3) * 8);
}

static void bank_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    Nex6Registers *regs = opaque;
    uint32_t *word = &regs->words[offset >> 4];

    unsigned shift = (offset & 3) * 8;
    uint32_t mask = MAKE_64BIT_MASK(shift, size * 8);
    uint32_t bits = (value << shift) & mask;

    if (regs->has_fcs && (offset & ~15) == 0x730) {
        return; /* FCS_CK_STATUS */
    }
    switch (offset & 12) {
    case 0:
        *word = (*word & ~mask) | bits;
        break;
    case 4:
        *word |= bits;
        break;
    case 8:
        *word &= ~bits;
        break;
    }
    if (regs->has_fcs) {
        /* upm.ko enables DFS, selects clocks, then requests the switch. */
        uint32_t *status = &regs->words[0x730 >> 4];
        if (offset == 0x710) {
            *status = (*status & ~0x20) | ((*word & 1) << 5);
        } else if (offset == 0x700 && (*word & 1)) {
            *status = (*status & ~0x13) | (regs->words[0x720 >> 4] & 0x13);
        }
    }
}

static const MemoryRegionOps bank_ops = {
    .read = bank_read, .write = bank_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void bank_reset(void *opaque)
{
    Nex6Registers *regs = opaque;
    memset(regs->words, 0, sizeof(regs->words));
}

static Nex6Registers *map_banks(MachineState *machine, const char *name,
                                hwaddr address)
{
    Nex6Registers *regs = g_new0(Nex6Registers, 1);
    memory_region_init_io(&regs->mmio, OBJECT(machine), &bank_ops, regs,
                          name, 0x1000);
    memory_region_add_subregion(get_system_memory(), address, &regs->mmio);
    qemu_register_reset(bank_reset, regs);
    return regs;
}

/* AV programs signed phase at 0x30, mode at 0x34, and timing
 * control at 0x38 separately. The output delay at 0x48 is also a
 * full word. Other clock-controller banks retain DATA/SET/CLR.
 */
static uint64_t av_timing_read(void *opaque, hwaddr offset, unsigned size)
{
    Nex6Registers *regs = opaque;
    return regs->words[offset / 4];
}

static void av_timing_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    Nex6Registers *regs = opaque;
    regs->words[offset / 4] = value;
}

static const MemoryRegionOps av_timing_ops = {
    .read = av_timing_read,
    .write = av_timing_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void map_av_timing(MachineState *machine, const char *name,
                          hwaddr address, unsigned size)
{
    Nex6Registers *regs = g_new0(Nex6Registers, 1);

    memory_region_init_io(&regs->mmio, OBJECT(machine), &av_timing_ops, regs,
                          name, size);
    memory_region_add_subregion_overlap(get_system_memory(), address,
                                        &regs->mmio, 1);
    qemu_register_reset(bank_reset, regs);
}

/*
 * Loader2 configures LPDDR2 before starting Linux. The command strobes
 * clear on completion. Both ZQ calibration and the SRAM suspend routine
 * poll these registers (Sony's regs-dmc.h).
 */
static void sdc_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    Nex6Registers *regs = opaque;

    if (offset == 0x204) {
        value &= ~0x000f0000u; /* rank 0/1 mode-register read/write */
    } else if (offset == 0x208) {
        value &= ~0x707u; /* rank 0/1 self-refresh/deep-power-down */
    }
    regs->words[offset / 4] = value;
}

static const MemoryRegionOps sdc_ops = {
    .read = av_timing_read,
    .write = sdc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* Four FSP DMA channel settings, followed by the NAND/LDEC mode selector.
 * unidrv1 saves these words before suspending and restores them on resume.
 */
static uint64_t fsp_read(void *opaque, hwaddr offset, unsigned size)
{
    uint32_t *words = opaque;
    return offset == 0x10 ? 0 : words[offset / 4];
}

static void fsp_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    uint32_t *words = opaque;
    if (offset != 0x10) {
        words[offset / 4] = value;
    }
}

static const MemoryRegionOps fsp_ops = {
    .read = fsp_read,
    .write = fsp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void fsp_reset(void *opaque)
{
    memset(opaque, 0, 0x18);
}

/* libObj.so switches the low nibble of four AIC registers around GPE work. */
static uint64_t aic_read(void *opaque, hwaddr offset, unsigned size)
{
    return *(uint32_t *)opaque;
}

static void aic_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    *(uint32_t *)opaque = value;
}

static const MemoryRegionOps aic_ops = {
    .read = aic_read,
    .write = aic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void aic_reset(void *opaque)
{
    *(uint32_t *)opaque = 0;
}

static void map_aic(MachineState *machine)
{
    static const hwaddr addresses[] = {
        0xf3804064, 0xf38040dc, 0xf3805054, 0xf38050c0,
    };
    for (unsigned i = 0; i < ARRAY_SIZE(addresses); i++) {
        MemoryRegion *reg = g_new0(MemoryRegion, 1);
        uint32_t *value = g_new0(uint32_t, 1);
        memory_region_init_io(reg, OBJECT(machine), &aic_ops, value,
                              "nex6.aic", sizeof(*value));
        memory_region_add_subregion(get_system_memory(), addresses[i], reg);
        qemu_register_reset(aic_reset, value);
    }
}

static uint64_t nex6_sys_read(void *opaque, hwaddr offset, unsigned size)
{
    switch (offset) {
    case 0x00: /* OneNAND boot source */
        return 0;
    case 0x10: /* strap read complete */
        return 1;
    case 0x20: /* CXD4132 silicon ID */
        return 0x301;
    default:
        return 0;
    }
}

static uint64_t nex6_phy_read(void *opaque, hwaddr offset, unsigned size)
{
    return offset == 0x40; /* USB_ID_EXT, floating connector ID */
}

static void nex6_sys_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    /* The boot-source and silicon ID registers are sampled straps. */
}

static const MemoryRegionOps nex6_sys_ops = {
    .read = nex6_sys_read,
    .write = nex6_sys_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static const MemoryRegionOps nex6_phy_ops = {
    .read = nex6_phy_read,
    .write = nex6_sys_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static SysBusDevice *map_device(DeviceState *dev, hwaddr addr)
{
    SysBusDevice *bus = SYS_BUS_DEVICE(dev);
    sysbus_realize_and_unref(bus, &error_fatal);
    sysbus_mmio_map(bus, 0, addr);
    return bus;
}

static void nex6_map_ahb_dma(MachineState *machine, MemoryRegion *sys,
                             qemu_irq *irq)
{
    /*
     * The AV firmware uses the CXD4132 bus-master DDR window at 0xc0000000
     * for PL080 transfers. Linux maps the same DDR at physical 0x80000000.
     */
    MemoryRegion *dma_bus = g_new0(MemoryRegion, 1);
    MemoryRegion *dma_system = g_new0(MemoryRegion, 1);
    MemoryRegion *dma_ddr = g_new0(MemoryRegion, 1);
    DeviceState *dev = qdev_new("pl080");

    memory_region_init(dma_bus, OBJECT(machine), "nex6.ahb-dma", 1ULL << 32);
    memory_region_init_alias(dma_system, OBJECT(machine), "nex6.ahb-system",
                             sys, 0, 1ULL << 32);
    memory_region_add_subregion_overlap(dma_bus, 0, dma_system, -1);
    memory_region_init_alias(dma_ddr, OBJECT(machine), "nex6.ahb-ddr",
                             machine->ram, 0, NEX6_DDR_SIZE);
    memory_region_add_subregion(dma_bus, 0xc0000000, dma_ddr);
    object_property_set_link(OBJECT(dev), "downstream", OBJECT(dma_bus),
                             &error_fatal);
    qdev_prop_set_bit(dev, "zero-count-4k", true);
    map_device(dev, 0xf0000000);
    for (unsigned int i = 0; i < 8; i++) {
        qdev_connect_gpio_out_named(dev, "channel-irq", i, irq[184 + i - 32]);
    }
}

static void nex6_init(MachineState *machine)
{
    MemoryRegion *sys = get_system_memory();
    MemoryRegion *sram = g_new0(MemoryRegion, 1);
    MemoryRegion *av_tables = g_new0(MemoryRegion, 1);
    MemoryRegion *rom = g_new0(MemoryRegion, 1);
    MemoryRegion *misc = g_new0(MemoryRegion, 1);
    unsigned int cores = machine->smp.cpus;
    DeviceState *cpu[3], *gpio[16], *gic, *dev;
    SysBusDevice *bus;
    DriveInfo *flash = drive_get(IF_MTD, 0, 0);
    DeviceState *nand[2] = {}, *mux;
    qemu_irq irq[224];

    if (!flash || !machine->firmware || machine->kernel_filename ||
        machine->initrd_filename || machine->ram_size != NEX6_DDR_SIZE) {
        error_report("nex6 requires a 24 KiB -bios bootrom, an if=mtd drive "
                     "and 512 MiB DDR; boot images are selected by the ROM");
        exit(EXIT_FAILURE);
    }

    memory_region_add_subregion(sys, 0x80000000, machine->ram);
    memory_region_init_ram(sram, NULL, "nex6.sram", 4 * MiB, &error_fatal);
    memory_region_add_subregion(sys, 0xa0000000, sram);
    /* LIRO clears these 512 words and stores its imaging table pointers here. */
    memory_region_init_ram(av_tables, NULL, "nex6.av-table-ram", 0x800,
                           &error_fatal);
    memory_region_add_subregion(sys, 0xf4031000, av_tables);
    memory_region_init_rom(rom, NULL, "nex6.rom", NEX6_ROM_SIZE, &error_fatal);
    memory_region_add_subregion(sys, NEX6_ROM_BASE, rom);
    if (load_image_targphys(machine->firmware, NEX6_ROM_BASE, NEX6_ROM_SIZE, &error_fatal) != NEX6_ROM_SIZE) {
        error_report("could not load 24 KiB NEX-6 ROM from %s", machine->firmware);
        exit(EXIT_FAILURE);
    }
    for (unsigned int i = 0; i < cores; i++) {
        cpu[i] = DEVICE(object_new(machine->cpu_type));
        set_feature(&ARM_CPU(cpu[i])->env, ARM_FEATURE_SCTLR_BRANCH_PREFETCH);
        object_property_set_bool(OBJECT(cpu[i]), "reset-hivecs", true, &error_fatal);
        qdev_realize(cpu[i], NULL, &error_fatal);
        qemu_register_resettable(OBJECT(cpu[i]));
    }
    gic = qdev_new(TYPE_ARM11MPCORE_PRIV);
    qdev_prop_set_uint32(gic, "num-cpu", cores);
    qdev_prop_set_uint32(gic, "num-irq", 256);
    bus = map_device(gic, 0xf8000000);
    for (unsigned int i = 0; i < cores; i++) {
        sysbus_connect_irq(bus, i, qdev_get_gpio_in(cpu[i], ARM_CPU_IRQ));
    }
    for (unsigned int i = 0; i < ARRAY_SIZE(irq); i++) {
        irq[i] = qdev_get_gpio_in(gic, i);
    }
    dev = qdev_new("l2x0");
    /* Sony cache-pl310.h selects the r2p0 revision fitted to CXD4132. */
    qdev_prop_set_uint32(dev, "cache-id", 0x410000c4);
    map_device(dev, 0xf8002000);
    MemoryRegion *phy = g_new0(MemoryRegion, 1);
    memory_region_init_io(phy, OBJECT(machine), &nex6_phy_ops, NULL, "nex6.usb-phy", 0x100);
    memory_region_add_subregion(sys, 0xf3050000, phy);
    memory_region_init_io(misc, OBJECT(machine), &nex6_sys_ops, NULL, "nex6.miscctrl", 0x30);
    memory_region_add_subregion(sys, 0xf3060000, misc);

    mux = qdev_new(TYPE_NEX6_NAND_MUX);
    for (unsigned int i = 0; i < ARRAY_SIZE(nand); i++) {
        DriveInfo *dinfo = drive_get(IF_MTD, 0, i);
        if (!dinfo) {
            continue;
        }
        nand[i] = qdev_new("onenand");
        qdev_prop_set_uint16(nand[i], "manufacturer_id", 0xec);
        qdev_prop_set_int32(nand[i], "shift", 1);
        qdev_prop_set_drive_err(nand[i], "drive", blk_by_legacy_dinfo(dinfo), &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(nand[i]), &error_fatal);
        object_property_set_link(OBJECT(mux), i ? "bank-b" : "bank-a", OBJECT(nand[i]), &error_fatal);
    }
    sysbus_connect_irq(map_device(mux, 0), 0, irq[183 - 32]);
    for (unsigned int i = 0; i < ARRAY_SIZE(nand); i++) {
        if (nand[i]) {
            sysbus_connect_irq(SYS_BUS_DEVICE(nand[i]), 0, qdev_get_gpio_in_named(mux, "flash-irq", i));
        }
    }
    dev = qdev_new("bionz_bootcon");
    qdev_prop_set_chr(dev, "chardev", serial_hd(0));
    map_device(dev, 0xf0100000);

    for (unsigned int i = 0; i < 16; i++) {
        gpio[i] = dev = qdev_new("bionz_gpio");
        qdev_prop_set_uint8(dev, "version", 2);
        map_device(dev, 0xf3000000 + 0x100 * i);
    }
    /* The empty E-mount releases its active-low lens detect contact. */
    qemu_irq_raise(qdev_get_gpio_in(gpio[6], 0));
    uint32_t *fsp_config = g_new0(uint32_t, 6);
    MemoryRegion *fsp = g_new0(MemoryRegion, 1);
    memory_region_init_io(fsp, OBJECT(machine), &fsp_ops, fsp_config,
                          "nex6.fsp-config", 0x18);
    memory_region_add_subregion(sys, 0xf2000018, fsp);
    qemu_register_reset(fsp_reset, fsp_config);
    nex6_map_ahb_dma(machine, sys, irq);
    map_device(qdev_new("nex6-scd"), 0xf0040000);
    create_unimplemented_device("CXD4132 AHB", 0xf0000000, 16 * MiB);
    create_unimplemented_device("CXD4132 APB", 0xf2000000, 64 * MiB);
    qdev_connect_gpio_out(gpio[9], 2, qdev_get_gpio_in_named(mux, "chip-select", 0));
    qdev_connect_gpio_out(gpio[5], 4, qdev_get_gpio_in_named(mux, "chip-select", 1));
    map_banks(machine, "nex6.permisc", 0xf2068000);
    map_banks(machine, "nex6.per-clkrst", 0xf2069000);
    map_banks(machine, "nex6.per-srst", 0xf206a000);
    map_banks(machine, "nex6.octrl", 0xf3010000);
    map_banks(machine, "nex6.clkrst", 0xf3020000)->has_fcs = true;
    Nex6Registers *sdc = g_new0(Nex6Registers, 1);
    memory_region_init_io(&sdc->mmio, OBJECT(machine), &sdc_ops, sdc,
                          "nex6.sdc", sizeof(sdc->words));
    memory_region_add_subregion(sys, 0xf3803000, &sdc->mmio);
    qemu_register_reset(bank_reset, sdc);
    map_aic(machine);
    static const unsigned cmpr_irq[] = { 48, 51, 68 };
    for (unsigned i = 0; i < ARRAY_SIZE(cmpr_irq); i++) {
        sysbus_create_simple("nex6-cmpr", 0xf50a0000 + i * 0x10000,
                             irq[cmpr_irq[i] - 32]);
    }
    map_banks(machine, "nex6.avb-clock-select", 0xf5002000);
    map_av_timing(machine, "nex6.av-system-timing", 0xf5002030, 12);
    map_av_timing(machine, "nex6.av-output-delay", 0xf5002048, 4);
    map_banks(machine, "nex6.avb-clock-enable", 0xf5005000);
    sysbus_connect_irq(SYS_BUS_DEVICE(gpio[0]), 12, irq[108 - 32]);
    /* Timer 6 drives AV release sequencing, timer 12 is the watchdog. */
    for (unsigned i = 0; i <= 12; i++) {
        bus = map_device(qdev_new("bionz_hwtimer"), 0xf2008000 + 0x20 * i);
        sysbus_connect_irq(bus, 0, irq[163 + i - 32]);
    }
    DeviceState *dials = qdev_new("nex6-dials");
    map_device(dials, 0xf2020000);
    sysbus_create_simple("nex6-adc", 0xf2048000, irq[210 - 32]);
    DeviceState *adc1 = qdev_new("nex6-adc");
    qdev_prop_set_bit(adc1, "imager-thermistor", true);
    bus = map_device(adc1, 0xf2048100);
    sysbus_connect_irq(bus, 0, irq[211 - 32]);
    for (unsigned int i = 0; i < 5; i++) {
        bus = map_device(qdev_new("bionz_sio"), 0xf2010000 + 0x200 * i);
        sysbus_mmio_map(bus, 1, 0xf2010100 + 0x200 * i);
        sysbus_connect_irq(bus, 0, irq[196 + i - 32]);
        if (i == 0) {
            DeviceState *ca = qdev_new("bionz_ca");
            qdev_realize_and_unref(ca, qdev_get_child_bus(DEVICE(bus), "sio"), &error_fatal);
            qdev_connect_gpio_out(gpio[0], 10,
                                  qdev_get_gpio_in_named(ca, "xpower-off", 0));
            for (unsigned k = 0; k < 8; k++) {
                qdev_connect_gpio_out_named(ca, "navigation", k,
                                            qdev_get_gpio_in_named(adc1, "contact", k));
            }
            for (unsigned k = 0; k < 4; k++) {
                qdev_connect_gpio_out_named(ca, "dial", k,
                                            qdev_get_gpio_in_named(dials, "step", k));
            }
            /* S1 and S2 use separate rising and falling GPIO interrupts. */
            for (unsigned k = 0; k < 2; k++) {
                unsigned pin = k ? 5 : 1;
                unsigned line = k * 16 + pin;
                qdev_connect_gpio_out_named(ca, "shutter", k,
                                            qdev_get_gpio_in(gpio[k], pin));
                sysbus_connect_irq(SYS_BUS_DEVICE(gpio[k]), pin,
                                   irq[96 + line - 32]);
                qdev_connect_gpio_out_named(gpio[k], "falling", pin,
                                            irq[120 + line - 32]);
            }
            qdev_connect_gpio_out_named(ca, "req", 0, qdev_get_gpio_in(gpio[0], 12));
            qdev_connect_gpio_out_named(ca, "dir", 0, qdev_get_gpio_in(gpio[5], 2));
        }
    }
    for (unsigned int i = 0; i < 3; i++) {
        pl011_create(0xf2038000 + i * 0x1000, irq[160 + i - 32], serial_hd(i + 1));
    }
    DeviceState *ldec = sysbus_create_simple("nex6-ldec", 0xf2000100,
                                               irq[181 - 32]);
    dev = qdev_new("bionz_dma");
    object_property_set_link(OBJECT(dev), "ldec", OBJECT(ldec), &error_fatal);
    qdev_prop_set_uint32(dev, "num-channel", 4);
    bus = map_device(dev, 0xf2001000);
    for (unsigned int i = 0; i < 4; i++) {
        sysbus_connect_irq(bus, i, irq[176 + i - 32]);
    }

    dev = qdev_new("bionz_meno");
    object_property_set_link(OBJECT(dev), "nand-mux", OBJECT(mux), &error_fatal);
    sysbus_connect_irq(map_device(dev, 0xf2002000), 0, irq[180 - 32]);
    create_unimplemented_device("CXD4132 FSP CS2", 0xb8000000, 64 * MiB);
    bus = map_device(qdev_new("nex6-dfe"), 0xb801f000);
    sysbus_mmio_map(bus, 1, 0xb8088300);
    sysbus_mmio_map(bus, 2, 0xb8089300);
    sysbus_connect_irq(bus, 0, qdev_get_gpio_in(gpio[0], 13));
    qdev_connect_gpio_out_named(gpio[0], "falling", 13, irq[133 - 32]);
    dev = sysbus_create_varargs("nex6-imaging-sync", 0xf2030000,
                                irq[220 - 32], irq[221 - 32], NULL);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 1, 0xf500203c, 1);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 2, 0xf500202c, 1);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 3, 0xf4000214, 1);

    bus = SYS_BUS_DEVICE(qdev_new("nex6-panel"));
    object_property_set_link(OBJECT(bus), "imager", OBJECT(dev), &error_fatal);
    sysbus_realize_and_unref(bus, &error_fatal);
    sysbus_connect_irq(bus, 0, irq[82 - 32]);
    qdev_connect_gpio_out_named(dev, "sysv", 0,
                                qdev_get_gpio_in_named(DEVICE(bus), "sysv", 0));
    sysbus_mmio_map_overlap(bus, 0, 0xf5002094, 1);
    sysbus_connect_irq(bus, 1, irq[86 - 32]);
    sysbus_connect_irq(bus, 2, irq[87 - 32]);
    sysbus_mmio_map(bus, 1, 0xf5040000);
    sysbus_mmio_map_overlap(bus, 2, 0xf5002028, 1);
    sysbus_create_simple("nex6-gpe", 0xf5060000, irq[64 - 32]);
}

static void nex6_machine_init(MachineClass *mc)
{
    mc->desc = "Sony NEX-6 camera (CXD4132)";
    mc->init = nex6_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("arm11mpcore");
    mc->default_cpus = 3;
    mc->max_cpus = 3;
    mc->default_ram_id = "nex6.ddr";
    mc->default_ram_size = NEX6_DDR_SIZE;
    mc->block_default_type = IF_MTD;
    mc->units_per_default_bus = 2;
    mc->no_floppy = true;
    mc->no_cdrom = true;
}
DEFINE_MACHINE_ARM("nex6", nex6_machine_init)
