/*
 * Sony BIONZ CXD4132 OneNAND coprocessor (MENO).
 * Mailbox and register layout from ma1co/qemu's hw/misc/bionz_meno.c.
 * LZ77 stream format from Sony's lib/lz77/lz77_inflate.c.
 * SPDX-License-Identifier: GPL-2.0-only
 */
#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "qapi/error.h"
#include "hw/block/nex6-nand.h"
#include "hw/misc/nex6-ldec.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"

#define TYPE_BIONZ_MENO "bionz_meno"
OBJECT_DECLARE_SIMPLE_TYPE(MenoState, BIONZ_MENO)

#define SECTORS_PER_BLOCK 256
#define SECTOR_BYTES 512
#define SPARE_BYTES 16
#define MAX_EXTENTS 4096
#define MAX_LZ_BYTES (2 * MiB)

struct MenoState {
    SysBusDevice parent_obj;
    MemoryRegion container, mmio, fwram;
    qemu_irq intr;
    Nex6NandMux *mux;
    DeviceState *chip;
    BlockBackend *blk;
    uint64_t sectors;
    uint32_t status, poll_mode;
};

/* The MENO DMA view of DDR and system SRAM is offset by 256 MiB.
 * Validate the complete guest range first so a DMA cannot reenter MMIO. */
static bool meno_ram_range(uint64_t addr, size_t len)
{
    return addr >= 0x90000000 && addr <= 0xb0400000 &&
           len <= 0xb0400000 - addr;
}

static bool meno_words(uint64_t addr, uint32_t *words, size_t count)
{
    size_t bytes = count * sizeof(*words);
    if (!meno_ram_range(addr, bytes)) {
        return false;
    }
    MemTxResult ret = address_space_read(&address_space_memory, addr - 0x10000000,
                                          MEMTXATTRS_UNSPECIFIED, words, bytes);
    if (ret != MEMTX_OK) {
        return false;
    }
    for (size_t i = 0; i < count; i++) {
        le32_to_cpus(&words[i]);
    }
    return true;
}

static bool meno_store(uint64_t addr, const void *buf, size_t len)
{
    return meno_ram_range(addr, len) &&
           address_space_write(&address_space_memory, addr - 0x10000000,
                               MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK;
}

static bool meno_read_data(MenoState *s, uint64_t addr, bool spare)
{
    uint32_t args[5];
    uint8_t chunk[4096];
    const unsigned unit = spare ? SPARE_BYTES : SECTOR_BYTES;

    if (!meno_words(addr, args, ARRAY_SIZE(args)) ||
        args[1] >= SECTORS_PER_BLOCK || args[2] > MAX_EXTENTS) {
        return false;
    }
    uint64_t offset = ((uint64_t)args[0] * SECTORS_PER_BLOCK + args[1]) * unit;
    for (unsigned i = 0; i < args[2]; i++) {
        uint32_t dst, size;
        if (!meno_words((uint64_t)args[3] + i * 4, &dst, 1) ||
            !meno_words((uint64_t)args[4] + i * 4, &size, 1) ||
            offset + size > s->sectors * unit || !meno_ram_range(dst, size)) {
            return false;
        }
        while (size) {
            size_t n = MIN(size, sizeof(chunk));
            uint64_t pos = offset + (spare ? s->sectors * SECTOR_BYTES : 0);
            if (blk_pread(s->blk, pos, n, chunk, 0) < 0 ||
                !meno_store(dst, chunk, n)) {
                return false;
            }
            size -= n;
            dst += n;
            offset += n;
        }
    }
    return true;
}

/* unidrv1.ko meno_submit builds two scatterlists of bus addresses and sizes.
 * Collect each entire input before modifying the selected OneNAND. */
static bool meno_gather(const uint32_t *sg, GByteArray *data, unsigned limit)
{
    if (sg[0] > MAX_EXTENTS) {
        return false;
    }
    for (unsigned i = 0; i < sg[0]; i++) {
        uint32_t addr, size;
        unsigned base = data->len;
        if (!meno_words((uint64_t)sg[1] + 4 * i, &addr, 1) ||
            !meno_words((uint64_t)sg[2] + 4 * i, &size, 1) ||
            size > limit - base || !meno_ram_range(addr, size)) {
            return false;
        }
        if (size) {
            g_byte_array_set_size(data, base + size);
            if (address_space_read(&address_space_memory, addr - 0x10000000,
                                   MEMTXATTRS_UNSPECIFIED, data->data + base,
                                   size) != MEMTX_OK) {
                return false;
            }
        }
    }
    return true;
}

static bool meno_program(MenoState *s, const uint32_t *a, bool spare_only)
{
    g_autoptr(GByteArray) main = g_byte_array_new();
    g_autoptr(GByteArray) spare = g_byte_array_new();
    unsigned remaining = SECTORS_PER_BLOCK - a[1];
    unsigned spare_count;

    if (!spare_only && !meno_gather(a + 2, main, remaining * SECTOR_BYTES)) {
        return false;
    }
    if (!meno_gather(a + (spare_only ? 2 : 6), spare,
                     SECTORS_PER_BLOCK * SPARE_BYTES) ||
        main->len % SECTOR_BYTES || spare->len % SPARE_BYTES) {
        return false;
    }
    spare_count = spare->len / SPARE_BYTES;
    if (!spare_only) {
        /* write_sectors can supply a whole erased spare page for a partial
         * main write. Transfer OOB for the requested sectors only. */
        spare_count = MIN(spare_count, main->len / SECTOR_BYTES);
        if (!onenand_program_sectors(s->chip, a[0], a[1], main->len / SECTOR_BYTES,
                                     main->data, false, a[9])) {
            return false;
        }
    }
    return onenand_program_sectors(s->chip, a[0], a[1], spare_count,
                                   spare->data, true, a[spare_only ? 5 : 9]);
}

#define MAIN_BUFFER 0x80000400u
#define SPARE_BUFFER 0x80010020u

static bool meno_dataram(MenoState *s, uint32_t action, const uint32_t *a)
{
    bool spare = (action == 9 ? a[1] : a[3]) >= SPARE_BUFFER;
    unsigned unit = spare ? SPARE_BYTES : SECTOR_BYTES;
    unsigned base = spare ? SPARE_BUFFER : MAIN_BUFFER;
    uint8_t *page = onenand_dataram(s->chip, spare);
    unsigned pos = (action == 9 ? a[1] : a[3]) - base;

    if (pos >= 4 * unit) {
        return false;
    }
    if (action == 9) {
        g_autoptr(GByteArray) data = g_byte_array_new();
        if (!meno_gather(a + 2, data, 4 * unit - pos)) {
            return false;
        }
        if (data->len) {
            memcpy(page + pos, data->data, data->len);
        }
        return true;
    }
    if (pos != (a[1] & 3) * unit || a[2] > 4 - (a[1] & 3)) {
        return false;
    }
    uint64_t first = (uint64_t)a[0] * SECTORS_PER_BLOCK + a[1];
    unsigned spare_pos = (a[1] & 3) * SPARE_BYTES;
    uint8_t *oob = onenand_dataram(s->chip, true) + spare_pos;
    if (action == 3) {
        return !spare &&
               blk_pread(s->blk, first * SECTOR_BYTES, a[2] * SECTOR_BYTES,
                         page + pos, 0) >= 0 &&
               blk_pread(s->blk, s->sectors * SECTOR_BYTES + first * SPARE_BYTES,
                         a[2] * SPARE_BYTES, oob, 0) >= 0;
    }
    return (spare || onenand_program_sectors(s->chip, a[0], a[1], a[2],
                                             page + pos, false, a[4])) &&
           onenand_program_sectors(s->chip, a[0], a[1], a[2], oob, true, a[4]);
}

static bool meno_copy(MenoState *s, const uint32_t *a)
{
    uint64_t first = (uint64_t)a[0] * SECTORS_PER_BLOCK + a[1];
    unsigned count = a[2];
    if (!count || count > SECTORS_PER_BLOCK - a[1] ||
        a[3] >= s->sectors / SECTORS_PER_BLOCK || a[4] >= SECTORS_PER_BLOCK ||
        count > SECTORS_PER_BLOCK - a[4]) {
        return false;
    }
    g_autofree uint8_t *data = g_malloc(count * SECTOR_BYTES);
    g_autofree uint8_t *oob = g_malloc(count * SPARE_BYTES);
    return blk_pread(s->blk, first * SECTOR_BYTES, count * SECTOR_BYTES,
                     data, 0) >= 0 &&
           blk_pread(s->blk, s->sectors * SECTOR_BYTES + first * SPARE_BYTES,
                     count * SPARE_BYTES, oob, 0) >= 0 &&
           onenand_program_sectors(s->chip, a[3], a[4], count, data, false, a[6]) &&
           onenand_program_sectors(s->chip, a[3], a[4], count, oob, true, a[6]);
}

static bool meno_flash_op(MenoState *s, uint32_t action, uint64_t addr)
{
    uint32_t a[10];
    unsigned blocks = s->sectors / SECTORS_PER_BLOCK;

    if (!meno_words(addr, a, ARRAY_SIZE(a))) {
        return false;
    }
    if (action == 10) {
        if (!a[0] || a[0] > blocks) {
            return false;
        }
        g_autofree uint32_t *list = g_new(uint32_t, a[0]);
        if (!meno_words(a[1], list, a[0])) {
            return false;
        }
        for (unsigned i = 0; i < a[0]; i++) {
            if (!onenand_erase_block(s->chip, list[i], a[2])) {
                return false;
            }
        }
        return true;
    }
    if (a[0] >= blocks || (action != 9 && a[1] >= SECTORS_PER_BLOCK)) {
        return false;
    }
    switch (action) {
    case 3:
    case 7:
    case 9:
        return meno_dataram(s, action, a);
    case 5:
    case 6:
        return meno_program(s, a, action == 6);
    case 8:
        return meno_copy(s, a);
    case 11:
        return (a[1] == 0 || a[1] == 2) &&
               onenand_set_lock(s->chip, a[0], a[1] == 0);
    default:
        return false;
    }
}

static bool meno_inflate(const uint8_t *src, size_t size,
                         uint8_t *dst, size_t output_size)
{
    while (output_size) {
        size_t written;

        if (!bionz_lz77_block(&src, &size, dst, output_size, &written)) {
            return false;
        }
        dst += written;
        output_size -= written;
    }
    return true;
}

static bool meno_read_lz(MenoState *s, uint64_t addr)
{
    uint32_t args[7];
    g_autoptr(GByteArray) src = g_byte_array_new();
    g_autofree uint8_t *dst = NULL;
    /* The length field counts 4 KiB output pages. A stock LZPT block
     * uses 16 pages; WBI sections request varying multiples of a page. */
    if (!meno_words(addr, args, ARRAY_SIZE(args)) || args[0] > MAX_EXTENTS ||
        !args[5] || args[5] > MAX_LZ_BYTES / 4096 ||
        !meno_ram_range(args[6], (size_t)args[5] * 4096)) {
        return false;
    }
    for (unsigned i = 0; i < args[0]; i++) {
        uint32_t block, sector, count;
        if (!meno_words((uint64_t)args[1] + 4 * i, &block, 1) ||
            !meno_words((uint64_t)args[2] + 4 * i, &sector, 1) ||
            !meno_words((uint64_t)args[3] + 4 * i, &count, 1) ||
            sector >= SECTORS_PER_BLOCK) {
            return false;
        }
        uint64_t first = (uint64_t)block * SECTORS_PER_BLOCK + sector;
        uint64_t bytes = (uint64_t)count * SECTOR_BYTES;
        unsigned old_size = src->len;
        if (first + count > s->sectors || bytes > MAX_LZ_BYTES - old_size) {
            return false;
        }
        if (count) {
            g_byte_array_set_size(src, old_size + bytes);
            if (blk_pread(s->blk, first * SECTOR_BYTES, bytes,
                          src->data + old_size, 0) < 0) {
                return false;
            }
        }
    }
    if (args[4] >= src->len) {
        return false;
    }
    unsigned length = args[5] * 4096;
    dst = g_malloc(length);
    return meno_inflate(src->data + args[4], src->len - args[4], dst, length) &&
           meno_store(args[6], dst, length);
}

static void meno_update_irq(MenoState *s)
{
    qemu_set_irq(s->intr, !s->poll_mode && s->status);
}

static bool meno_dispatch(MenoState *s, uint32_t action, uint64_t args)
{
    switch (action) {
    case 1:
    case 2:
        return meno_read_data(s, args, action == 2);
    case 12:
        return meno_read_lz(s, args);
    default:
        return meno_flash_op(s, action, args);
    }
}

static void meno_command(MenoState *s)
{
    uint8_t *fw = memory_region_get_ram_ptr(&s->fwram);
    uint32_t mailbox = ldl_le_p(fw + 0x18d4);
    uint32_t count = ldl_le_p(fw + 0x18d0);
    uint32_t command = 0, action = 0;
    s->chip = nex6_nand_selected_chip(s->mux);
    s->blk = s->chip ? onenand_backend(s->chip) : NULL;
    int64_t length = s->blk ? blk_getlength(s->blk) : -1;
    s->sectors = length > 0 ? length / (SECTOR_BYTES + SPARE_BYTES) : 0;

    /* unidrv1 submits at most four commands per doorbell. The firmware
     * publishes the failing slot and a nonzero result on a command error. */
    for (unsigned i = 0; i < count; i++) {
        if (count <= 4 && s->sectors &&
            meno_words((uint64_t)mailbox + 4 * i, &command, 1) &&
            meno_words(command, &action, 1) &&
            meno_dispatch(s, action, (uint64_t)command + 0x14)) {
            continue;
        }
        uint32_t index = cpu_to_le32(i), error = cpu_to_le32(1);
        meno_store((uint32_t)ldl_le_p(fw + 0x18cc), &index, sizeof(index));
        meno_store((uint32_t)ldl_le_p(fw + 0x18c0), &error, sizeof(error));
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bionz_meno: rejected command %u at %#x, slot %u/%u\n",
                      action, command, i, count);
        break;
    }
    s->status = 1;
    meno_update_irq(s);
}

static uint64_t meno_read(void *opaque, hwaddr offset, unsigned size)
{
    MenoState *s = opaque;
    switch (offset) {
    case 0xf88: return s->status;
    case 0xf8c: return s->poll_mode;
    default: return 0;
    }
}

static void meno_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    MenoState *s = opaque;
    switch (offset) {
    case 0xf84:
        if (value & 1) {
            meno_command(s);
        }
        break;
    case 0xf88:
        s->status = value;
        meno_update_irq(s);
        break;
    case 0xf8c:
        s->poll_mode = value;
        meno_update_irq(s);
        break;
    }
}

static const MemoryRegionOps meno_ops = {
    .read = meno_read,
    .write = meno_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void meno_reset(DeviceState *dev)
{
    MenoState *s = BIONZ_MENO(dev);
    s->status = s->poll_mode = 0;
    meno_update_irq(s);
}

static void meno_realize(DeviceState *dev, Error **errp)
{
    MenoState *s = BIONZ_MENO(dev);
    if (!s->mux) {
        error_setg(errp, "MENO requires the board OneNAND bus");
        return;
    }
    memory_region_init(&s->container, OBJECT(dev), TYPE_BIONZ_MENO, 0x3000);
    memory_region_init_io(&s->mmio, OBJECT(dev), &meno_ops, s,
                          TYPE_BIONZ_MENO ".mmio", 0x1000);
    if (!memory_region_init_ram(&s->fwram, OBJECT(dev), TYPE_BIONZ_MENO ".fwram",
                                0x2000, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, 0, &s->mmio);
    memory_region_add_subregion(&s->container, 0x1000, &s->fwram);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->container);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->intr);
}

static const Property meno_props[] = {
    DEFINE_PROP_LINK("nand-mux", MenoState, mux, TYPE_NEX6_NAND_MUX, Nex6NandMux *),
};

static void meno_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = meno_realize;
    device_class_set_legacy_reset(dc, meno_reset);
    device_class_set_props(dc, meno_props);
}

static const TypeInfo meno_type = {
    .name = TYPE_BIONZ_MENO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MenoState),
    .class_init = meno_class_init,
};

static void meno_register_types(void)
{
    type_register_static(&meno_type);
}

type_init(meno_register_types)
