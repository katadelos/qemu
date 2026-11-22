/* Sony NEX-6 shared dual-chip OneNAND bus. SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_NEX6_NAND_H
#define HW_NEX6_NAND_H

#include "hw/core/sysbus.h"
#include "system/block-backend.h"

#define TYPE_NEX6_NAND_MUX "nex6-nand-mux"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6NandMux, NEX6_NAND_MUX)

BlockBackend *onenand_backend(DeviceState *flash);
DeviceState *nex6_nand_selected_chip(Nex6NandMux *mux);
uint8_t *onenand_dataram(DeviceState *chip, bool spare);
bool onenand_program_sectors(DeviceState *chip, unsigned block, unsigned sector,
                             unsigned count, const uint8_t *data, bool spare,
                             bool auto_unlock);
bool onenand_erase_block(DeviceState *chip, unsigned block, bool auto_unlock);
bool onenand_set_lock(DeviceState *chip, unsigned block, bool lock);

#endif
