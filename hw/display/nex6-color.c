/*
 * Sony NEX-6 live-view color matrix, firmware 1.00.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/display/nex6-color.h"

/* The shooting firmware publishes nine signed Q10 coefficients here. */
#define NEX6_MONITOR_MATRIX 0x83aa97fe

bool nex6_color_matrix(int16_t matrix[9], bool *monochrome)
{
    /* Four signed chroma offsets and four gains follow the matrix.
     * The stock B/W style zeros the gains and enables monochrome. */
    uint8_t raw[36];

    if (address_space_read(&address_space_memory, NEX6_MONITOR_MATRIX,
                           MEMTXATTRS_UNSPECIFIED, raw, sizeof(raw)) != MEMTX_OK) {
        return false;
    }
    for (unsigned i = 0; i < 9; i++) {
        matrix[i] = (int16_t)lduw_le_p(raw + i * 2);
        if (matrix[i] < -4096 || matrix[i] > 4095) {
            return false;
        }
    }
    *monochrome = lduw_le_p(raw + 34) == 1;
    return true;
}
