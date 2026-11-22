/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HW_MISC_NEX6_LDEC_H
#define HW_MISC_NEX6_LDEC_H

#include "hw/core/sysbus.h"

#define TYPE_NEX6_LDEC "nex6-ldec"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6Ldec, NEX6_LDEC)

bool nex6_ldec_dma(Nex6Ldec *s, uint32_t src, size_t size, bool last);
bool bionz_lz77_block(const uint8_t **src, size_t *size, uint8_t *dst,
                      size_t capacity, size_t *written);

#endif
