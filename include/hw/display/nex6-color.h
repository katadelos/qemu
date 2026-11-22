/* Sony NEX-6 live-view color matrix. SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_DISPLAY_NEX6_COLOR_H
#define HW_DISPLAY_NEX6_COLOR_H

bool nex6_color_matrix(int16_t matrix[9], bool *monochrome);

static inline int nex6_color_channel(const int16_t *row, int r, int g, int b)
{
    int sum = row[0] * r + row[1] * g + row[2] * b;
    return (CLAMP(sum, 0, 255 * 1024) + 512) / 1024;
}

static inline void nex6_color_apply(const int16_t matrix[9], int *red,
                                    int *green, int *blue)
{
    int r = *red, g = *green, b = *blue;
    *red = nex6_color_channel(matrix, r, g, b);
    *green = nex6_color_channel(matrix + 3, r, g, b);
    *blue = nex6_color_channel(matrix + 6, r, g, b);
}

#endif
