/* Sony NEX-6 live imager input. SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_TIMER_NEX6_SYNC_H
#define HW_TIMER_NEX6_SYNC_H

#include "qom/object.h"

#define TYPE_NEX6_SYNC "nex6-imaging-sync"
OBJECT_DECLARE_SIMPLE_TYPE(Nex6Sync, NEX6_SYNC)

enum {
    NEX6_CAMERA_WIDTH = 640,
    NEX6_CAMERA_HEIGHT = 480,
    NEX6_CAMERA_STRIDE = 2 * NEX6_CAMERA_WIDTH,
    NEX6_CAMERA_BYTES = NEX6_CAMERA_STRIDE * NEX6_CAMERA_HEIGHT,
};

/* Complete YUYV422 image latched on the last imaging VD. */
const uint8_t *nex6_camera_frame(Nex6Sync *s, uint64_t *sequence);

/* Virtual-clock timestamp in ns of the edge delivered on the SYSV line. */
int64_t nex6_sync_sysv_time(Nex6Sync *s);

#endif
