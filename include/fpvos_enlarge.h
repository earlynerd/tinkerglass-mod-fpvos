/*
 * fpvos_enlarge.h — a picture of 720 or 864 rows to 1080, by the goggles' 2D engine (/dev/dji_c2d): 2.4 ms a picture from 1280x720.
 * Those with 1044 and 1056 rows are nearly there: they are shown as they are, without the delay. It also puts a picture that comes in strips together.
 *
 * The engine is reached through DJI's libduml_hal.so. Its parameter block is as c2d_ut, DJI's own test tool, fills it for
 * the same job (firmware 01.00.1600; the layout was first described in dji-goggles-3-dangy-ofdm view/c2d.h).
 * The CPU is no substitute: decoded pictures are in memory it does not cache, a NEON scaler needed 36 ms.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_ENLARGE_H
#define FPVOS_ENLARGE_H

#include <stdint.h>

#define FPVOS_ENLARGE_TO_H 1080
#define FPVOS_ENLARGE_TO_W 1920

/* How wide a picture of this size is at 1080 rows, 16:9 or 4:3; 0: it is not to be enlarged */
static inline int fpvos_enlarge_width(int w, int h) {
    if (h != 720 && h != 864) return 0;
    return w * 9 == h * 16 ? FPVOS_ENLARGE_TO_W : w * 3 == h * 4 ? FPVOS_ENLARGE_TO_H * 4 / 3 : 0;
}

typedef struct {
    int    (*draw)(void *, void *);
    void    *inst;
    uint32_t width;       /* what they become, by 1080 */
    uint32_t n;           /* pictures */
    uint64_t us_sum;
    uint32_t us_worst;
} fpvos_enlarge;

/* `hal`: libduml_hal.so, initialized; `width`: by fpvos_enlarge_width(), 0 if it is only for strips. Returns -1 if there is no engine. One thread only from here on. */
int fpvos_enlarge_open(fpvos_enlarge *e, void *hal, int width);
/* `to`, `from`: DJI's duss_frame_buffer. Waits until it is done; not 0: an error of the engine. */
int fpvos_enlarge_picture(fpvos_enlarge *e, void *to, void *from);
/* The same, scaled to an explicit w x h output window (for Picture Size or the Stats preview box). */
int fpvos_enlarge_picture_to(fpvos_enlarge *e, void *to, void *from, int w, int h);
/* Rows from_y on of `from`, as they are, to rows to_y on of `to`: `rows` of them, w wide, all even. The same thread and errors */
int fpvos_enlarge_rows(fpvos_enlarge *e, void *to, void *from, int w, int from_y, int rows, int to_y);

#endif /* FPVOS_ENLARGE_H */
