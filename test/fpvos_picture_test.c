/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "fpvos_picture.h"

#include <assert.h>
#include <stdio.h>

int main(void) {
    int w, h;
    fpvos_picture_dims(1920, 1080, 100, &w, &h);
    assert(w == 1920 && h == 1080);
    fpvos_picture_dims(1920, 1080, 80, &w, &h);
    assert(w == 1536 && h == 864);
    fpvos_picture_dims(1920, 1080, 65, &w, &h);
    assert(w % 16 == 0 && h % 2 == 0 && w <= 1248 && h <= 702);
    fpvos_picture_dims(1920, 1080, 10, &w, &h);
    assert(w == 1152 && h == 648); /* no less than 60 % */

    static uint32_t src[64 * 40], dst[64 * 40];
    for (int i = 0; i < 64 * 40; i++) src[i] = 0xff336699u;
    fpvos_picture_shrink(dst, src, 64, 40, 75); /* 48 x 30, at 8,4 */
    assert(dst[0] == 0 && dst[3 * 64 + 8] == 0 && dst[4 * 64 + 7] == 0);
    assert(dst[4 * 64 + 8] == 0xff336699u && dst[33 * 64 + 55] == 0xff336699u);
    assert(dst[34 * 64 + 8] == 0 && dst[4 * 64 + 56] == 0);

    /* a line between see-through pixels keeps its colour, only fainter */
    for (int i = 0; i < 64 * 40; i++) src[i] = i % 64 == 21 ? 0xffff0000u : 0u;
    fpvos_picture_shrink(dst, src, 64, 40, 75);
    int lit = 0;
    for (int x = 0; x < 64; x++) {
        const uint32_t p = dst[10 * 64 + x];
        if (!(p >> 24)) continue;
        lit++;
        assert((p & 0xffffffu) == 0xff0000u);
    }
    assert(lit >= 1);
    puts("ok");
    return 0;
}
