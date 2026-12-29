/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>

#include "../include/fpvos_layout.h"

#define CHECK(x) do { if (!(x)) { printf("%s:%d: %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

int main(void) {
    const fpvos_layout d = fpvos_layout_default(), none = fpvos_layout_parse("");
    CHECK(!memcmp(&d, &none, sizeof d));
    for (int side = 0; side < 2; side++)
        for (int s = 0; s < FPVOS_SLOTS; s++)
            CHECK(d.at[side][s] == FPVOS_FIELD_NONE || fpvos_field_kind(d.at[side][s]) == fpvos_slot_kind(s));
    fpvos_layout l = fpvos_layout_parse("canopy_left_big: speed\r\ncanopy_right_row1: none\ncanopy_left_bar2:  video \n");
    CHECK(l.at[0][FPVOS_SLOT_BIG] == FPVOS_FIELD_SPEED);
    CHECK(l.at[1][FPVOS_SLOT_ROW1] == FPVOS_FIELD_NONE);
    CHECK(l.at[0][FPVOS_SLOT_BAR2] == FPVOS_FIELD_VIDEO);
    /* a track in a figure's spot, a field not offered, a wrong key: the default stays */
    l = fpvos_layout_parse("canopy_left_big: cell\ncanopy_right_small2: snr\ncanopy_middle_big: speed\n"
                           "canopy_left_small: warp_drive\ncanopy_left_big\n");
    CHECK(!memcmp(&d, &l, sizeof d));
    puts("fpvos_layout_test: ok");
    return 0;
}
