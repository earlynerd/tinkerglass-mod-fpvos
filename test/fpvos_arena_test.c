/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <string.h>

#include "../include/fpvos_arena.h"

#define CHECK(x) do { if (!(x)) { printf("%s:%d: %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

int main(void) {
    fpvos_arena_panel p;
    fpvos_arena_input in = { .mcs = -99, .data = 0x00e6ff, .live = 0xb3ff00 };
    fpvos_arena_left(&in, &p);
    CHECK(p.rows == 2 && !strcmp(p.row[0].text, "LATENCY (gnd): --") && !strcmp(p.row[1].text, "- | 0 FPS | 0.0 Mbps"));
    fpvos_arena_right(&in, &p);
    CHECK(p.rows == 2 && !strcmp(p.row[0].lead, "IDLE | ") && !strcmp(p.row[0].text, "LINK 0%") && !strcmp(p.row[1].text, "RX MCS-"));
    in = (fpvos_arena_input){ .video_active = 1, .width = 1280, .height = 720, .fps = 60, .mbps = 7.8f, .latency_ms = 26.0f,
                              .connected = 1, .mcs = 8, .rx_mbps = 11.2f, .freq_mhz = 5839, .width_mhz = 20, .power = "25mW" };
    fpvos_arena_left(&in, &p);
    CHECK(!strcmp(p.row[0].text, "LATENCY (gnd): 26.0ms") && !strcmp(p.row[1].text, "1280x720 | 60 FPS | 7.8 Mbps"));
    fpvos_arena_right(&in, &p);
    CHECK(p.rows == 2 && !strcmp(p.row[0].text, "LINK  25mW") && !strcmp(p.row[1].text, "RX MCS8  11.20 Mbps"));
    in.full = 1;
    fpvos_arena_right(&in, &p);
    CHECK(p.rows == 4 && !strcmp(p.row[1].text, "PWR: 25mW") && !strcmp(p.row[3].text, "5839 MHz  BW: 20 MHz"));
    CHECK(fpvos_arena_rung(-99) < 0 && fpvos_arena_rung(-1) == 0 && fpvos_arena_rung(4) == 2 && fpvos_arena_rung(10) == 6);
    const float v[2] = { 0.8f, 0.6f };
    int lit[2];
    fpvos_arena_segments(v, 2, 34, lit);
    CHECK(lit[0] + lit[1] <= 34 && lit[0] > lit[1]);
    puts("fpvos_arena_test: ok");
    return 0;
}
