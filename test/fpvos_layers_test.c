/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Composing only what changed gives the same screen as composing all of it, and the HUD with its panels apart is the
 * HUD as drawn in one. Run from the repository's root (the fonts in assets/). */
#include <stdio.h>
#include <stdlib.h>

#include "../include/fpvos_hud.h"

#define CHECK(x) do { if (!(x)) { printf("%s:%d: %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

#define PIXELS ((size_t)FPVOS_INK_W * FPVOS_INK_H)

static uint32_t *screen(void) { return calloc(PIXELS, 4u); }

static int same(const uint32_t *a, const uint32_t *b) { return !memcmp(a, b, PIXELS * 4u); }

/* every channel within 3 of the other's: a layer put over another rounds as its own blend does, not exactly as drawn */
static int near(const uint32_t *a, const uint32_t *b) {
    for (size_t i = 0; i < PIXELS; i++)
        for (int sh = 0; sh < 32; sh += 8) {
            const int d = (int)(a[i] >> sh & 255u) - (int)(b[i] >> sh & 255u);
            if ((d > 3 || d < -3) && (a[i] >> 24 || b[i] >> 24)) return 0;
        }
    return 1;
}

static void words(uint32_t *fixed, fpvos_ink *ink, unsigned seed) {
    fpvos_ink_clear(fixed, ink);
    srand(seed);
    for (int r = 0; r < 40; r++) {
        const int x = rand() % 1900, y = rand() % 1060, w = 1 + rand() % 20, h = 1 + rand() % 20;
        for (int j = y; j < y + h; j++)
            for (int i = x; i < x + w; i++) fixed[j * FPVOS_INK_W + i] = (uint32_t)rand() | 0x40000000u;
    }
    fpvos_ink_scan(ink, fixed);
}

int main(void) {
    static fpvos_ink ink, dirty, full;
    static fpvos_composed part, whole;
    static fpvos_panels panels;
    uint32_t *fixed = screen(), *pan = calloc((size_t)FPVOS_PAN_STRIDE * FPVOS_INK_H, 4u), *a = screen(), *b = screen(), *shown = screen();
    CHECK(fixed && pan && a && b && shown);

    CHECK(fpvos_over(0u, 0x80112233u) == 0x80112233u && fpvos_over(0xff010203u, 0x80112233u) == 0xff010203u);
    CHECK(fpvos_over(0x80ffffffu, 0u) == 0x80ffffffu);
    CHECK(fpvos_over(0x80ffffffu, 0xff000000u) == 0xff808080u);

    /* the ink holds everything that is there, and clearing it leaves nothing */
    words(fixed, &ink, 1);
    memcpy(a, fixed, PIXELS * 4u);
    fpvos_ink_clear(a, &ink);
    CHECK(same(a, b));
    fpvos_ink_copy(a, fixed, &ink);
    CHECK(same(a, fixed));
    memset(a, 0, PIXELS * 4u);

    panels.px = pan, panels.y0 = FPVOS_INK_H / 6;
    for (int side = 0; side < 2; side++) {
        panels.on[side] = 1, panels.dy[side] = side ? 20 : -7;
        for (int r = 100; r < FPVOS_INK_H - panels.y0; r++) {
            const int from = side ? 1300 : 0, to = side ? 1920 : 600;
            panels.from[side][r] = (int16_t)from, panels.to[side][r] = (int16_t)to;
            for (int x = from; x < to; x++) pan[r * FPVOS_INK_W + x] = 0x60000000u | (uint32_t)(r << 8 | (x & 255));
        }
    }

    /* moving and drawing anew, against composing the whole screen from nothing each time; `shown` is a buffer of the
     * screen layer that is only given what was written */
    static const int at[][3] = { { 0, 0, 1 }, { 25, -49, 0 }, { -147, 147, 0 }, { -147, 147, 1 }, { 3, 2, 0 }, { 0, 0, 1 },
                                 { 700, 900, 0 } };
    for (unsigned step = 0; step < sizeof at / sizeof at[0]; step++) {
        const int ox = at[step][0], oy = at[step][1], anew = at[step][2];
        if (anew) words(fixed, &ink, 2 + step);
        fpvos_compose(&part, a, &panels, fixed, &ink, ox, oy, anew, &dirty);
        fpvos_ink_copy(shown, a, &dirty);
        fpvos_ink_reset(&whole.ink);
        memset(b, 0, PIXELS * 4u);
        fpvos_compose(&whole, b, &panels, fixed, &ink, ox, oy, 1, &full);
        CHECK(same(a, b));
        CHECK(same(shown, b));
    }

    /* the HUD: panels apart and put under the rest is the HUD drawn in one */
    fpvos_hud *h = fpvos_hud_open("assets");
    CHECK(h);
    fpvos_hud_data d = fpvos_hud_none();
    d.link_pct = 92, d.armed = 1, d.pack_mv = 15400, d.cells = 4, d.kbps = 7000, d.link_kbps = 11000, d.latency_ms = 30;
    d.fps = 60, d.pic_h = 720;
    uint64_t now = 10000000u;
    for (int i = 0; i < 60; i++) (void)fpvos_hud_draw(h, a, &d, 0, now += 33000u);
    for (int style = 0; style <= 2; style++) {
        d.style = (uint8_t)style;
        for (int i = 0; i < 60; i++) (void)fpvos_hud_draw(h, a, &d, 0, now += 33000u);
        fpvos_hud_layered(h, 2);
        memset(fixed, 0, PIXELS * 4u);
        (void)fpvos_hud_draw(h, fixed, &d, 0, now);
        fpvos_hud_panels(h, pan, &panels);
        fpvos_hud_layered(h, 0);
        (void)fpvos_hud_draw(h, a, &d, 0, now);
        CHECK(panels.on[0] && panels.on[1]);
        fpvos_ink_scan(&ink, fixed);
        fpvos_ink_reset(&whole.ink);
        memset(b, 0, PIXELS * 4u);
        fpvos_compose(&whole, b, &panels, fixed, &ink, 0, 0, 1, &full);
        CHECK(near(a, b));
        /* past the screen's edges the panels go on, so that none opens a gap when it is moved in from one */
        for (int side = 0; side < 2; side++) {
            const int x = side ? FPVOS_INK_W - 1 : 0, far = side ? x + 300 : x - 300;
            int rest = 0, past = 0, moved = 0;
            for (int r = 0; r < panels.rows; r++) {
                const uint32_t *row = pan + r * FPVOS_PAN_STRIDE + panels.mx;
                rest += x >= panels.from[side][r] && x < panels.to[side][r] && row[x] >> 24 != 0u;
                past += far >= panels.from[side][r] && far < panels.to[side][r] && row[far] >> 24 != 0u;
            }
            CHECK(rest > 100 && past * 10 > rest * 7);
            memset(a, 0, PIXELS * 4u);
            fpvos_panels_put(a, NULL, &panels, side ? -170 : 170, -40);
            for (int y = 0; y < FPVOS_INK_H; y++) moved += a[y * FPVOS_INK_W + x] >> 24 != 0u;
            CHECK(moved * 10 > rest * 7);
        }
    }
    /* with the HUD off there are no panels */
    d.style = 0, d.menu_only = 1;
    fpvos_hud_layered(h, 1);
    for (int i = 0; i < 60; i++) {
        memset(fixed, 0, PIXELS * 4u);
        (void)fpvos_hud_draw(h, fixed, &d, 0, now += 33000u);
    }
    fpvos_hud_panels(h, pan, &panels);
    CHECK(!panels.on[0] && !panels.on[1]);
    fpvos_hud_close(h);
    free(fixed), free(pan), free(a), free(b), free(shown);
    puts("fpvos_layers_test: ok");
    return 0;
}
