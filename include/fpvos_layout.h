/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_LAYOUT_INCLUDED
#define FPVOS_LAYOUT_INCLUDED

/* What each spot of the HUD's two panels shows: fpvOS's canopy slots and its settings file (kestrel-gnd
 * ui/canopy_slots.cpp, GPL-3.0). Seven spots a side, one line each, "canopy_<left|right>_<spot>: <field>". A spot
 * takes a field of its own kind only, or "none"; anything else leaves the spot as it was. Fields this receiver has no
 * reading for (snr, rssi, battery_percent, satellites, battery) are not offered. */

#include <stdint.h>
#include <string.h>

enum { FPVOS_SLOT_BIG, FPVOS_SLOT_SMALL, FPVOS_SLOT_SMALL2, FPVOS_SLOT_BAR1, FPVOS_SLOT_BAR2, FPVOS_SLOT_ROW1,
       FPVOS_SLOT_ROW2, FPVOS_SLOTS };

/* figures, then tracks, then rows */
enum { FPVOS_FIELD_NONE, FPVOS_FIELD_VOLTAGE, FPVOS_FIELD_CURRENT, FPVOS_FIELD_SPEED, FPVOS_FIELD_DISTANCE,
       FPVOS_FIELD_ALTITUDE, FPVOS_FIELD_LINK_QUALITY, FPVOS_FIELD_FLIGHT_TIMER, FPVOS_FIELD_CELL, FPVOS_FIELD_SAG,
       FPVOS_FIELD_RC, FPVOS_FIELD_VIDEO, FPVOS_FIELD_FLIGHT, FPVOS_FIELD_RECEIVER, FPVOS_FIELD_AIR_UNIT,
       FPVOS_FIELD_VIDEO_LINK, FPVOS_FIELDS };

typedef struct {
    uint8_t at[2][FPVOS_SLOTS]; /* [side][spot], side 0 the left panel */
} fpvos_layout;

static inline fpvos_layout fpvos_layout_default(void) {
    return (fpvos_layout){ .at = {
        { FPVOS_FIELD_VOLTAGE, FPVOS_FIELD_CURRENT, FPVOS_FIELD_NONE, FPVOS_FIELD_CELL, FPVOS_FIELD_SAG,
          FPVOS_FIELD_FLIGHT, FPVOS_FIELD_RECEIVER },
        { FPVOS_FIELD_SPEED, FPVOS_FIELD_DISTANCE, FPVOS_FIELD_NONE, FPVOS_FIELD_RC, FPVOS_FIELD_VIDEO,
          FPVOS_FIELD_AIR_UNIT, FPVOS_FIELD_VIDEO_LINK },
    } };
}

/* 0: a figure, 1: a track, 2: a row */
static inline int fpvos_slot_kind(int slot) { return slot <= FPVOS_SLOT_SMALL2 ? 0 : slot <= FPVOS_SLOT_BAR2 ? 1 : 2; }
static inline int fpvos_field_kind(int field) { return field < FPVOS_FIELD_CELL ? 0 : field < FPVOS_FIELD_FLIGHT ? 1 : 2; }

/* one line of the file, without its end; returns 1 if it set a spot */
static inline int fpvos_layout_line(fpvos_layout *l, const char *s, size_t len) {
    static const char *const sides[2] = { "canopy_left_", "canopy_right_" };
    static const char *const spots[FPVOS_SLOTS] = { "big", "small", "small2", "bar1", "bar2", "row1", "row2" };
    static const char *const ids[FPVOS_FIELDS] = { "none", "voltage", "current", "speed", "distance", "altitude",
        "link_quality", "flight_timer", "cell", "sag", "rc", "video", "flight", "receiver", "air_unit", "video_link" };
    const char *colon = memchr(s, ':', len);
    if (!colon) return 0;
    const char *value = colon + 1, *end = s + len;
    while (value < end && (*value == ' ' || *value == '\t')) value++;
    while (end > value && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r')) end--;
    const size_t key = (size_t)(colon - s), n = (size_t)(end - value);
    for (int side = 0; side < 2; side++) {
        const size_t pre = strlen(sides[side]);
        if (key <= pre || memcmp(s, sides[side], pre)) continue;
        for (int slot = 0; slot < FPVOS_SLOTS; slot++) {
            if (key - pre != strlen(spots[slot]) || memcmp(s + pre, spots[slot], key - pre)) continue;
            for (int f = 0; f < FPVOS_FIELDS; f++)
                if (n == strlen(ids[f]) && !memcmp(value, ids[f], n) &&
                    (f == FPVOS_FIELD_NONE || fpvos_field_kind(f) == fpvos_slot_kind(slot))) {
                    l->at[side][slot] = (uint8_t)f;
                    return 1;
                }
        }
    }
    return 0;
}

/* the whole file over the default */
static inline fpvos_layout fpvos_layout_parse(const char *text) {
    fpvos_layout l = fpvos_layout_default();
    while (*text) {
        const size_t len = strcspn(text, "\n");
        fpvos_layout_line(&l, text, len);
        text += len + (text[len] == '\n');
    }
    return l;
}

#endif /* FPVOS_LAYOUT_INCLUDED */
