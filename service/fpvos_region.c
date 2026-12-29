/*
 * fpvos_region.c — fpvOS's region/zones.cpp and region/rule_label.hpp in C. See fpvos_region.h.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "fpvos_region.h"

#include <stdio.h>
#include <string.h>

int fpvos_zone_find(const char *name) {
    if (!name || !*name) return -1;
    for (int i = 0; i < fpvos_zone_count; i++)
        if (!strcmp(name, fpvos_zones[i].name)) return i;
    for (int i = 0; i < fpvos_alias_count; i++)
        if (!strcmp(name, fpvos_aliases[i].name)) return fpvos_aliases[i].zone;
    return -1;
}

int fpvos_countries_in(int area, int *out, int cap) {
    int n = 0;
    for (int i = 0; i < fpvos_zone_count && n < cap; i++)
        if (fpvos_zones[i].area == area && (!n || out[n - 1] != fpvos_zones[i].country)) out[n++] = fpvos_zones[i].country;
    return n;
}

int fpvos_zones_in(int area, int country, int *out, int cap) {
    int n = 0;
    for (int i = 0; i < fpvos_zone_count && n < cap; i++)
        if (fpvos_zones[i].area == area && fpvos_zones[i].country == country) out[n++] = i;
    return n;
}

int fpvos_pick_area(int zone, int area) {
    int c, z;
    if (area < 0) return -1;
    if (zone >= 0 && fpvos_zones[zone].area == area) return zone;
    return fpvos_countries_in(area, &c, 1) && fpvos_zones_in(area, c, &z, 1) ? z : zone;
}

int fpvos_pick_country(int zone, int country) {
    int z;
    if (zone < 0 || fpvos_zones[zone].country == country) return zone;
    return fpvos_zones_in(fpvos_zones[zone].area, country, &z, 1) ? z : zone;
}

/* The 5 cm amateur band per ITU region (Radio Regulations, Article 5) */
static const int AMATEUR_LO[4] = { 0, 5650, 5650, 5650 }, AMATEUR_HI[4] = { 0, 5850, 5925, 5850 };
static const char *const AMATEUR_NOTE[4] = {
    "",
    "Amateur band, ITU Region 1 (Radio Regulations art. 5): with an amateur licence; national rules may narrow it",
    "Amateur band, ITU Region 2 (Radio Regulations art. 5): with an amateur licence; national rules may narrow it",
    "Amateur band, ITU Region 3 (Radio Regulations art. 5): with an amateur licence; national rules may narrow it",
};

typedef struct { int lo2, hi2, cap_mw, indoor; const char *note; } range_t; /* in half-MHz */

/* The country's licence-exempt lines, and with `amateur` its region's amateur band */
static int ranges_of(int c, int amateur, range_t *out, int cap) {
    int n = 0;
    for (int i = 0; i < fpvos_rule_count && n < cap; i++) {
        const fpvos_rule *r = &fpvos_rules[i];
        if (!strcmp(r->country, fpvos_countries[c].code))
            out[n++] = (range_t){ r->lo_mhz * 2, r->hi_mhz * 2, r->cap_mw, r->indoor, r->note };
    }
    const int reg = fpvos_countries[c].itu_region;
    if (amateur && reg >= 1 && reg <= 3 && n < cap) out[n++] = (range_t){ AMATEUR_LO[reg] * 2, AMATEUR_HI[reg] * 2, 0, 0, AMATEUR_NOTE[reg] };
    return n;
}

/* Whether r[0..n) cover [lo, hi] without a gap; their lowest known cap */
static int covers(const range_t *r, int n, int lo, int hi, int *cap) {
    int x = lo;
    *cap = 0;
    for (;;) {
        const range_t *next = NULL;
        for (int i = 0; i < n; i++)
            if (r[i].lo2 <= x && r[i].hi2 > x && (!next || r[i].hi2 > next->hi2)) next = &r[i];
        if (!next) return 0;
        if (next->cap_mw > 0 && (!*cap || next->cap_mw < *cap)) *cap = next->cap_mw;
        x = next->hi2;
        if (x >= hi) return 1;
    }
}

/* The range holding the centre, for the note; else the first one touched */
static const range_t *deciding(const range_t *r, int n, int lo, int hi) {
    const int mid = (lo + hi) / 2;
    const range_t *touched = NULL;
    for (int i = 0; i < n; i++) {
        if (r[i].hi2 <= lo || r[i].lo2 >= hi) continue;
        if (r[i].lo2 <= mid && r[i].hi2 > mid) return &r[i];
        if (!touched) touched = &r[i];
    }
    return touched;
}

fpvos_verdict fpvos_judge(int c, int mhz, int bw_mhz, int licensed) {
    fpvos_verdict v = { FPVOS_NO_RULES, 0, 0, 0, 0, "" };
    range_t r[32];
    if (c < 0 || c >= fpvos_country_count || (fpvos_countries[c].itu_region <= 0 && !ranges_of(c, 0, r, 32))) return v;
    if (bw_mhz < 1) bw_mhz = 1;
    const int lo = mhz * 2 - bw_mhz, hi = mhz * 2 + bw_mhz;
    int cap = 0;
    const int ne = ranges_of(c, 0, r, 32); /* licence-exempt first */
    if (ne > 0 && covers(r, ne, lo, hi, &cap)) {
        v.state = FPVOS_ALLOWED;
        v.cap_mw = cap;
        const range_t *d = deciding(r, ne, lo, hi);
        for (int i = 0; i < ne; i++)
            if (r[i].indoor && r[i].hi2 > lo && r[i].lo2 < hi) { v.state = FPVOS_INDOOR, d = &r[i]; break; }
        if (d) v.note = d->note, v.rule_lo = d->lo2 / 2, v.rule_hi = d->hi2 / 2;
        return v;
    }
    const int na = ranges_of(c, 1, r, 32); /* then with the amateur band: the licence decides */
    if (na > ne && covers(r, na, lo, hi, &cap)) {
        const range_t *am = &r[na - 1];
        v.state = licensed ? FPVOS_ALLOWED : FPVOS_LICENCE;
        v.amateur = 1;
        v.note = am->note, v.rule_lo = am->lo2 / 2, v.rule_hi = am->hi2 / 2;
        return v;
    }
    v.state = FPVOS_NOT_ALLOWED;
    return v;
}

void fpvos_rule_label(const fpvos_verdict *v, char *out, size_t cap) {
    static const char *const no[] = { [FPVOS_INDOOR] = "INDOOR ONLY", [FPVOS_LICENCE] = "LICENCE NEEDED",
                                      [FPVOS_NOT_ALLOWED] = "NOT ALLOWED", [FPVOS_NO_RULES] = "RULES UNKNOWN" };
    if (v->state != FPVOS_ALLOWED) snprintf(out, cap, "%s", no[v->state]);
    else if (v->amateur) snprintf(out, cap, "OK - AMATEUR");
    else if (v->cap_mw >= 1000 && v->cap_mw % 1000 == 0) snprintf(out, cap, "OK - %d W MAX", v->cap_mw / 1000);
    else if (v->cap_mw > 0) snprintf(out, cap, "OK - %d mW MAX", v->cap_mw);
    else snprintf(out, cap, "OK");
}
