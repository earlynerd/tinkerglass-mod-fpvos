/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "fpvos_region.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static const char *label(const char *zone, int mhz, int licensed) {
    static char t[24];
    const int z = fpvos_zone_find(zone);
    assert(z >= 0);
    const fpvos_verdict v = fpvos_judge(fpvos_zones[z].country, mhz, 20, licensed);
    fpvos_rule_label(&v, t, sizeof t);
    return t;
}

int main(void) {
    assert(fpvos_zone_count == 418 && fpvos_country_count == 247 && fpvos_area_count == 10);
    const int india = fpvos_zone_find("Asia/Kolkata");
    assert(india >= 0 && fpvos_zone_find("Asia/Calcutta") == india && fpvos_zone_find("Mars/Olympus") == -1);

    /* an area lands on its first country, a country on its first zone */
    int area = fpvos_zones[india].area, c[128], z[64];
    assert(fpvos_pick_area(-1, -1) == -1 && fpvos_pick_area(india, area) == india);
    const int z0 = fpvos_pick_area(-1, area);
    assert(z0 >= 0 && fpvos_zones[z0].area == area);
    assert(fpvos_pick_country(z0, fpvos_zones[india].country) == india);
    for (int a = 0; a < fpvos_area_count; a++) { /* every list fits the menu */
        const int n = fpvos_countries_in(a, c, 128);
        assert(n > 0 && n <= 71);
        for (int i = 0; i < n; i++) assert(fpvos_zones_in(a, c[i], z, 64) <= 40);
    }

    assert(!strcmp(label("Europe/London", 5805, 0), "OK - 25 mW MAX"));
    assert(!strcmp(label("America/New_York", 5805, 0), "OK - 1 W MAX"));
    assert(!strcmp(label("America/New_York", 5875, 0), "LICENCE NEEDED"));
    assert(!strcmp(label("America/New_York", 5875, 1), "OK - AMATEUR"));
    assert(!strcmp(label("Europe/London", 5900, 1), "NOT ALLOWED"));
    assert(!strcmp(label("Antarctica/Troll", 5805, 1), "RULES UNKNOWN"));
    puts("ok");
    return 0;
}
