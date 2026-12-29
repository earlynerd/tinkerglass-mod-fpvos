/*
 * fpvos_region.h — SYSTEM > Where You Fly, as fpvOS has it (region/zones.hpp): a named time zone says the time the
 * clock shows and the country, whose rules say which channels are allowed.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef FPVOS_REGION_H
#define FPVOS_REGION_H

#include <stddef.h>

typedef struct { const char *code, *name; int itu_region; } fpvos_country; /* region 0: none */
typedef struct { const char *name, *city; int area, country; const char *posix; } fpvos_zone;
typedef struct { const char *name; int zone; } fpvos_alias;
typedef struct { const char *country; int lo_mhz, hi_mhz, cap_mw, indoor; const char *note; } fpvos_rule; /* cap 0: none known */

extern const char *const fpvos_tzdata, *const fpvos_areas[];
extern const int fpvos_area_count, fpvos_country_count, fpvos_zone_count, fpvos_alias_count, fpvos_rule_count;
extern const fpvos_country fpvos_countries[];
extern const fpvos_zone fpvos_zones[];
extern const fpvos_alias fpvos_aliases[];
extern const fpvos_rule fpvos_rules[];

/* A zone by name, old names included. -1: none. */
int fpvos_zone_find(const char *name);
/* The countries with a zone in an area, and a country's zones there: up to `cap`, returns how many */
int fpvos_countries_in(int area, int *out, int cap);
int fpvos_zones_in(int area, int country, int *out, int cap);
/* The zone a choice lands on, from `zone` (-1: none): a new area on its first country's first zone, a new country on
 * its first zone */
int fpvos_pick_area(int zone, int area);
int fpvos_pick_country(int zone, int country);

typedef enum { FPVOS_ALLOWED, FPVOS_INDOOR, FPVOS_LICENCE, FPVOS_NOT_ALLOWED, FPVOS_NO_RULES } fpvos_legal;
typedef struct { fpvos_legal state; int amateur, cap_mw, rule_lo, rule_hi; const char *note; } fpvos_verdict;
/* A channel centred on mhz, bw_mhz wide, in country c, judged by its whole width */
fpvos_verdict fpvos_judge(int c, int mhz, int bw_mhz, int licensed);
/* As the channel page writes it: "OK - 25 mW MAX", "LICENCE NEEDED", ... */
void fpvos_rule_label(const fpvos_verdict *v, char *out, size_t cap);

#endif /* FPVOS_REGION_H */
