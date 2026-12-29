/*
 * fpvos_thermal_test.c — Host unit tests for Sparrow2 SARADC PA NTC & TSEN conversion
 * and fail-closed integration with fpvos_tx_temps_eval() (include/fpvos_thermal.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdint.h>

#include "fpvos_thermal.h"
#include "fpvos_tx_pwr.h"

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

int main(void)
{
    /* 1. 10-bit SARADC mV scaling (0..1023 -> 0..1800 mV) */
    CHECK(fpvos_saradc_raw_to_mv(0u) == 0u);
    CHECK(fpvos_saradc_raw_to_mv(512u) == 900u);
    CHECK(fpvos_saradc_raw_to_mv(1023u) == 1798u);
    CHECK(fpvos_saradc_raw_to_mv(0xfc00u | 512u) == 900u); /* upper garbage bits masked */

    /* 2. PA NTC ratiometric curve: monotonic across operating span, accurate at key points */
    int16_t prev = -100;
    for (uint16_t raw = 1005u; raw >= 221u; raw = (uint16_t)(raw - 5u)) {
        int16_t c = fpvos_ntc_raw_to_c(raw);
        CHECK(c >= -30 && c <= 120);
        CHECK(c >= prev);
        prev = c;
    }
    CHECK(fpvos_ntc_raw_to_c(949u) == 0);
    CHECK(fpvos_ntc_raw_to_c(840u) == 25);
    CHECK(fpvos_ntc_raw_to_c(669u) == 50);
    CHECK(fpvos_ntc_raw_to_c(441u) == 80);
    CHECK(fpvos_ntc_raw_to_c(406u) == 85);
    CHECK(fpvos_ntc_raw_to_c(342u) == 95);
    CHECK(fpvos_ntc_raw_to_c(314u) == 100);

    /* Open-circuit / short-circuit NTC faults must return fault sentinel */
    CHECK(fpvos_ntc_raw_to_c(0u) == FPVOS_THERM_FAULT_PA_C);
    CHECK(fpvos_ntc_raw_to_c(100u) == FPVOS_THERM_FAULT_PA_C);
    CHECK(fpvos_ntc_raw_to_c(1020u) == FPVOS_THERM_FAULT_PA_C);
    CHECK(fpvos_ntc_raw_to_c(1023u) == FPVOS_THERM_FAULT_PA_C);

    /* 3. Internal TSEN 5-channel average: T = (650 - raw10) / 3.376 in 0.1 deg C */
    const uint16_t tsen_50c[5] = { 481u, 481u, 481u, 481u, 481u }; /* (650-481)/3.376 = 50.06 C */
    int16_t d50 = fpvos_tsen_avg_d10(tsen_50c);
    CHECK(d50 >= 499 && d50 <= 502);

    const uint16_t tsen_95c[5] = { 329u, 329u, 329u, 329u, 329u }; /* (650-329)/3.376 = 95.08 C */
    int16_t d95 = fpvos_tsen_avg_d10(tsen_95c);
    CHECK(d95 >= 949 && d95 <= 952);

    /* Rail-fault TSEN channels (0 or 0x3ff) fail closed */
    const uint16_t tsen_bad0[5] = { 481u, 481u, 0u, 481u, 481u };
    const uint16_t tsen_bad1[5] = { 481u, 0x3ffu, 481u, 481u, 481u };
    CHECK(fpvos_tsen_avg_d10(tsen_bad0) == FPVOS_THERM_FAULT_DIE_D10);
    CHECK(fpvos_tsen_avg_d10(tsen_bad1) == FPVOS_THERM_FAULT_DIE_D10);

    /* 4. Integration with fpvos_tx_temps_eval(): normal, throttle, cutoff, fault */
    struct fpvos_tx_temps t;
    fpvos_tx_temps_eval(fpvos_ntc_raw_to_c(669u), fpvos_ntc_raw_to_c(669u), d50, &t);
    CHECK(t.valid == 1u && t.throttle == 0u && t.cutoff == 0u);

    fpvos_tx_temps_eval(fpvos_ntc_raw_to_c(441u), fpvos_ntc_raw_to_c(669u), d50, &t);
    CHECK(t.valid == 1u && t.throttle == 1u && t.cutoff == 0u);

    fpvos_tx_temps_eval(fpvos_ntc_raw_to_c(406u), fpvos_ntc_raw_to_c(669u), d50, &t);
    CHECK(t.valid == 1u && t.throttle == 1u && t.cutoff == 1u);

    fpvos_tx_temps_eval(fpvos_ntc_raw_to_c(669u), fpvos_ntc_raw_to_c(669u), d95, &t);
    CHECK(t.valid == 1u && t.throttle == 1u && t.cutoff == 1u);

    fpvos_tx_temps_eval(fpvos_ntc_raw_to_c(0u), fpvos_ntc_raw_to_c(669u), d50, &t);
    CHECK(t.valid == 0u && t.cutoff == 1u);

    fpvos_tx_temps_eval(fpvos_ntc_raw_to_c(669u), fpvos_ntc_raw_to_c(669u),
                        fpvos_tsen_avg_d10(tsen_bad0), &t);
    CHECK(t.valid == 0u && t.cutoff == 1u);

    /* 5. Stale-reading watcher: per-sensor staleness, saturating uint8_t (no 25.6 s wrap),
     *    check_stale=0 (retune / TX_PWR_SET) preserving cutoff, and recovery. */
    struct fpvos_therm_watch w = { { 0u, 0u, 0u }, { 0u, 0u, 0u } };
    uint32_t seq[3] = { 0u, 0u, 0u };

    /* Uninitialized seq == 0 or bad magic must fail closed */
    CHECK(fpvos_therm_watch_update(&w, 0, seq, 1) == 0);
    CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 0);
    seq[0] = 1u; seq[1] = 1u; seq[2] = 0u;
    CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 0);
    seq[2] = 1u;
    CHECK(fpvos_therm_watch_update(&w, 0, seq, 1) == 0); /* bad magic fails even with nonzero seq */

    /* Fresh startup with all 3 sensors nonzero + valid magic */
    CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 1);

    /* Steady temperatures stay valid as long as hardware seq advances */
    for (int tick = 0; tick < 20; tick++) {
        seq[0]++; seq[1]++; seq[2]++;
        CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 1);
    }

    /* Test each sensor (PA0, PA1, Die) stalling individually while the other two keep advancing */
    for (int s = 0; s < 3; s++) {
        /* 9 stale ticks (0.9 s) stay within grace window */
        for (int tick = 1; tick < (int)FPVOS_THERM_STALE_LIMIT; tick++) {
            for (int j = 0; j < 3; j++) if (j != s) seq[j]++;
            CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 1);
            CHECK(w.stale[s] == (uint8_t)tick);
        }
        /* Calling check_stale=0 (retune / TX_PWR_SET) before cutoff does not spuriously bump stale */
        CHECK(fpvos_therm_watch_update(&w, 1, seq, 0) == 1);
        CHECK(w.stale[s] == (uint8_t)(FPVOS_THERM_STALE_LIMIT - 1u));

        /* Tick 10 (1.0 s): fails closed and saturates for 300+ ticks (>30 s, past uint8_t 256 wrap) */
        for (int tick = 0; tick < 300; tick++) {
            for (int j = 0; j < 3; j++) if (j != s) seq[j]++;
            int ok = fpvos_therm_watch_update(&w, 1, seq, 1);
            CHECK(ok == 0);
            CHECK(w.stale[s] == (uint8_t)FPVOS_THERM_STALE_LIMIT);
            fpvos_tx_temps_eval(ok ? 50 : 0, ok ? 50 : 0, ok ? 500 : 0, &t);
            CHECK(t.valid == 0u && t.cutoff == 1u);
            /* Retune / TX_PWR_SET (check_stale=0) MUST NOT lift an already-stale cutoff */
            CHECK(fpvos_therm_watch_update(&w, 1, seq, 0) == 0);
        }

        /* Recovery: stalled sensor resumes advancing alongside the other live sensors */
        seq[0]++; seq[1]++; seq[2]++;
        CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 1);
        CHECK(w.stale[s] == 0u);
    }

    /* 32-bit sequence wraparound (0xffffffff -> 1, skipping 0) stays fresh */
    seq[0] = 0xffffffffu; seq[1] = 0xffffffffu; seq[2] = 0xffffffffu;
    CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 1);
    seq[0] = 1u; seq[1] = 1u; seq[2] = 1u;
    CHECK(fpvos_therm_watch_update(&w, 1, seq, 1) == 1);

    printf("fpvos_thermal_test: all tests passed\n");
    return 0;
}
