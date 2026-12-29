/*
 * fpvos_thermal.h — Sparrow2 SARADC (PA NTC thermistor + internal TSEN) conversion helpers.
 *
 * Pure integer, header-only math shared between bare-metal AP firmware (dsp/m7/ap_fpvos.c)
 * and host unit tests (test/fpvos_thermal_test.c).
 *
 * Hardware characteristics (verified live on Sparrow2 Goggles 3):
 *   - 10-bit SARADC (0x48046000): external channels 0..11 (PA0 = ch 5, PA1 = ch 4) and
 *     internal TSEN channels 12..16 (CHIP0..4) read raw 10-bit counts (0..1023).
 *   - PA NTC divider: ratiometric 47 kOhm NTC (B = 3490 K) with 10 kOhm pull-up across
 *     the ADC reference (raw10(T) = 1020 * r / (1 + r), R25 / R_pull = 4.6667),
 *     represented by 16 physics-derived nodes from -30..+120 deg C.
 *   - Internal TSEN: T_die (deg C) = (650 - raw10) / 3.376, averaged across all 5 sensors
 *     and reported in 0.1 deg C units.
 *
 * Fault sentinels (-99 deg C for PA, -999 d10 for die) sit outside fpvos_tx_temps_eval()'s
 * plausible bounds so open/shorted sensors fail closed (TX cutoff).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_THERMAL_H
#define FPVOS_THERMAL_H

#include <stdint.h>

#define FPVOS_SARADC_VREF_MV      1800u
#define FPVOS_SARADC_CH_PA1       4u
#define FPVOS_SARADC_CH_PA0       5u
#define FPVOS_SARADC_TSEN_COUNT   5u

#define FPVOS_THERM_FAULT_PA_C    (-99)
#define FPVOS_THERM_FAULT_DIE_D10 (-999)
#define FPVOS_THERM_STALE_LIMIT   10u /* 10 ticks @ 10 Hz = 1.0 s without fresh HW EOC */

/* Per-sensor freshness tracker shared between L1C (txdfe.c) and host unit tests.
 * stale[i] saturates at FPVOS_THERM_STALE_LIMIT so uint8_t never wraps after 25.6 s,
 * and check_stale == 0 (retune / TX_PWR_SET) still enforces an already-stale cutoff. */
struct fpvos_therm_watch {
    uint32_t seq[3];
    uint8_t  stale[3];
};

static inline int fpvos_therm_watch_update(struct fpvos_therm_watch *w, int magic_ok,
                                           const uint32_t seq[3], int check_stale)
{
    int ok = magic_ok ? 1 : 0;
    for (uint32_t i = 0u; i < 3u; i++) {
        if (seq[i] == 0u) {
            ok = 0;
        } else if (seq[i] != w->seq[i]) {
            w->seq[i]   = seq[i];
            w->stale[i] = 0u;
        } else if (check_stale && w->stale[i] < FPVOS_THERM_STALE_LIMIT) {
            w->stale[i]++;
        }
        if (w->stale[i] >= FPVOS_THERM_STALE_LIMIT) ok = 0;
    }
    return ok;
}

static inline uint32_t fpvos_saradc_raw_to_mv(uint16_t raw10)
{
    return ((uint32_t)(raw10 & 0x3ffu) * FPVOS_SARADC_VREF_MV) >> 10;
}

/* Convert ratiometric 10-bit PA NTC ADC count to deg C using piecewise-linear interpolation
 * over 16 physics nodes (10 deg C spacing, -30..+120 deg C; max error <= 1 deg C). */
static inline int16_t fpvos_ntc_raw_to_c(uint16_t raw10)
{
    /* raw10(T) = round(1020 * r / (1 + r)), r = 4.6667 * exp(3490 * (1/(T+273.15) - 1/298.15)) */
    static const uint16_t k_raw[16] = {
        1005u, 993u, 976u, 950u, 915u, 868u, 810u, 742u,
         667u, 589u, 511u, 438u, 372u, 314u, 263u, 221u,
    };
    uint32_t v = (uint32_t)(raw10 & 0x3ffu);
    if (v > 1015u || v < 180u) return (int16_t)FPVOS_THERM_FAULT_PA_C;
    if (v >= k_raw[0]) return -30;
    if (v <= k_raw[15]) return 120;
    for (uint32_t i = 0u; i < 15u; i++) {
        uint32_t v_hi = k_raw[i];
        uint32_t v_lo = k_raw[i + 1u];
        if (v >= v_lo) {
            int32_t t_lo = -30 + (int32_t)(i * 10u);
            uint32_t den = v_hi - v_lo;
            uint32_t num = (v_hi - v) * 10u;
            return (int16_t)(t_lo + (int32_t)((num + (den >> 1)) / den));
        }
    }
    return 120;
}

/* Convert 5 internal TSEN 10-bit readings to averaged SoC die temperature in 0.1 deg C. */
static inline int16_t fpvos_tsen_avg_d10(const uint16_t raw[FPVOS_SARADC_TSEN_COUNT])
{
    int32_t sum_diff = 0;
    for (uint32_t i = 0u; i < FPVOS_SARADC_TSEN_COUNT; i++) {
        uint16_t v = raw[i] & 0x3ffu;
        if (v == 0u || v == 0x3ffu) return (int16_t)FPVOS_THERM_FAULT_DIE_D10;
        sum_diff += 650 - (int32_t)v;
    }
    /* (sum_diff / 5) * (10 / 3.376) = (sum_diff * 2000) / 3376 */
    int32_t num = sum_diff * 2000;
    int32_t res = (num >= 0) ? ((num + 1688) / 3376) : ((num - 1688) / 3376);
    if (res <= -400 || res >= 1400) return (int16_t)FPVOS_THERM_FAULT_DIE_D10;
    return (int16_t)res;
}

#endif /* FPVOS_THERMAL_H */
