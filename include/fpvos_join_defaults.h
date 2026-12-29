/*
 * fpvos_join_defaults.h — what `join` transmits with when no option says otherwise. The menu's session passes no front-end
 * or gain options, so on the goggles these are what pairing from the menu uses.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_JOIN_DEFAULTS_H
#define FPVOS_JOIN_DEFAULTS_H

#include "ar8030_tx.h"

/* What --tx-gain may ask for, here and in tx-cal: the N3's cap is in contract.json */
static inline int fpvos_tx_gain_allowed(uint8_t gain, int n3) {
    return gain <= (n3 ? TG_S2DSP_TX_SAFE_GAIN_MAX : AR8030_S2_TX_GAIN_SAFE_MAX);
}

/* Whether antennas 0 and 1 are off or muted while we reply: combining antennas and a wider link are built on that. The N3
 * turns them off (rx_off 2), the G3 mutes them (rx_mute). ant is the one antenna asked for. */
static inline int fpvos_join_reply_muted(const ar8030_s2_rfc_tx_fe_opts *fe, uint32_t ant, int n3) {
    return fe->rx_mute || (n3 && ant != 2u && ant != 3u && fe->rx_off == 2u);
}

/* fe zeroed by the caller */
static inline void fpvos_join_tx_defaults(ar8030_s2_rfc_tx_fe_opts *fe, uint8_t *gain, int n3) {
    fe->fem_bank1_en = 1u;
    fe->fem_bank1_tx = AR8030_S2_FEM_5G_TX;
    fe->fem_bank1_rx = AR8030_S2_FEM_5G_RX;
    if (n3) {
        /* Capped by contract.json tx_safe_gain_max; GPIO bank 2 is left alone. */
        *gain = TG_S2DSP_TX_SAFE_GAIN_MAX;
        fe->tx_off_first = 1u;
        fe->rx_off = 2u; /* ant 0/1 are on the chip that transmits */
    } else {
        *gain = AR8030_S2_TX_GAIN_SAFE_MAX;
        fe->fem_bank2_en = 1u; /* 6 to 7 dB more on air */
        fe->fem_bank2_tx = 0x01u;
        fe->fem_bank2_rx = 0x02u;
        fe->rx_mute = 1u; /* the video after our reply comes out cleaner (s2-docs 07) */
    }
}

#endif
