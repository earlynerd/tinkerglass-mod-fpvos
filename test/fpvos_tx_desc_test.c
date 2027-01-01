/*
 * fpvos_tx_desc_test.c — verifies the unified stock TXDFE descriptor words
 * shared by both Goggles 3 and Goggles N3. Compiled once for each, with -DN3 for the N3.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <stdio.h>

#include "tg_fpvos_contract.h"
#ifdef N3 /* the checked-in header is the Goggles 3's */
#undef TG_S2DSP_BOARD_N3
#define TG_S2DSP_BOARD_N3 1
#define NAME "N3"
#else
#define NAME "Goggles 3"
#endif
#include "../service/ar8030_tx.c"

int main(void) {
    static const struct { int word; uint32_t val; } want[] = {
        { 17, 0x98000000u },
        { 18, 0u          },
        { 19, 0x1fba0000u },
        { 20, 0x10100101u },
        { 21, 0x202029ffu },
        { 22, 0x8007fc00u },
        { 23, 0u          },
        { 24, 0x028ffc00u },
        { 25, 0x0007fc00u },
        { 26, 0x30000800u },
        { 27, 0u          },
    };
    uint32_t desc[AR8030_S2_TXDFE_DESC_WORDS];
    assert(ar8030_s2_build_txdfe_desc(AR8030_S2_TXDFE_DMA_BASE, 1024u, 0x60u, desc) == 0);
    for (unsigned i = 0; i < sizeof want / sizeof want[0]; i++)
        assert(desc[want[i].word] == want[i].val);
    printf("fpvos_tx_desc_test (%s): OK\n", NAME);
    return 0;
}
