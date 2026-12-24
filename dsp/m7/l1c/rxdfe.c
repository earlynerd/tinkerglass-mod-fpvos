/* SPDX-License-Identifier: MIT */
/*
 * rxdfe.c — Standalone 4-lane RXDFE descriptor ring, 122.88 MHz BB_TIMER_0,
 * circular IQ_RING_BASE (0x732f0000) DMA pump, and optional FIQ1 (0x73280000) publisher.
 *
 * Supports 15.36 MS/s, 11.2 MS/s (5 MHz fpvOS), 22.4 MS/s (10 MHz fpvOS), 27.0 MS/s,
 * and 17.0 MS/s in 2-ant 16-bit (0x03/0x0c) or 4-ant 8-bit (0x0f) modes, with hardware
 * RXDFE DCOC enabled (d[6] bit 22 = 0).
 */
#include "s2_cm7.h"
#include "../../../include/fpvos_l1c_lite.h"

#define RXDFE_GLOB_BASE   0x52040000u
#define RXDFE_LANE0_BASE  0x52041000u
#define RXDFE_LANE_STRIDE 0x00001000u
#define RXDFE_NUM_LANES   4u
#define RXDFE_POWER_REG(i) (0x52041038u + 0x1000u * (i))

#define MDM_TMR_BASE      0x52000000u
#define BB_TIMER_0_REG    0x52000028u
#define BB_TIMER_0_LATCH  0x52000130u /* bit 0 = write-1 snapshot latch into 0x52000028/2c */

/* Snapshot-latch and read the live 122.88 MHz hardware baseband timer (sf[31:20]:tick[19:0]). */
static inline uint32_t bb_timer_read(void)
{
    S2_REG32(BB_TIMER_0_LATCH) |= 1u;
    cm7_dsb();
    return S2_REG32(BB_TIMER_0_REG);
}
#define MDM_SEQ0_CTRL     0x52000800u
#define MDM_SEQ0_RAM      0x5200d000u
#define MDM_CLK_BASE      0x5200cc50u
#define MDM_RST_BASE      0x50013000u
#define DUMP_DMA_BASE     0x50020000u
#define BUS_QOS_BASE      0x40005000u
#define DTCM_TO_GLOBAL    0x51200000u /* L1C DTCM 0x200xxxxx -> global 0x712xxxxx */

#define RXDFE_DESC_SLOTS  32u
#define RXDFE_STAT_SLOTS  16u
#define RXDFE_DESC_WORDS  40u
#define RXDFE_STAT_WORDS  36u
#define RXDFE_Q_TARGET    4u

#define IQ_RING_DEFAULT   0x732f0000u /* matches ap_bridge.c IQ_RING_BASE (below 0x733a8000) */
#define FIQ_RING_BASE     0x73280000u
#define FIQ_RING_SLOTS    4u
#define FIQ_SLOT_BYTES    0x10000u
#define FIQ_HDR_BYTES     64u
#define FIQ_PAYLOAD_BYTES 0xf000u
#define FIQ_SEQ_TAIL_OFF  0xfffcu
#define FIQ_MAGIC_WORD    0x31514946u

__attribute__((aligned(64)))
static uint32_t g_rx_desc_ring[RXDFE_NUM_LANES][RXDFE_DESC_SLOTS][RXDFE_DESC_WORDS];

__attribute__((aligned(64)))
static uint32_t g_rx_stat_ring[RXDFE_NUM_LANES][RXDFE_STAT_SLOTS][RXDFE_STAT_WORDS];

static uint32_t g_rx_active_mask;
static uint32_t g_rx_rate_mode;
static uint32_t g_rx_resamp_step;
static uint32_t g_rx_nco_step;
static uint32_t g_rx_ring_base;
static uint32_t g_rx_ring_len;
static uint32_t g_rx_block_bytes;
static uint32_t g_rx_submitted[RXDFE_NUM_LANES];
static uint32_t g_rx_seq[RXDFE_NUM_LANES];
static uint32_t g_rx_fiq_rd_blk;
static int      g_rx_timer_started;
static void rxdfe_stop(void);

static const uint32_t k_rxdfe_template[RXDFE_DESC_WORDS] = {
    0x0140e090u, 0x100e0000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x2ab79f89u, 0xe146900cu,
    0xc013c410u, 0xf0000000u, 0x01ff0000u, 0x00000000u,
    0x0000b504u, 0x80000800u, 0xa0000000u, 0x56000000u,
    0x00000000u, 0x00117001u, 0x00800000u, 0x04000000u,
    0x04000400u, 0x04000000u, 0x04000400u, 0x10000000u,
    0x88080800u, 0x3a000000u, 0x00004780u, 0x03c656c5u,
    0x06b36424u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x2497b425u, 0x8d100000u, 0x80000400u, 0x0000000fu,
    0x00000000u, 0x13001d0bu, 0x00010136u, 0x78000000u,
};

static inline uint32_t rxdfe_lane_base(unsigned lane)
{
    return RXDFE_LANE0_BASE + lane * RXDFE_LANE_STRIDE;
}

static void rxdfe_fill_slot(unsigned lane, uint32_t slot,
                            const struct fpvos_l1c_rxdfe_cfg *rc,
                            uint32_t nco_step, uint32_t resamp_step)
{
    uint32_t *d = g_rx_desc_ring[lane][slot];
    for (unsigned i = 0u; i < RXDFE_DESC_WORDS; i++) d[i] = k_rxdfe_template[i];
    d[0]  = rc->d0;
    d[1]  = rc->d1;
    d[6]  = rc->d6;
    d[7]  = rc->d7;
    d[29] = nco_step;
    d[32] = resamp_step;
    d[35] = rc->d35;
    uint32_t tag = fpvos_l1c_lane_dump_tag(lane, g_rx_active_mask);
    d[39] = tag | ((g_rx_seq[lane] & 0xffu) << 8);
    g_rx_seq[lane]++;
    if (g_rx_seq[lane] >= 255u) g_rx_seq[lane] = 0u;
}

static void rxdfe_init_lane(unsigned lane, const struct fpvos_l1c_rxdfe_cfg *rc,
                            uint32_t nco_step, uint32_t resamp_step)
{
    uint32_t rst_bit = 1u << (lane + 1u);
    S2_REG32(MDM_RST_BASE + 0xf0u) = rst_bit;
    S2_REG32(MDM_RST_BASE + 0xf4u) = rst_bit;
    S2_REG32(MDM_RST_BASE + 0xe4u) = 0x1bffu;

    for (unsigned i = 0u; i < RXDFE_STAT_SLOTS * RXDFE_STAT_WORDS; i++) {
        ((uint32_t *)g_rx_stat_ring[lane])[i] = 0u;
    }
    g_rx_seq[lane] = 0u;
    for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) {
        rxdfe_fill_slot(lane, s, rc, nco_step, resamp_step);
    }

    uint32_t base = rxdfe_lane_base(lane);
    for (uint32_t off = 0x800u; off < 0xa00u; off += 4u) S2_REG32(base + off) = 0u;

    uint32_t desc_global = (uint32_t)(uintptr_t)g_rx_desc_ring[lane] + DTCM_TO_GLOBAL;
    uint32_t stat_global = (uint32_t)(uintptr_t)g_rx_stat_ring[lane] + DTCM_TO_GLOBAL;

    S2_REG32(base + 0xa4u) = desc_global;
    S2_REG32(base + 0xa8u) = RXDFE_DESC_SLOTS;
    S2_REG32(base + 0xacu) = stat_global;
    S2_REG32(base + 0xb0u) = RXDFE_STAT_SLOTS;
    S2_REG32(base + 0xa0u) = 1u;
    S2_REG32(base + 0xb8u) = 0u;
    S2_REG32(base + 0xbcu) = 0u;
    S2_REG32(base + 0xc0u) = 0u;
    S2_REG32(base + 0xc4u) = 0u;
    g_rx_submitted[lane] = 0u;
    cm7_dsb();
    cm7_isb();
}

static void rxdfe_start_modem_timer(void)
{
    if (g_rx_timer_started) return;
    uint32_t mux = S2_REG32(MDM_CLK_BASE + 0x00u);
    S2_REG32(MDM_CLK_BASE + 0x00u) = (mux & ~3u) | 1u;
    S2_REG32(MDM_CLK_BASE + 0x0cu) = 1u;
    S2_REG32(MDM_CLK_BASE + 0x10u) = 0u;
    S2_REG32(MDM_CLK_BASE + 0x14u) = 0x1014aaaau;

    S2_REG32(MDM_TMR_BASE + 0x0048u) &= ~1u;
    S2_REG32(MDM_TMR_BASE + 0x004cu) &= ~1u;
    S2_REG32(MDM_TMR_BASE + 0x0120u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0124u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0054u) = 0xffffffffu;
    S2_REG32(MDM_TMR_BASE + 0x0050u) = 3u;

    /* 122.88 MHz baseband timer: 1024 subframes x 122,880 ticks (0x3ff1dfff). */
    S2_REG32(MDM_TMR_BASE + 0x0010u) = 0u;
    S2_REG32(MDM_TMR_BASE + 0x0018u) = ((0x400u - 1u) << 20) | (0x1e000u - 1u);
    S2_REG32(MDM_TMR_BASE + 0x001cu) = 0xffffu - 1u;
    S2_REG32(MDM_TMR_BASE + 0x0010u) = (1u << 10) | 1u;
    S2_REG32(MDM_TMR_BASE + 0x0130u) |= 1u;
    g_rx_timer_started = 1;
    cm7_dsb();
}

static void rxdfe_arm_dump_dma(uint32_t ring_base, uint32_t ring_len)
{
    for (uint32_t off = 0x4cu; off <= 0xb4u; off += 4u) {
        S2_REG32(BUS_QOS_BASE + off) = 0x00040060u;
    }
    S2_REG32(MDM_RST_BASE + 0x120u) = 3u;
    S2_REG32(MDM_RST_BASE + 0x124u) = 3u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(DUMP_DMA_BASE + 0x08u) = 1u;
    S2_REG32(DUMP_DMA_BASE + 0x14u) = 0x00001000u;
    S2_REG32(DUMP_DMA_BASE + 0x18u) = 0x733c8278u;
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 0u;
    S2_REG32(DUMP_DMA_BASE + 0x20u) = 0x55aau;
    S2_REG32(DUMP_DMA_BASE + 0x24u) = 0x00103100u;
    S2_REG32(DUMP_DMA_BASE + 0x28u) = ring_len;
    S2_REG32(DUMP_DMA_BASE + 0x2cu) = ring_base;
    S2_REG32(DUMP_DMA_BASE + 0x48u) = 0x4001e000u;
    S2_REG32(DUMP_DMA_BASE + 0x4cu) = 0x0000ffffu;
    (void)S2_REG32(DUMP_DMA_BASE + 0x5cu);
    S2_REG32(DUMP_DMA_BASE + 0x5cu) = 0u;
    S2_REG32(DUMP_DMA_BASE + 0x30u) = 1u;
    cm7_isb();
    cm7_dsb();
    S2_REG32(DUMP_DMA_BASE + 0x30u) = 0u;
    g_rx_fiq_rd_blk = 0u;
}

static void rxdfe_fire_start_seq(uint32_t ant_mask)
{
    uint32_t m = (ant_mask & 0x0fu) << 18;
    S2_REG32(0x52000c14u) = 0u;
    S2_REG32(0x52000c10u) = 0xffff0000u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_CLK_BASE + 0x04u) &= ~1u;

    /* Goggles 3 Band-4 all-RX FEM Bank 1 = 0x4b (bits 0,1,3,6 = ANT0..3 RX LNA; zero TX PA bits!). */
    uint32_t fem_b1 = 0x4bu, fem_b2 = 0u;
    if (ant_mask & 0x03u) fem_b2 |= 0x02u;
    if (ant_mask & 0x0cu) fem_b2 |= 0x01u;

    uint32_t seq_on[14] = {
        0x00000001u,
        0x21000001u | (fem_b2 << 16),
        0x21000001u | (fem_b2 << 16),
        0x29000001u | (fem_b1 << 16),
        0x23890001u, 0x238b0001u, 0x238d0001u, 0x238f0001u,
        0x38800001u | m, 0x30010a8cu | m, 0x3800000au | m, 0x10000000u,
        0x00000001u, 0x00000001u,
    };
    for (uint32_t i = 0u; i < 14u; i++) S2_REG32(MDM_SEQ0_RAM + i * 4u) = seq_on[i];
    cm7_dsb();
    cm7_isb();

    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();
}

static void rxdfe_strobe_boundary(void)
{
    if (g_rx_active_mask == 0u) return;

    uint32_t done_before[RXDFE_NUM_LANES] = { 0u, 0u, 0u, 0u };
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (!(g_rx_active_mask & (1u << lane))) continue;
        uint32_t base = rxdfe_lane_base(lane);
        done_before[lane] = S2_REG32(base + 0xbcu);
        if (g_rx_submitted[lane] - done_before[lane] <= RXDFE_Q_TARGET) {
            S2_REG32(base + 0xb4u) = 1u;
            g_rx_submitted[lane] += 1u;
        }
    }
    cm7_dsb();

    uint32_t m = (g_rx_active_mask & 0x0fu) << 18;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_RAM + 0x00u) = 0x00000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x04u) = 0x38800001u | m;
    S2_REG32(MDM_SEQ0_RAM + 0x08u) = 0x30010010u | m;
    S2_REG32(MDM_SEQ0_RAM + 0x0cu) = 0x3800000au | m;
    S2_REG32(MDM_SEQ0_RAM + 0x10u) = 0x10000000u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();

    for (uint32_t wait = 0u; wait < 4000u; wait++) {
        uint32_t ready = 1u;
        for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
            if (!(g_rx_active_mask & (1u << lane))) continue;
            if (S2_REG32(rxdfe_lane_base(lane) + 0xbcu) == done_before[lane]) ready = 0u;
        }
        if (ready) break;
        cm7_nop();
    }
}

static enum fpvos_l1c_status rxdfe_start(uint32_t ant_mask, uint32_t rate_mode,
                                         uint32_t nco_step, uint32_t custom_step)
{
    struct fpvos_l1c_rxdfe_cfg rc;
    if (fpvos_l1c_rate_params(rate_mode, &rc) != 0) return FPVOS_L1C_BAD_ARG;
    uint32_t mask = ant_mask & 0x0fu;
    if (mask == 0u) return FPVOS_L1C_BAD_ARG;

    uint32_t step = custom_step ? custom_step : rc.d32;
    g_rx_active_mask = mask;
    g_rx_rate_mode   = rate_mode;
    g_rx_resamp_step = step;
    g_rx_nco_step    = nco_step;
    g_rx_ring_base   = IQ_RING_DEFAULT;
    g_rx_block_bytes = rc.block_bytes;
    g_rx_ring_len    = rc.block_bytes * rc.ring_blocks;

    rxdfe_start_modem_timer();

    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (mask & (1u << lane)) {
            rxdfe_init_lane(lane, &rc, nco_step, step);
        } else {
            uint32_t rst_bit = 1u << (lane + 1u);
            S2_REG32(MDM_RST_BASE + 0xf0u) = rst_bit;
            cm7_dsb();
            S2_REG32(MDM_RST_BASE + 0xf4u) = rst_bit;
            cm7_dsb();
            S2_REG32(rxdfe_lane_base(lane) + 0xa0u) = 0u;
            g_rx_submitted[lane] = 0u;
            g_rx_seq[lane] = 0u;
        }
    }

    S2_REG32(RXDFE_GLOB_BASE + 0x20u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x24u) = 0xfbfbfbfbu;
    S2_REG32(RXDFE_GLOB_BASE + 0x34u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x48u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x10u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x38u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x58u) = 0x00000060u;
    S2_REG32(RXDFE_GLOB_BASE + 0x5cu) = 0x733c9278u;
    S2_REG32(RXDFE_GLOB_BASE + 0x60u) = 0x00000010u;
    cm7_dsb();

    rxdfe_arm_dump_dma(g_rx_ring_base, g_rx_ring_len);

    cm7_isb();
    cm7_dsb();
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (mask & (1u << lane)) {
            S2_REG32(rxdfe_lane_base(lane) + 0xb4u) = RXDFE_Q_TARGET;
            g_rx_submitted[lane] = RXDFE_Q_TARGET;
        }
    }
    cm7_dsb();

    /* Align RXDFE + DUMP_DMA start ~85 us before a BB_TIMER_0 subframe rollover (tick in
     * [112000..113000], ~911..920 us). Accounting for MDM_SEQ0's ~22 us trigger delay,
     * each 1 ms block starts at ~935 us of sf-1 (reaching RING_INSIDE=12288 at ~72 us of sf)
     * and finishes at ~935 us of sf — strictly inside one subframe so ring_watch() never
     * sees a block straddling the sf rollover and never jitters end_bb28 by +/-1 ms. */
    for (uint32_t w = 0u; w < 400000u; w++) {
        uint32_t t = bb_timer_read() & 0xfffffu;
        if (t >= 112000u && t < 113000u) break;
        cm7_nop();
    }
    rxdfe_fire_start_seq(mask);
    return FPVOS_L1C_OK;
}

static void rxdfe_switch_rate_live(uint32_t rate_mode, uint32_t custom_step)
{
    uint32_t mask = g_rx_active_mask;
    uint32_t nco  = g_rx_nco_step;
    if (mask == 0u) return;
    /* Sparrow2 RXDFE requires a clean lane reset to reload d[0]/d[1]/d[32] sample-rate geometry. */
    rxdfe_stop();
    (void)rxdfe_start(mask, rate_mode, nco, custom_step);
}

static void rxdfe_poll(uint32_t done_out[4], uint32_t *dma_cursor)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (!(g_rx_active_mask & (1u << lane))) {
            if (done_out) done_out[lane] = 0u;
            continue;
        }
        uint32_t base = rxdfe_lane_base(lane);
        uint32_t done = S2_REG32(base + 0xbcu);
        uint32_t inflight = g_rx_submitted[lane] - done;
        if (inflight < RXDFE_Q_TARGET) {
            uint32_t add = RXDFE_Q_TARGET - inflight;
            cm7_isb();
            cm7_dsb();
            S2_REG32(base + 0xb4u) = add;
            g_rx_submitted[lane] += add;
        }
        if (done_out) done_out[lane] = done;
    }
    if (dma_cursor) *dma_cursor = S2_REG32(DUMP_DMA_BASE + 0x5cu);
}

/* Measure genuine 12-bit mean I^2+Q^2 across the most recent completed 1 ms block in
 * IQ_RING_BASE (128 strided samples, ~1.5 us on 390 MHz CM7). Hardware RXDFE_POWER clamps to
 * full-scale 0x007fe002 when ChFIR is bypassed; reading IQ_RING gives exact post-DCOC power. */
static void rxdfe_measure_power(volatile uint32_t pwr_out[4])
{
    for (unsigned a = 0u; a < 4u; a++) pwr_out[a] = 0u;
    if (g_rx_active_mask == 0u || g_rx_ring_len == 0u || g_rx_block_bytes < 1024u) return;

    uint32_t cur = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    if (cur < g_rx_ring_base || cur >= g_rx_ring_base + g_rx_ring_len) return;

    uint32_t pos = cur - g_rx_ring_base;
    uint32_t off = (pos >= g_rx_block_bytes) ? (pos - g_rx_block_bytes)
                                             : (g_rx_ring_len - (g_rx_block_bytes - pos));
    off &= ~7u;
    uint32_t stride = (g_rx_block_bytes / 128u) & ~7u;
    if (stride < 8u) stride = 8u;

    uint32_t n_active = 0u, slot_to_ant[2] = { 0u, 1u };
    for (unsigned a = 0u; a < 4u; a++) {
        if (g_rx_active_mask & (1u << a)) {
            if (n_active < 2u) slot_to_ant[n_active] = a;
            n_active++;
        }
    }

    uint64_t sum[4] = { 0u, 0u, 0u, 0u };
    if (n_active > 2u) {
        for (uint32_t k = 0u; k < 128u; k++) {
            const volatile int8_t *p = (const volatile int8_t *)(uintptr_t)(g_rx_ring_base + off);
            sum[0] += fpvos_l1c_iq8_pwr_sample(p[0], p[1]);
            sum[1] += fpvos_l1c_iq8_pwr_sample(p[2], p[3]);
            sum[2] += fpvos_l1c_iq8_pwr_sample(p[4], p[5]);
            sum[3] += fpvos_l1c_iq8_pwr_sample(p[6], p[7]);
            off += stride;
            if (off >= g_rx_ring_len) off -= g_rx_ring_len;
        }
        for (unsigned a = 0u; a < 4u; a++) {
            if (g_rx_active_mask & (1u << a)) pwr_out[a] = fpvos_l1c_mean_power_iq8(sum[a]);
        }
    } else {
        uint32_t a0 = slot_to_ant[0], a1 = (n_active >= 2u) ? slot_to_ant[1] : a0;
        for (uint32_t k = 0u; k < 128u; k++) {
            const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(g_rx_ring_base + off);
            sum[a0] += fpvos_l1c_iq16_pwr_sample(p[0], p[1]);
            if (n_active >= 2u) sum[a1] += fpvos_l1c_iq16_pwr_sample(p[2], p[3]);
            off += stride;
            if (off >= g_rx_ring_len) off -= g_rx_ring_len;
        }
        pwr_out[a0] = fpvos_l1c_mean_power_iq16(sum[a0]);
        if (n_active >= 2u) pwr_out[a1] = fpvos_l1c_mean_power_iq16(sum[a1]);
    }
}

/* Optional FIQ1 ring copy (0x73280000, 4 x 64 KiB) for non-ring callers such as `tx-cal`.
 * Deinterleaves one antenna from IQ_RING_BASE (8 B/sample 2-ant 16-bit) into FIQ_RING_BASE. */
static void rxdfe_publish_fiq1(volatile uint32_t *l1c_shm, const volatile uint32_t rx_pwr[4])
{
    if (l1c_shm[0] != FIQ_MAGIC_WORD || g_rx_active_mask == 0u || g_rx_block_bytes != 122880u) return;
    uint32_t cur = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    if (cur < g_rx_ring_base || cur >= g_rx_ring_base + g_rx_ring_len) return;
    uint32_t wr_blk = (cur - g_rx_ring_base) / g_rx_block_bytes;
    uint32_t n_blks = g_rx_ring_len / g_rx_block_bytes;
    if (wr_blk == g_rx_fiq_rd_blk) return;

    /* Catch up if more than 2 blocks behind. */
    uint32_t avail = (wr_blk + n_blks - g_rx_fiq_rd_blk) % n_blks;
    if (avail > 2u) g_rx_fiq_rd_blk = (wr_blk + n_blks - 1u) % n_blks;

    uint32_t sel = l1c_shm[1];
    uint32_t slot_off = 0u;
    if (sel < 4u && (g_rx_active_mask & (1u << sel))) {
        uint32_t idx = 0u;
        for (uint32_t a = 0u; a < sel; a++) if (g_rx_active_mask & (1u << a)) idx++;
        slot_off = (idx & 1u) * 4u;
    } else {
        sel = 0u;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (g_rx_active_mask & (1u << a)) { sel = a; break; }
        }
    }

    uint32_t src = g_rx_ring_base + g_rx_fiq_rd_blk * g_rx_block_bytes + slot_off;
    g_rx_fiq_rd_blk = (g_rx_fiq_rd_blk + 1u) % n_blks;

    uint32_t next_seq = l1c_shm[8] + 1u;
    if (next_seq == 0u) next_seq = 1u;
    uint32_t slot_base = FIQ_RING_BASE + ((next_seq - 1u) & (FIQ_RING_SLOTS - 1u)) * FIQ_SLOT_BYTES;
    volatile uint32_t *hdr = (volatile uint32_t *)(uintptr_t)slot_base;
    uint32_t bb28 = bb_timer_read();

    hdr[0] = 0u;
    cm7_dsb();
    const volatile uint32_t *sp = (const volatile uint32_t *)(uintptr_t)src;
    volatile uint32_t *dp = (volatile uint32_t *)(uintptr_t)(slot_base + FIQ_HDR_BYTES);
    for (uint32_t i = 0u; i < FIQ_PAYLOAD_BYTES / 4u; i++) dp[i] = sp[i * 2u];

    hdr[1]  = FIQ_MAGIC_WORD;
    hdr[2]  = next_seq;
    hdr[3]  = bb28;
    hdr[4]  = 0u;
    hdr[5]  = src;
    hdr[6]  = sel;
    hdr[7]  = FIQ_PAYLOAD_BYTES;
    hdr[8]  = src;
    hdr[9]  = 0u;
    hdr[10] = 0u;
    hdr[11] = 0u;
    for (uint32_t a = 0u; a < 4u; a++) hdr[12u + a] = rx_pwr[a];
    S2_REG32(slot_base + FIQ_SEQ_TAIL_OFF) = next_seq;
    cm7_dsb();
    hdr[0] = next_seq;
    cm7_dsb();

    l1c_shm[7]++;         /* iq_frames */
    l1c_shm[8]  = next_seq;
    l1c_shm[9]  = bb28;
    l1c_shm[11] = src;
    l1c_shm[16] = sel;
}

static void rxdfe_set_nco(uint32_t nco_step)
{
    g_rx_nco_step = nco_step;
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) g_rx_desc_ring[lane][s][29] = nco_step;
    }
    cm7_dsb();
    rxdfe_strobe_boundary();
}

static void rxdfe_set_dcoc_bypass(int bypass)
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        for (uint32_t s = 0u; s < RXDFE_DESC_SLOTS; s++) {
            if (bypass) g_rx_desc_ring[lane][s][6] |= 0x00400000u;
            else        g_rx_desc_ring[lane][s][6] &= ~0x00400000u;
        }
    }
    cm7_dsb();
    rxdfe_strobe_boundary();
}

static int rxdfe_measure_dc(uint32_t ant_mask, int32_t mean_i[4], int32_t mean_q[4])
{
    for (unsigned a = 0u; a < 4u; a++) { mean_i[a] = 0; mean_q[a] = 0; }
    uint32_t mask = (ant_mask ? ant_mask : g_rx_active_mask) & 0x0fu;
    if (mask == 0u || g_rx_active_mask == 0u || g_rx_ring_len == 0u) return 0;

    uint32_t cur0 = S2_REG32(DUMP_DMA_BASE + 0x5cu);
    uint32_t cur1 = cur0;
    uint32_t advanced = 0u;
    for (uint32_t iter = 0u; iter < 500u; iter++) {
        rxdfe_poll((uint32_t *)0, &cur1);
        for (volatile uint32_t d = 0u; d < 64u; d++) cm7_nop();
        if (cur1 >= g_rx_ring_base && cur1 < g_rx_ring_base + g_rx_ring_len && cur0 >= g_rx_ring_base) {
            uint32_t diff = (cur1 >= cur0) ? (cur1 - cur0) : (g_rx_ring_len - (cur0 - cur1));
            if (diff >= 4096u && iter >= 40u) { advanced = 1u; break; }
        }
    }
    if (!advanced || cur1 < g_rx_ring_base || cur1 >= g_rx_ring_base + g_rx_ring_len) return 0;

    uint32_t n_active = 0u, slot_to_ant[2] = { 0u, 1u };
    for (unsigned a = 0u; a < 4u; a++) {
        if (g_rx_active_mask & (1u << a)) {
            if (n_active < 2u) slot_to_ant[n_active] = a;
            n_active++;
        }
    }

    const uint32_t n_samps = 256u;
    uint32_t pos = cur1 - g_rx_ring_base;
    uint32_t back = n_samps * 8u;
    uint32_t off = (pos >= back) ? (pos - back) : (g_rx_ring_len - (back - pos));
    off &= ~7u;

    int32_t si[4] = { 0, 0, 0, 0 }, sq[4] = { 0, 0, 0, 0 };
    if (n_active > 2u) {
        for (uint32_t k = 0u; k < n_samps; k++) {
            const volatile int8_t *p = (const volatile int8_t *)(uintptr_t)(g_rx_ring_base + off);
            si[0] += p[0]; sq[0] += p[1];
            si[1] += p[2]; sq[1] += p[3];
            si[2] += p[4]; sq[2] += p[5];
            si[3] += p[6]; sq[3] += p[7];
            off += 8u;
            if (off >= g_rx_ring_len) off = 0u;
        }
        for (unsigned a = 0u; a < 4u; a++) { mean_i[a] = si[a] / 16; mean_q[a] = sq[a] / 16; }
    } else {
        uint32_t a0 = slot_to_ant[0], a1 = (n_active >= 2u) ? slot_to_ant[1] : a0;
        for (uint32_t k = 0u; k < n_samps; k++) {
            const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(g_rx_ring_base + off);
            si[a0] += p[0]; sq[a0] += p[1];
            if (n_active >= 2u) { si[a1] += p[2]; sq[a1] += p[3]; }
            off += 8u;
            if (off >= g_rx_ring_len) off = 0u;
        }
        for (unsigned a = 0u; a < 4u; a++) { mean_i[a] = si[a] / 256; mean_q[a] = sq[a] / 256; }
    }
    return 1;
}

static void rxdfe_stop(void)
{
    g_rx_active_mask = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_RAM + 0x00u) = 0x00000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x04u) = 0x29000001u;
    S2_REG32(MDM_SEQ0_RAM + 0x08u) = 0x10000000u;
    S2_REG32(MDM_SEQ0_RAM + 0x0cu) = 0x00000001u;
    cm7_dsb();
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();
    for (volatile uint32_t i = 0u; i < 4000u; i++) cm7_nop();
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        S2_REG32(rxdfe_lane_base(lane) + 0xa0u) = 0u;
        g_rx_submitted[lane] = 0u;
        g_rx_seq[lane] = 0u;
    }
    cm7_dsb();
    S2_REG32(MDM_RST_BASE + 0xf0u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x120u) = 3u;
    cm7_dsb();
    cm7_isb();
    S2_REG32(MDM_RST_BASE + 0xf4u) = 0x1eu;
    S2_REG32(MDM_RST_BASE + 0x124u) = 3u;
    cm7_dsb();
    cm7_isb();
}
