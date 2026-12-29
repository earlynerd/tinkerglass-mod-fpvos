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
#define RXDFE_POWER_REG(i)  (0x52041038u + 0x1000u * (i))
#define RXDFE_HWPWR_REG(i)  (0x52041040u + 0x1000u * (i))
#define DOOR2_BASE          ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE)
#define DOOR2_WR_CNT        ((uint32_t)TG_S2DSP_RXDFE_DOOR2_WR_CNT)
#define DOOR2_LANE_STRIDE   ((uint32_t)TG_S2DSP_RXDFE_DOOR2_LANE_STRIDE)
#define DOOR2_RING_WORDS    ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS)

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

#define IQ_RING_DEFAULT   0x732f0000u /* matches ap_fpvos.c IQ_RING_BASE (below 0x733a8000) */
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
static uint32_t g_rx_door2_en;
static uint32_t g_rx_door2_wr0;
static int      g_rx_timer_started;
static void rxdfe_stop(void);

/* Symbolic Sparrow2 RXDFE 40-word descriptor bitfields (matching docs/SPARROW2_RXDFE.md). */
#define RXDFE_D0_SEG(cp0, fft_log2, cp1) (((uint32_t)(cp1) << 17) | ((uint32_t)(fft_log2) << 13) | (uint32_t)(cp0))
#define RXDFE_D1_SYMS(n_syms)            (0x10000000u | ((uint32_t)(n_syms) << 16))
#define RXDFE_D6_WIDE_BASE               (0x2a800000u | (3u << 20) /* IQMC byp */ | (0x1f80u << 6) /* /8 HBF */ | 0x09u /* ChFIR byp */)
#define RXDFE_D7_SHIFTS(dcoc, s3, s2, s1, s0) \
    (((uint32_t)(dcoc) << 28) | ((uint32_t)(s3) << 24) | ((uint32_t)(s2) << 20) | ((uint32_t)(s1) << 16) | ((uint32_t)(s0) << 12) | 0x00cu)
#define RXDFE_D12_IQMC_NEUTRAL           ((0x5a8u << 5) | 4u)  /* sqrt2 scale 1448, shift 4, phase 0 */
#define RXDFE_D13_IQMC_Q_UNITY           (0x80000000u | 0x0800u)
#define RXDFE_D17_AGC_CFG                (0x00117001u)         /* agc_en=1, sh=14, div=2, win=8 */
#define RXDFE_D19_Q10_UNITY_HI           (0x04000000u)
#define RXDFE_D20_Q10_UNITY_PAIR         (0x04000400u)
#define RXDFE_D24_OUT_SHIFTS(a, b, c)    (0x80000000u | ((uint32_t)(a) << 24) | ((uint32_t)(b) << 16) | ((uint32_t)(c) << 8))

static const uint32_t k_rxdfe_template[RXDFE_DESC_WORDS] = {
    RXDFE_D0_SEG(144u, 7u, 160u),        /* d[0]:  2048-pt FFT, CP0=144, CP1=160 */
    RXDFE_D1_SYMS(14u),                  /* d[1]:  14 symbols/subframe */
    0x00000000u, 0x00000000u,            /* d[2..3]: seg 1 unused */
    0x00000000u, 0x00000000u,            /* d[4..5]: seg 2 / Door2 chain */
    0x2ab79f89u,                         /* d[6]:  HBF /8, NCO on, IQMC byp, HW DCOC on */
    RXDFE_D7_SHIFTS(0xeu, 1u, 4u, 6u, 9u), /* d[7]: stage right-shifts + HW DCOC enable */
    0xc013c410u, 0xf0000000u,            /* d[8..9]: capture window len & DCOC/AGC log2 win */
    0x01ff0000u, 0x00000000u,            /* d[10..11]: 4-tap fractional delay neutral */
    RXDFE_D12_IQMC_NEUTRAL,              /* d[12]: HW IQMC neutral scale & phase=0 */
    RXDFE_D13_IQMC_Q_UNITY,              /* d[13]: HW IQMC Q gain=1.0, dc_cross=0 */
    0xa0000000u, 0x56000000u,            /* d[14..15]: stock RXDFE timing/threshold defaults */
    0x00000000u,                         /* d[16] */
    RXDFE_D17_AGC_CFG, 0x00800000u,      /* d[17..18]: digital AGC cfg & ref */
    RXDFE_D19_Q10_UNITY_HI, RXDFE_D20_Q10_UNITY_PAIR, /* d[19..20]: Q10 digital gain = 1.0 */
    RXDFE_D19_Q10_UNITY_HI, RXDFE_D20_Q10_UNITY_PAIR, /* d[21..22]: Q10 digital gain = 1.0 */
    0x10000000u,                         /* d[23] */
    RXDFE_D24_OUT_SHIFTS(8u, 8u, 8u),    /* d[24]: output right-shifts */
    0x3a000000u,                         /* d[25]: digital clipper disabled */
    0x00004780u, 0x03c656c5u, 0x06b36424u, /* d[26..28]: 3x spur notch filters (disabled) */
    0x00000000u, 0x00000000u, 0x00000000u, /* d[29..31]: NCO step, init phase */
    FPVOS_L1C_RESAMP_27M0,               /* d[32]: fractional resampler step (overwritten) */
    0x8d100000u,                         /* d[33]: resampler output log2 shift = 13 */
    0x80000400u,                         /* d[34]: d[34][19:16] saturating shift (overwritten) */
    0x0000000fu,                         /* d[35]: decimation/pack factor (overwritten) */
    0x00000000u,                         /* d[36] */
    0x13001d0bu, 0x00010136u,            /* d[37..38]: DMA/FIFO burst thresholds */
    0x78000000u,                         /* d[39]: DUMP_DMA tap/width/seq (overwritten) */
};
_Static_assert(RXDFE_D0_SEG(144u, 7u, 160u) == 0x0140e090u, "d0 template");
_Static_assert(RXDFE_D7_SHIFTS(0xeu, 1u, 4u, 6u, 9u) == 0xe146900cu, "d7 template");
_Static_assert(RXDFE_D12_IQMC_NEUTRAL == 0x0000b504u, "d12 template");
_Static_assert(RXDFE_D24_OUT_SHIFTS(8u, 8u, 8u) == 0x88080800u, "d24 template");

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
    d[6]  = rc->d6;
    d[7]  = rc->d7;
    d[29] = nco_step;
    d[32] = resamp_step;
    d[35] = rc->d35;
    if (g_rx_door2_en) {
        /* Door 2 (0x52110000) production 4-ant planar 16-bit Raw Time-Domain DMA:
         *   d[0..1,5] emit 3,932,160 unstripped samples/desc (~351 ms @ 11.2 MS/s);
         *             d[5]=0x4000 (bit 14=1, bit 13=0) chains descriptors continuously.
         *   d[34] s=0 delivers x_14 >> 2 in [-2048..+2047]: strict 12-bit full scale
         *             (+24 dB SQNR over 8-bit DUMP_DMA, +12 dB headroom over 12-bit DUMP_DMA,
         *             and guaranteed never to wrap CEVA-XC sub_shift_all4 << 3 during TX leakage).
         *   d[39] bit 5 = 0 disables redundant DUMP_DMA tap. */
        d[0]  = FPVOS_L1C_DOOR2_D0;
        d[1]  = FPVOS_L1C_DOOR2_D1;
        d[5]  = FPVOS_L1C_DOOR2_D5;
        d[28] |= FPVOS_L1C_DOOR2_D28_NCO_CONT;
        d[34] = fpvos_l1c_rxdfe_d34(0u);
        d[39] = 0x78000000u | ((g_rx_seq[lane] & 0xffu) << 8);
    } else {
        d[0]  = rc->d0;
        d[1]  = rc->d1;
        uint32_t n_active = 0u;
        for (unsigned i = 0u; i < 4u; i++) if (g_rx_active_mask & (1u << i)) n_active++;
        /* DUMP_DMA 8-bit outputs sat_8((x_14 << s) >> 6): s=2 (+12 dB) slices bits[11:4] cleanly. */
        d[34] = fpvos_l1c_rxdfe_d34(n_active > 2u ? FPVOS_L1C_RXDFE_D34_SHIFT_4ANT : 0u);
        uint32_t tag = fpvos_l1c_lane_dump_tag(lane, g_rx_active_mask);
        d[39] = tag | ((g_rx_seq[lane] & 0xffu) << 8);
    }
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

static void rxdfe_door2_stop(void)
{
    S2_REG32(DOOR2_BASE + 0xd0u) = 0u;
    S2_REG32(DOOR2_BASE + 0x24u) = 0u;
    S2_REG32(DOOR2_BASE + 0xd8u) = 1u;
    S2_REG32(DOOR2_BASE + 0xdcu) = 1u;
    cm7_dsb();
}

static void rxdfe_door2_arm(uint32_t ant_mask, uint32_t ring_base,
                            uint32_t lane_stride, uint32_t ring_words)
{
    for (uint32_t off = 0x4cu; off <= 0xb4u; off += 4u) {
        S2_REG32(BUS_QOS_BASE + off) = 0x00040060u;
    }
    S2_REG32(DOOR2_BASE + 0xd0u) = 0u;
    S2_REG32(DOOR2_BASE + 0x24u) = 0u;
    S2_REG32(DOOR2_BASE + 0xd8u) = 0u;
    S2_REG32(DOOR2_BASE + 0xdcu) = 0u;
    S2_REG32(DOOR2_BASE + 0x48u) = 0u;
    for (uint32_t off = 0x4cu; off <= 0x88u; off += 4u) S2_REG32(DOOR2_BASE + off) = 0u;
    S2_REG32(DOOR2_BASE + 0x8cu) = 0u;
    for (uint32_t off = 0x90u; off <= 0xccu; off += 4u) S2_REG32(DOOR2_BASE + off) = 0x0090u;
    S2_REG32(DOOR2_BASE + 0x18u) = 0x0fu;
    S2_REG32(DOOR2_BASE + 0x10u) = 0x0au;
    S2_REG32(DOOR2_BASE + 0x14u) = 0u;
    for (unsigned l = 0u; l < RXDFE_NUM_LANES; l++) {
        S2_REG32(DOOR2_BASE + 0x28u + 8u * l) =
            fpvos_l1c_door2_lane_addr_word(ring_base, l, lane_stride);
        S2_REG32(DOOR2_BASE + 0x2cu + 8u * l) = ring_words;
    }
    S2_REG32(DOOR2_BASE + 0x24u) = fpvos_l1c_door2_ctl(ant_mask, FPVOS_L1C_DOOR2_BURST_20M);
    S2_REG32(DOOR2_BASE + 0xd0u) = 1u;
    cm7_dsb();
    cm7_isb();
    /* 0x521100e4 is monotonic across stop/re-arm while Door 2's SHARERAM write cursor resets to 0. */
    g_rx_door2_wr0 = S2_REG32(DOOR2_WR_CNT);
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
    rxdfe_door2_stop();
    g_rx_door2_en = 0u;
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

#if defined(S2_BOARD_N3)
    uint32_t fem[3];
    n3_fem_cmds(fem); /* the amplifiers as rfic.c last chose them */
#else
    /* Preserve live per-antenna FEM LNA bypass state from rfic.c (0x4b all-ON .. 0xd8 all-bypass; zero TX PA bits!). */
    uint32_t fem_b1 = g_fem_rx_b1 ? g_fem_rx_b1 : 0x4bu, fem_b2 = 0u;
    if (ant_mask & 0x03u) fem_b2 |= 0x02u;
    if (ant_mask & 0x0cu) fem_b2 |= 0x01u;
    const uint32_t fem[3] = {
        0x21000001u | (fem_b2 << 16),
        0x21000001u | (fem_b2 << 16),
        0x29000001u | (fem_b1 << 16),
    };
#endif

    uint32_t seq_on[14] = {
        0x00000001u,
        fem[0], fem[1], fem[2],
        0x23890001u, 0x238b0001u, 0x238d0001u, 0x238f0001u,
        /* Only waits before the RX gate, no TX gate (0x3880) or TXDFE start (0x3001): lane 2 is our transmitter, and
         * started with nothing queued it takes no burst any more (four antennas then never logged in). */
        0x00000001u, 0x00000a8cu, 0x3800000au | m, 0x10000000u,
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
    S2_REG32(MDM_SEQ0_RAM + 0x04u) = 0x00000001u; /* waits, as in rxdfe_fire_start_seq(): nothing for the TXDFE */
    S2_REG32(MDM_SEQ0_RAM + 0x08u) = 0x00000010u;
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
                                         uint32_t nco_step, uint32_t custom_step,
                                         uint32_t want_door2)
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
    g_rx_door2_en    = (want_door2 && mask == 0x0fu && fpvos_l1c_door2_rate(rate_mode)) ? 1u : 0u;
    g_rx_block_bytes = g_rx_door2_en ? 44800u : rc.block_bytes;
    g_rx_ring_len    = g_rx_door2_en ? (DOOR2_LANE_STRIDE * 4u) : (rc.block_bytes * rc.ring_blocks);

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

    if (g_rx_door2_en) {
        S2_REG32(DUMP_DMA_BASE + 0x38u) = 1u;
        rxdfe_door2_arm(mask, g_rx_ring_base, DOOR2_LANE_STRIDE, DOOR2_RING_WORDS);
    } else {
        rxdfe_door2_stop();
        rxdfe_arm_dump_dma(g_rx_ring_base, g_rx_ring_len);
    }

    cm7_isb();
    cm7_dsb();
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (mask & (1u << lane)) {
            S2_REG32(rxdfe_lane_base(lane) + 0xb4u) = RXDFE_Q_TARGET;
            g_rx_submitted[lane] = RXDFE_Q_TARGET;
        }
    }
    cm7_dsb();

    /* Align RXDFE start before a BB_TIMER_0 subframe rollover so every 1 ms block finishes
     * strictly inside one subframe (~920..935 us, ~70 us before rollover) and ring_watch()
     * never overwrites g_rr_sf[blk] across the rollover boundary (+/-1 ms timestamp jump).
     * Door 2's deeper burst pipeline (~90 us vs DUMP_DMA) starts ~100 us earlier. */
    uint32_t t_lo = g_rx_door2_en ? 100000u : 112000u;
    uint32_t t_hi = t_lo + 1000u;
    /* At 22.4 and 44.8 MS/s the bridge measures where the ring is, and has no time to lose. */
    const int any = rate_mode == FPVOS_L1C_RATE_22M4 || rate_mode == FPVOS_L1C_RATE_44M8;
    for (uint32_t w = 0u; !any && w < 400000u; w++) {
        uint32_t t = bb_timer_read() & 0xfffffu;
        if (t >= t_lo && t < t_hi) break;
        cm7_nop();
    }
    rxdfe_fire_start_seq(mask);
    return FPVOS_L1C_OK;
}

static void rxdfe_switch_rate_live(uint32_t rate_mode, uint32_t custom_step, uint32_t want_door2)
{
    uint32_t mask = g_rx_active_mask;
    uint32_t nco  = g_rx_nco_step;
    if (mask == 0u) return;
    /* Sparrow2 RXDFE requires a clean lane reset to reload d[0]/d[1]/d[32] sample-rate geometry. */
    rxdfe_stop();
    (void)rxdfe_start(mask, rate_mode, nco, custom_step, want_door2);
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
    if (dma_cursor) *dma_cursor = g_rx_door2_en ? S2_REG32(DOOR2_WR_CNT) : S2_REG32(DUMP_DMA_BASE + 0x5cu);
}

/* Read live 24-bit hardware power (RXDFE_LANE+0x40) and latest stat[11] clip counter (zero SHARERAM reads). */
static void rxdfe_read_hw_telemetry(volatile uint32_t hw_pwr[4], volatile uint32_t hw_clip[4])
{
    for (unsigned lane = 0u; lane < RXDFE_NUM_LANES; lane++) {
        if (!(g_rx_active_mask & (1u << lane))) {
            hw_pwr[lane] = 0u;
            hw_clip[lane] = 0u;
            continue;
        }
        hw_pwr[lane] = fpvos_l1c_rxdfe_hw_power(S2_REG32(RXDFE_HWPWR_REG(lane)));
        uint32_t widx = S2_REG32(rxdfe_lane_base(lane) + 0xc0u);
        uint32_t slot = (widx - 1u) & (RXDFE_STAT_SLOTS - 1u);
        hw_clip[lane] = g_rx_stat_ring[lane][slot][11];
    }
}

/* Measure genuine 12-bit mean I^2+Q^2 across the most recent completed 1 ms block in
 * IQ_RING_BASE (128 strided samples, ~1.5 us on 390 MHz CM7). Hardware RXDFE_POWER clamps to
 * full-scale 0x007fe002 when ChFIR is bypassed; reading IQ_RING gives exact post-DCOC power. */
static void rxdfe_measure_power(volatile uint32_t pwr_out[4])
{
    for (unsigned a = 0u; a < 4u; a++) pwr_out[a] = 0u;
    if (g_rx_active_mask == 0u || g_rx_ring_len == 0u || g_rx_block_bytes < 1024u) return;

    if (g_rx_door2_en) {
        uint32_t wr = S2_REG32(DOOR2_WR_CNT) - g_rx_door2_wr0;
        uint32_t pos = wr % DOOR2_RING_WORDS;
        uint32_t back = 11200u;
        uint32_t idx = (pos >= back) ? (pos - back) : (DOOR2_RING_WORDS - (back - pos));
        const uint32_t step = 87u; /* 128 strided samples across the last 1 ms block */
        for (unsigned a = 0u; a < 4u; a++) {
            uint64_t s = 0u;
            uint32_t cur_idx = idx;
            uint32_t base = g_rx_ring_base + a * DOOR2_LANE_STRIDE;
            for (uint32_t k = 0u; k < 128u; k++) {
                const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(base + cur_idx * 4u);
                s += fpvos_l1c_iq16_pwr_sample(p[0], p[1]);
                cur_idx += step;
                if (cur_idx >= DOOR2_RING_WORDS) cur_idx -= DOOR2_RING_WORDS;
            }
            pwr_out[a] = fpvos_l1c_mean_power_iq16(s);
        }
        return;
    }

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

    if (g_rx_door2_en) {
        uint32_t wr0 = S2_REG32(DOOR2_WR_CNT), wr1 = wr0;
        uint32_t advanced = 0u;
        for (uint32_t iter = 0u; iter < 500u; iter++) {
            rxdfe_poll((uint32_t *)0, &wr1);
            for (volatile uint32_t d = 0u; d < 64u; d++) cm7_nop();
            if ((uint32_t)(wr1 - wr0) >= 512u && iter >= 40u) { advanced = 1u; break; }
        }
        if (!advanced) return 0;
        const uint32_t n_samps = 256u;
        uint32_t pos = (wr1 - g_rx_door2_wr0) % DOOR2_RING_WORDS;
        uint32_t idx = (pos >= n_samps) ? (pos - n_samps) : (DOOR2_RING_WORDS - (n_samps - pos));
        for (unsigned a = 0u; a < 4u; a++) {
            int32_t si = 0, sq = 0;
            uint32_t cur_idx = idx;
            uint32_t base = g_rx_ring_base + a * DOOR2_LANE_STRIDE;
            for (uint32_t k = 0u; k < n_samps; k++) {
                const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(base + cur_idx * 4u);
                si += p[0]; sq += p[1];
                if (++cur_idx >= DOOR2_RING_WORDS) cur_idx = 0u;
            }
            mean_i[a] = si / 256;
            mean_q[a] = sq / 256;
        }
        return 1;
    }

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
    rxdfe_door2_stop();
    g_rx_door2_en = 0u;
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
