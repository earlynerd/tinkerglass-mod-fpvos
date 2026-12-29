/*
 * fpvos_l1c_n3_test.c — Runs the standalone L1C's RF driver (dsp/m7/l1c/rfic.c, rxdfe.c) on the host against mocked
 * registers, for both boards. Modelled on OpenOFDM's test/n3_l1c_test.c (MIT).
 *
 *   cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -Iinclude -DS2_BOARD_N3 test/fpvos_l1c_n3_test.c -o t && ./t
 *   the first again with -DN3_TX_OFF, for the receive-only build (tx_live = 0)
 *   cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -Iinclude test/fpvos_l1c_n3_test.c -o t && ./t
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#if defined(S2_BOARD_N3) && !defined(N3_TX_OFF)
#define N3_TEST_TX 1
#include <sys/mman.h>
#endif

/* Replace the Cortex-M7 header before the driver sees it. */
#define FPVOS_S2_CM7_H
static inline void cm7_nop(void) {}
static inline void cm7_dsb(void) {}
static inline void cm7_isb(void) {}
static inline void cm7_dmb(void) {}

static uint32_t *mock32(uint32_t addr);
#define S2_REG32(a) (*mock32((uint32_t)(a)))
#define S2_REG16(a) (*(volatile uint16_t *)mock32((uint32_t)(a)))
#define S2_REG8(a)  ((void)(a), (uint8_t)0x31u) /* RC calibration done, code 17 */

#define SPI0      0x52008800u
#define SPI1      0x52009000u
#define BANK1_REG 0x5200c814u
#define BANK2_REG 0x5200c818u
#define SEQ_RAM   0x5200d000u

static struct { uint32_t addr, val; } regs[1024];
static unsigned n_regs;
/* One SPI write, with the amplifier pins as they were when it was sent. */
static struct wr { uint8_t port, bank, reg, val, amps; } wrs[6000];
static unsigned n_wrs;
static uint8_t bank_of[2];
static int tx_window_touched, tx_dac_touched, tx_other_lane, spi_fail;

static uint32_t *slot(uint32_t addr)
{
    for (unsigned i = 0; i < n_regs; i++)
        if (regs[i].addr == addr) return &regs[i].val;
    regs[n_regs].addr = addr;
    regs[n_regs].val = 0u;
    return &regs[n_regs++].val;
}

static uint32_t *mock32(uint32_t addr)
{
    if (addr >= 0x52080000u && addr <= 0x5209ffffu) tx_window_touched = 1;
    /* what belongs to TX lanes 1..3 */
    if ((addr >= 0x52084000u && addr <= 0x5208cfffu) || (addr >= 0x480580a4u && addr <= 0x480580acu) ||
        (addr >= 0x48059500u && addr <= 0x480597ffu)) tx_other_lane = 1;
    /* TX DAC clock gates and the AFE_TX lanes */
    if ((addr >= 0x480580a0u && addr <= 0x480580acu) || (addr >= 0x48059400u && addr <= 0x480597ffu)) tx_dac_touched = 1;
    if (addr == 0x48058180u && *slot(0x48058100u) == 1u) *slot(addr) = 1u; /* the AFE PLL locks once enabled */
    if (addr == SPI0 + 0x44u || addr == SPI1 + 0x44u) {
        /* The status poll: the data register now holds the word just sent. */
        uint32_t port = addr == SPI1 + 0x44u;
        uint32_t w = *slot(addr - 0x44u + 0x14u);
        if (spi_fail) {
            *slot(addr) = 0u;
            return slot(addr);
        }
        if (!(w & 0x8000u)) {
            struct wr e = { (uint8_t)port, bank_of[port], (uint8_t)(w >> 8), (uint8_t)w, (uint8_t)*slot(BANK1_REG) };
            if (n_wrs < sizeof(wrs) / sizeof(wrs[0])) wrs[n_wrs++] = e;
            if (e.reg == 0x7cu) bank_of[port] = e.val;
        }
        *slot(addr) = 0x6u;
    }
    return slot(addr);
}

#include "../gen/tg_fpvos_contract.h"
#ifdef S2_BOARD_N3 /* the checked-in header is the Goggles 3's; these are contract.json's for the N3 */
#undef TG_S2DSP_BOARD_N3
#undef TG_S2DSP_TX_LIVE
#undef TG_S2DSP_TX_SAFE_GAIN_MAX
#undef TG_S2DSP_FEM_5G_TX
#undef TG_S2DSP_TXDFE_5G_LANE
#undef TG_S2DSP_TXDFE_5G_MMIO
#undef TG_S2DSP_AFE_TX_5G_MMIO
#define TG_S2DSP_BOARD_N3 1
#ifdef N3_TX_OFF
#define TG_S2DSP_TX_LIVE 0
#else
#define TG_S2DSP_TX_LIVE 1
#endif
#define TG_S2DSP_TX_SAFE_GAIN_MAX 21
#define TG_S2DSP_FEM_5G_TX 20
#define TG_S2DSP_TXDFE_5G_LANE 0
#define TG_S2DSP_TXDFE_5G_MMIO 1376260096
#define TG_S2DSP_AFE_TX_5G_MMIO 1208325120
#endif
#include "../include/fpvos_l1c_lite.h"
#include "../include/fpvos_rx_gain.h"
#include "../dsp/m7/l1c/rfic.c"

/* The receive lanes' driver, for the pin commands of its start; its DC functions are replaced below. */
#define rxdfe_set_dcoc_bypass real_set_dcoc_bypass
#define rxdfe_measure_dc      real_measure_dc
#include "../dsp/m7/l1c/rxdfe.c"
#undef rxdfe_set_dcoc_bypass
#undef rxdfe_measure_dc
#ifdef N3_TEST_TX
#include "../dsp/m7/l1c/txdfe.c"
#endif

static void rxdfe_set_dcoc_bypass(int b) { (void)b; }
static int rxdfe_measure_dc(uint32_t m, int32_t i[4], int32_t q[4])
{
    (void)m;
    memset(i, 0, 4 * sizeof(*i));
    memset(q, 0, 4 * sizeof(*q));
    return 1;
}

static int fails;
#define CHECK(c)                                                             \
    do {                                                                     \
        if (!(c)) {                                                          \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
            fails++;                                                         \
        }                                                                    \
    } while (0)

#ifdef S2_BOARD_N3
#define BOARD "N3"
#define PHYS(logical) ((logical) ^ 1u)
#else
#define BOARD "Goggles 3"
#define PHYS(logical) (logical)
#endif

static void reset(void)
{
    n_regs = n_wrs = 0;
    bank_of[0] = bank_of[1] = 0;
    spi_fail = tx_window_touched = tx_dac_touched = tx_other_lane = 0;
    g_rfic_awake[0] = g_rfic_awake[1] = 0;
    memset(g_rx_gain_trim, 0, sizeof(g_rx_gain_trim));
    memset(g_gain_idx, 0, sizeof(g_gain_idx));
    memset(g_gain_byte, 0, sizeof(g_gain_byte));
    g_fem_rx_b1 = g_fem_rx_b2 = 0u;
    *slot(0x48058180u) = 1u;
}

/* The last value written to an RF register, or -1. */
static int last(uint32_t port, uint8_t bank, uint8_t reg)
{
    int v = -1;
    for (unsigned i = 0; i < n_wrs; i++)
        if (wrs[i].port == port && wrs[i].bank == bank && wrs[i].reg == reg) v = wrs[i].val;
    return v;
}

/* The gain register of one antenna, on the chip it should be on. */
static const struct wr *gain_write(uint32_t ant)
{
    const struct wr *r = NULL;
    for (unsigned i = 0; i < n_wrs; i++)
        if (wrs[i].port == PHYS(ant >> 1) && wrs[i].bank == 0 && wrs[i].reg == ((ant & 1u) ? 0x2du : 0x25u)) r = &wrs[i];
    return r;
}

static uint8_t step_of(int32_t db) { return fpvos_l1c_gain_db_to_step(db, 0); }
static uint8_t byte_of(int32_t db) { return fpvos_l1c_gain_lut_byte(step_of(db)); }

static void start(uint32_t mask, int32_t db)
{
    const uint32_t pll[4] = { 0x0731u, 0x0664u, 0x0589u, 0x04cbu };
    uint8_t s[4] = { step_of(db), step_of(db), step_of(db), step_of(db) };
    uint32_t chk[2] = { 0u, 0u };
    CHECK(rfic_start_band4(mask, 0x0a5du, pll, 0x10000u, s, chk) == FPVOS_L1C_OK);
}

static void set_all(int32_t db)
{
    uint8_t s[4] = { step_of(db), step_of(db), step_of(db), step_of(db) };
    CHECK(rfic_set_gain_steps(0x0fu, s) == FPVOS_L1C_OK);
}

static void check_no_tx(void)
{
    static const uint8_t tx_en[] = { 0x08u, 0x10u, 0x38u, 0x40u };
    for (unsigned i = 0; i < n_wrs; i++) {
        for (unsigned k = 0; k < 4; k++) CHECK(!(wrs[i].bank == 0 && wrs[i].reg == tx_en[k] && wrs[i].val != 0));
        /* Banks 3 and 8 are the transmit side of the resonators. */
        CHECK(!((wrs[i].bank == 3 || wrs[i].bank == 8) && wrs[i].reg == 0x45u && wrs[i].val != 0));
    }
    CHECK(!tx_window_touched);
}

static void test_cold_boot(void)
{
    reset();
    *slot(0x48058180u) = 0u;
    CHECK(rfic_init_afe_clocks() == 1);
    CHECK(*slot(0x48058204u) == 8u && *slot(0x48058200u) == 1u);
#ifdef S2_BOARD_N3
#ifdef N3_TEST_TX
    CHECK(tx_dac_touched && *slot(0x480580a0u) == 1u);
    for (uint32_t off = 0x00u; off <= 0x14u; off += 4u) CHECK(*slot(0x48059400u + off) == 0u); /* off at idle */
    CHECK(*slot(0x48059480u) == 0u && *slot(0x48059484u) == 0u);
#else
    CHECK(!tx_dac_touched);
#endif
    CHECK(!tx_other_lane);
    for (uint32_t i = 0; i < 31u; i++) CHECK(*slot(0x400050d0u + 4u * i) == 0x00010060u);
#else
    CHECK(tx_dac_touched);
    /* Goggles 3 cold-boot RF GPIO & RFIC pad IOMUX init (0x400050d0..0x40005148) */
    CHECK(*slot(0x400050d0u) == 0x00010060u && *slot(0x400050d4u) == 0x00010060u);
#endif
}

static void test_spi_ports_and_registers(void)
{
    for (uint32_t ant = 0; ant < 4u; ant++) {
        reset();
        start(1u << ant, 20);
        for (uint32_t port = 0; port < 2u; port++) {
            const int ours = port == PHYS(ant >> 1);
            CHECK((last(port, 0, (ant & 1u) ? 0x28u : 0x20u) == 1) == ours);
        }
        CHECK(gain_write(ant) && gain_write(ant)->val == byte_of(20));
        check_no_tx();
    }

    reset();
    start(0x0fu, 20);
    const struct fpvos_band4_rf_cal rf = fpvos_l1c_band4_rf_lookup(0x0a5du);
    const int hi = (rf.rxfe_t12 & 0x0f) << 3;
    for (uint32_t port = 0; port < 2u; port++) {
        CHECK(last(port, 5, 0x41u) == (0x04 | hi));
#ifdef S2_BOARD_N3
        CHECK(last(port, 6, 0x41u) == (0x02 | hi));
#else
        CHECK(last(port, 6, 0x41u) == (0x04 | hi));
#endif
    }
    check_no_tx();
}

/* Every SPI helper goes through the same port map: the RC calibration of logical port 0, and the stop. */
static void test_other_paths(void)
{
    reset();
    uint32_t rc = 0u;
    CHECK(rfic_measure_rc_port(0u, &rc) == FPVOS_L1C_OK && rc == 17u);
    for (unsigned i = 0; i < n_wrs; i++) CHECK(wrs[i].port == PHYS(0u));

    reset();
    start(0x0fu, 20);
    rfic_stop_all(0x0fu);
    for (uint32_t port = 0; port < 2u; port++) CHECK(last(port, 0, 0x20u) == 0 && last(port, 0, 0x28u) == 0);
    CHECK(*slot(BANK1_REG) == 0u);
    check_no_tx();
}

static void check_seq(uint32_t w1, uint32_t w2, uint32_t w3)
{
    rxdfe_fire_start_seq(0x0fu);
    CHECK(*slot(SEQ_RAM + 4u) == w1 && *slot(SEQ_RAM + 8u) == w2 && *slot(SEQ_RAM + 12u) == w3);
}

#ifdef S2_BOARD_N3
static void test_amplifiers(void)
{
    reset();
    start(0x0fu, 20);
    CHECK(*slot(BANK1_REG) == 0x4bu && *slot(BANK2_REG) == 0x02u);
    check_seq(0x21000001u, 0x21030001u, 0x294b0001u);

    set_all(1); /* between the thresholds: stays on */
    CHECK(*slot(BANK1_REG) == 0x4bu);

    set_all(-3); /* bypassed: the chip gives 18 dB more */
    CHECK(*slot(BANK1_REG) == 0xd8u);
    for (uint32_t a = 0; a < 4u; a++) {
        const struct wr *w = gain_write(a);
        CHECK(w && w->val == byte_of(15) && w->amps == 0xd8u); /* amplifier off before the gain went up */
    }
    check_seq(0x21000001u, 0x21030001u, 0x29d80001u);

    set_all(5); /* between the thresholds: stays bypassed */
    CHECK(*slot(BANK1_REG) == 0xd8u && gain_write(0)->val == byte_of(23));

    set_all(9);
    CHECK(*slot(BANK1_REG) == 0x4bu);
    for (uint32_t a = 0; a < 4u; a++) {
        const struct wr *w = gain_write(a);
        CHECK(w && w->val == byte_of(9) && w->amps == 0xd8u); /* amplifier on only after the gain went down */
    }

    /* one antenna alone */
    uint8_t s[4] = { step_of(9), step_of(9), step_of(-5), step_of(9) };
    CHECK(rfic_set_gain_steps(0x0fu, s) == FPVOS_L1C_OK);
    CHECK(*slot(BANK1_REG) == 0x4au && gain_write(2)->val == byte_of(13));

    /* a restart at low gain begins bypassed */
    start(0x0fu, -11);
    CHECK(*slot(BANK1_REG) == 0xd8u && gain_write(3)->val == byte_of(7));

    /* the factory trim is in the step, and does not count while bypassed */
    reset();
    const int8_t trim[4] = { -2, -2, -2, -2 };
    rfic_set_rx_trim(trim);
    start(0x01u, 20);
    s[0] = fpvos_l1c_gain_db_to_step(-3, -2);
    CHECK(rfic_set_gain_steps(0x01u, s) == FPVOS_L1C_OK);
    CHECK(*slot(BANK1_REG) == 0x18u && gain_write(0)->val == byte_of(15));

    /* a failed write leaves the amplifiers bypassed */
    reset();
    start(0x0fu, 20);
    set_all(-3);
    spi_fail = 1;
    s[0] = s[1] = s[2] = s[3] = step_of(11);
    CHECK(rfic_set_gain_steps(0x0fu, s) == FPVOS_L1C_TIMEOUT);
    CHECK(*slot(BANK1_REG) == 0xd8u);
    spi_fail = 0;
    CHECK(rfic_set_gain_steps(0x0fu, s) == FPVOS_L1C_OK);
    CHECK(*slot(BANK1_REG) == 0x4bu && gain_write(0)->val == byte_of(11));
    check_no_tx();
}

/* amt.bin's pair: first byte with the amplifier on, second with it bypassed. Synthetic values. */
static void test_bypass_trim(void)
{
    static uint8_t amt[0x700];
    int8_t on[4], byp[4];
    memset(amt, 0, sizeof amt);
    memset(amt + 0x7c, 20, 4);
    for (unsigned a = 0; a < 4u; a++) {
        amt[0x608u + a * 30u + 11u * 2u] = (uint8_t)-1;            /* 5839 MHz is bin 11 */
        amt[0x608u + a * 30u + 11u * 2u + 1u] = (uint8_t)-3;
    }
    CHECK(fpvos_l1c_parse_amt_trims_lna(amt, 5839u, 0, on) == 1 && fpvos_l1c_parse_amt_trims_lna(amt, 5839u, 1, byp) == 1);
    CHECK(on[0] == -1 && on[3] == -1 && byp[0] == -3 && byp[3] == -3);

    reset();
    rfic_set_rx_trim(on);
    rfic_set_lna_byp_trim(byp);
    start(0x0fu, 20);
    uint8_t s[4];
    memset(s, fpvos_l1c_gain_db_to_step(-3, -1), sizeof s);
    CHECK(rfic_set_gain_steps(0x0fu, s) == FPVOS_L1C_OK);
    /* 18 dB more for the amplifier's place, 6 dB for its trim; the on-trim drops out */
    for (uint32_t a = 0; a < 4u; a++) CHECK(gain_write(a) && gain_write(a)->val == byte_of(-3 + 18 + 6));
    CHECK(*slot(BANK1_REG) == 0xd8u);
    /* and a restart while weak writes the same */
    n_wrs = 0;
    start(0x0fu, -3);
    for (uint32_t a = 0; a < 4u; a++) CHECK(gain_write(a) && gain_write(a)->val == byte_of(-3 + 18 + 6 - 2));
    memset(g_lna_byp_trim, 0, sizeof(g_lna_byp_trim));
}
#else
static void test_goggles3_pins(void)
{
    reset();
    rfic_init_fem_defaults();
    start(0x0fu, 20);
    CHECK(*slot(BANK1_REG) == 0x4bu && *slot(BANK2_REG) == 0x03u);
    check_seq(0x21030001u, 0x21030001u, 0x294b0001u);
    set_all(-11);
    /* Goggles 3 also bypasses external FEM LNAs at <= -1 dB (0xd8) and compensates RFIC +18 dB */
    CHECK(*slot(BANK1_REG) == 0xd8u && gain_write(0)->val == byte_of(-11 + 18));
}
#endif

#ifdef N3_TEST_TX
static void stage_synthetic_tx_blobs(void)
{
    uint8_t *pwr = (uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
    uint8_t *rf  = (uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
    uint8_t *amt = (uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
    memset(pwr, 0, FPVOS_TX_PWR_BLOCK_BYTES);
    memset(rf,  0, FPVOS_TX_RFNV_BYTES);
    memset(amt, 0, FPVOS_TX_AMT_BYTES);

    for (uint32_t m = 0u; m < 10u; m++) {
        for (uint32_t c = 0u; c < 255u; c++) pwr[FPVOS_TX_PWR_B3_OFF + m * 255u + c] = 36u;
        for (uint32_t c = 0u; c < 150u; c++) pwr[FPVOS_TX_PWR_B4_OFF + m * 150u + c] = 25u;
        pwr[FPVOS_TX_PWR_B4_OFF + m * 150u + 0u]   = 0x9cu;
        pwr[FPVOS_TX_PWR_B4_OFF + m * 150u + 120u] = 0x9cu;
        for (uint32_t c = 0u; c < 50u; c++)  pwr[FPVOS_TX_PWR_B5_OFF + m * 50u + c]  = 32u;
    }
    for (uint32_t b = 3u; b <= 5u; b++) {
        uint8_t *gtbl = rf + FPVOS_TX_RFNV_GAIN_TBL + b * 0x13cu;
        for (uint32_t i = 0u; i < 79u; i++) {
            uint32_t rfic  = 0xc0u - (i * (0xc0u - 0x04u)) / 78u;
            uint32_t shift = (i < 60u) ? 0u : ((i < 70u) ? 1u : 2u);
            uint32_t v = (shift << 28) | rfic;
            gtbl[i * 4u + 0u] = (uint8_t)(v & 0xffu);
            gtbl[i * 4u + 1u] = (uint8_t)((v >> 8) & 0xffu);
            gtbl[i * 4u + 2u] = (uint8_t)((v >> 16) & 0xffu);
            gtbl[i * 4u + 3u] = (uint8_t)((v >> 24) & 0xffu);
        }
        rf[FPVOS_TX_RFNV_TEMP_EN + b] = 1u;
        for (uint32_t i = 0u; i < 23u; i++) {
            rf[FPVOS_TX_RFNV_TEMP_CURVE + b * 46u + i * 2u + 0u] = (uint8_t)(int8_t)(-50 + (int)i * 5);
            rf[FPVOS_TX_RFNV_TEMP_CURVE + b * 46u + i * 2u + 1u] = (uint8_t)(int8_t)(((int)i - 10) / 2);
        }
    }
    amt[FPVOS_TX_AMT_FLAGS_OFF] = 0x80u;
    for (uint32_t b = 3u; b <= 5u; b++) {
        for (uint32_t a = 0u; a < 4u; a++) {
            amt[FPVOS_TX_AMT_STEP_BASE + b * 8u + a] = 20u;
            amt[FPVOS_TX_AMT_TEMP_BASE + b * 16u + a * 2u + 0u] = 25u;
            amt[FPVOS_TX_AMT_TEMP_BASE + b * 16u + a * 2u + 1u] = 1u;
        }
    }
}

static uint32_t g_test_temp_seq;

static void set_l1c_temps(int16_t pa0, int16_t pa1, int16_t die_d10)
{
    uint32_t s = ++g_test_temp_seq;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x00u) = FPVOS_L1C_TEMP_MAGIC;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x10u) = (uint32_t)(int32_t)pa0;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x14u) = (uint32_t)(int32_t)pa1;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x18u) = (uint32_t)(int32_t)die_d10;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x04u) = s;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x08u) = s;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x0cu) = s;
}

static void solve_n3_tx_pwr(void)
{
    struct fpvos_l1c_tx_tlm tlm;
    stage_synthetic_tx_blobs();
    set_l1c_temps(35, 35, 450);
    g_tx_hot = 0u;
    g_tx_held = 0u;
    g_tx_thermal_ms = 0u;
    for (int i = 0; i < 3; i++) { g_tx_seq[i] = 0u; g_tx_stale[i] = 0u; }
    g_tx_duty_rejects = 0u;
    fpvos_tx_duty_reset(&g_tx_duty);
    CHECK(tx_pwr_init(FPVOS_TX_REGION_CE, 25, &tlm) == FPVOS_L1C_OK);
    /* ant=0, mode=2, mimo=0, papr=0, req=+10.0 dBm (20 hdb) */
    uint32_t packed = 0u | (2u << 4) | ((uint32_t)(uint8_t)20 << 16);
    CHECK(tx_pwr_set(5839000u, packed, 0u, &tlm) == FPVOS_L1C_OK);
    CHECK(g_tx_pwr_solved == 1u && g_tx_sol.tx_lane == 0u && g_tx_sol.spdt_b2 == 0u && g_tx_sol.fem_tx_b1 == 0x14u);
}

/* The transmit driver on the N3: lane 0, the chip of antennas 0/1, unified solver, loopback cal, and FEM restore. */
static void test_n3_tx(void)
{
    reset();
    (void)txdfe2_init();
    CHECK(!tx_other_lane);
    CHECK(*slot(0x500130d8u) == 3u && *slot(0x500130dcu) == 3u);
    CHECK(*slot(0x52081050u) == 1u && *slot(0x52083f00u + 63u * 4u) == fpvos_l1c_tx_ramp_tap(63u));

    const uint32_t spi[4] = { 0x0780u, 0x7c00u, 0x0780u, 0x1000u };
    const uint32_t tmpl[] = { 0x28u, 0x27u, 1u, 1u, 1u, 1u, 0x92000000u, FPVOS_SCHED_BANK1(0x14u), 0x38840000u | 100u,
                              0x30050a8cu, 0x300401eau, 0x92000002u, 144u, FPVOS_SCHED_BANK1(0x4bu), 0xau, 0x10000000u, 1u, 1u };
    const uint32_t n = sizeof tmpl / sizeof tmpl[0];
    uint32_t d[32];
    memcpy(d, tmpl, sizeof tmpl);
    g_fem_rx_b1 = 0u; /* not receiving: nothing to go back to */
    CHECK(!tx_n3_program(spi, 4u, d, n, 1, 2700u));
    g_fem_rx_b1 = 0x5bu; /* antenna 0 bypassed */
    CHECK(tx_n3_program(spi, 4u, d, n, 1, 2700u));
    CHECK(d[13] == FPVOS_SCHED_BANK1(0x5bu) && d[7] == FPVOS_SCHED_BANK1(0x14u));
    memcpy(d, tmpl, sizeof tmpl);
    CHECK(!tx_n3_program(spi, 4u, d, n, 0, 2700u)); /* a program with pins in it, sent as a dry run */
    d[7] = FPVOS_SCHED_BANK1(0x57u);
    CHECK(!tx_n3_program(spi, 4u, d, n, 1, 2700u));

    reset();
    start(0x0fu, 0);
    n_wrs = 0;
    *slot(BANK1_REG) = 0x14u;
    rfic_emergency_tx_off();
    CHECK(n_wrs > 0u);
    for (unsigned i = 0; i < n_wrs; i++) CHECK(wrs[i].port == 1u && wrs[i].amps != 0x14u);
    CHECK(*slot(BANK1_REG) == g_fem_rx_b1);

    /* Unified TX power solver on N3: 2 TX antennas (0..1) -> lanes 0..1, no Bank 2 SPDT, ant >= 2 rejected. */
    void *blobs = mmap((void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR, 0x10000u, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    CHECK(blobs == (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR);
    if (blobs == (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR) {
        stage_synthetic_tx_blobs();
        struct fpvos_tx_temps t_ok;
        fpvos_tx_temps_eval(35, 35, 450, &t_ok);
        const uint8_t *pwr = (const uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
        const uint8_t *rf  = (const uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
        const uint8_t *amt = (const uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
        struct fpvos_tx_pwr_query q = { .freq_khz = 5839000u, .ant_idx = 0u, .pwr_mode = 2u, .req_pwr_hdb = 20 };
        struct fpvos_tx_pwr_solution sol;
        fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
        CHECK(sol.reject_mask == 0u && sol.tx_lane == 0u && sol.spdt_b2 == 0u && sol.fem_tx_b1 == 0x14u);
        q.ant_idx = 1u;
        fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
        CHECK(sol.reject_mask == 0u && sol.tx_lane == 1u && sol.spdt_b2 == 0u && sol.fem_tx_b1 == 0xa0u);
        q.ant_idx = 2u;
        fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
        CHECK((sol.reject_mask & FPVOS_TX_REJ_BAD_ANT) != 0u);

        /* tx_cal_set accepts N3 lanes 0/1 and rejects G3 lane 2. */
        struct fpvos_l1c_tx_tlm tlm;
        CHECK(tx_cal_set(0u | (FPVOS_TX_CAL_DC_EN << 8), 0x08000000u, 0x00010002u, &tlm) == FPVOS_L1C_OK);
        CHECK(tx_cal_set(1u | (FPVOS_TX_CAL_DC_EN << 8), 0x08000000u, 0x00010002u, &tlm) == FPVOS_L1C_OK);
        CHECK(tx_cal_set(2u | (FPVOS_TX_CAL_DC_EN << 8), 0x08000000u, 0x00010002u, &tlm) == FPVOS_L1C_BAD_ARG);
        CHECK(tx_cal_set(0u, 0x08000000u, 0u, &tlm) == FPVOS_L1C_OK);

        /* rfic_apply_tx_rf_cal and rfic_tx_loopback_enter: lanes 0/1, physical SPI1, RX ADC lanes 0/1, PA OFF. */
        reset();
        uint8_t lpf_cap = 0u;
        CHECK(rfic_apply_tx_rf_cal(2u, &sol, 0u, &lpf_cap) == FPVOS_L1C_BAD_ARG);
        CHECK(rfic_apply_tx_rf_cal(0u, &sol, 0u, &lpf_cap) == FPVOS_L1C_OK);
        CHECK(n_wrs > 0u);
        for (unsigned i = 0u; i < n_wrs; i++) CHECK(wrs[i].port == 1u); /* physical SPI1 (logical port 0) */

        reset();
        const uint32_t pll[4] = { 0x0731u, 0x0664u, 0x0589u, 0x04cbu };
        uint32_t fem_b1 = 0xffu;
        CHECK(rfic_tx_loopback_enter(2u, 0x10u, 0, 5839500u, pll, 0, &fem_b1) == FPVOS_L1C_BAD_ARG);
        CHECK(rfic_tx_loopback_enter(0u, 0x10u, 0, 5839500u, pll, 0, &fem_b1) == FPVOS_L1C_OK);
        CHECK(fem_b1 == 0u && *slot(BANK1_REG) == 0u);
        CHECK(*slot(AFE_BASE + 0x1000u) == 1u && *slot(AFE_BASE + 0x1100u) == 1u);
        CHECK(*slot(AFE_BASE + 0x1200u) == 0u && *slot(AFE_BASE + 0x1300u) == 0u);
        for (unsigned i = 0u; i < n_wrs; i++) CHECK(wrs[i].port == 1u && wrs[i].amps == 0u);
        n_wrs = 0u;
        rfic_tx_loopback_exit();
        CHECK(n_wrs > 0u && *slot(BANK1_REG) == 0u);
        for (unsigned i = 0u; i < n_wrs; i++) CHECK(wrs[i].port == 1u);
        munmap(blobs, 0x10000u);
    }
}

#define SHM_CMD  ((struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR)
#define SHM_TD   ((volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_ADDR)
#define DAC_REG  (AFE_TX2_MMIO + 0x04u)
#define TIMER(lin) (*slot(BB_TIMER_0_REG) = fpvos_sched_bb28(lin))

/* The single burst as tx-cal --shots=1 --burst=1024 --tx-gain=0x00 stages it on an N3: its printed program, 5.6 MS/s. */
static const uint32_t k_spi[20] = { 0x0780u, 0x7c00u, 0x2000u, 0x2800u, 0x1700u, 0x160fu, 0x1007u, 0x166bu, 0x0780u, 0x7c00u,
                                    0x1000u, 0x160fu, 0x3800u, 0x3e0fu, 0x2001u, 0x217du, 0x217cu, 0x2801u, 0x297du, 0x297cu };
static const uint32_t k_desc[19] = { 0x383c0028u, 0x27u, 1u, 1u, 1u, 1u, 0x92300000u, 0x29140001u, 0x38840001u, 0x30050a8cu,
                                     0x3884cf8bu, 0x300401eau, 0x92500008u, 0x360u, 0x294b0001u, 0xau, 0x10000000u, 1u, 1u };
#define PLAY_AT  1000000u /* linear tick of the shot */

static void arm(uint32_t txdfe_en)
{
    struct l1c_rfc_cmd_shm *c = SHM_CMD;
    for (uint32_t i = 0; i < 20u; i++) c->spi_words[i] = k_spi[i];
    for (uint32_t i = 0; i < 19u; i++) c->desc_words[i] = k_desc[i];
    for (uint32_t i = 0; i < 36u; i++) SHM_TD[i] = 0u;
    SHM_TD[1] = 1u << 14;
    SHM_TD[12] = (uint32_t)(16.0 * 5.6e6 / 247.0e6 * 536870912.0 + 0.5);
    c->spi_cnt = 20u;
    c->desc_cnt = 19u;
    c->target_sf = 0u;
    c->status = 0u;
    c->txdfe_en = txdfe_en;
    c->arm_magic = L1C_RFC_ARM_MAGIC;
}

/* A receiving goggles with nothing on the air. */
static void oneshot_reset(volatile struct fpvos_l1c_mbox *mb, uint32_t mask, int32_t db)
{
    reset();
    memset((void *)mb, 0, sizeof *mb);
    memset((void *)(uintptr_t)0x733f8000u, 0, 0x1000u);
    g_tx_active = g_tx_inited = g_tx_from_sched = g_tx_fault = 0u;
    g_tx_blobs_mask = g_tx_pwr_solved = 0u;
    start(mask, db);
    solve_n3_tx_pwr();
    g_rx_timer_started = 1;
    *slot(BANK1_REG) = g_fem_rx_b1;
    tx_dac_touched = 0;
    TIMER(PLAY_AT);
}

/* Refused: the DAC and the sequencer were not touched, and nothing is left armed. */
static void check_refused(volatile struct fpvos_l1c_mbox *mb, uint32_t status)
{
    const uint32_t rejects = mb->tx_rejects;
    *slot(SEQ_RAM) = 0x5a5a5a5au;
    tx_poll_oneshot(mb);
    CHECK(SHM_CMD->status == status && SHM_CMD->arm_magic == 0u && !g_tx_active);
    CHECK(!tx_dac_touched && *slot(SEQ_RAM) == 0x5a5a5a5au && mb->tx_fires == 0u);
    CHECK(mb->tx_rejects == rejects + 1u);
}

static void test_n3_oneshot(void)
{
    static struct fpvos_l1c_mbox box;
    volatile struct fpvos_l1c_mbox *mb = &box;
    void *shm = mmap((void *)(uintptr_t)0x733f8000u, 0x1000u, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    void *blobs = mmap((void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR, 0x10000u, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    CHECK(shm == (void *)(uintptr_t)0x733f8000u && blobs == (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR);
    if (shm != (void *)(uintptr_t)0x733f8000u || blobs != (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR) return;

    /* antennas 0 and 1, as tx-cal tunes, and all four; amplifiers on and bypassed: the pins are never zero, so it always plays */
    static const uint32_t masks[2] = { 0x03u, 0x0fu };
    static const int32_t dbs[2] = { 45, -20 };
    for (uint32_t v = 0u; v < 4u; v++) {
        oneshot_reset(mb, masks[v & 1u], dbs[v >> 1]);
        set_all(dbs[v >> 1]);
        const uint32_t rx = g_fem_rx_b1;
        CHECK(rx != 0u && rx != 0x14u);
        arm(1u);
        tx_poll_oneshot(mb);
        CHECK(SHM_CMD->status == 1u && SHM_CMD->arm_magic == 0u && mb->tx_fires == 1u && mb->tx_rejects == 0u);
        CHECK(g_tx_active == 1u && *slot(DAC_REG) == 1u && !tx_other_lane);

        /* what the sequencer got: authoritative L1C-patched RFIC gain at index 4, and the present receive pins at its end */
        uint32_t on = 0u, n = 0u, prog = 0u;
        for (uint32_t i = 0u; i < 20u; i++) {
            const uint32_t want_spi = (i == 4u) ? (0x1700u | g_tx_sol.rfic_tx_gain) : k_spi[i];
            CHECK(*slot(MDM_SEQ0_SPI + 4u * i) == want_spi);
        }
        for (uint32_t i = 0u; i < 19u; i++) {
            const uint32_t w = *slot(SEQ_RAM + 4u * i);
            const uint32_t want = i == 0u ? 0x28u : i == 14u ? FPVOS_SCHED_BANK1(rx) : k_desc[i];
            CHECK(w == want);
            if (w == FPVOS_SCHED_BANK1(0x14u)) on++;
            if ((w >> 24) == 0x92u) prog += (((w >> 19) & 0x3fu) + 2u) * FPVOS_SCHED_SPI_WORD_TICKS;
            else if (w != 0x10000000u && (w >> 24) != 0x29u) prog += w & 0xffffu;
            n++;
        }
        CHECK(on == 1u && n == 19u);
        CHECK(*slot(MDM_SEQ0_CTRL + 0x10u) == 1u);

        /* the DAC stays until the program is over, and not 0.1 ms longer */
        const uint32_t dur = fpvos_sched_sub(g_tx_end_lin, PLAY_AT);
        CHECK(dur > prog && dur < prog + 12288u && dur < FPVOS_L1C_MAX_BURST_TICKS);

        /* armed again under the burst: waits */
        arm(1u);
        tx_poll_oneshot(mb);
        CHECK(SHM_CMD->status == 0u && mb->tx_fires == 1u);
        SHM_CMD->arm_magic = 0u;

        *slot(BANK1_REG) = 0x14u; /* on the air */
        TIMER(PLAY_AT + dur - 200u);
        tx_poll_completion(mb);
        CHECK(g_tx_active == 1u && *slot(DAC_REG) == 1u);
        *slot(BANK1_REG) = rx; /* the program's end */
        n_wrs = 0;
        TIMER(PLAY_AT + dur + 10u);
        tx_poll_completion(mb);
        CHECK(!g_tx_active && *slot(DAC_REG) == 0u && *slot(AFE_TX2_MMIO) == 0u);
        CHECK(mb->tx_done == 1u && mb->tx_wd_trips == 0u && n_wrs == 0u && *slot(BANK1_REG) == rx);
    }

    /* the program stalls with the amplifier on: found at its end, all off */
    oneshot_reset(mb, 0x03u, 45);
    arm(1u);
    tx_poll_oneshot(mb);
    CHECK(SHM_CMD->status == 1u);
    *slot(BANK1_REG) = 0x14u;
    n_wrs = 0;
    TIMER(g_tx_end_lin + 10u);
    tx_poll_completion(mb);
    CHECK(!g_tx_active && *slot(DAC_REG) == 0u && *slot(BANK1_REG) == g_fem_rx_b1 && *slot(MDM_SEQ0_CTRL + 0x10u) == 0u);
    CHECK(last(1u, 0u, 0x10u) == 0 && last(1u, 0u, 0x38u) == 0);
    CHECK(SHM_CMD->status == 0xe000002cu && mb->tx_wd_trips == 1u && mb->tx_done == 0u);

    /* STOP under a burst: the same, at once */
    oneshot_reset(mb, 0x03u, 45);
    arm(1u);
    tx_poll_oneshot(mb);
    *slot(BANK1_REG) = 0x14u;
    tx_force_safe_off();
    CHECK(!g_tx_active && *slot(DAC_REG) == 0u && *slot(BANK1_REG) == g_fem_rx_b1 && *slot(MDM_SEQ0_CTRL + 0x10u) == 0u);

    /* refusals: N3 program rules, SPI rules, and unified calibrated TX power/thermal/duty gates */
    oneshot_reset(mb, 0x03u, 45);
    arm(1u);
    SHM_CMD->desc_words[10] += 6000u; /* longer than what is sent */
    check_refused(mb, 0xe000002bu);
    arm(1u);
    SHM_CMD->desc_words[7] = FPVOS_SCHED_BANK1(0x57u); /* the Goggles 3's pins */
    check_refused(mb, 0xe000002bu);
    arm(1u);
    SHM_CMD->desc_words[14] = FPVOS_SCHED_BANK1(0x14u); /* never back to receive */
    check_refused(mb, 0xe000002bu);
    arm(1u);
    SHM_TD[12] = 0u; /* no rate */
    check_refused(mb, 0xe000002bu);
    arm(1u);
    SHM_CMD->spi_words[7] = 0x1680u; /* illegal bias word */
    check_refused(mb, 0xe000002au);
    arm(0u); /* a dry run must switch nothing */
    check_refused(mb, 0xe000002bu);

    /* Refused if TX power solver has not run */
    g_tx_pwr_solved = 0u;
    arm(1u);
    check_refused(mb, 0xe000002au);

    /* Refused on PA thermal cutoff (>= 85 C) */
    oneshot_reset(mb, 0x03u, 45);
    set_l1c_temps(86, 40, 600);
    tx_read_temps(0);
    arm(1u);
    check_refused(mb, 0xe000002au);

    /* Refused if AP thermal mailbox goes stale (10 x 100 ms ticks without seq advance) */
    oneshot_reset(mb, 0x03u, 45);
    for (int st = 0; st < 10; st++) tx_read_temps(1);
    CHECK(g_tx_temps.valid == 0u && g_tx_temps.cutoff == 1u);
    arm(1u);
    check_refused(mb, 0xe000002au);

    /* Refused on 50% sliding-window duty-cycle limit */
    oneshot_reset(mb, 0x03u, 45);
    g_tx_duty.sum_ticks = FPVOS_TX_DUTY_MAX_TICKS;
    arm(1u);
    check_refused(mb, 0xe000002au);
    CHECK(g_tx_duty_rejects == 1u);

    munmap(blobs, 0x10000u);
    munmap(shm, 0x1000u);
}

#define SCHED_SHM ((struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE)

/* The scheduler sending replies, the next one PLAY_AT + 60000 ticks, both slots ready. */
static void sched_start(volatile struct fpvos_l1c_mbox *mb, uint32_t flags)
{
    struct fpvos_sched *sc = SCHED_SHM;
    oneshot_reset(mb, 0x03u, 45);
    arm(0u);
    SHM_CMD->arm_magic = 0u; /* only its program is used */
    for (uint32_t k = 0u; k < 2u; k++) {
        for (uint32_t i = 0u; i < 36u; i++) sc->txdfe[k][i] = SHM_TD[i];
        sc->slot[k].seq = k;
        sc->slot[k].state = FPVOS_SLOT_READY;
    }
    sc->flags = flags;
    sc->period_q8 = 177227162u;
    sc->lat_total = 5320u;
    sc->burst_ticks = fpvos_txdfe_play_ticks(SHM_TD[1], SHM_TD[12]) + TXDFE_TAIL_TICKS_V;
    sc->anchor_tx = PLAY_AT + 60000u;
    sc->anchor_gen = 1u;
    sc->heartbeat = 1u;
    sc->enable = FPVOS_SCHED_MAGIC;
    tx_on_1khz_tick(mb, NULL); /* sees the first heartbeat */
}

/* The program on the goggles dies: its heartbeats end, and 200 ms later so must everything we send. */
static void test_n3_watchdog(void)
{
    static struct fpvos_l1c_mbox box;
    static struct fpvos_l1c_hop hop;
    volatile struct fpvos_l1c_mbox *mb = &box;
    struct fpvos_sched *sc = SCHED_SHM;
    void *shm = mmap((void *)(uintptr_t)0x733f8000u, 0x1000u, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    void *blobs = mmap((void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR, 0x10000u, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    CHECK(shm == (void *)(uintptr_t)0x733f8000u && blobs == (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR);
    if (shm != (void *)(uintptr_t)0x733f8000u || blobs != (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR) return;

    /* 0: nothing on the air, 1: the program still waits to switch the amplifier on, 2: it is on */
    for (uint32_t at = 0u; at < 3u; at++) {
        sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
        const uint32_t rx = g_fem_rx_b1;

        /* fed: never trips */
        for (uint32_t ms = 0u; ms < 1000u; ms++) {
            if (ms % 50u == 0u) { sc->heartbeat++; set_l1c_temps(35, 35, 450); }
            tx_on_1khz_tick(mb, NULL);
        }
        CHECK(sc->enable == FPVOS_SCHED_MAGIC && sc->wd_trips == 0u && mb->tx_wd_trips == 0u);
        sc->heartbeat++;
        set_l1c_temps(35, 35, 450);
        tx_on_1khz_tick(mb, NULL);

        for (uint32_t ms = 0u; ms < FPVOS_SCHED_HB_MAX; ms++) tx_on_1khz_tick(mb, NULL);
        CHECK(sc->enable == FPVOS_SCHED_MAGIC && sc->wd_trips == 0u);
        if (at) {
            tx_poll_sched(mb, &hop);
            CHECK(sc->fires == 1u && g_tx_active == 1u && *slot(DAC_REG) == 1u && *slot(MDM_SEQ0_CTRL + 0x10u) == 1u);
            CHECK(sc->slot[0].state == FPVOS_SLOT_PLAYING);
        }
        if (at == 2u) *slot(BANK1_REG) = 0x14u;
        n_wrs = 0;
        tx_on_1khz_tick(mb, NULL);
        CHECK(sc->enable == 0u && sc->wd_trips == 1u && mb->tx_wd_trips == 1u);
        CHECK(!g_tx_active && *slot(DAC_REG) == 0u && *slot(BANK1_REG) == rx && *slot(MDM_SEQ0_CTRL + 0x10u) == 0u);
        CHECK(last(1u, 0u, 0x10u) == 0 && last(1u, 0u, 0x38u) == 0);
        CHECK(sc->slot[0].state != FPVOS_SLOT_PLAYING);

        /* and it stays so, with replies ready and their time come */
        const uint32_t fires = sc->fires;
        for (uint32_t ms = 0u; ms < 1000u; ms++) {
            if (ms % 50u == 0u) set_l1c_temps(35, 35, 450);
            sc->slot[sc->consume_seq & 1u].seq = sc->consume_seq;
            sc->slot[sc->consume_seq & 1u].state = FPVOS_SLOT_READY;
            TIMER(PLAY_AT + ms * FPVOS_SCHED_TICKS_SF);
            tx_on_1khz_tick(mb, NULL);
            tx_poll_completion(mb);
            tx_poll_sched(mb, &hop);
        }
        CHECK(sc->fires == fires && !g_tx_active && *slot(DAC_REG) == 0u && *slot(BANK1_REG) == rx);
        CHECK(sc->wd_trips == 1u && sc->enable == 0u);

        /* The AP switches it on again by itself at every burst of a wide link: still nothing, not even before the next ms */
        for (uint32_t n = 0u; n < 2u; n++) {
            TIMER(PLAY_AT);
            sc->anchor_tx = PLAY_AT + 60000u;
            sc->anchor_gen++;
            sc->slot[sc->consume_seq & 1u].seq = sc->consume_seq;
            sc->slot[sc->consume_seq & 1u].state = FPVOS_SLOT_READY;
            sc->enable = FPVOS_SCHED_MAGIC;
            if (n) { /* the program is back */
                sc->heartbeat++;
                set_l1c_temps(35, 35, 450);
                tx_read_temps(0);
                tx_on_1khz_tick(mb, NULL);
            }
            tx_poll_sched(mb, &hop);
            CHECK(sc->fires == fires + n && g_tx_active == n && *slot(DAC_REG) == n);
            if (!n) tx_on_1khz_tick(mb, NULL);
            CHECK(sc->enable == (n ? FPVOS_SCHED_MAGIC : 0u));
        }
    }
    munmap(blobs, 0x10000u);
    munmap(shm, 0x1000u);
}
#endif

/* The radio's own power limit: 0x15, on the N3 as on the Goggles 3. */
static void test_tx_gain_limit(void)
{
    const uint32_t max = 0x15u;
    for (uint32_t v = 0u; v < 256u; v++) {
        const uint32_t ch0[2] = { 0x7c00u, 0x1700u | v }, ch1[2] = { 0x7c00u, 0x3f00u | v };
        CHECK(fpvos_sched_spi_safe(ch0, 2u) == (v <= max));
        CHECK(fpvos_sched_spi_safe(ch1, 2u) == (v <= max));
    }
}

int main(void)
{
    test_cold_boot();
    test_spi_ports_and_registers();
    test_other_paths();
#ifdef S2_BOARD_N3
    test_amplifiers();
    test_bypass_trim();
#ifdef N3_TEST_TX
    test_n3_tx();
    test_n3_oneshot();
    test_n3_watchdog();
    test_tx_gain_limit();
#endif
#else
    test_goggles3_pins();
#endif
    if (fails) {
        fprintf(stderr, "%s: %d checks failed\n", BOARD, fails);
        return 1;
    }
    printf("%s: L1C RF driver checks passed\n", BOARD);
    return 0;
}
