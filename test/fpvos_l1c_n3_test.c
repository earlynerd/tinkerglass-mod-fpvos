/*
 * fpvos_l1c_n3_test.c — Runs the standalone L1C's RF driver (dsp/m7/l1c/rfic.c, rxdfe.c) on the host against mocked
 * registers, for both boards. Modelled on OpenOFDM's test/n3_l1c_test.c (MIT).
 *
 *   cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -Iinclude -DS2_BOARD_N3 test/fpvos_l1c_n3_test.c -o t && ./t
 *   the first again with -DN3_TX_LIVE, for the transmit driver, which an N3 image that only receives leaves out
 *   cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -Iinclude test/fpvos_l1c_n3_test.c -o t && ./t
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#if defined(N3_TX_LIVE) || !defined(S2_BOARD_N3)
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

static struct { uint32_t addr, val; } regs[2048];
static unsigned n_regs;
/* One SPI write, with the amplifier pins as they were when it was sent. */
static struct wr { uint8_t port, bank, reg, val, amps; } wrs[6000];
static unsigned n_wrs;
static uint8_t bank_of[2];
static int tx_window_touched, tx_dac_touched, tx_other_lane, spi_fail, lb_auto_done;
#if defined(N3_TX_LIVE) || !defined(S2_BOARD_N3)
static int g_tables_mapped;
#endif

static uint32_t *slot(uint32_t addr)
{
    for (unsigned i = 0; i < n_regs; i++)
        if (regs[i].addr == addr) return &regs[i].val;
    regs[n_regs].addr = addr;
    regs[n_regs].val = 0u;
    return &regs[n_regs++].val;
}

static unsigned in_stop, lane_resets, door2_early; /* Door 2 touched by rxdfe_stop() while the lanes can still bring samples */

static int temps_alive; /* the AP converts: each read of a sensor's counter finds a new one */

static uint32_t *mock32(uint32_t addr)
{
    if (in_stop && (addr == 0x500130f0u || addr == 0x500130f4u)) lane_resets++;
    if (in_stop && (addr & 0xffffff00u) == 0x52110000u) {
        int on = lane_resets < 2u; /* reset and released */
        for (unsigned l = 0; l < 4u; l++) on |= *slot(0x520410a0u + 0x1000u * l) != 0u;
        door2_early += (unsigned)on;
    }
    if (lb_auto_done && (addr == 0x520410bcu || addr == 0x520420bcu ||
                         addr == 0x520430bcu || addr == 0x520440bcu)) *slot(addr) = 1u;
    if (temps_alive && addr >= 0x200001c4u && addr <= 0x200001ccu) (*slot(addr))++; /* FPVOS_L1C_TEMP_LOCAL + 4..0xc */
    /* TXDFE (0x52080000..0x5209ffff) and TXBRP_TOP (0x520b0000..0x520b0fff): receiver setup must not touch these. */
    if ((addr >= 0x52080000u && addr <= 0x5209ffffu) ||
        (addr >= 0x520b0000u && addr <= 0x520b0fffu)) tx_window_touched = 1;
    /* what belongs to TX lanes 2 and 3 */
    if ((addr >= 0x52088000u && addr <= 0x5208ffffu) || (addr >= 0x480580a8u && addr <= 0x480580acu) ||
        (addr >= 0x48059600u && addr <= 0x480597ffu)) tx_other_lane = 1;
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
#undef TG_S2DSP_TX_LIVE
#undef TG_S2DSP_FEM_5G_TX
#undef TG_S2DSP_FEM_5G_TX_CH1
#undef TG_S2DSP_FEM_5G_TX_BOTH
#undef TG_S2DSP_TXDFE_5G_LANE
#undef TG_S2DSP_TXDFE_5G_MMIO
#undef TG_S2DSP_AFE_TX_5G_MMIO
#ifdef N3_TX_LIVE
#define TG_S2DSP_TX_LIVE 1
#else
#define TG_S2DSP_TX_LIVE 0
#endif
#define TG_S2DSP_FEM_5G_TX 20
#define TG_S2DSP_FEM_5G_TX_CH1 160
#define TG_S2DSP_FEM_5G_TX_BOTH 180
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
#if defined(N3_TX_LIVE) || !defined(S2_BOARD_N3)
#include "../dsp/m7/l1c/txdfe.c"
static volatile struct fpvos_l1c_hop g_no_hop; /* no change of channel is ordered */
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
#ifdef N3_TX_LIVE
    CHECK(tx_dac_touched && *slot(0x480580a0u) == 1u && *slot(0x480580a4u) == 1u);
    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t afe = 0x48059400u + k * 0x100u;
        for (uint32_t off = 0x00u; off <= 0x14u; off += 4u) CHECK(*slot(afe + off) == 0u); /* off at idle */
        CHECK(*slot(afe + 0x80u) == 0u && *slot(afe + 0x84u) == 0u);
    }
#else
    CHECK(!tx_dac_touched);
#endif
    CHECK(!tx_other_lane);
    for (uint32_t i = 0; i < 31u; i++) CHECK(*slot(0x400050d0u + 4u * i) == 0x00010060u);
#else
    CHECK(tx_dac_touched && *slot(0x480580a8u) == 1u && *slot(0x480580acu) == 1u);
    CHECK(*slot(0x400050d0u) == 0x00010060u && *slot(0x400050d4u) == 0x00010060u);
#endif

    /* The reset pulse: the Goggles 3 clears this pin register first, the N3 leaves it as it has run. */
    reset();
    *slot(0x5200c810u) = 0xa5u;
    rfic_hw_power_reset();
#ifdef S2_BOARD_N3
    CHECK(*slot(0x5200c810u) == 0xa5u);
#else
    CHECK(*slot(0x5200c810u) == 0u);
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
    memset(g_lna_byp_trim, 0, sizeof(g_lna_byp_trim));
    start(0x0fu, 20);
    CHECK(*slot(BANK1_REG) == 0x4bu && *slot(BANK2_REG) == 0x03u);
    check_seq(0x2a030001u, 0x00000001u, 0x294b0001u);
    /* Both fold-up antennas are 0: a start of the receiver, at every change of width, leaves them */
    g_fem_rx_b2 = 0u;
    check_seq(0x2a000001u, 0x00000001u, 0x294b0001u);
    g_fem_rx_b2 = 0x03u;

    /* Entering bypass: external LNA is bypassed BEFORE RFIC gain rises (+18 dB), avoiding ADC saturation. */
    n_wrs = 0;
    set_all(-11);
    CHECK(*slot(BANK1_REG) == 0xd8u);
    for (uint32_t a = 0; a < 4u; a++) {
        const struct wr *w = gain_write(a);
        CHECK(w && w->val == byte_of(-11 + 18) && w->amps == 0xd8u);
    }
    check_seq(0x2a030001u, 0x00000001u, 0x29d80001u);

    /* Exiting bypass: RFIC gain drops FIRST while LNA is still bypassed, then LNA re-enables. */
    n_wrs = 0;
    set_all(11);
    CHECK(*slot(BANK1_REG) == 0x4bu);
    for (uint32_t a = 0; a < 4u; a++) {
        const struct wr *w = gain_write(a);
        CHECK(w && w->val == byte_of(11) && w->amps == 0xd8u);
    }

    /* SPI timeout while exiting bypass leaves external LNAs safely bypassed. */
    set_all(-11);
    spi_fail = 1;
    uint8_t s_hi[4] = { step_of(11), step_of(11), step_of(11), step_of(11) };
    CHECK(rfic_set_gain_steps(0x0fu, s_hi) == FPVOS_L1C_TIMEOUT);
    CHECK(*slot(BANK1_REG) == 0xd8u);
    spi_fail = 0;
    CHECK(rfic_set_gain_steps(0x0fu, s_hi) == FPVOS_L1C_OK);
    CHECK(*slot(BANK1_REG) == 0x4bu);

    /* amt.bin LNA-bypass trims apply when bypassed, LNA-on trims when ON. */
    const int8_t tr_on[4]  = { -1, 0, 1, -2 };
    const int8_t tr_byp[4] = { -4, -3, -2, -5 };
    rfic_set_rx_trim(tr_on);
    rfic_set_lna_byp_trim(tr_byp);
    n_wrs = 0;
    set_all(-3);
    CHECK(*slot(BANK1_REG) == 0xd8u);
    for (uint32_t a = 0; a < 4u; a++) {
        uint8_t want_idx = fpvos_l1c_vstep_to_lut(step_of(-3), tr_byp[a], 0u);
        CHECK(gain_write(a) && gain_write(a)->val == fpvos_l1c_gain_lut_byte(want_idx));
    }
    n_wrs = 0;
    set_all(11);
    CHECK(*slot(BANK1_REG) == 0x4bu);
    for (uint32_t a = 0; a < 4u; a++) {
        uint8_t want_idx = fpvos_l1c_vstep_to_lut(step_of(11), tr_on[a], 1u);
        CHECK(gain_write(a) && gain_write(a)->val == fpvos_l1c_gain_lut_byte(want_idx));
    }
    memset(g_rx_gain_trim, 0, sizeof(g_rx_gain_trim));
    memset(g_lna_byp_trim, 0, sizeof(g_lna_byp_trim));

    /* 6-antenna physical amt.bin trim mapping follows Bank 2 SPDT bits (L0=ANT4, L1=ANT5, L2=ANT0/2, L3=ANT1/3). */
    const int8_t tr6_on[6]  = { -1, 2, -3, 4, 1, -2 };
    const int8_t tr6_byp[6] = { -4, -5, -2, -3, -1, -6 };
    rfic_set_rx_trim6(tr6_on, tr6_byp);
    g_fem_rx_b2 = 0x00u; /* fold-ups: ANT0/ANT1 */
    rfic_sync_lane_trims_from_b2();
    CHECK(g_rx_gain_trim[0] == 1 && g_rx_gain_trim[1] == -2 && g_rx_gain_trim[2] == -1 && g_rx_gain_trim[3] == 2);
    CHECK(g_lna_byp_trim[0] == -1 && g_lna_byp_trim[1] == -6 && g_lna_byp_trim[2] == -4 && g_lna_byp_trim[3] == -5);
    g_fem_rx_b2 = 0x03u; /* nose pair: ANT2/ANT3 */
    rfic_sync_lane_trims_from_b2();
    CHECK(g_rx_gain_trim[0] == 1 && g_rx_gain_trim[1] == -2 && g_rx_gain_trim[2] == -3 && g_rx_gain_trim[3] == 4);
    CHECK(g_lna_byp_trim[0] == -1 && g_lna_byp_trim[1] == -6 && g_lna_byp_trim[2] == -2 && g_lna_byp_trim[3] == -3);
    /* Retune preserves g_fem_rx_b2 (e.g. 0x00 fold-ups) rather than clobbering it. */
    g_fem_rx_b2 = 0x00u;
    start(0x0fu, 20);
    CHECK(*slot(BANK2_REG) == 0x00u && g_rx_gain_trim[2] == -1 && g_rx_gain_trim[3] == 2);
    g_rx_trim6_valid = 0u;
    memset(g_rx_gain_trim, 0, sizeof(g_rx_gain_trim));
    memset(g_lna_byp_trim, 0, sizeof(g_lna_byp_trim));
}
#endif

#ifdef N3_TX_LIVE
/* The transmit driver on the N3: lane 0, the chip of antennas 0/1, and the amplifiers back to what the gain wants. */
static void test_n3_tx(void)
{
    reset();
    /* Unified TXDFE init: clocks enabled, IRQs masked, DPD/TX-FIR tables zeroed on both lanes. */
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        uint32_t mmio = TXDFE_MMIO_OF(TXDFE_LANE + ch);
        *slot(mmio + 0x0500u) = 0xa5u;
        *slot(mmio + 0x2900u) = 0xa5u;
    }
    (void)txdfe2_init();
    CHECK(*slot(0x50013164u) == 0x000f0000u && *slot(0x50013030u) == 0x000f8000u);
    CHECK(*slot(0x50013054u) == 0x008f8000u && *slot(0x50013058u) == 0x008f8000u);
    for (uint32_t off = 0x10u; off <= 0x38u; off += 0x14u) CHECK(*slot(TXDFETOP_MMIO + off) == 0x0fffffffu);
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        uint32_t mmio = TXDFE_MMIO_OF(TXDFE_LANE + ch);
        CHECK(*slot(mmio + 0x0500u) == 0u && *slot(mmio + 0x2900u) == 0u);
    }
    CHECK(!tx_other_lane);
    CHECK(*slot(0x500130d8u) == 7u && *slot(0x500130dcu) == 7u);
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
}

#define SHM_CMD  ((struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR)
#define SHM_TD   ((volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_ADDR)
#define DAC_REG  (AFE_TX2_MMIO + 0x04u)
#define DAC1_REG 0x48059500u /* antenna 1's */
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

/* What the AP writes: both amplifiers, and the chip in 0.1 C. */
static void temps(int pa0, int pa1, int die_d10)
{
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x00u) = FPVOS_L1C_TEMP_MAGIC;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x10u) = (uint32_t)pa0;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x14u) = (uint32_t)pa1;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x18u) = (uint32_t)die_d10;
}

static void wr32(uint8_t *p, uint32_t v)
{
    for (uint32_t i = 0; i < 4u; i++) p[i] = (uint8_t)(v >> (8u * i));
}

/* Tables in the stock format, where the loader puts them. Band 4's gain codes go as the N3's do: 0x41 at +12.5 dBm,
 * then 0x15 down to 0x00 from +12 to +6, and shifted down digitally below that. */
static void tables(void)
{
    if (!g_tables_mapped) {
        void *p = mmap((void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR, 0xb000u, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
        CHECK(p == (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR);
        if (p != (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR) return;
        g_tables_mapped = 1;
    }
    uint8_t *pwr = (uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
    uint8_t *rf  = (uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
    uint8_t *amt = (uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
    memset(pwr, 53, 8192u); /* +26.5 dBm */
    for (uint32_t i = 0; i < 79u; i++) {
        const uint32_t code  = i <= 45u ? 0xc0u - i * (0xc0u - 0x41u) / 45u : i <= 58u ? (58u - i) * 0x15u / 12u : 0x10u;
        const uint32_t shift = i <= 58u ? 0u : i < 70u ? 1u : 2u;
        wr32(rf + FPVOS_TX_RFNV_GAIN_TBL + 4u * 0x13cu + 4u * i, (shift << 28) | code);
    }
    for (uint32_t i = 0; i < 23u; i++) rf[FPVOS_TX_RFNV_TEMP_CURVE + 4u * 46u + 2u * i] = (uint8_t)(int8_t)(-50 + 5 * (int)i);
    amt[FPVOS_TX_AMT_FLAGS_OFF] = 0x80u;
}

/* What join asks for: the block, then a power in half dBm on antenna 0 at 5800 MHz. */
static void power(uint32_t region, int32_t req_hdb)
{
    static struct fpvos_l1c_tx_tlm t;
    CHECK(tx_pwr_init(region, 62, &t) == FPVOS_L1C_OK);
    CHECK(tx_pwr_set(5800000u, (2u << 4) | ((uint32_t)(uint8_t)req_hdb << 16), 0u, &t) == FPVOS_L1C_OK);
}

/* A receiving goggles with nothing on the air. */
static void oneshot_reset(volatile struct fpvos_l1c_mbox *mb, uint32_t mask, int32_t db)
{
    reset();
    memset((void *)mb, 0, sizeof *mb);
    memset((void *)(uintptr_t)0x733f8000u, 0, 0x1000u);
    g_tx_active = g_tx_inited = g_tx_from_sched = 0u;
    g_tx_hot = 0u;
    memset(&g_tx_therm_watch, 0, sizeof g_tx_therm_watch);
    temps_alive = 1;
    temps(45, 44, 500);
    tx_read_temps(0);
    tables();
    fpvos_tx_duty_reset(&g_tx_duty);
    g_tx_held = 0u;
    g_tx_thermal_ms = 0u;
    power(FPVOS_TX_REGION_CE, 24); /* +12 dBm: the code 0x15 */
    start(mask, db);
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
    CHECK(shm == (void *)(uintptr_t)0x733f8000u);
    if (shm != (void *)(uintptr_t)0x733f8000u) return;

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

        /* what the sequencer got: the printed program, with the present receive pins at its end */
        uint32_t on = 0u, n = 0u, prog = 0u;
        for (uint32_t i = 0u; i < 20u; i++) { /* the gain is the solved one */
            const int gain = k_spi[i] >> 8 == 0x17u || k_spi[i] >> 8 == 0x3fu;
            CHECK(*slot(MDM_SEQ0_SPI + 4u * i) == (gain ? (k_spi[i] & ~0xffu) | 0x15u : k_spi[i]));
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

    /* refusals */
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
    SHM_CMD->spi_words[7] = 0x1680u; /* a gain above the limit */
    check_refused(mb, 0xe000002au);
    arm(0u); /* a dry run must switch nothing */
    check_refused(mb, 0xe000002bu);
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
    volatile struct fpvos_l1c_mbox *mb = &box;
    struct fpvos_sched *sc = SCHED_SHM;
    void *shm = mmap((void *)(uintptr_t)0x733f8000u, 0x1000u, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    CHECK(shm == (void *)(uintptr_t)0x733f8000u);
    if (shm != (void *)(uintptr_t)0x733f8000u) return;

    /* 0: nothing on the air, 1: the program still waits to switch the amplifier on, 2: it is on */
    for (uint32_t at = 0u; at < 3u; at++) {
        sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
        const uint32_t rx = g_fem_rx_b1;

        /* fed: never trips */
        for (uint32_t ms = 0u; ms < 1000u; ms++) {
            if (ms % 50u == 0u) sc->heartbeat++;
            tx_on_1khz_tick(mb, NULL);
        }
        CHECK(sc->enable == FPVOS_SCHED_MAGIC && sc->wd_trips == 0u && mb->tx_wd_trips == 0u);
        sc->heartbeat++;
        tx_on_1khz_tick(mb, NULL);

        for (uint32_t ms = 0u; ms < FPVOS_SCHED_HB_MAX; ms++) tx_on_1khz_tick(mb, NULL);
        CHECK(sc->enable == FPVOS_SCHED_MAGIC && sc->wd_trips == 0u);
        if (at) {
            tx_poll_sched(mb, &g_no_hop);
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
            sc->slot[sc->consume_seq & 1u].seq = sc->consume_seq;
            sc->slot[sc->consume_seq & 1u].state = FPVOS_SLOT_READY;
            TIMER(PLAY_AT + ms * FPVOS_SCHED_TICKS_SF);
            tx_on_1khz_tick(mb, NULL);
            tx_poll_completion(mb);
            tx_poll_sched(mb, &g_no_hop);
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
                tx_on_1khz_tick(mb, NULL);
            }
            tx_poll_sched(mb, &g_no_hop);
            CHECK(sc->fires == fires + n && g_tx_active == n && *slot(DAC_REG) == n);
            if (!n) tx_on_1khz_tick(mb, NULL);
            CHECK(sc->enable == (n ? FPVOS_SCHED_MAGIC : 0u));
        }
    }
    munmap(shm, 0x1000u);
}

/* The gain writes, ch0 and ch1, among what the sequencer got. */
static int sent_gain(uint32_t gain)
{
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < 20u; i++) {
        const uint32_t w = *slot(MDM_SEQ0_SPI + 4u * i);
        if (w >> 8 != 0x17u && w >> 8 != 0x3fu) continue;
        if ((w & 0xffu) != gain) return 0;
        n++;
    }
    return n >= 1u;
}

/* The AP's reading, then the 100 ms in which the monitor acts on it, as on the Goggles 3. */
static void heat(volatile struct fpvos_l1c_mbox *mb, int pa0, int pa1, int die_d10)
{
    temps(pa0, pa1, die_d10);
    for (uint32_t ms = 0u; ms < 100u; ms++) tx_on_1khz_tick(mb, NULL);
    tx_dac_touched = 0; /* the monitor's safe-off writes it */
}

/* Heat, and sensors that cannot be read: nothing is sent, and what was wrong has to be gone again first. */
static void test_n3_heat(void)
{
    static struct fpvos_l1c_mbox box;
    static struct fpvos_l1c_tx_tlm tlm;
    volatile struct fpvos_l1c_mbox *mb = &box;
    struct fpvos_sched *sc = SCHED_SHM;
    void *shm = mmap((void *)(uintptr_t)0x733f8000u, 0x1000u, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    CHECK(shm == (void *)(uintptr_t)0x733f8000u);
    if (shm != (void *)(uintptr_t)0x733f8000u) return;

    /* one shot: each sensor at its limit, a sensor at fault, no mailbox */
    static const int bad[6][3] = { { 85, 44, 500 }, { 45, 85, 500 }, { 45, 44, 950 },
                                   { -99, 44, 500 }, { 45, -99, 500 }, { 45, 44, -999 } };
    for (uint32_t i = 0u; i < 7u; i++) {
        oneshot_reset(mb, 0x03u, 45);
        if (i < 6u) {
            heat(mb, bad[i][0], bad[i][1], bad[i][2]);
        } else {
            *slot(FPVOS_L1C_TEMP_LOCAL) = 0u;
            for (uint32_t ms = 0u; ms < 100u; ms++) tx_on_1khz_tick(mb, NULL);
            tx_dac_touched = 0;
        }
        arm(1u);
        check_refused(mb, 0xe000002au);
    }
    oneshot_reset(mb, 0x03u, 45);
    heat(mb, 84, 84, 949); /* just under */
    arm(1u);
    tx_poll_oneshot(mb);
    CHECK(SHM_CMD->status == 1u && mb->tx_fires == 1u && sent_gain(0u));

    /* the step before the cutoff: at 80 C 6 dB under the power sent, at the cap or far below it, for one shots and replies */
    for (uint32_t far = 0u; far < 2u; far++) {
    uint32_t cool = 0u;
    for (uint32_t hot = 0u; hot < 2u; hot++) {
        for (uint32_t reply = 0u; reply < 2u; reply++) {
            if (reply) sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
            else oneshot_reset(mb, 0x03u, 45);
            power(FPVOS_TX_REGION_FCC, far ? 24 : 53);
            heat(mb, 79 + (int)hot, 44, 500);
            if (reply) {
                tx_poll_sched(mb, &g_no_hop);
                CHECK(sc->fires == 1u);
            } else {
                arm(1u);
                tx_poll_oneshot(mb);
                CHECK(SHM_CMD->status == 1u);
            }
            if (!hot) cool = g_tx_sol_ch[0].gain_idx;
            CHECK(g_tx_sol_ch[0].gain_idx == cool + 12u * hot && sent_gain(g_tx_sol_ch[0].rfic_tx_gain));
        }
    }
    }

    /* replies: none while hot, the rhythm goes on, and they come back below the lower limit by themselves */
    sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
    temps(85, 44, 500);
    for (uint32_t ms = 0u; ms < 100u; ms++) tx_on_1khz_tick(mb, &tlm);
    CHECK(tlm.magic == FPVOS_L1C_TX_TLM_MAGIC && tlm.temp_flags == 7u && (tlm.temps_word & 0xffu) == 85u);
    const uint32_t next = sc->next_tx;
    tx_poll_sched(mb, &g_no_hop);
    CHECK(sc->fires == 0u && !g_tx_active && *slot(DAC_REG) == 0u && sc->enable == FPVOS_SCHED_MAGIC);
    CHECK(sc->next_tx != next && sc->consume_seq == 0u && sc->slot[0].state == FPVOS_SLOT_READY && mb->tx_rejects == 1u); /* the monitor's one, for the hold */
    temps(82, 44, 500); /* under the cutoff, not yet under 80 */
    sc->heartbeat++;
    for (uint32_t ms = 0u; ms < 100u; ms++) tx_on_1khz_tick(mb, &tlm);
    sc->anchor_tx = PLAY_AT + 60000u;
    sc->anchor_gen++;
    tx_poll_sched(mb, &g_no_hop);
    CHECK(sc->fires == 0u && !g_tx_active);
    temps(79, 44, 500);
    sc->heartbeat++;
    for (uint32_t ms = 0u; ms < 100u; ms++) tx_on_1khz_tick(mb, &tlm);
    sc->anchor_tx = PLAY_AT + 60000u;
    sc->anchor_gen++;
    tx_poll_sched(mb, &g_no_hop);
    CHECK(sc->fires == 1u && g_tx_active == 1u && (tlm.temp_flags & 4u) == 0u);

    /* the AP stops converting: off after a second, whatever the last reading said */
    sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
    temps_alive = 0;
    for (uint32_t ms = 0u; ms < 1200u; ms++) {
        if (ms % 50u == 0u) sc->heartbeat++;
        tx_on_1khz_tick(mb, &tlm);
    }
    sc->anchor_tx = PLAY_AT + 60000u;
    sc->anchor_gen++;
    tx_poll_sched(mb, &g_no_hop);
    CHECK(sc->fires == 0u && !g_tx_active && sc->enable == FPVOS_SCHED_MAGIC && (tlm.temp_flags & 5u) == 4u);
    tx_dac_touched = 0; /* the monitor's safe-off wrote it */
    arm(1u);
    check_refused(mb, 0xe000002au);
    munmap(shm, 0x1000u);
}
#endif

#ifdef N3_TX_LIVE
/* The solver on the N3, as on the Goggles 3: the block's cap and the table decide the gain, and what was solved goes out. */
static void test_n3_solver(void)
{
    static struct fpvos_l1c_mbox box;
    volatile struct fpvos_l1c_mbox *mb = &box;
    void *shm = mmap((void *)(uintptr_t)0x733f8000u, 0x1000u, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    CHECK(shm == (void *)(uintptr_t)0x733f8000u);
    if (shm != (void *)(uintptr_t)0x733f8000u) return;

    for (uint32_t v = 0u; v < 2u; v++) { /* +12 dBm, then all the tables allow */
        const int32_t req = v ? 53 : 24;
        oneshot_reset(mb, 0x03u, 45);
        power(FPVOS_TX_REGION_FCC, req);
        const uint32_t code = g_tx_sol_ch[0].rfic_tx_gain;
        CHECK(v ? code > 0x41u : code == 0x15u);
        arm(1u);
        tx_poll_oneshot(mb);
        CHECK(SHM_CMD->status == 1u && sent_gain(code));
        sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
        power(FPVOS_TX_REGION_FCC, req);
        tx_poll_sched(mb, &g_no_hop);
        CHECK(SCHED_SHM->fires == 1u && sent_gain(code));
    }

    /* nothing solved, or tables that do not pass: nothing is sent */
    for (uint32_t v = 0; v < 2u; v++) {
        oneshot_reset(mb, 0x03u, 45);
        if (v) g_tx_blobs_mask = 0x03u;
        else g_tx_pwr_solved = 0u;
        arm(1u);
        check_refused(mb, 0xe000002au);
        sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
        if (v) g_tx_blobs_mask = 0x03u;
        else g_tx_pwr_solved = 0u;
        tx_poll_sched(mb, &g_no_hop);
        CHECK(SCHED_SHM->fires == 0u && !g_tx_active && SCHED_SHM->enable == 0u);
    }
    munmap(shm, 0x1000u);
}
#endif

#ifdef N3_TX_LIVE
/* join's program for both antennas, and the L1C's choice of ANT0, ANT1 or both out of it: only the chosen one's DAC, chain, lane and
 * pins, at its own solved gain, and all of it off again at once. */
static void test_n3_antennas(void)
{
    static const uint32_t spi[24] = { 0x0780u, 0x7c00u, 0x2000u, 0x2800u, 0x1700u, 0x160fu, 0x1007u, 0x166bu, 0x3f00u, 0x3e0fu,
                                      0x3807u, 0x3e6bu, 0x0780u, 0x7c00u, 0x1000u, 0x160fu, 0x3800u, 0x3e0fu, 0x2001u, 0x217du,
                                      0x217cu, 0x2801u, 0x297du, 0x297cu };
    static const uint32_t desc[19] = { 0x383c0028u, 0x27u, 1u, 1u, 1u, 1u, 0x92500000u, 0x29b40001u, 0x38b00001u, 0x30310a8cu,
                                       0x38b0cf8bu, 0x303001eau, 0x9250000cu, 0x360u, 0x294b0001u, 0xau, 0x10000000u, 1u, 1u };
    static const uint32_t pins[4] = { 0u, 0x14u, 0xa0u, 0xb4u };
    static struct fpvos_l1c_mbox box;
    static struct fpvos_l1c_tx_tlm t;
    volatile struct fpvos_l1c_mbox *mb = &box;
    struct fpvos_sched *sc = SCHED_SHM;
    void *shm = mmap((void *)(uintptr_t)0x733f8000u, 0x1000u, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    CHECK(shm == (void *)(uintptr_t)0x733f8000u);
    uint32_t *buf = mmap((void *)(uintptr_t)0x73100000u, 0x3c000u, PROT_READ | PROT_WRITE,
                         MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0); /* the replies' samples */
    CHECK(buf == (void *)(uintptr_t)0x73100000u);
    if (shm != (void *)(uintptr_t)0x733f8000u || buf != (void *)(uintptr_t)0x73100000u) return;

    /* cm: what is chosen; bad 1: antenna 1's power was not solved, 2: the pins of another choice, 3: too hot */
    for (uint32_t v = 0u; v < 12u; v++) {
        const uint32_t cm = 1u + v % 3u, bad = v / 3u;
        sched_start(mb, FPVOS_SCHED_F_LIVE | FPVOS_SCHED_F_WAIT);
        for (uint32_t i = 0u; i < 24u; i++) SHM_CMD->spi_words[i] = spi[i];
        for (uint32_t i = 0u; i < 19u; i++) SHM_CMD->desc_words[i] = desc[i];
        SHM_CMD->spi_cnt = 24u;
        SHM_CMD->desc_cnt = 19u;
        CHECK(tx_route_set(5800000u, (uint8_t)cm, 1u, 1, 24, &t) == FPVOS_L1C_BAD_ARG); /* there is no ANT2 to switch to */
        CHECK(tx_route_set(5800000u, (uint8_t)cm, 0u, 1, 24, &t) == FPVOS_L1C_OK && (g_tx_pwr_solved & cm) == cm);
        const uint32_t rx = g_fem_rx_b1;
        if (bad == 1u) g_tx_pwr_solved &= ~cm;
        if (bad == 2u) for (uint32_t i = 0u; i < 19u; i++) if (desc[i] == 0x29b40001u) SHM_CMD->desc_words[i] = 0x29b70001u;
        if (bad == 3u) {
            temps(45, 91, 500); /* only antenna 1's amplifier: stops either */
            for (uint32_t ms = 0u; ms < 100u; ms++) {
                sc->heartbeat++;
                tx_on_1khz_tick(mb, &t);
            }
        }
        tx_dac_touched = 0;
        tx_poll_sched(mb, &g_no_hop);
        if (bad == 2u) { /* the choice writes the pins itself, so the wrong ones never go out */
            CHECK(sc->fires == 1u);
        } else if (bad) {
            CHECK(sc->fires == 0u && !g_tx_active && *slot(DAC_REG) == 0u && *slot(DAC1_REG) == 0u && *slot(BANK1_REG) == rx);
            continue;
        }
        CHECK(sc->fires == 1u && g_tx_active == 1u && !tx_other_lane);
        CHECK(*slot(DAC_REG) == (cm & 1u) && *slot(DAC1_REG) == cm >> 1);
        uint32_t got = 0u, npins = 0u, nrx = 0u, first = 0u;
        for (uint32_t i = 0u; i < 24u; i++) {
            const uint32_t w = *slot(MDM_SEQ0_SPI + 4u * i);
            if (w == 0x1007u) got |= 1u;
            if (w == 0x3807u) got |= 2u;
            if (w >> 8 == 0x17u && (cm & 1u)) CHECK((w & 0xffu) == g_tx_sol_ch[0].rfic_tx_gain);
            if (w >> 8 == 0x3fu && (cm & 2u)) CHECK((w & 0xffu) == g_tx_sol_ch[1].rfic_tx_gain);
        }
        for (uint32_t r = 0u; r < n_regs; r++) { /* the pins, wherever the sequencer's program is */
            if (regs[r].val == (0x29000001u | pins[cm] << 16)) npins++;
            if (regs[r].val == (0x29000001u | rx << 16)) nrx++;
            for (uint32_t o = 1u; o <= 3u; o++) if (o != cm && regs[r].val == (0x29000001u | pins[o] << 16)) first++;
        }
        CHECK(got == cm && npins == 1u && nrx >= 1u && first == 0u);
        /* both at once: antenna 1 a little later than antenna 0, so that they do not cancel; alone: not shifted */
        const uint32_t at1 = g_txdfe_cfg_ring[1][0][33] & 0x3ffffu, at0 = SHM_TD[33] & 0x3ffffu;
        if (cm & 2u) CHECK(cm == 3u ? at1 > at0 && at1 <= at0 + 8u : at1 == at0);
        tx_force_safe_off();
        CHECK(*slot(DAC_REG) == 0u && *slot(DAC1_REG) == 0u && *slot(BANK1_REG) == rx);
        CHECK(last(1u, 0u, 0x10u) == 0 && last(1u, 0u, 0x38u) == 0);
        g_tx_active = 0u;
    }
    CHECK(tx_route_set(5800000u, 0u, 0u, 0, 0, &t) == FPVOS_L1C_OK);
    munmap(buf, 0x3c000u);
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

static void test_rx_tx_window_mock(void)
{
    reset();
    (void)mock32(0x5207fffcu);
    (void)mock32(0x520a0000u);
    (void)mock32(0x520afffcu);
    (void)mock32(0x520b1000u);
    CHECK(!tx_window_touched);
    (void)mock32(0x52080000u);
    CHECK(tx_window_touched);
    reset();
    (void)mock32(0x520b0000u);
    CHECK(tx_window_touched);
    reset();
    (void)mock32(0x520b0ffcu);
    CHECK(tx_window_touched);
}

/* Door 2 stopped ahead of the lanes can keep its error through every start after that */
static void test_lanes_stop_before_door2(void)
{
    static const uint32_t rates[] = { FPVOS_L1C_RATE_44M8, FPVOS_L1C_RATE_22M4 };
    for (unsigned i = 0; i < 4u; i++) {
        reset();
        CHECK(rxdfe_start(i & 1u ? 0x0fu : 0x03u, rates[i >> 1], 0u, 0u, i & 1u) == FPVOS_L1C_OK);
        CHECK(g_rx_door2_en == (i & 1u));
        *slot(0x52110018u) = 0u;
        lane_resets = door2_early = 0;
        in_stop = 1;
        rxdfe_stop();
        in_stop = 0;
        CHECK(lane_resets == 2u && door2_early == 0u);
        CHECK(*slot(0x521100d0u) == 0u && *slot(0x521100d8u) == 1u && *slot(0x52110018u) == 0x0fu && g_rx_door2_en == 0u);
    }
}

#if defined(N3_TX_LIVE) || !defined(S2_BOARD_N3)
static void wr32_u(uint8_t *p, uint32_t v)
{
    for (uint32_t i = 0; i < 4u; i++) p[i] = (uint8_t)(v >> (8u * i));
}

static void tables_u(void)
{
    if (!g_tables_mapped) {
        void *p = mmap((void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR, 0xb000u, PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
        CHECK(p == (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR);
        if (p != (void *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR) return;
        g_tables_mapped = 1;
    }
    uint8_t *pwr = (uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
    uint8_t *rf  = (uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
    uint8_t *amt = (uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
    memset(pwr, 53, 8192u);
    for (uint32_t i = 0; i < 79u; i++) {
        const uint32_t code  = i <= 45u ? 0xc0u - i * (0xc0u - 0x41u) / 45u : i <= 58u ? (58u - i) * 0x15u / 12u : 0x10u;
        const uint32_t shift = i <= 58u ? 0u : i < 70u ? 1u : 2u;
        wr32_u(rf + FPVOS_TX_RFNV_GAIN_TBL + 4u * 0x13cu + 4u * i, (shift << 28) | code);
    }
    for (uint32_t i = 0; i < 23u; i++) rf[FPVOS_TX_RFNV_TEMP_CURVE + 4u * 46u + 2u * i] = (uint8_t)(int8_t)(-50 + 5 * (int)i);
    amt[FPVOS_TX_AMT_FLAGS_OFF] = 0x80u;
}

static void temps_u(int pa0, int pa1, int die_d10)
{
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x00u) = FPVOS_L1C_TEMP_MAGIC;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x10u) = (uint32_t)pa0;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x14u) = (uint32_t)pa1;
    *slot(FPVOS_L1C_TEMP_LOCAL + 0x18u) = (uint32_t)die_d10;
}

/* Unified TX RF cal (resonator + TX LPF), tx_cal_set, and PA-OFF loopback on both TX lanes (G3 & N3). */
static void test_unified_tx_cal_and_loopback(void)
{
    static struct fpvos_l1c_mbox mb;
    static struct fpvos_l1c_tx_tlm tlm;
    memset(&mb, 0, sizeof mb);
    memset(&tlm, 0, sizeof tlm);
    mb.center_khz = 5839500u;

    /* 1. tx_pwr_set applies TX resonator + RC-calibrated TX LPF on physical SPI port 1 on BOTH boards. */
    reset();
    g_tx_pwr_solved = 0u;
    g_tx_active = g_tx_inited = 0u;
    g_tx_hot = 0u;
    memset(&g_tx_therm_watch, 0, sizeof g_tx_therm_watch);
    temps_alive = 1;
    temps_u(45, 44, 500);
    tx_read_temps(0);
    tables_u();
    CHECK(tx_pwr_init(FPVOS_TX_REGION_CE, 62, &tlm) == FPVOS_L1C_OK);
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        n_wrs = 0u;
        g_tx_pwr_solved = 0u;
        uint32_t packed = ch | (2u << 4) | (20u << 16);
        CHECK(tx_pwr_set(5800000u, packed, 0u, &tlm) == FPVOS_L1C_OK);
        CHECK(g_tx_sol_ch[ch].tx_lane == TXDFE_LANE + ch);
        uint8_t tx_bank = ch ? 0x08u : 0x03u;
        CHECK(last(1u, tx_bank, 0x45u) >= 0 && last(1u, tx_bank, 0x41u) >= 0);
        CHECK(last(1u, 9u, 0x45u) >= 0 && last(1u, 2u, 0x40u) >= 0);
        CHECK(last(1u, 0u, 0x10u) == 0 && last(1u, 0u, 0x38u) == 0);
    }

    /* 2. tx_cal_set accepts TXDFE_LANE..TXDFE_LANE+1, rejects out-of-range lane, and patches desc. */
    CHECK(tx_cal_set(TXDFE_LANE | ((FPVOS_TX_CAL_IQMC_EN | FPVOS_TX_CAL_DC_EN) << 8),
                     (0x0810u << 16) | ((uint16_t)-12), (25u) | ((uint32_t)(uint16_t)-30 << 16), &tlm) == FPVOS_L1C_OK);
    CHECK(tx_cal_set((TXDFE_LANE + 1u) | (FPVOS_TX_CAL_DC_EN << 8), 0x0800u << 16, 0x00010002u, &tlm) == FPVOS_L1C_OK);
    CHECK(tx_cal_set((TXDFE_LANE ^ 2u) | (FPVOS_TX_CAL_DC_EN << 8), 0x0800u << 16, 0u, &tlm) == FPVOS_L1C_BAD_ARG);
    uint32_t td[TXDFE_DESC_WORDS];
    memset(td, 0, sizeof td);
    td[16] = 0x0080u | (1u << 9) | (1u << 11) | (1u << 12);
    fpvos_tx_desc_apply_cal(td, 0x40u, &g_tx_cal[0]);
    CHECK((td[16] & 0x1ffu) == 0x40u && (td[16] & (1u << 9)) == 0u && (td[16] & (1u << 12)) == 0u);
    CHECK((td[19] & 0x0fffu) == ((uint32_t)(-12) & 0x0fffu));
    CHECK(td[26] == ((4u << 28) | 0x0810u));
    CHECK(td[27] == (((uint32_t)25u & 0x0fffu) | (((uint32_t)(-30) & 0x0fffu) << 16)));

    /* 3. tx_run_loopback runs on both TX lanes with PA strictly OFF and paired RXDFE mask. */
    reset();
    g_tx_active = g_tx_inited = 0u;
    lb_auto_done = 1;
    CHECK(tx_run_loopback((TXDFE_LANE ^ 2u), 0x000007d0u, 0u, &mb, &tlm) == FPVOS_L1C_BAD_ARG);
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        uint32_t ln = TXDFE_LANE + ch;
        uint32_t a0 = ln | (0x46u << 8) | (1u << 18); /* dcoc_byp=1 */
        uint32_t a1 = 2000u | (0x2fau << 16);
        *slot(BANK1_REG) = 0x57u; /* must be cleared to 0x00 before/during/after */
        CHECK(tx_run_loopback(a0, a1, 0u, &mb, &tlm) == FPVOS_L1C_OK);
        CHECK(*slot(BANK1_REG) == 0u && ((tlm.tx_lpf_cap >> 16) & 0xffu) == 0u);
        CHECK(g_rx_active_mask == (0x03u << TXDFE_LANE));
        CHECK(*slot(TXDFE_MMIO_OF(ln) + 0x64u) == 2u);
        CHECK(tx_run_loopback(ln | (1u << 17), 0u, 0u, &mb, &tlm) == FPVOS_L1C_OK); /* do_stop */
        CHECK(*slot(BANK1_REG) == 0u && last(1u, 0u, 0x10u) == 0 && last(1u, 0u, 0x38u) == 0);
    }
#ifdef S2_BOARD_N3
    CHECK(!tx_other_lane);
#endif
    lb_auto_done = 0;
}
#endif

int main(void)
{
    test_rx_tx_window_mock();
    test_cold_boot();
    test_spi_ports_and_registers();
    test_other_paths();
    test_lanes_stop_before_door2();
#ifdef S2_BOARD_N3
    test_amplifiers();
    test_bypass_trim();
#ifdef N3_TX_LIVE
    test_n3_tx();
    test_n3_oneshot();
    test_n3_watchdog();
    test_n3_heat();
    test_n3_solver();
    test_n3_antennas();
    test_unified_tx_cal_and_loopback();
    test_tx_gain_limit();
#endif
#else
    test_goggles3_pins();
    test_unified_tx_cal_and_loopback();
#endif
    if (fails) {
        fprintf(stderr, "%s: %d checks failed\n", BOARD, fails);
        return 1;
    }
    printf("%s: L1C RF driver checks passed\n", BOARD);
    return 0;
}
