/* SPDX-License-Identifier: MIT */
/*
 * rfic.c — Cold-boot AFE 247 MHz PLL + 4x RX ADC + AFE_TX2 gate + 819 MHz DSP PLL,
 * dual-port RFIC0/RFIC1 Band 4 (5470..5970 MHz) RX + TX-ready bring-up, per-port RC cal,
 * amt.bin flatness trims, independent 4-antenna gain control, and analog DCOC calibration.
 */
#include "s2_cm7.h"
#include "../../../include/fpvos_l1c_lite.h"

#define AFE_BASE                  0x48058000u
#define AFE_PLL_EN_REG            0x48058100u
#define AFE_LOCK_REG              0x48058180u
#define PMU_AFE_HANDSHAKE         0x40004028u
#define RFIC_SPI_BASE             0x52008800u
#define RFIC_SPI_STRIDE           0x00000800u
#define RFIC_SPI_COMPANION        0x52100000u
#define RFIC_SPI_COMPANION_STRIDE 0x00001000u
#define SPI_WRITE_DONE            (1u << 1)
#define SPI_READ_DONE             (1u << 2)
#define SPI_POLL_LIMIT            4096u
#define RC_POLL_LIMIT             100u
#define RC_DONE                   (1u << 5)
#define SPI_CFG_WRITE             0x00000780u
#define SPI_CFG_READ              0x00c00781u

#define RF_GPIO_BANK1             0x5200c814u
#define RF_GPIO_BANK2             0x5200c818u

struct rfic_reg16_pair {
    uint16_t off;
    uint16_t val;
};

struct rfic_spi_port {
    uint32_t addr;
    uint32_t control;
};

static int      g_rfic_awake[2];
static uint32_t g_port_rc[2];
static uint32_t g_port_rc_valid;
static int8_t   g_rx_gain_trim[4];
static int8_t   g_lna_byp_trim[4];
#if !defined(S2_BOARD_N3)
static int8_t   g_rx_trim6_on[6];
static int8_t   g_rx_trim6_byp[6];
static uint8_t  g_rx_trim6_valid;
#endif
static uint8_t  g_gain_idx[4];
static uint8_t  g_gain_byte[4];
#if !defined(S2_BOARD_N3)
static uint8_t  g_fem_lna_on[4];
static uint32_t g_fem_active_mask;
#endif
static uint8_t  g_dcoc_cal[4][4];
static uint32_t g_dcoc_valid_mask;
static uint32_t g_fem_rx_b1;
static uint32_t g_fem_rx_b2;

#if defined(S2_BOARD_N3)
static void rfic_init_fem_defaults(void) {} /* rfic_start_band4() chooses them */
#else
/* Goggles 3 physical antenna index in amt.bin (0..5) for RXDFE lane (0..3) & Bank 2 SPDT state:
 *   Lane 0 (RFIC0 Ch0) -> ANT4 (headband #1, fixed RX-only)
 *   Lane 1 (RFIC0 Ch1) -> ANT5 (headband #2, fixed RX-only)
 *   Lane 2 (RFIC1 Ch0) -> ANT0 (b0=0, fold-up #1) / ANT2 (b0=1, nose #1)
 *   Lane 3 (RFIC1 Ch1) -> ANT1 (b1=0, fold-up #2) / ANT3 (b1=1, nose #2) */
static inline uint32_t rfic_g3_lane_phys_ant(uint32_t lane, uint32_t b2)
{
    if (lane == 0u) return 4u;
    if (lane == 1u) return 5u;
    if (lane == 2u) return (b2 & 0x01u) ? 2u : 0u;
    return (b2 & 0x02u) ? 3u : 1u;
}

static void rfic_sync_lane_trims_from_b2(void)
{
    if (!g_rx_trim6_valid) return;
    for (uint32_t l = 0u; l < 4u; l++) {
        uint32_t pa = rfic_g3_lane_phys_ant(l, g_fem_rx_b2);
        g_rx_gain_trim[l] = g_rx_trim6_on[pa];
        g_lna_byp_trim[l] = g_rx_trim6_byp[pa];
    }
}

static void rfic_init_fem_defaults(void)
{
    for (uint32_t a = 0u; a < 4u; a++) g_fem_lna_on[a] = 1u;
    g_fem_active_mask = 0x0fu;
    g_fem_rx_b1 = 0x4bu;
    g_fem_rx_b2 = 0x03u; /* default: headband (ANT4/5) + nose crossed pair (ANT2/3) */
    g_rx_trim6_valid = 0u;
}

static uint32_t rfic_fem_lna_mask(void)
{
    uint32_t m = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (g_fem_lna_on[a]) m |= (1u << a);
    }
    return m;
}
#endif

/* Forward declarations into rxdfe.c for closed-loop DCOC calibration. */
static void rxdfe_set_dcoc_bypass(int bypass);
static int  rxdfe_measure_dc(uint32_t ant_mask, int32_t mean_i[4], int32_t mean_q[4]);

static void rfic_delay_us(uint32_t us)
{
    for (volatile uint32_t i = 0u; i < us * 100u; i++) cm7_nop();
}

/* The N3's image holds no transmit code until the contract's tx_live says so. */
#if !defined(S2_BOARD_N3) || TG_S2DSP_TX_LIVE
#define RF_TX_BUILT 1
#else
#define RF_TX_BUILT 0
#endif
#define AFE_TXO ((uint32_t)TG_S2DSP_AFE_TX_5G_MMIO - AFE_BASE) /* the transmit lane's DAC block */

#if defined(S2_BOARD_N3)
/* The N3 as OpenOFDM drives it (MIT; its ant4u/hook/l1c/rfic.c and docs/N3-L1C-MAP.md).
 * Antennas 0/1 sit on SPI port 1 and antennas 2/3 on port 0; "port" elsewhere in this file stays the logical one. */
#define RF_SPI_PORT(logical) ((logical) ^ 1u)
#define RF_TX_LOGICAL_PORT   0u /* the chip of antennas 0/1 transmits */

/* 31 pads, not the Goggles 3's one. */
#define RF_N3_PINS_REG   0x400050d0u
#define RF_N3_PINS_COUNT 31u
#define RF_N3_PINS_GPIO  0x00010060u

static void rf_pins_apply(void)
{
    for (uint32_t i = 0u; i < RF_N3_PINS_COUNT; i++) S2_REG32(RF_N3_PINS_REG + 4u * i) = RF_N3_PINS_GPIO;
}

/* External receive amplifiers: one pin pattern per antenna with the amplifier on, one with it bypassed. It is bypassed
 * when the wanted gain falls to -1 dB and on again from +9 dB. While bypassed the RF chip gives 18 dB more, and the
 * factory trim for that state (the second byte of amt.bin's pair) counts instead of the usual one. */
#define N3_LNA_OFF_DB    (-1)
#define N3_LNA_ON_DB     9
#define N3_LNA_STEPS     9 /* 18 dB in 2 dB table steps */

static uint32_t g_lna_ants, g_lna_byp; /* antennas in use, and those with the amplifier bypassed */

static uint32_t n3_fem_amps(void)
{
    static const uint8_t on[4] = { 0x08u, 0x40u, 0x01u, 0x02u }, byp[4] = { 0x18u, 0xc0u, 0x00u, 0x00u };
    uint32_t w = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (g_lna_ants & (1u << a)) w |= (g_lna_byp & (1u << a)) ? byp[a] : on[a];
    }
    return w;
}

/* The same as three sequencer commands: pin 16 low, pin 17 high, then the amplifiers. */
static void n3_fem_cmds(uint32_t cmd[3])
{
    cmd[0] = 0x21000001u;
    cmd[1] = 0x21030001u;
    cmd[2] = 0x29000001u | (n3_fem_amps() << 16);
}

static void n3_fem_write(void)
{
    g_fem_rx_b1 = n3_fem_amps();
    g_fem_rx_b2 = 0x02u;
    S2_REG32(RF_GPIO_BANK1) = g_fem_rx_b1;
    S2_REG32(RF_GPIO_BANK2) = g_fem_rx_b2;
}

/* A step (0..43) holds the whole wanted gain, factory trim included: 45 - 2 * (step - trim) dB. */
static void n3_lna_choose(uint32_t ant, uint32_t step)
{
    const uint32_t bit = 1u << ant;
    if (step >= FPVOS_L1C_GAIN_STEPS) step = FPVOS_L1C_GAIN_STEPS - 1u;
    int32_t db = FPVOS_L1C_GAIN_DB_MAX - 2 * ((int32_t)step - (int32_t)g_rx_gain_trim[ant]);
    if ((g_lna_byp & bit) ? db < N3_LNA_ON_DB : db > N3_LNA_OFF_DB) return;
    g_lna_byp ^= bit;
}
#else
#define RF_SPI_PORT(logical) (logical)
#define RF_TX_LOGICAL_PORT   1u
#endif

#if defined(S2_BOARD_N3)
/* The RF chip's gain byte for a wanted step, given which amplifiers are bypassed. */
static uint8_t rfic_gain_byte(uint32_t ant, uint32_t step, uint32_t bypassed)
{
    if (bypassed & (1u << ant)) {
        int32_t s = (int32_t)step - N3_LNA_STEPS - (int32_t)g_rx_gain_trim[ant] + (int32_t)g_lna_byp_trim[ant];
        step = (s < 0) ? 0u : (uint32_t)s; /* lut_byte clamps the top */
    }
    return fpvos_l1c_gain_lut_byte(step);
}
#endif

static uint32_t rf_gpio_map(uint32_t pin)
{
    if (pin >= 24u) pin += 40u;
    if (pin >= 72u && pin <= 80u) pin = 152u - pin;
    return pin;
}

static void rf_gpio_set(uint32_t pin, int high)
{
    uint32_t m = rf_gpio_map(pin);
    volatile uint32_t *reg = &S2_REG32(0x5200c810u + (m >> 3) * 4u); /* S2_REG32 so the host test can mock it */
    uint32_t bit = 1u << (m & 7u);
    if (high) *reg |= bit;
    else      *reg &= ~bit;
}

/* Cold-boot RFIC power rails, RF GPIO IOMUX (stock 0x730186c8), and hardware reset pulse. */
static void rfic_hw_power_reset(void)
{
#if defined(S2_BOARD_N3)
    rf_pins_apply();
#endif
    S2_REG32(0x520000f8u) = 0u;
    S2_REG32(0x5200cc18u) = 0u;
    S2_REG32(0x5200cc38u) = 0u;
#if !defined(S2_BOARD_N3) /* the N3's pads are set by rf_pins_apply() above: its start is left as it has run */
    /* Guarantee all 2.4/5.8 GHz FEM PAs & LNAs are strictly 0 BEFORE enabling RF GPIO pads! */
    S2_REG32(0x5200c810u) = 0u;
    S2_REG32(RF_GPIO_BANK1) = 0u;
    S2_REG32(RF_GPIO_BANK2) = 0u;
#endif
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
    cm7_dsb();

#if !defined(S2_BOARD_N3)
    /* Exact stock L1C RF GPIO & RFIC pad IOMUX init (0x730186c8 -> 0x400050d0..0x400051dc).
     * Without this, 0x400050d4..0x40005148 stay at LK reset default 0x00010015/0x00010011 and
     * 0x5200c810/c814/c818 FEM PA, LNA, and SPDT signals never reach the physical chip pins. */
    S2_REG32(0x400051dcu) = 0u;
    for (uint32_t off = 0x0d0u; off <= 0x148u; off += 4u) S2_REG32(0x40005000u + off) = 0x00010060u;
    S2_REG32(0x4000514cu) = 0x00020065u;
    for (uint32_t off = 0x1b8u; off <= 0x1d8u; off += 4u) S2_REG32(0x40005000u + off) = 0x00010060u;
    S2_REG32(0x40005138u) = 0x00020018u;
    S2_REG32(0x4000513cu) = 0x0002001du;
    S2_REG32(0x40005140u) = 0x00020018u;
    S2_REG32(0x40005144u) = 0x0002001au;
    S2_REG32(0x40005150u) = 0x00010100u; S2_REG32(0x40005154u) = 0x00010063u;
    S2_REG32(0x40005158u) = 0x000100c0u; S2_REG32(0x4000515cu) = 0x000100c6u;
    S2_REG32(0x40005160u) = 0x00010100u; S2_REG32(0x40005164u) = 0x00010063u;
    S2_REG32(0x40005168u) = 0x000100c0u; S2_REG32(0x4000516cu) = 0x000100c6u;
    S2_REG32(0x40005170u) = 0x00010100u; S2_REG32(0x40005174u) = 0x000100c0u;
    S2_REG32(0x40005178u) = 0x000100c6u; S2_REG32(0x4000517cu) = 0x00010063u;
    for (uint32_t off = 0x180u; off <= 0x1b4u; off += 4u) S2_REG32(0x40005000u + off) = 0x00010063u;
    S2_REG32(0x40005198u) = 0x00010062u; S2_REG32(0x400051a0u) = 0x00010062u;
    S2_REG32(0x400051a8u) = 0x00010062u; S2_REG32(0x400051b0u) = 0x00010062u;
    cm7_dsb();
#endif

    rf_gpio_set(32u, 1);
    rf_gpio_set(36u, 1);
    rfic_delay_us(5000u);
    rf_gpio_set(22u, 0);
    rf_gpio_set(23u, 0);
    for (uint32_t p = 37u; p <= 40u; p++) rf_gpio_set(p, 0);
    rfic_delay_us(5000u);
    rf_gpio_set(37u, 1);
    rf_gpio_set(38u, 1);
    rfic_delay_us(5000u);
    rf_gpio_set(32u, 0);
    rf_gpio_set(36u, 0);
    S2_REG32(0x5200c82cu) = 0x000000f0u;
    cm7_dsb();
}

static int rfic_init_afe_clocks(void)
{
    static const struct rfic_reg16_pair pre_pll[] = {
        { 0x0104u, 0x0001u }, { 0x0108u, 0x0001u }, { 0x0124u, 0x0000u },
        { 0x0120u, 0x0025u }, /* 247 MHz AFE PLL */
        { 0x0128u, 0x0002u }, { 0x0130u, 0x0000u }, { 0x0134u, 0x0007u },
        { 0x010cu, 0x0000u }, { 0x0110u, 0x0001u }, { 0x0114u, 0x0000u },
        { 0x0160u, 0x0000u }, { 0x0164u, 0x0000u },
    };
    static const struct rfic_reg16_pair rx_adc_pre[] = {
        { 0x0014u, 0x0080u }, { 0x0018u, 0x0080u }, { 0x001cu, 0x0003u },
        { 0x0020u, 0x0000u }, { 0x0024u, 0x0006u }, { 0x0028u, 0x0004u },
        { 0x002cu, 0x0000u }, { 0x0030u, 0x0000u }, { 0x0034u, 0x0001u },
        { 0x0038u, 0x0000u }, { 0x003cu, 0x0000u }, { 0x0040u, 0x0001u },
        { 0x0044u, 0x0000u }, { 0x0048u, 0x0000u }, { 0x004cu, 0x0000u },
        { 0x0054u, 0x0001u }, { 0x0058u, 0x0000u }, { 0x005cu, 0x0001u },
        { 0x0060u, 0x0000u }, { 0x0080u, 0x0000u }, { 0x0084u, 0x0001u },
    };
    static const struct rfic_reg16_pair rx_adc_en[] = {
        { 0x0050u, 0x0000u }, { 0x0008u, 0x0001u }, { 0x000cu, 0x0001u },
        { 0x0004u, 0x0001u }, { 0x0010u, 0x0000u }, { 0x0000u, 0x0001u },
    };

    if ((S2_REG32(AFE_LOCK_REG) & 1u) != 0u) return 1;

    for (size_t i = 0u; i < sizeof(pre_pll) / sizeof(pre_pll[0]); i++) {
        S2_REG32(AFE_BASE + pre_pll[i].off) = pre_pll[i].val;
    }
    rfic_delay_us(10u);
    S2_REG32(AFE_PLL_EN_REG) = 1u;

    int locked = 0;
    for (unsigned t = 0u; t < 200u; t++) {
        if ((S2_REG32(AFE_LOCK_REG) & 1u) != 0u) { locked = 1; break; }
        rfic_delay_us(5u);
    }
    if (!locked) return 0;

#if !RF_TX_BUILT
    /* Receive only: the TX DACs and AFE_TX2 are never touched, just the global AFE bias. */
    S2_REG32(AFE_BASE + 0x0204u) = 0x0008u;
    S2_REG32(AFE_BASE + 0x0200u) = 0x0001u;
    rfic_delay_us(100u);
    cm7_dsb();
#else
    /* Enable TX DAC channel clock gates (0x00a0..0x00ac) and cold-boot AFE_TX2 (0x48059600)
     * analog bias around the global AFE bias enable (0x0200), then immediately power AFE_TX2
     * back OFF so the TX DAC stays silent until an explicit timed TX burst. */
    const uint32_t tx_dac_cnt = 2u; /* G3: AFE_TX2+3, N3: AFE_TX0+1 */
    for (uint32_t k = 0u; k < tx_dac_cnt; k++) {
        S2_REG32(AFE_BASE + 0x00a0u + 4u * ((uint32_t)TG_S2DSP_TXDFE_5G_LANE + k)) = 1u;
    }
    for (uint32_t k = 0u; k < tx_dac_cnt; k++) {
        uint32_t txo = AFE_TXO + k * 0x100u;
        S2_REG32(AFE_BASE + txo + 0x90u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x10u) = 1u;
    }
    S2_REG32(AFE_BASE + 0x0204u) = 0x0008u;
    for (uint32_t k = 0u; k < tx_dac_cnt; k++) {
        uint32_t txo = AFE_TXO + k * 0x100u;
        S2_REG32(AFE_BASE + txo + 0x40u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x44u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x48u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x18u) = 0u;
        for (uint32_t off = 0x20u; off <= 0x3cu; off += 4u) S2_REG32(AFE_BASE + txo + off) = 0x0006u;
        S2_REG32(AFE_BASE + txo + 0x94u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x00u) = 1u;
    }
    S2_REG32(AFE_BASE + 0x0200u) = 0x0001u;
    for (uint32_t k = 0u; k < tx_dac_cnt; k++) {
        S2_REG32(AFE_BASE + AFE_TXO + k * 0x100u + 0x14u) = 1u;
    }
    rfic_delay_us(100u);
    for (uint32_t k = 0u; k < tx_dac_cnt; k++) {
        uint32_t txo = AFE_TXO + k * 0x100u;
        S2_REG32(AFE_BASE + txo + 0x04u) = 1u;
        S2_REG32(AFE_BASE + txo + 0x08u) = 1u;
        S2_REG32(AFE_BASE + txo + 0x0cu) = 1u;
        S2_REG32(AFE_BASE + txo + 0x88u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x80u) = 1u;
        S2_REG32(AFE_BASE + txo + 0x84u) = 1u;
        S2_REG32(AFE_BASE + txo + 0x18u) = 0u;
    }
    cm7_dsb();
    /* Leave AFE_TX strictly powered down at idle. */
    for (uint32_t k = 0u; k < tx_dac_cnt; k++) {
        uint32_t txo = AFE_TXO + k * 0x100u;
        S2_REG32(AFE_BASE + txo + 0x84u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x80u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x0cu) = 0u;
        S2_REG32(AFE_BASE + txo + 0x08u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x04u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x14u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x00u) = 0u;
        S2_REG32(AFE_BASE + txo + 0x10u) = 0u;
    }
    cm7_dsb();
#endif

    for (size_t i = 0u; i < sizeof(rx_adc_pre) / sizeof(rx_adc_pre[0]); i++) {
        for (uint32_t ch = 0u; ch < 4u; ch++) {
            S2_REG32(AFE_BASE + 0x1000u + ch * 0x100u + rx_adc_pre[i].off) = rx_adc_pre[i].val;
        }
    }
    for (uint32_t ch = 0u; ch < 4u; ch++) {
        S2_REG32(AFE_BASE + 0x0080u + ch * 4u) = 1u;
    }

    for (size_t i = 0u; i < sizeof(rx_adc_en) / sizeof(rx_adc_en[0]); i++) {
        for (uint32_t ch = 0u; ch < 4u; ch++) {
            S2_REG32(AFE_BASE + 0x1000u + ch * 0x100u + rx_adc_en[i].off) = rx_adc_en[i].val;
        }
    }

    /* PMU AFE domain acknowledge. */
    S2_REG32(PMU_AFE_HANDSHAKE) |= 0x01000000u;
    for (unsigned t = 0u; t < 10000u; t++) {
        if ((int32_t)S2_REG32(PMU_AFE_HANDSHAKE) < 0) break;
        rfic_delay_us(1u);
    }

    /* PMU 819 MHz DSP (63 * 26 MHz / 2) / modem / RXDFE / TXDFE PLL & clock mux bring-up. */
    S2_REG32(0x40004008u) = 0x00736867u;
    S2_REG32(0x40004114u) = 0x0f000100u;
    rfic_delay_us(10u);
    S2_REG32(0x400040fcu) = 0x00300020u;
    S2_REG32(0x400040fcu) = 0x00c00080u;
    S2_REG32(0x40004020u) |= 0x01000000u;
    S2_REG32(0x40004008u) = 0u;
    for (unsigned t = 0u; t < 100000u; t++) {
        if ((int32_t)S2_REG32(0x40004020u) < 0) break;
        rfic_delay_us(1u);
    }
    S2_REG32(0x40004008u) = 0x00736867u;
    S2_REG32(0x40004114u) = 0xf0001000u;
    S2_REG32(0x40004020u) = (S2_REG32(0x40004020u) & ~0x0fffu) | 63u;
    S2_REG32(0x400040fcu) = 0x30000000u;
    S2_REG32(0x40004118u) = 0x0f000000u;
    S2_REG32(0x40004118u) = 0x00ff0000u;
    S2_REG32(0x40004008u) = 0u;

    /* Unlock MDM_CRG_RST (0x50013008) and enable RXDFE/modem subsystem clocks. */
    S2_REG32(0x50013008u) = 0x00736867u;
    S2_REG32(0x50013160u) = 0x00f00000u;
    if ((S2_REG32(0x50013014u) & 0x40u) == 0u) {
        S2_REG32(0x5001300cu) = 0x40u;
    }

    rfic_hw_power_reset();
    cm7_dsb();
    return 1;
}

static struct rfic_spi_port rfic_init_port(uint32_t port)
{
    uint32_t addr = RFIC_SPI_BASE + RFIC_SPI_STRIDE * RF_SPI_PORT(port);
    uint32_t companion = RFIC_SPI_COMPANION + RFIC_SPI_COMPANION_STRIDE * RF_SPI_PORT(port);
    struct rfic_spi_port spi = { addr, (companion >> 8) << 1 };

    S2_REG32(addr + 0x10u) = SPI_CFG_WRITE;
    S2_REG32(addr + 0x1cu) = spi.control;
    S2_REG32(addr + 0x20u) = 0x00040002u;
    S2_REG32(addr + 0x24u) = 0x00100008u;
    S2_REG32(addr + 0x28u) = 0x00400020u;
    S2_REG32(addr + 0x2cu) = 0x01000080u;
    S2_REG32(addr + 0x30u) = 0x00100010u;
    S2_REG32(addr + 0x34u) = 0x00020002u;
    S2_REG32(addr + 0x38u) = 0x00080008u;
    S2_REG32(addr + 0x3cu) = 0x00400020u;
    S2_REG32(companion + 0xf0u) = 1u;
    return spi;
}

__attribute__((noinline))
static int rfic_spi_wait(const struct rfic_spi_port *spi, uint32_t bit)
{
    S2_REG32(spi->addr + 0x1cu) = spi->control | 1u;
    for (unsigned i = 0u; i < SPI_POLL_LIMIT; i++) {
        if (S2_REG32(spi->addr + 0x44u) & bit) return 1;
        cm7_nop();
    }
    return 0;
}

static int rfic_spi_write(const struct rfic_spi_port *spi, uint8_t reg, uint8_t value)
{
    S2_REG32(spi->addr + 0x10u) = SPI_CFG_WRITE;
    S2_REG32(spi->addr + 0x14u) = ((uint32_t)reg << 8) | value;
    int ok = rfic_spi_wait(spi, SPI_WRITE_DONE);
    S2_REG32(spi->addr + 0x1cu) = spi->control;
    if (!ok) return 0;
    S2_REG32(spi->addr + 0x50u) = SPI_WRITE_DONE;
    return 1;
}

static int rfic_spi_read(const struct rfic_spi_port *spi, uint8_t reg, uint8_t *value)
{
    S2_REG32(spi->addr + 0x10u) = SPI_CFG_READ;
    S2_REG32(spi->addr + 0x14u) = 0x8000u | ((uint32_t)reg << 8);
    int ok = rfic_spi_wait(spi, SPI_READ_DONE);
    S2_REG32(spi->addr + 0x1cu) = spi->control;
    if (!ok) {
        S2_REG32(spi->addr + 0x10u) = SPI_CFG_WRITE;
        return 0;
    }
    *value = S2_REG8(spi->addr + 0x18u);
    S2_REG32(spi->addr + 0x50u) = SPI_READ_DONE;
    S2_REG32(spi->addr + 0x10u) = SPI_CFG_WRITE;
    return 1;
}

/* Cold-boot RFIC soft-reset, bias/LDO wake, RX analog init, and TX-ready bank bias
 * (Bank 0 TX enables 0x08/0x10/0x38/0x40 strictly 0x00; TX output route 0x11/0x39 = 0x0b). */
static int rfic_cold_init(const struct rfic_spi_port *spi)
{
    if (!rfic_spi_write(spi, 0x7du, 0x01u)) return 0;
    rfic_delay_us(10u);

    static const uint16_t wake_seq[] = {
        0x7c01u, 0x4260u, 0x783cu, 0x7c04u, 0x4360u,
        0x7c00u, 0x1c08u, 0x7800u,
    };
    for (size_t i = 0u; i < sizeof(wake_seq) / sizeof(wake_seq[0]); i++) {
        if (!rfic_spi_write(spi, (uint8_t)(wake_seq[i] >> 8), (uint8_t)(wake_seq[i] & 0xffu))) return 0;
    }
    rfic_delay_us(1000u);

    uint8_t reg5c = 0u;
    if (!rfic_spi_write(spi, 0x7cu, 0x01u) || !rfic_spi_read(spi, 0x5cu, &reg5c)) return 0;
    if (!rfic_spi_write(spi, 0x7cu, 0x00u) || !rfic_spi_write(spi, 0x00u, 0x01u)) return 0;
    if (!rfic_spi_write(spi, 0x7cu, 0x01u) || !rfic_spi_write(spi, 0x5cu, (uint8_t)(reg5c | 0x10u)) ||
        !rfic_spi_write(spi, 0x43u, 0x59u)) return 0;
    rfic_delay_us(100u);

    static const uint16_t init_seq[] = {
        0x7c01u, 0x4130u, 0x4d45u, 0x4269u, 0x5d29u, 0x5eb9u, 0x4681u, 0x4a0fu, 0x4912u, 0x4800u,
        0x783cu, 0x7c04u, 0x4369u, 0x7800u, 0x7c00u,
        0x0100u, 0x0000u, 0x7c01u, 0x5400u, 0x7c00u,
        0x7c01u, 0x471fu, 0x541fu, 0x5627u, 0x5800u, 0x7c00u,
        0x7c0fu, 0x40ffu, 0x41ffu, 0x42ffu, 0x43ffu, 0x4480u, 0x4500u,
        0x48ffu, 0x49ffu, 0x4affu, 0x4bffu,
        0x7c07u, 0x4004u, 0x7c04u, 0x4004u, 0x7c05u, 0x4004u, 0x7c06u, 0x4004u,
        0x7c00u,
        0x783cu, 0x7c04u, 0x44ffu, 0x4553u, 0x4a16u,
        0x4002u, 0x4604u, 0x3805u, 0x3904u, 0x3a0cu,
        0x3b10u, 0x3c08u, 0x3d08u, 0x3e08u, 0x3f08u,
        0x7824u, 0x7c04u, 0x44fbu,
        0x7c00u, 0x7800u,
        /* TX banks 2/3/8/9 bias (Band-4 TX-ready; Bank 0 enables 0x10/0x38 stay 0x00!) */
        0x78c3u, 0x7c02u, 0x4035u, 0x4269u, 0x4307u, 0x4422u, 0x46f3u, 0x470fu, 0x4b16u,
        0x7c00u, 0x7800u, 0x7c09u, 0x4402u, 0x7c02u, 0x4402u, 0x7c00u,
        /* RX baseband / TIA / filter bias defaults */
        0x7818u, 0x7c05u, 0x4230u, 0x4369u, 0x488bu, 0x44fdu,
        0x4e08u, 0x4f08u, 0x5108u, 0x5008u, 0x7800u,
        0x7824u, 0x7c07u, 0x48dfu, 0x4204u, 0x4369u, 0x44fdu,
        0x4e08u, 0x4f08u, 0x5108u, 0x5008u, 0x7800u, 0x7c00u,
        /* Bank 0 RX & TX idle mode registers (5G TX route 0x11/0x39=0x0b, enables OFF) */
        0x340bu, 0x3580u, 0x3203u, 0x3172u, 0x7c07u, 0x455fu, 0x7c00u,
        0x1c0bu, 0x1d80u, 0x1a03u, 0x1972u, 0x7c04u, 0x455fu, 0x7c00u,
        0x240bu, 0x2580u, 0x2203u, 0x2172u, 0x7c05u, 0x455fu, 0x7c00u,
        0x2c0bu, 0x2d80u, 0x2a03u, 0x2972u, 0x7c06u, 0x455fu, 0x7c00u,
        0x4270u, 0x460fu, 0x410bu,
        0x0a70u, 0x0e0fu, 0x090bu,
        0x1270u, 0x160fu, 0x110bu, 0x1000u,
        0x3a70u, 0x3e0fu, 0x390bu, 0x3800u,
    };
    for (size_t i = 0u; i < sizeof(init_seq) / sizeof(init_seq[0]); i++) {
        if (!rfic_spi_write(spi, (uint8_t)(init_seq[i] >> 8), (uint8_t)(init_seq[i] & 0xffu))) return 0;
        if (i == 12u) rfic_delay_us(100u);
    }
    rfic_delay_us(100u);
    return 1;
}

static enum fpvos_l1c_status rfic_measure_rc_port(uint32_t port, uint32_t *rc_code)
{
    if (port >= 2u) return FPVOS_L1C_BAD_ARG;
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return FPVOS_L1C_CLK_UNLOCKED;

    struct rfic_spi_port spi = rfic_init_port(port);
    int init_ok = g_rfic_awake[port] ? 1 : rfic_cold_init(&spi);
    if (init_ok) g_rfic_awake[port] = 1;

    int began = init_ok &&
                rfic_spi_write(&spi, 0x7cu, 1u) && rfic_spi_write(&spi, 0x47u, 0x1fu) &&
                rfic_spi_write(&spi, 0x54u, 0x1fu) && rfic_spi_write(&spi, 0x41u, 0x30u) &&
                rfic_spi_write(&spi, 0x4du, 0x4du) && rfic_spi_write(&spi, 0x7cu, 0u) &&
                rfic_spi_write(&spi, 0x00u, 0xc0u);
    uint8_t result = 0u;
    if (began) {
        for (unsigned tries = 0u; tries < RC_POLL_LIMIT; tries++) {
            rfic_delay_us(10u);
            if (!rfic_spi_read(&spi, 0x02u, &result) || (result & RC_DONE) != 0u) break;
        }
    }
    int restored = rfic_spi_write(&spi, 0x00u, 0u) && rfic_spi_write(&spi, 0x7cu, 1u) &&
                   rfic_spi_write(&spi, 0x4du, 0x45u) && rfic_spi_write(&spi, 0x7cu, 0u);
    if (!began || !restored || (result & RC_DONE) == 0u) return FPVOS_L1C_TIMEOUT;

    *rc_code = result & 31u;
    g_port_rc[port] = *rc_code;
    g_port_rc_valid |= (1u << port);
    return FPVOS_L1C_OK;
}

static void rfic_set_rx_trim(const int8_t trim[4])
{
#if !defined(S2_BOARD_N3)
    g_rx_trim6_valid = 0u;
#endif
    for (unsigned a = 0u; a < 4u; a++) {
        int32_t t = (int32_t)trim[a];
        if (t < -12) t = -12;
        if (t >  12) t =  12;
        g_rx_gain_trim[a] = (int8_t)t;
    }
}

__attribute__((unused))
static void rfic_set_lna_byp_trim(const int8_t trim[4])
{
    for (unsigned a = 0u; a < 4u; a++) {
        int32_t t = (int32_t)trim[a];
        if (t < -12) t = -12;
        if (t >  12) t =  12;
        g_lna_byp_trim[a] = (int8_t)t;
    }
}

#if !defined(S2_BOARD_N3)
static void rfic_set_rx_trim6(const int8_t on[6], const int8_t byp[6])
{
    for (unsigned a = 0u; a < 6u; a++) {
        int32_t to = (int32_t)on[a];
        int32_t tb = (int32_t)byp[a];
        if (to < -12) to = -12;
        if (to >  12) to =  12;
        if (tb < -12) tb = -12;
        if (tb >  12) tb =  12;
        g_rx_trim6_on[a]  = (int8_t)to;
        g_rx_trim6_byp[a] = (int8_t)tb;
    }
    g_rx_trim6_valid = 1u;
    rfic_sync_lane_trims_from_b2();
}
#endif

static uint32_t g_adc_open;

static void rx_adc_enable_lane(uint32_t lane, int enable)
{
    uint32_t base = AFE_BASE + 0x1000u + lane * 0x100u;
    if (enable) {
        S2_REG32(base + 0x20u) = 3u;
        S2_REG32(base + 0x54u) = 1u;
        S2_REG32(base + 0x5cu) = g_adc_open;
        S2_REG32(base + 0x50u) = !g_adc_open;
        S2_REG32(base + 0x08u) = 1u;
        S2_REG32(base + 0x0cu) = 1u;
        S2_REG32(base + 0x04u) = 1u;
        S2_REG32(base + 0x00u) = 1u;
    } else {
        S2_REG32(base + 0x00u) = 0u;
        S2_REG32(base + 0x04u) = 0u;
        S2_REG32(base + 0x50u) = 0u;
        S2_REG32(base + 0x08u) = 0u;
        S2_REG32(base + 0x0cu) = 0u;
        S2_REG32(base + 0x54u) = 0u;
    }
    cm7_dsb();
}

/* Emergency unconditional TX-off on the 5.8 GHz TX RFIC + external FEM RX restore. */
static void rfic_emergency_tx_off(void)
{
#if defined(S2_BOARD_N3)
    if (g_lna_ants) n3_fem_write(); /* the amplifiers first; their pins do not need the PLL */
#endif
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return;
    struct rfic_spi_port spi = rfic_init_port(RF_TX_LOGICAL_PORT);
    (void)rfic_spi_write(&spi, 0x78u, 0x00u);
    (void)rfic_spi_write(&spi, 0x7cu, 0x00u);
    (void)rfic_spi_write(&spi, 0x10u, 0x00u);
    (void)rfic_spi_write(&spi, 0x16u, 0x0fu);
    (void)rfic_spi_write(&spi, 0x38u, 0x00u);
    (void)rfic_spi_write(&spi, 0x3eu, 0x0fu);
#if defined(S2_BOARD_N3)
    if (g_lna_ants) n3_fem_write(); /* antennas 2/3 bypassed is the all-zero pattern */
#else
    if (g_fem_rx_b1) {
        S2_REG32(RF_GPIO_BANK1) = g_fem_rx_b1;
        S2_REG32(RF_GPIO_BANK2) = (S2_REG32(RF_GPIO_BANK2) & ~0x3fu) | (g_fem_rx_b2 & 0x3fu);
    }
#endif
    cm7_dsb();
}

/* RC-calibrated RX LPF of one port (both its chains). */
static int rfic_write_lpf(struct rfic_spi_port *spi, uint32_t port, uint32_t lpf_mult)
{
    uint32_t rc = (g_port_rc_valid & (1u << port)) ? g_port_rc[port] : 16u;
    uint32_t cap = fpvos_l1c_lpf_cap(rc, lpf_mult);
    const uint16_t lpf_seq[5] = { 0x783cu, 0x7c04u, (uint16_t)(0x7700u | cap), 0x7c00u, 0x7800u };
    for (unsigned i = 0u; i < 5u; i++) {
        if (!rfic_spi_write(spi, (uint8_t)(lpf_seq[i] >> 8), (uint8_t)(lpf_seq[i] & 0xffu))) return 0;
    }
    return 1;
}

/* The LPF and the ADC's filter alone, for a change of rate on the same channel: no new PLL lock. */
static enum fpvos_l1c_status rfic_set_lpf(uint32_t lpf_mult, volatile uint32_t check[2])
{
    g_adc_open = lpf_mult >> 31;
    for (uint32_t lane = 0u; lane < 4u; lane++) {
        uint32_t base = AFE_BASE + 0x1000u + lane * 0x100u;
        if (!S2_REG32(base)) continue;
        S2_REG32(base + 0x5cu) = g_adc_open;
        S2_REG32(base + 0x50u) = !g_adc_open;
    }
    for (uint32_t port = 0u; port < 2u; port++) {
        if (!g_rfic_awake[port]) continue;
        struct rfic_spi_port spi = rfic_init_port(port);
        if (!rfic_write_lpf(&spi, port, lpf_mult)) return FPVOS_L1C_TIMEOUT;
        uint8_t b5 = 0u, b6 = 0u;
        if (!rfic_spi_write(&spi, 0x7cu, 0x05u) || !rfic_spi_read(&spi, 0x77u, &b5) || !rfic_spi_write(&spi, 0x7cu, 0x06u) ||
            !rfic_spi_read(&spi, 0x77u, &b6) || !rfic_spi_write(&spi, 0x7cu, 0x00u)) return FPVOS_L1C_TIMEOUT;
        check[port] = fpvos_l1c_lpf_cap((g_port_rc_valid & (1u << port)) ? g_port_rc[port] : 16u, lpf_mult) |
                      (uint32_t)b5 << 8 | (uint32_t)b6 << 16 |
                      (S2_REG32(AFE_BASE + 0x105cu + port * 0x200u) & 1u) << 24;
    }
    return FPVOS_L1C_OK;
}

/* Tune one RFIC port (0 = ANT0/ANT1 RX, 1 = ANT2/ANT3 RX + 5.8 GHz TX ch0/ch1) to Band 4 LO.
 * Takes < 1.5 ms when already awake (fast channel retune without radio reload!). */
static enum fpvos_l1c_status rfic_tune_port(uint32_t port, uint32_t pair_mask, int tx_ready,
                                            uint32_t nf, const uint32_t pll_words[4],
                                            uint32_t lpf_mult, const uint8_t step_pair[2],
                                            uint32_t *rf_reg_check)
{
    struct rfic_spi_port spi = rfic_init_port(port);
    if (!g_rfic_awake[port]) {
        if (!rfic_cold_init(&spi)) return FPVOS_L1C_TIMEOUT;
        g_rfic_awake[port] = 1;
    }

    const struct fpvos_band4_rf_cal rf = fpvos_l1c_band4_rf_lookup(nf);
    const uint8_t b1_46  = fpvos_l1c_band4_b1_46(nf);
    const uint8_t b1_40  = rf.b1_40;
    const uint8_t b74_41 = (uint8_t)(0x03u | ((uint32_t)rf.rxfe_t0 << 3));
    const uint8_t b56_41 = (uint8_t)(0x04u | (((uint32_t)rf.rxfe_t12 & 0x0fu) << 3));
    const uint8_t b56_47 = (uint8_t)(0x04u | (((uint32_t)rf.rxfe_t12 >> 4) << 4));
#if defined(S2_BOARD_N3)
    const uint8_t b6_41  = (uint8_t)(b56_41 ^ 0x06u); /* low bits 0x02 in bank 6, 0x04 in bank 5 */
#else
    const uint8_t b6_41  = b56_41;
#endif
    const uint8_t b9_45  = (uint8_t)(0x60u | (rf.lna_5g & 0x1fu));
    const uint8_t b2_45  = (uint8_t)(0x20u | (rf.lna_5g & 0x1fu));

    /* 1. Band 4 PLL, VCO, and LO distribution. */
    const uint16_t pll_pre[] = {
        0x7c01u, 0x471fu, 0x541fu, (uint16_t)(0x4600u | b1_46), 0x583cu,
        (uint16_t)(0x4000u | b1_40), 0x4800u, 0x5627u, 0x5cbbu, 0x4952u,
        0x7c00u, 0x0000u,
    };
    for (size_t i = 0u; i < sizeof(pll_pre) / sizeof(pll_pre[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(pll_pre[i] >> 8), (uint8_t)(pll_pre[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }
    for (unsigned i = 0u; i < 4u; i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(pll_words[i] >> 8), (uint8_t)(pll_words[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }
    if (!rfic_spi_write(&spi, 0x01u, 0xddu)) return FPVOS_L1C_TIMEOUT;
    rfic_delay_us(300u);
    if (!rfic_spi_write(&spi, 0x00u, 0x1fu)) return FPVOS_L1C_TIMEOUT;
    rfic_delay_us(100u);

    if (rf_reg_check) {
        uint8_t r02 = 0u, r07 = 0u, r06 = 0u, r05 = 0u;
        (void)rfic_spi_read(&spi, 0x02u, &r02);
        (void)rfic_spi_read(&spi, 0x07u, &r07);
        (void)rfic_spi_read(&spi, 0x06u, &r06);
        (void)rfic_spi_read(&spi, 0x05u, &r05);
        *rf_reg_check = ((uint32_t)r02 << 24) | ((uint32_t)r07 << 16) |
                        ((uint32_t)r06 << 8) | (uint32_t)r05;
    }

    /* 2. Band 4 RX front-end tanks (banks 4..7). */
    const uint16_t rx_fe[] = {
        0x7c07u, (uint16_t)(0x4100u | b74_41), 0x4764u,
        0x7c04u, (uint16_t)(0x4100u | b74_41), 0x4764u,
        0x7c05u, (uint16_t)(0x4100u | b56_41), (uint16_t)(0x4700u | b56_47),
        0x7c06u, (uint16_t)(0x4100u | b6_41), (uint16_t)(0x4700u | b56_47),
        0x7c00u,
    };
    for (size_t i = 0u; i < sizeof(rx_fe) / sizeof(rx_fe[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(rx_fe[i] >> 8), (uint8_t)(rx_fe[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }

    /* 3. RX gain (virtual step + amt.bin trim + FEM LNA bypass comp) & chain enable. */
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        uint32_t ant = port * 2u + ch;
        uint8_t gain_reg = ch ? 0x2du : 0x25u;
        uint8_t en_reg   = ch ? 0x28u : 0x20u;
        uint8_t strb_reg = ch ? 0x29u : 0x21u;
        if (pair_mask & (1u << ch)) {
#if defined(S2_BOARD_N3)
            uint8_t vstep = step_pair[ch];
            if (vstep >= FPVOS_L1C_GAIN_STEPS) vstep = FPVOS_L1C_GAIN_STEPS - 1u;
            uint8_t gb = rfic_gain_byte(ant, vstep, g_lna_byp);
            g_gain_idx[ant]  = vstep;
#else
            uint8_t vstep = step_pair[ch];
            if (vstep >= FPVOS_L1C_GAIN_STEPS) vstep = FPVOS_L1C_GAIN_STEPS - 1u;
            int32_t tr = g_fem_lna_on[ant] ? (int32_t)g_rx_gain_trim[ant] : (int32_t)g_lna_byp_trim[ant];
            uint8_t lut_idx = fpvos_l1c_vstep_to_lut(vstep, tr, g_fem_lna_on[ant]);
            uint8_t gb = fpvos_l1c_gain_lut_byte(lut_idx);
            g_gain_idx[ant]  = vstep;
#endif
            g_gain_byte[ant] = gb;
            if (!rfic_spi_write(&spi, gain_reg, gb) ||
                !rfic_spi_write(&spi, en_reg, 0x01u) ||
                !rfic_spi_write(&spi, strb_reg, 0x7du) ||
                !rfic_spi_write(&spi, strb_reg, 0x7cu)) return FPVOS_L1C_TIMEOUT;
        } else {
            if (!rfic_spi_write(&spi, en_reg, 0x00u)) return FPVOS_L1C_TIMEOUT;
        }
    }

    /* 4. Per-port RC-calibrated RX LPF. */
    if (!rfic_write_lpf(&spi, port, lpf_mult)) return FPVOS_L1C_TIMEOUT;

    /* 4b. Re-apply cached per-antenna analog DCOC if calibrated. */
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        uint32_t ant = port * 2u + ch;
        if ((pair_mask & (1u << ch)) && (g_dcoc_valid_mask & (1u << ant))) {
            if (!rfic_spi_write(&spi, 0x7cu, (uint8_t)(5u + ch))) return FPVOS_L1C_TIMEOUT;
            for (uint32_t r = 0u; r < 4u; r++) {
                if (!rfic_spi_write(&spi, (uint8_t)(0x4eu + r), g_dcoc_cal[ant][r])) return FPVOS_L1C_TIMEOUT;
            }
            if (!rfic_spi_write(&spi, 0x7cu, 0x00u)) return FPVOS_L1C_TIMEOUT;
        }
    }

    /* 5. Band 4 5.8 GHz LNA resonators (banks 9 & 2) + Band 4 5.8 GHz TX bank prep (banks 3 & 8).
     *    Bank 0 TX enables 0x10/0x38 remain strictly OFF (0x00) until timed MDM_SEQ0 TX bursts! */
    const uint16_t lna_tx_prep[] = {
        0x7c09u, (uint16_t)(0x4500u | b9_45), 0x4101u,
        0x7c02u, (uint16_t)(0x4500u | b2_45), 0x4101u,
        0x7c03u, 0x4500u, 0x4100u,
        0x7c08u, 0x4500u, 0x4100u,
        0x7c00u,
    };
    for (size_t i = 0u; i < sizeof(lna_tx_prep) / sizeof(lna_tx_prep[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(lna_tx_prep[i] >> 8), (uint8_t)(lna_tx_prep[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }
    if (tx_ready) {
        /* Band 4 5.8 GHz TX bank 3 (ch0) & 8 (ch1) bias/LPF init (stock 5.8 GHz values; TX stays OFF). */
        static const uint16_t tx_bank_seq[] = {
            0x7c03u, 0x4269u, 0x4307u, 0x4422u, 0x46f3u, 0x470fu, 0x4b16u, 0x4064u,
            0x7c08u, 0x4269u, 0x4307u, 0x4422u, 0x46f3u, 0x470fu, 0x4b16u, 0x4064u,
            0x7c00u, 0x110bu, 0x1000u, 0x160fu, 0x390bu, 0x3800u, 0x3e0fu,
        };
        for (size_t i = 0u; i < sizeof(tx_bank_seq) / sizeof(tx_bank_seq[0]); i++) {
            if (!rfic_spi_write(&spi, (uint8_t)(tx_bank_seq[i] >> 8), (uint8_t)(tx_bank_seq[i] & 0xffu))) {
                return FPVOS_L1C_TIMEOUT;
            }
        }
    }
    return FPVOS_L1C_OK;
}

static enum fpvos_l1c_status rfic_start_band4(uint32_t ant_mask, uint32_t nf,
                                              const uint32_t pll_words[4], uint32_t lpf_mult,
                                              const uint8_t steps[4], uint32_t rf_chk[2])
{
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) {
        if (!rfic_init_afe_clocks()) return FPVOS_L1C_CLK_UNLOCKED;
    }
    uint32_t mask = ant_mask & 0x0fu;
    if (mask == 0u) return FPVOS_L1C_BAD_ARG;

#if defined(S2_BOARD_N3)
    g_lna_ants = mask;
    g_lna_byp = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (mask & (1u << a)) n3_lna_choose(a, steps[a]);
    }

    rf_pins_apply();
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
    n3_fem_write();
    S2_REG32(0x5200c82cu) = 0x000000f0u;
#else
    /* Compute external 5.8 GHz FEM RX LNA GPIOs (stock G3 Band 4: 0x4b all-ON, per-ant bypass up to 0xd8; zero TX PA bits). */
    g_fem_active_mask = mask;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (mask & (1u << a)) {
            g_fem_lna_on[a] = fpvos_l1c_fem_lna_step(g_fem_lna_on[a], steps[a]);
        }
    }
    uint32_t b1 = fpvos_l1c_fem_b1_rx(0x0fu, rfic_fem_lna_mask());
    uint32_t b2 = g_fem_rx_b2 & 0x3fu;
    g_fem_rx_b1 = b1;
    g_fem_rx_b2 = b2;
    rfic_sync_lane_trims_from_b2();

    S2_REG32(0x400050d0u) = 0x00010060u;
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
    S2_REG32(RF_GPIO_BANK1) = b1;
    S2_REG32(RF_GPIO_BANK2) = (S2_REG32(RF_GPIO_BANK2) & ~0x3fu) | b2;
    S2_REG32(0x5200c82cu) = 0x000000f0u;
#endif

    g_adc_open = lpf_mult >> 31;
    for (uint32_t lane = 0u; lane < 4u; lane++) {
        rx_adc_enable_lane(lane, (mask & (1u << lane)) ? 1 : 0);
    }

    /* Always tune RFIC0 if ANT0/1 active, and ALWAYS tune RFIC1 (port 1) with TX banks ready
     * because Goggles 3 5.8 GHz TX routes through TXDFE2 -> AFE_TX2 -> RFIC on SPI port 1! */
    enum fpvos_l1c_status st;
#if defined(S2_BOARD_N3)
    const int tx_port0 = RF_TX_BUILT; /* the N3 transmits on the chip of antennas 0/1 */
#else
    const int tx_port0 = 0;
#endif
    if ((mask & 0x03u) || tx_port0) {
        st = rfic_tune_port(0u, mask & 0x03u, tx_port0, nf, pll_words, lpf_mult, &steps[0], &rf_chk[0]);
        if (st != FPVOS_L1C_OK) return st;
    }
#if defined(S2_BOARD_N3)
    const int tx_ready = 0;
#else
    const int tx_ready = 1;
#endif
    st = rfic_tune_port(1u, (mask >> 2) & 0x03u, tx_ready, nf, pll_words, lpf_mult, &steps[2], &rf_chk[1]);
    return st;
}

static enum fpvos_l1c_status rfic_set_gain_steps(uint32_t ant_mask, const uint8_t steps[4])
{
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return FPVOS_L1C_CLK_UNLOCKED;
#if defined(S2_BOARD_N3)
    /* An amplifier goes off before the RF chip's gain goes up, and on after that gain went down: while the chips are
     * written, everything bypassed before or after stays bypassed. After a failed write it stays that way. */
    const uint32_t was = g_lna_byp;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (ant_mask & g_lna_ants & (1u << a)) n3_lna_choose(a, steps[a]);
    }
    const uint32_t bypassed = g_lna_byp;
    g_lna_byp = was | bypassed;
    if (g_lna_byp != was) n3_fem_write();
#else
    /* Glitch-free make-before-break FEM LNA bypass:
     *   - Entering bypass: bypass external LNA FIRST (interim = prev & next), then raise RFIC gain.
     *   - Exiting bypass: lower RFIC gain FIRST over SPI, then re-enable external LNA (final = next).
     *   - On SPI timeout, any bypassed LNA stays safely bypassed so ADC never saturates. */
    uint32_t prev_lna = rfic_fem_lna_mask();
    uint8_t next_lna_arr[4];
    uint32_t next_lna = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        next_lna_arr[a] = g_fem_lna_on[a];
        if (ant_mask & (1u << a)) {
            uint32_t s = steps[a];
            if (s >= FPVOS_L1C_GAIN_STEPS) s = FPVOS_L1C_GAIN_STEPS - 1u;
            next_lna_arr[a] = fpvos_l1c_fem_lna_step(g_fem_lna_on[a], s);
        }
        if (next_lna_arr[a]) next_lna |= (1u << a);
    }
    uint32_t interim_lna = prev_lna & next_lna;
    if (interim_lna != prev_lna) {
        for (uint32_t a = 0u; a < 4u; a++) g_fem_lna_on[a] = (uint8_t)((interim_lna >> a) & 1u);
        g_fem_rx_b1 = fpvos_l1c_fem_b1_rx(0x0fu, interim_lna);
        S2_REG32(RF_GPIO_BANK1) = g_fem_rx_b1;
        cm7_dsb();
    }
#endif
    for (uint32_t port = 0u; port < 2u; port++) {
        uint32_t pm = (ant_mask >> (port * 2u)) & 0x03u;
        if (!pm) continue;
        uint32_t dirty = 0u;
        uint8_t new_gb[2] = { 0u, 0u };
        uint8_t new_vs[2] = { 0u, 0u };
        for (uint32_t ch = 0u; ch < 2u; ch++) {
            if (!(pm & (1u << ch))) continue;
            uint32_t ant = port * 2u + ch;
            uint32_t s = steps[ant];
            if (s >= FPVOS_L1C_GAIN_STEPS) s = FPVOS_L1C_GAIN_STEPS - 1u;
#if defined(S2_BOARD_N3)
            uint8_t gb = rfic_gain_byte(ant, s, bypassed);
#else
            int32_t tr = next_lna_arr[ant] ? (int32_t)g_rx_gain_trim[ant] : (int32_t)g_lna_byp_trim[ant];
            uint8_t lut_idx = fpvos_l1c_vstep_to_lut(s, tr, next_lna_arr[ant]);
            uint8_t gb = fpvos_l1c_gain_lut_byte(lut_idx);
#endif
            new_vs[ch] = (uint8_t)s;
            new_gb[ch] = gb;
            if (g_gain_idx[ant] != (uint8_t)s || g_gain_byte[ant] != gb) dirty |= (1u << ch);
        }
        if (!dirty) continue;
        struct rfic_spi_port spi = rfic_init_port(port);
        if (!rfic_spi_write(&spi, 0x7cu, 0x00u)) return FPVOS_L1C_TIMEOUT;
        for (uint32_t ch = 0u; ch < 2u; ch++) {
            if (!(dirty & (1u << ch))) continue;
            uint32_t ant = port * 2u + ch;
            uint8_t gain_reg = ch ? 0x2du : 0x25u;
            uint8_t strb_reg = ch ? 0x29u : 0x21u;
            if (!rfic_spi_write(&spi, gain_reg, new_gb[ch]) ||
                !rfic_spi_write(&spi, strb_reg, 0x7du) ||
                !rfic_spi_write(&spi, strb_reg, 0x7cu)) return FPVOS_L1C_TIMEOUT;
            g_gain_idx[ant]  = new_vs[ch];
            g_gain_byte[ant] = new_gb[ch];
        }
    }
#if defined(S2_BOARD_N3)
    if (g_lna_byp != bypassed) {
        g_lna_byp = bypassed;
        n3_fem_write();
    }
#else
    if (next_lna != interim_lna) {
        for (uint32_t a = 0u; a < 4u; a++) g_fem_lna_on[a] = next_lna_arr[a];
        g_fem_rx_b1 = fpvos_l1c_fem_b1_rx(0x0fu, next_lna);
        S2_REG32(RF_GPIO_BANK1) = g_fem_rx_b1;
        cm7_dsb();
    }
#endif
    return FPVOS_L1C_OK;
}

static inline int32_t rfic_iabs32(int32_t x) { return (x < 0) ? -x : x; }

static uint32_t rfic_pack_dc_mag(const int32_t mi[4], const int32_t mq[4])
{
    uint32_t out = 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        int32_t m = rfic_iabs32(mi[a]) + rfic_iabs32(mq[a]);
        if (m > 255) m = 255;
        out |= ((uint32_t)m << (a << 3));
    }
    return out;
}

static int rfic_write_bank_reg(const struct rfic_spi_port *spi, uint8_t bank, uint8_t reg, uint8_t val)
{
    return rfic_spi_write(spi, 0x7cu, bank) && rfic_spi_write(spi, reg, val) && rfic_spi_write(spi, 0x7cu, 0x00u);
}

static enum fpvos_l1c_status rfic_cal_dcoc(uint32_t ant_mask, uint32_t mode,
                                           uint32_t *valid_mask, uint32_t *before_rms,
                                           uint32_t *after_rms)
{
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return FPVOS_L1C_CLK_UNLOCKED;
    uint32_t mask = ant_mask & 0x0fu;
    if (mask == 0u) return FPVOS_L1C_BAD_ARG;

    if (mode == 1u) {
        for (uint32_t p = 0u; p < 2u; p++) {
            uint32_t pm = (mask >> (p * 2u)) & 3u;
            if (!pm) continue;
            struct rfic_spi_port spi = rfic_init_port(p);
            for (uint32_t ch = 0u; ch < 2u; ch++) {
                if (!(pm & (1u << ch))) continue;
                uint32_t a = p * 2u + ch;
                for (uint32_t r = 0u; r < 4u; r++) {
                    g_dcoc_cal[a][r] = 8u;
                    (void)rfic_write_bank_reg(&spi, (uint8_t)(5u + ch), (uint8_t)(0x4eu + r), 8u);
                }
                g_dcoc_valid_mask &= ~(1u << a);
            }
        }
        if (valid_mask) *valid_mask = g_dcoc_valid_mask;
        if (before_rms) *before_rms = 0u;
        if (after_rms)  *after_rms  = 0u;
        return FPVOS_L1C_OK;
    }

    int32_t mi0[4], mq0[4], mi1[4], mq1[4];
    rxdfe_set_dcoc_bypass(1);
    if (!rxdfe_measure_dc(mask, mi0, mq0)) {
        rxdfe_set_dcoc_bypass(0);
        return FPVOS_L1C_TIMEOUT;
    }
    uint32_t b_rms = rfic_pack_dc_mag(mi0, mq0);
    uint32_t vmask = 0u;

    for (uint32_t p = 0u; p < 2u; p++) {
        uint32_t pm = (mask >> (p * 2u)) & 3u;
        if (!pm) continue;
        struct rfic_spi_port spi = rfic_init_port(p);
        for (uint32_t ch = 0u; ch < 2u; ch++) {
            if (!(pm & (1u << ch))) continue;
            uint32_t a = p * 2u + ch;
            uint8_t bank = (uint8_t)(5u + ch);
            for (uint32_t r = 0u; r < 4u; r++) {
                uint8_t reg = (uint8_t)(0x4eu + r);
                int32_t ilo[4], qlo[4], ihi[4], qhi[4];
                if (!rfic_write_bank_reg(&spi, bank, reg, 0u) ||
                    !rxdfe_measure_dc(mask, ilo, qlo) ||
                    !rfic_write_bank_reg(&spi, bank, reg, 15u) ||
                    !rxdfe_measure_dc(mask, ihi, qhi)) {
                    (void)rfic_write_bank_reg(&spi, bank, reg, 8u);
                    continue;
                }
                int32_t di = ihi[a] - ilo[a], dq = qhi[a] - qlo[a];
                int use_i = (rfic_iabs32(di) >= rfic_iabs32(dq)) ? 1 : 0;
                int32_t span = use_i ? rfic_iabs32(di) : rfic_iabs32(dq);
                if (span < 32) {
                    g_dcoc_cal[a][r] = 8u;
                    (void)rfic_write_bank_reg(&spi, bank, reg, 8u);
                    continue;
                }
                int slope_pos = (use_i ? di : dq) > 0;
                uint32_t lo = 0u, hi = 15u;
                uint8_t best_v = 8u;
                int32_t best_e = 0x7fffffff;
                int32_t v_lo = use_i ? ilo[a] : qlo[a], v_hi = use_i ? ihi[a] : qhi[a];
                if (rfic_iabs32(v_lo) < best_e) { best_e = rfic_iabs32(v_lo); best_v = 0u; }
                if (rfic_iabs32(v_hi) < best_e) { best_e = rfic_iabs32(v_hi); best_v = 15u; }
                for (unsigned step = 0u; step < 4u && lo <= hi; step++) {
                    uint32_t mid = (lo + hi) >> 1;
                    int32_t im[4], qm[4];
                    if (!rfic_write_bank_reg(&spi, bank, reg, (uint8_t)mid) ||
                        !rxdfe_measure_dc(mask, im, qm)) break;
                    int32_t vm = use_i ? im[a] : qm[a];
                    if (rfic_iabs32(vm) < best_e) { best_e = rfic_iabs32(vm); best_v = (uint8_t)mid; }
                    if (vm == 0) break;
                    if ((vm > 0) == slope_pos) { if (mid == 0u) break; hi = mid - 1u; }
                    else { lo = mid + 1u; }
                }
                (void)rfic_write_bank_reg(&spi, bank, reg, best_v);
                g_dcoc_cal[a][r] = best_v;
                vmask |= (1u << a);
            }
        }
    }

    (void)rxdfe_measure_dc(mask, mi1, mq1);
    uint32_t a_rms = rfic_pack_dc_mag(mi1, mq1);
    rxdfe_set_dcoc_bypass(0);
    (void)rxdfe_measure_dc(mask, mi0, mq0);

    g_dcoc_valid_mask = (g_dcoc_valid_mask & ~mask) | vmask;
    if (valid_mask) *valid_mask = g_dcoc_valid_mask;
    if (before_rms) *before_rms = b_rms;
    if (after_rms)  *after_rms  = a_rms;
    return FPVOS_L1C_OK;
}

static void rfic_stop_all(uint32_t ant_mask)
{
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return;
    rfic_emergency_tx_off();
    for (uint32_t port = 0u; port < 2u; port++) {
        if (!g_rfic_awake[port]) continue;
        struct rfic_spi_port spi = rfic_init_port(port);
        (void)rfic_spi_write(&spi, 0x7cu, 0x00u);
        (void)rfic_spi_write(&spi, 0x20u, 0x00u);
        (void)rfic_spi_write(&spi, 0x28u, 0x00u);
        (void)rfic_spi_write(&spi, 0x00u, 0x00u);
    }
    for (uint32_t lane = 0u; lane < 4u; lane++) {
        if (ant_mask & (1u << lane)) rx_adc_enable_lane(lane, 0);
    }
    S2_REG32(RF_GPIO_BANK1) = 0u;
    S2_REG32(RF_GPIO_BANK2) &= ~0x00000014u;
#if defined(S2_BOARD_N3)
    g_lna_ants = g_lna_byp = 0u;
    g_fem_rx_b1 = g_fem_rx_b2 = 0u;
#endif
    cm7_dsb();
}

#if RF_TX_BUILT
/* Apply Band 3/4/5 TX resonator tuning (ev 0x66, Banks 9/2/3/8) and RC-calibrated TX analog
 * LPF (ev 0x68, broadcast 0x78c3 Bank 2 reg 0x40) on the TX RFIC (RF_TX_LOGICAL_PORT).
 * Bank 0 TX enables 0x10/0x38 remain strictly OFF (0x00). */
static enum fpvos_l1c_status rfic_apply_tx_rf_cal(uint32_t tx_lane,
                                                  const struct fpvos_tx_pwr_solution *sol,
                                                  uint32_t lpf_mult, uint8_t *lpf_cap_out)
{
    const uint32_t base_lane = (uint32_t)TG_S2DSP_TXDFE_5G_LANE;
    if (tx_lane < base_lane || tx_lane >= base_lane + 2u || !sol) return FPVOS_L1C_BAD_ARG;
    const uint32_t ch = tx_lane - base_lane;
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return FPVOS_L1C_CLK_UNLOCKED;
    struct rfic_spi_port spi = rfic_init_port(RF_TX_LOGICAL_PORT);
    if (!g_rfic_awake[RF_TX_LOGICAL_PORT]) {
        if (!rfic_cold_init(&spi)) return FPVOS_L1C_TIMEOUT;
        g_rfic_awake[RF_TX_LOGICAL_PORT] = 1;
    }
    uint8_t tx_bank = (ch == 0u) ? 0x03u : 0x08u;
    uint32_t rc_tx = (g_port_rc_valid & (1u << RF_TX_LOGICAL_PORT)) ? g_port_rc[RF_TX_LOGICAL_PORT] : 16u;
    uint8_t tx_cap = fpvos_tx_lpf_cap(rc_tx, lpf_mult ? lpf_mult : FPVOS_TX_LPF_MULT_10M);

    const uint16_t seq[] = {
        /* 1. Band 3/4/5 TX resonator (stock ev 0x66) */
        0x7c09u, (uint16_t)(0x4560u | (sol->res_b9b2_45 & 0x1fu)), 0x4101u,
        0x7c02u, (uint16_t)(0x4520u | (sol->res_b9b2_45 & 0x1fu)), 0x4101u,
        (uint16_t)(0x7c00u | tx_bank), (uint16_t)(0x4500u | (sol->res_reg45 & 0x1fu)),
        (uint16_t)(0x4100u | sol->res_reg41),
        0x7c00u,
        /* 2. RC-calibrated TX analog LPF (stock ev 0x68) */
        0x78c3u, 0x7c02u, (uint16_t)(0x4000u | tx_cap), 0x7c00u, 0x7800u,
        /* 3. Ensure normal TX output route and TX enables strictly OFF */
        0x110bu, 0x390bu, 0x1000u, 0x3800u,
    };
    for (size_t i = 0u; i < sizeof(seq) / sizeof(seq[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(seq[i] >> 8), (uint8_t)(seq[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }
    if (lpf_cap_out) *lpf_cap_out = tx_cap;
    return FPVOS_L1C_OK;
}

/* Zero-emission internal RFIC1 TX->RX loopback setup (external FEM Bank 1 HARD-HELD 0x00!).
 * When fast_retrigger != 0, only updates TX gain register 0x17/0x3f so RFIC1's /2 quadrature
 * LO divider phase stays locked across calibration steps. */
static enum fpvos_l1c_status rfic_tx_loopback_enter(uint32_t tx_lane, uint8_t tx_gain_reg,
                                                    int32_t rx_gain_db, uint32_t lo_khz,
                                                    const uint32_t pll_words[4],
                                                    int fast_retrigger, uint32_t *fem_b1_out)
{
    const uint32_t base_lane = (uint32_t)TG_S2DSP_TXDFE_5G_LANE;
    if (tx_lane < base_lane || tx_lane >= base_lane + 2u) return FPVOS_L1C_BAD_ARG;
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) {
        if (!rfic_init_afe_clocks()) return FPVOS_L1C_CLK_UNLOCKED;
    }
    /* SAFETY: Strictly force ALL external 5.8 GHz FEM PAs & LNAs OFF (0x5200c814 = 0x00)! */
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
    S2_REG32(RF_GPIO_BANK1) = 0u;
    S2_REG32(RF_GPIO_BANK2) = 0u;
    S2_REG32(0x5200c82cu) = 0x000000f0u;
    cm7_dsb();

    struct rfic_spi_port spi = rfic_init_port(RF_TX_LOGICAL_PORT);
    uint32_t ch = tx_lane - base_lane;
    uint8_t reg_tx_gain = ch ? 0x3fu : 0x17u;

    if (fast_retrigger && g_rfic_awake[RF_TX_LOGICAL_PORT]) {
        if (!rfic_spi_write(&spi, 0x7cu, 0x00u) ||
            !rfic_spi_write(&spi, reg_tx_gain, tx_gain_reg)) return FPVOS_L1C_TIMEOUT;
        S2_REG32(RF_GPIO_BANK1) = 0u;
        cm7_dsb();
        if (fem_b1_out) *fem_b1_out = S2_REG32(RF_GPIO_BANK1);
        return FPVOS_L1C_OK;
    }

    if (!g_rfic_awake[RF_TX_LOGICAL_PORT]) {
        if (!rfic_cold_init(&spi)) return FPVOS_L1C_TIMEOUT;
        g_rfic_awake[RF_TX_LOGICAL_PORT] = 1;
    }
    rx_adc_enable_lane(base_lane + 0u, 1);
    rx_adc_enable_lane(base_lane + 1u, 1);

    /* Ensure RX front-end tanks (banks 4..7) & TX bank 3/8 biases are initialized (matches rfic_tune_port). */
    uint32_t f_mhz = (lo_khz + 500u) / 1000u;
    uint32_t nf = (f_mhz >= 3186u) ? (f_mhz - 3186u) : 2653u;
    const struct fpvos_band4_rf_cal rf = fpvos_l1c_band4_rf_lookup(nf);
    const uint8_t b74_41 = (uint8_t)(0x03u | ((uint32_t)rf.rxfe_t0 << 3));
    const uint8_t b56_41 = (uint8_t)(0x04u | (((uint32_t)rf.rxfe_t12 & 0x0fu) << 3));
    const uint8_t b56_47 = (uint8_t)(0x04u | (((uint32_t)rf.rxfe_t12 >> 4) << 4));
#if defined(S2_BOARD_N3)
    const uint8_t b6_41  = (uint8_t)(b56_41 ^ 0x06u); /* low bits 0x02 in bank 6, 0x04 in bank 5 */
#else
    const uint8_t b6_41  = b56_41;
#endif
    const uint16_t fe_prep[] = {
        0x7c07u, (uint16_t)(0x4100u | b74_41), 0x4764u,
        0x7c04u, (uint16_t)(0x4100u | b74_41), 0x4764u,
        0x7c05u, (uint16_t)(0x4100u | b56_41), (uint16_t)(0x4700u | b56_47),
        0x7c06u, (uint16_t)(0x4100u | b6_41),  (uint16_t)(0x4700u | b56_47),
        0x7c03u, 0x4269u, 0x4307u, 0x4422u, 0x46f3u, 0x470fu, 0x4b16u, 0x4064u,
        0x7c08u, 0x4269u, 0x4307u, 0x4422u, 0x46f3u, 0x470fu, 0x4b16u, 0x4064u,
        0x7c00u,
    };
    for (size_t i = 0u; i < sizeof(fe_prep) / sizeof(fe_prep[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(fe_prep[i] >> 8), (uint8_t)(fe_prep[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }

    /* TX+RX loopback PLL distribution (B0 0x01=0x1f, 0x00=0x1f, B1 loopback distribution). */
    static const uint16_t pll_txrx[] = {
        0x7c01u, 0x4006u, 0x4681u, 0x4801u, 0x4912u, 0x5603u, 0x5800u, 0x5cbbu, 0x5d29u,
        0x7c00u, 0x0000u,
    };
    for (size_t i = 0u; i < sizeof(pll_txrx) / sizeof(pll_txrx[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(pll_txrx[i] >> 8), (uint8_t)(pll_txrx[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }
    for (unsigned i = 0u; i < 4u; i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(pll_words[i] >> 8), (uint8_t)(pll_words[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }
    if (!rfic_spi_write(&spi, 0x01u, 0x1fu)) return FPVOS_L1C_TIMEOUT;
    rfic_delay_us(300u);
    if (!rfic_spi_write(&spi, 0x00u, 0x1fu)) return FPVOS_L1C_TIMEOUT;
    rfic_delay_us(100u);

    uint8_t res45 = 0u, res41 = 0u, res_b9b2 = 0x06u;
    fpvos_tx_resonator_lookup(lo_khz, &res45, &res41, &res_b9b2);
    uint32_t rc_tx = (g_port_rc_valid & (1u << RF_TX_LOGICAL_PORT)) ? g_port_rc[RF_TX_LOGICAL_PORT] : 16u;
    uint8_t tx_cap = fpvos_tx_lpf_cap(rc_tx, FPVOS_TX_LPF_MULT_33M);
    uint8_t rx_gain_reg = fpvos_l1c_gain_lut_byte(fpvos_l1c_gain_db_to_step(rx_gain_db, 0));
    uint8_t tx_bank     = ch ? 0x08u : 0x03u;
    uint8_t rx_bank     = ch ? 0x06u : 0x05u;
    uint8_t reg_tx_en   = ch ? 0x38u : 0x10u;
    uint8_t reg_tx_11   = ch ? 0x39u : 0x11u;
    uint8_t reg_tx_12   = ch ? 0x3au : 0x12u;
    uint8_t reg_tx_16   = ch ? 0x3eu : 0x16u;
    uint8_t reg_rx_en   = ch ? 0x28u : 0x20u;
    uint8_t reg_rx_lat  = ch ? 0x29u : 0x21u;
    uint8_t reg_rx_mode = ch ? 0x2cu : 0x24u;
    uint8_t reg_rx_gain = ch ? 0x2du : 0x25u;

    const uint16_t lb_seq[] = {
        /* RC-calibrated RX & TX LPFs */
        0x78c3u, 0x7c02u, (uint16_t)(0x4000u | tx_cap), 0x7c00u, 0x7800u,
        /* Band 4 TX resonator */
        0x7c09u, (uint16_t)(0x4560u | (res_b9b2 & 0x1fu)), 0x4101u,
        0x7c02u, (uint16_t)(0x4520u | (res_b9b2 & 0x1fu)), 0x4101u,
        (uint16_t)(0x7c00u | tx_bank), (uint16_t)(0x4500u | (res45 & 0x1fu)),
        (uint16_t)(0x4100u | res41), 0x7c00u,
        /* Internal RFIC1 TX->RX loopback (0x11/0x39 = 0x4b, normal RX latch 0x24/0x2c = 0x0b) */
        (uint16_t)(((uint16_t)reg_rx_mode << 8) | 0x08u),
        (uint16_t)(0x7c00u | rx_bank), 0x44fdu, 0x7c00u,
        (uint16_t)(((uint16_t)reg_rx_en << 8) | 0x01u),
        (uint16_t)(((uint16_t)reg_tx_12 << 8) | 0x70u),
        (uint16_t)(((uint16_t)reg_tx_11 << 8) | 0x4bu),
        (uint16_t)(((uint16_t)reg_tx_en << 8) | 0x06u),
        (uint16_t)(((uint16_t)reg_rx_lat << 8) | 0x60u),
        (uint16_t)(((uint16_t)reg_tx_gain << 8) | tx_gain_reg),
        (uint16_t)(((uint16_t)reg_tx_16 << 8) | 0x0fu),
        (uint16_t)(((uint16_t)reg_tx_en << 8) | 0x07u),
        (uint16_t)(((uint16_t)reg_tx_16 << 8) | 0x6bu),
        (uint16_t)(((uint16_t)reg_rx_gain << 8) | rx_gain_reg),
        (uint16_t)(((uint16_t)reg_rx_mode << 8) | 0x0bu),
        (uint16_t)(((uint16_t)reg_rx_lat << 8) | 0x7du),
        (uint16_t)(((uint16_t)reg_rx_lat << 8) | 0x7cu),
    };
    if (!rfic_write_lpf(&spi, RF_TX_LOGICAL_PORT, FPVOS_L1C_LPF_MULT_33M)) return FPVOS_L1C_TIMEOUT;
    for (size_t i = 0u; i < sizeof(lb_seq) / sizeof(lb_seq[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(lb_seq[i] >> 8), (uint8_t)(lb_seq[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }

    S2_REG32(RF_GPIO_BANK1) = 0u;
    cm7_dsb();
    if (fem_b1_out) *fem_b1_out = S2_REG32(RF_GPIO_BANK1);
    return FPVOS_L1C_OK;
}

static void rfic_tx_loopback_exit(void)
{
    S2_REG32(RF_GPIO_BANK1) = 0u;
    cm7_dsb();
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return;
    struct rfic_spi_port spi = rfic_init_port(RF_TX_LOGICAL_PORT);
    static const uint16_t exit_seq[] = {
        0x7c00u, 0x1000u, 0x3800u, 0x160fu, 0x3e0fu, 0x110bu, 0x390bu,
        0x217cu, 0x297cu,
        0x7c03u, 0x7200u, 0x7c08u, 0x7200u, 0x7c00u,
    };
    for (size_t i = 0u; i < sizeof(exit_seq) / sizeof(exit_seq[0]); i++) {
        (void)rfic_spi_write(&spi, (uint8_t)(exit_seq[i] >> 8), (uint8_t)(exit_seq[i] & 0xffu));
    }
    S2_REG32(RF_GPIO_BANK1) = 0u;
    cm7_dsb();
}
#endif
