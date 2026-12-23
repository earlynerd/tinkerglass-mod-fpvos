/* SPDX-License-Identifier: MIT */
/*
 * rfic.c — Cold-boot AFE 247 MHz PLL + 4x RX ADC + AFE_TX2 gate + 780 MHz DSP PLL,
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
static uint8_t  g_gain_idx[4];
static uint8_t  g_gain_byte[4];
static uint8_t  g_dcoc_cal[4][4];
static uint32_t g_dcoc_valid_mask;
static uint32_t g_fem_rx_b1;
static uint32_t g_fem_rx_b2;

/* Forward declarations into rxdfe.c for closed-loop DCOC calibration. */
static void rxdfe_set_dcoc_bypass(int bypass);
static int  rxdfe_measure_dc(uint32_t ant_mask, int32_t mean_i[4], int32_t mean_q[4]);

static void rfic_delay_us(uint32_t us)
{
    for (volatile uint32_t i = 0u; i < us * 100u; i++) cm7_nop();
}

static uint32_t rf_gpio_map(uint32_t pin)
{
    if (pin >= 24u) pin += 40u;
    if (pin >= 72u && pin <= 80u) pin = 152u - pin;
    return pin;
}

static void rf_gpio_set(uint32_t pin, int high)
{
    uint32_t m = rf_gpio_map(pin);
    volatile uint32_t *reg = (volatile uint32_t *)(uintptr_t)(0x5200c810u + (m >> 3) * 4u);
    uint32_t bit = 1u << (m & 7u);
    if (high) *reg |= bit;
    else      *reg &= ~bit;
}

static void rfic_hw_power_reset(void)
{
    S2_REG32(0x400050d0u) = 0x00010060u;
    S2_REG32(0x520000f8u) = 0u;
    S2_REG32(0x5200cc18u) = 0u;
    S2_REG32(0x5200cc38u) = 0u;
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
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

    /* Enable TX DAC channel clock gates (0x00a0..0x00ac) and cold-boot AFE_TX2 (0x48059600)
     * analog bias around the global AFE bias enable (0x0200), then immediately power AFE_TX2
     * back OFF so the TX DAC stays silent until an explicit timed TX burst. */
    for (uint32_t ch = 0u; ch < 4u; ch++) {
        S2_REG32(AFE_BASE + 0x00a0u + ch * 4u) = 1u;
    }
    S2_REG32(AFE_BASE + 0x1690u) = 0u;
    S2_REG32(AFE_BASE + 0x1610u) = 1u;
    S2_REG32(AFE_BASE + 0x0204u) = 0x0008u;
    S2_REG32(AFE_BASE + 0x1640u) = 0u;
    S2_REG32(AFE_BASE + 0x1644u) = 0u;
    S2_REG32(AFE_BASE + 0x1648u) = 0u;
    S2_REG32(AFE_BASE + 0x1618u) = 0u;
    for (uint32_t off = 0x1620u; off <= 0x163cu; off += 4u) S2_REG32(AFE_BASE + off) = 0x0006u;
    S2_REG32(AFE_BASE + 0x1694u) = 0u;
    S2_REG32(AFE_BASE + 0x1600u) = 1u;
    S2_REG32(AFE_BASE + 0x0200u) = 0x0001u;
    S2_REG32(AFE_BASE + 0x1614u) = 1u;
    rfic_delay_us(100u);
    S2_REG32(AFE_BASE + 0x1604u) = 1u;
    S2_REG32(AFE_BASE + 0x1608u) = 1u;
    S2_REG32(AFE_BASE + 0x160cu) = 1u;
    S2_REG32(AFE_BASE + 0x1688u) = 0u;
    S2_REG32(AFE_BASE + 0x1680u) = 1u;
    S2_REG32(AFE_BASE + 0x1684u) = 1u;
    S2_REG32(AFE_BASE + 0x1618u) = 0u;
    cm7_dsb();
    /* Leave AFE_TX2 strictly powered down at idle. */
    S2_REG32(AFE_BASE + 0x1684u) = 0u;
    S2_REG32(AFE_BASE + 0x1680u) = 0u;
    S2_REG32(AFE_BASE + 0x160cu) = 0u;
    S2_REG32(AFE_BASE + 0x1608u) = 0u;
    S2_REG32(AFE_BASE + 0x1604u) = 0u;
    S2_REG32(AFE_BASE + 0x1614u) = 0u;
    S2_REG32(AFE_BASE + 0x1600u) = 0u;
    S2_REG32(AFE_BASE + 0x1610u) = 0u;
    cm7_dsb();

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

    /* PMU 780 MHz DSP / modem / RXDFE / TXDFE PLL & clock mux bring-up. */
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

    /* Enable RXDFE/modem subsystem clocks. */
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
    uint32_t addr = RFIC_SPI_BASE + RFIC_SPI_STRIDE * port;
    uint32_t companion = RFIC_SPI_COMPANION + RFIC_SPI_COMPANION_STRIDE * port;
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
    for (unsigned a = 0u; a < 4u; a++) {
        int32_t t = (int32_t)trim[a];
        if (t < -12) t = -12;
        if (t >  12) t =  12;
        g_rx_gain_trim[a] = (int8_t)t;
    }
}

static void rx_adc_enable_lane(uint32_t lane, int enable)
{
    uint32_t base = AFE_BASE + 0x1000u + lane * 0x100u;
    if (enable) {
        S2_REG32(base + 0x20u) = 3u;
        S2_REG32(base + 0x54u) = 1u;
        S2_REG32(base + 0x5cu) = 0u;
        S2_REG32(base + 0x50u) = 1u;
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

/* Emergency unconditional TX-off on RFIC port 1 (5.8 GHz TX RFIC) + external FEM RX restore. */
static void rfic_emergency_tx_off(void)
{
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return;
    struct rfic_spi_port spi = rfic_init_port(1u);
    (void)rfic_spi_write(&spi, 0x78u, 0x00u);
    (void)rfic_spi_write(&spi, 0x7cu, 0x00u);
    (void)rfic_spi_write(&spi, 0x10u, 0x00u);
    (void)rfic_spi_write(&spi, 0x16u, 0x0fu);
    (void)rfic_spi_write(&spi, 0x38u, 0x00u);
    (void)rfic_spi_write(&spi, 0x3eu, 0x0fu);
    if (g_fem_rx_b1) S2_REG32(RF_GPIO_BANK1) = g_fem_rx_b1;
    if (g_fem_rx_b2) S2_REG32(RF_GPIO_BANK2) = g_fem_rx_b2;
    cm7_dsb();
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
        0x7c06u, (uint16_t)(0x4100u | b56_41), (uint16_t)(0x4700u | b56_47),
        0x7c00u,
    };
    for (size_t i = 0u; i < sizeof(rx_fe) / sizeof(rx_fe[0]); i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(rx_fe[i] >> 8), (uint8_t)(rx_fe[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }

    /* 3. RX gain & chain enable (only enabled antennas turned on). */
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        uint32_t ant = port * 2u + ch;
        uint8_t gain_reg = ch ? 0x2du : 0x25u;
        uint8_t en_reg   = ch ? 0x28u : 0x20u;
        uint8_t strb_reg = ch ? 0x29u : 0x21u;
        if (pair_mask & (1u << ch)) {
            uint8_t idx = step_pair[ch];
            if (idx >= FPVOS_L1C_GAIN_STEPS) idx = FPVOS_L1C_GAIN_STEPS - 1u;
            uint8_t gb = fpvos_l1c_gain_lut_byte(idx);
            g_gain_idx[ant]  = idx;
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
    uint32_t rc = (g_port_rc_valid & (1u << port)) ? g_port_rc[port] : 16u;
    uint32_t cap = fpvos_l1c_lpf_cap(rc, lpf_mult);
    const uint16_t lpf_seq[5] = { 0x783cu, 0x7c04u, (uint16_t)(0x7700u | cap), 0x7c00u, 0x7800u };
    for (unsigned i = 0u; i < 5u; i++) {
        if (!rfic_spi_write(&spi, (uint8_t)(lpf_seq[i] >> 8), (uint8_t)(lpf_seq[i] & 0xffu))) {
            return FPVOS_L1C_TIMEOUT;
        }
    }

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

    /* Compute external 5.8 GHz FEM RX LNA GPIOs (Goggles 3 Band-4 all-RX = 0x4b; zero TX PA bits!). */
    uint32_t b1 = 0x4bu, b2 = 0u;
    if (mask & 0x03u) b2 |= 0x02u;
    if (mask & 0x0cu) b2 |= 0x01u;
    g_fem_rx_b1 = b1;
    g_fem_rx_b2 = b2;

    S2_REG32(0x400050d0u) = 0x00010060u;
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
    S2_REG32(RF_GPIO_BANK1) = b1;
    S2_REG32(RF_GPIO_BANK2) = b2;
    S2_REG32(0x5200c82cu) = 0x000000f0u;

    for (uint32_t lane = 0u; lane < 4u; lane++) {
        rx_adc_enable_lane(lane, (mask & (1u << lane)) ? 1 : 0);
    }

    /* Always tune RFIC0 if ANT0/1 active, and ALWAYS tune RFIC1 (port 1) with TX banks ready
     * because Goggles 3 5.8 GHz TX routes through TXDFE2 -> AFE_TX2 -> RFIC on SPI port 1! */
    enum fpvos_l1c_status st;
    if (mask & 0x03u) {
        st = rfic_tune_port(0u, mask & 0x03u, 0, nf, pll_words, lpf_mult, &steps[0], &rf_chk[0]);
        if (st != FPVOS_L1C_OK) return st;
    }
    st = rfic_tune_port(1u, (mask >> 2) & 0x03u, 1, nf, pll_words, lpf_mult, &steps[2], &rf_chk[1]);
    return st;
}

static enum fpvos_l1c_status rfic_set_gain_steps(uint32_t ant_mask, const uint8_t steps[4])
{
    if ((S2_REG32(AFE_LOCK_REG) & 1u) == 0u) return FPVOS_L1C_CLK_UNLOCKED;
    for (uint32_t port = 0u; port < 2u; port++) {
        uint32_t pm = (ant_mask >> (port * 2u)) & 0x03u;
        if (!pm) continue;
        uint32_t dirty = 0u;
        for (uint32_t ch = 0u; ch < 2u; ch++) {
            if (!(pm & (1u << ch))) continue;
            uint32_t ant = port * 2u + ch;
            uint32_t s = steps[ant];
            if (s >= FPVOS_L1C_GAIN_STEPS) s = FPVOS_L1C_GAIN_STEPS - 1u;
            uint8_t gb = fpvos_l1c_gain_lut_byte(s);
            if (g_gain_idx[ant] != (uint8_t)s || g_gain_byte[ant] != gb) dirty |= (1u << ch);
        }
        if (!dirty) continue;
        struct rfic_spi_port spi = rfic_init_port(port);
        if (!rfic_spi_write(&spi, 0x7cu, 0x00u)) return FPVOS_L1C_TIMEOUT;
        for (uint32_t ch = 0u; ch < 2u; ch++) {
            if (!(dirty & (1u << ch))) continue;
            uint32_t ant = port * 2u + ch;
            uint32_t s = steps[ant];
            if (s >= FPVOS_L1C_GAIN_STEPS) s = FPVOS_L1C_GAIN_STEPS - 1u;
            uint8_t gb = fpvos_l1c_gain_lut_byte(s);
            uint8_t gain_reg = ch ? 0x2du : 0x25u;
            uint8_t strb_reg = ch ? 0x29u : 0x21u;
            if (!rfic_spi_write(&spi, gain_reg, gb) ||
                !rfic_spi_write(&spi, strb_reg, 0x7du) ||
                !rfic_spi_write(&spi, strb_reg, 0x7cu)) return FPVOS_L1C_TIMEOUT;
            g_gain_idx[ant]  = (uint8_t)s;
            g_gain_byte[ant] = gb;
        }
    }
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
    cm7_dsb();
}
