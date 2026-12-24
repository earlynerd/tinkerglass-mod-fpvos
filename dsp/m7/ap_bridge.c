/*
 * ap_bridge.c — Volatile Cortex-M7 AP bridge for fpvOS on Sparrow2
 * (DJI Goggles 3 zv902, fw 01.00.1600).
 *
 * Loaded volatilely into free AP ITCM at 0x00051000 (replacing S2_START_SLOT
 * 0x898, calling stock omc_init first). Maps SHARERAM 0x73000000..0x733fffff
 * RW Non-Cacheable via unused MPU Region 12 and serves a receive-only
 * SHARERAM/RFIC/RXDFE/DSP command protocol over unused USB bulk interface 10
 * ("usb0bulk10"). Never touches TX or core-reset registers.
 *
 * RFIC tune, search-hold, and RXDFE IQ-dump register layout adapted from
 * tinkerglass mods/analog/hook/hook.c (MIT / AGPL-3.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stddef.h>
#include <stdint.h>

#define FPVOS_TRACK_FN static __attribute__((noinline, minsize, unused))
#define FPVOS_LOOP_FN static __attribute__((noinline, minsize, unused))
#define FPVOS_COMB_FN __attribute__((noinline, minsize, unused)) static
#define FPVOS_SEARCH_FN static __attribute__((noinline, minsize, unused))
#define FPVOS_BINS_FN static __attribute__((noinline, minsize, unused))
#define FPVOS_RXGAIN_FN static __attribute__((noinline, minsize, unused))
#include "../../include/fpvos_combine.h"
#include "../../include/fpvos_reply_loop.h"
#include "../../include/fpvos_rx_gain.h"
#include "../../include/fpvos_rxdfe.h"
#include "../../include/fpvos_search.h"
#include "../../include/fpvos_track.h"
#include "../../include/fpvos_tx_sched.h"
#include "../../include/fpvos_l1c_lite.h"
#include "../../gen/tg_fpvos_contract.h"

typedef int      (*omc_init_fn)(void);
typedef int      (*kal_task_create_fn)(void **handle, const void *attr);
typedef void     (*vtask_delay_fn)(uint32_t ticks);
typedef uint32_t (*xtask_tick_fn)(void);
typedef void    *(*dev_find_name_fn)(const char *name);
typedef void    *(*dev_open_id_fn)(uint32_t dev_id, uint16_t flags);
typedef int      (*dev_control_fn)(void *dev, uint32_t cmd, void *arg);
typedef int      (*dev_read_fn)(void *dev, uint32_t off, void *buf, uint32_t len);
typedef int      (*dev_write_fn)(void *dev, uint32_t off, const void *buf, uint32_t len);
typedef void    *(*pkt_init_fn)(void *raw_hdr, void *buf, uint32_t len);
typedef void     (*pkt_free_fn)(void *pkt);

/* Goggles 3 zv902 fw 01.00.1600 AP M7 entry points (Thumb bit 0 set). */
#define STOCK_OMC_INIT      ((omc_init_fn)0x0000a625u)
#define KAL_TASK_CREATE     ((kal_task_create_fn)0x0001e3d1u)
#define VTASK_DELAY         ((vtask_delay_fn)0x00031809u)
#define XTASK_GET_TICK      ((xtask_tick_fn)0x000350edu)
#define DEV_FIND_NAME       ((dev_find_name_fn)0x0000e311u)
#define DEV_OPEN_ID         ((dev_open_id_fn)0x0000e36du)
#define DEV_CONTROL         ((dev_control_fn)0x0000e349u)
#define DEV_READ            ((dev_read_fn)0x0000e399u)
#define DEV_WRITE           ((dev_write_fn)0x0000e425u)
#define STOCK_PKT_INIT      ((pkt_init_fn)0x00021b5du)
#define STOCK_PKT_FREE      ((pkt_free_fn)0x00021ca9u)
#define IOCTL_DEV_READ_TIMEOUT 0x10090000u /* f_bulk.c timeout read: arg[1]=buf, arg[2]=len, arg[4]=timeout_us */
#define IOCTL_USB_BULK_IN_Z    0x1061000du

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define MPU_RNR             0xe000ed98u
#define MPU_RBAR            0xe000ed9cu
#define MPU_RASR            0xe000eda0u
#define COREDEBUG_DEMCR     0xe000edfcu
#define DWT_CTRL            0xe0001000u
#define DWT_CYCCNT          0xe0001004u
#define M7_SCB_DCCMVAC      (*(volatile uint32_t *)0xe000ef68u)

__attribute__((noinline, minsize))
static void dcache_clean_range(uint32_t addr, uint32_t len) {
    uint32_t p = addr & ~31u;
    uint32_t end = addr + len;
    __asm__ volatile("dsb sy" ::: "memory");
    while (p < end) {
        M7_SCB_DCCMVAC = p;
        p += 32u;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}
#define DWT_LAR             0xe0001fb0u
#define BB_TIMER_0          0x52000028u /* Live 122.88 MHz [31:20]=sf(0..1023), [19:0]=tick(0..122879) */
#define BB_TIMER_0_CYCLE    0x5200002cu
#define BB_TIMER_0_LATCH    0x52000130u /* Bit 0: write-1 snapshot latch into 0x52000028/2c */

/* SHARERAM & read-only L1C ITCM/DTCM ranges */
#define SHM_MIN             0x73000000u
#define SHM_MAX             0x73400000u
#define L1C_ITCM_RO_MIN     0x71000000u
#define L1C_ITCM_RO_MAX     0x71050000u
#define L1C_DTCM_RO_MIN     0x71200000u
#define L1C_DTCM_RO_MAX     0x71290000u

/* L1C / RXDFE / IQ-dump registers (Goggles 3 zv902 fw 01.00.1600) */
#define L1C_DUMP_BASE_PTR   0x71202780u
#define L1C_RXDFE_DUMP_CTL  0x71203634u
#define IQ_DUMP_FALLBACK    0x50020000u

#define G3_SCAN_SLOT0_A     0x71286ab0u
#define G3_SCAN_SLOT1_A     0x71286ab8u
#define G3_SCAN_SLOT1_BW    0x71286abcu
#define G3_SCAN_SLOT0_B     0x71286ac4u
#define G3_SCAN_SLOT1_B     0x71286ac8u
#define L1C_RF_CUR_NF       0x71248f7cu

#define RXDFE_POWER(i)      (0x52041038u + 0x1000u * (i))
#define RXDFE_TICKS(i)      (0x520410b8u + 0x1000u * (i))

#define L1C_RX_COUNT        0x7302f8a8u
#define L1C_RX_COUNT_STOCK  0xfe1ff7fbu
#define L1C_RX_COUNT_ALL    0xbf004608u
#define L1C_SEARCH_BR       0x7302a690u
#define L1C_SEARCH_STOCK    0xe027e146u
#define L1C_SEARCH_HOLD     0xe11ae11bu

/* Quiet SHARERAM ring for RXDFE IQ_DUMP (outside 10/20 MHz stock RX pool 0x73200000..0x732effff) */
#define IQ_RING_BASE        0x732f0000u
#define IQ_RING_SUBFRAME    122880u

/* Volatile TX waveform staging buffer & safety bounds (0x733a8000..0x733c6000, <= 2.000 ms) */
#define RF_NVRAM_BASE       0x73002800u
/* LK strips the 0x50-byte SDRH header when loading rf_nvram.bin to 0x73002800.
 * Band 4 (5.8 GHz) TX gain table is 46 u32 entries at +0x354 + 4*0xb8, ordered
 * high-to-low power (idx 0 = 0x16 max power -> idx 41..44 = 0x82..0x80 min power). */
#define RF_NVRAM_B4_TX_OFF  (0x354u + 4u * 46u * 4u)
#define RF_NVRAM_B4_MIN_IDX 44u    /* 0x80 = maximum attenuation / minimum bench TX power */
#define TX_BUF_BASE         0x73100000u /* stock 2-slot TX SHARERAM DMA buffer (0x73100000..0x7313c307) */
#define TX_MAX_SAMPLES      25600u      /* 1.6667 ms @ 15.36 MS/s hard safety cap (25 x 1024) */
#define TX_BUF_MAX_BYTES    (TX_MAX_SAMPLES * 4u) /* 102,400 B */
#define TXDFE_WIN_MIN       0x73100000u /* TXDFE2 SHARERAM DMA bank (0x73100000..0x731ffff8) */
#define TXDFE_WIN_END       0x731ffff8u
#define SCHED_MAX_BURST     245760u     /* 2.000 ms @ 122.88 MHz */
#define L1C_TXDFE_DESC_SHM  0x733f8400u /* 144 B (36-word) TXDFE CFG descriptor */

#define FPVS_MAGIC          0x53565046u /* 'FPVS' */

#define CMD_READ_SHM        2u
#define CMD_TUNE_5G         4u
#define CMD_WRITE_SHM       8u
#define CMD_TX_INFO         11u
#define CMD_TX_STAGE        12u
#define CMD_L1C_STAT        15u
#define CMD_STREAM_FIQ      16u
#define CMD_RFC_SPLICE      17u
#define CMD_TX_STAGE_AT     18u /* a0 = absolute SHARERAM addr (TX slot), a1 = len (<= 16 KiB) */
#define CMD_SCHED_CTL       19u /* a0 = op (SCHED_OP_*), a1 = payload bytes */
#define CMD_DSP_CTL         21u /* a0 = op (DSP_CTL_*), a1 = start address: our own DSP image */
#define CMD_STREAM_DUPLEX   20u /* CMD_STREAM_FIQ + host slot writes/heartbeats on bulk-OUT */
#define SCHED_OP_CONFIG     1u
#define SCHED_OP_START      2u
#define SCHED_OP_ANCHOR     3u
#define SCHED_OP_STOP       4u
#define SCHED_OP_STATUS     5u
#define SCHED_OP_READY      6u
#define DUPLEX_MAGIC        0x57505646u /* 'FVPW' host -> AP packet during CMD_STREAM_DUPLEX */
#define DUPLEX_OP_WRITE     1u /* a0 = addr, a1 = len, then len bytes */
#define DUPLEX_OP_READY     2u /* a0 = slot, a1 = seq */
#define DUPLEX_OP_SAY       9u /* fpvos_reply_loop.h */
#define DUPLEX_OP_HB        3u
#define DUPLEX_OP_ANCHOR    4u /* a0 = anchor_tx, a1 = anchor_frac */
#define DUPLEX_OP_TURN      7u
#define DUPLEX_OP_BINS      8u
#define DUPLEX_OP_RXGAIN    6u /* a0 = antenna (0/1), a1 = 2 dB steps below the gain the stock L1C set */
#define DUPLEX_OP_END       5u /* host is done: leave the stream loop now (clean early stop) */
#define DUPLEX_MAX_CHUNK    16384u
#define FIQ_TLM_OFF         61504u /* 16 scheduler telemetry words inside each streamed FIQ1 slot */
#define MAX_SHM_XFER        4096u

/* L1C continuous 1 kHz FIQ1 ring + 4x 32 KiB AP async USB3 bounce pool (strictly below stock 0x732f7300) */
#define L1C_CTRL_BASE       0x733f8100u
#define L1C_RFC_CMD_BASE    0x733f8200u
#define RFC_ARM_MAGIC       0x31434652u /* 'RFC1' */
#define FIQ_MAGIC           0x31514946u /* 'FIQ1' */
#define FIQ_RING_BASE       0x73280000u /* 4 x 64 KiB = 0x73280000..0x732bffff */
#define FIQ_RING_SLOTS      4u
#define FIQ_SLOT_BYTES      0x10000u    /* 65,536 B (2 x 32 KiB chunks) */
#define FIQ_CHUNK_BYTES     0x8000u     /* 32,768 B per async USB3 DMA transfer */
#define FIQ_SEQ_TAIL_OFF    0xfffcu
#define AP_BOUNCE_BASE      0x732c0000u /* 4 x 32 KiB = 0x732c0000..0x732dffff */
#define AP_ASYNC_DESC_BASE  0x73072400u /* 4 x 64 B async pkt_hdr descriptors (MPU R10 low SHM) */
#define AP_ASYNC_NUM_DESCS  4u

struct ap_async_desc {
    volatile uint32_t w[16];
};

struct __attribute__((packed)) fpvs_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
};

struct __attribute__((packed)) fpvs_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

struct kal_task_attr {
    const char *name;
    void       *stack_buf;
    uint32_t    stack_size;
    uint32_t    priority;
    uint32_t    flags;
    void      (*entry)(void *);
    void       *arg;
    uint32_t    rsv[3];
};

static void    *g_task;
static uint8_t  g_rx[256];
static uint8_t  g_tx[MAX_SHM_XFER];

static void map_shareram_mpu_r12(void) {
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x73000000u | 0x10u | 12u;
    /* XN=1, AP=3 (full RW), TEX=0 C=0 B=0 (Non-Cacheable), SIZE=21 (4 MiB), EN=1 */
    REG32(MPU_RASR) = 0x1308002bu;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

__attribute__((noinline, minsize))
static int l1c_lite_on(void) {
    return REG32((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL) == (uint32_t)TG_S2DSP_L1C_LITE_MAGIC;
}

__attribute__((noinline, minsize))
static uint32_t l1c_lite_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    uint32_t seq = mb->req_seq + 1u;
    if (seq == 0u) seq = 1u;
    mb->req_op = op;
    mb->req_args[0] = a0;
    mb->req_args[1] = a1;
    mb->req_args[2] = a2;
    __asm__ volatile("dsb sy" ::: "memory");
    mb->req_seq = seq;
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint32_t s = 0u; s < 4000u; s++) {
        if (mb->rsp_seq == seq) return mb->rsp_status;
    }
    for (uint32_t t = 0u; t < 200u; t++) {
        if (mb->rsp_seq == seq) return mb->rsp_status;
        VTASK_DELAY(1u);
    }
    return FPVOS_L1C_TIMEOUT;
}

__attribute__((noinline, minsize))
static uint32_t get_live_dump_base(void) {
    if (l1c_lite_on()) return IQ_DUMP_FALLBACK;
    uint32_t base = REG32(L1C_DUMP_BASE_PTR);
    if (base < 0x50000000u || base > 0x53000000u || (base & 0xfffu) != 0u)
        base = IQ_DUMP_FALLBACK;
    return base;
}

static int is_valid_nf(uint32_t nf) {
    if (nf >= 0x0810u && nf <= 0x0887u) return 1; /* 5130..5249 MHz */
    if (nf >= 0x08ecu && nf <= 0x0adfu) return 1; /* 5470.5..5969.5 MHz */
    return 0;
}

__attribute__((noinline, minsize))
static void search_release(void) {
    if (l1c_lite_on()) return;
    if (REG32(L1C_SEARCH_BR) == L1C_SEARCH_HOLD) {
        REG32(L1C_SEARCH_BR) = L1C_SEARCH_STOCK;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
    }
}

__attribute__((noinline, minsize))
static void search_hold(void) {
    if (l1c_lite_on()) return;
    if (REG32(L1C_SEARCH_BR) == L1C_SEARCH_STOCK) {
        REG32(L1C_SEARCH_BR) = L1C_SEARCH_HOLD;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
    }
}

/* Align all 4 Band-2 (5.8 GHz) RXDFE paths to mode 2 so multi-antenna RXDFE packing
 * produces clean, zero-skew 8 B/sample records (same delay: [c0,c1,c2,c3] -> [0,c0,c1,c2+c3]).
 * Must run BEFORE search_hold() and let 2 unheld windows close so L1C prepares new windows with mode 2. */
#define L1C_CAL_MODE(a)   ((uint32_t)TG_S2DSP_L1C_RXDFE_CAL_TABLE_AXI + 2u * 0x70u + (a) * 0x1cu)
#define L1C_CAL_RESULT(a) ((uint32_t)TG_S2DSP_L1C_IQ_CAL_SHM + 2u * 0x120u + (a) * 0x24u)
__attribute__((noinline, minsize))
static uint32_t cal_align(void) {
    uint32_t changed = 0u;
    for (uint32_t i = 0u; i < 4u; i++) {
        const uint32_t e = REG32(L1C_CAL_MODE(i));
        if ((e & 0xffffu) || ((e >> 16) & 0xffu) != 3u) continue;
        const uint32_t w1 = REG32(L1C_CAL_MODE(i) + 4u), w2 = REG32(L1C_CAL_MODE(i) + 8u);
        const int32_t c0 = (int16_t)(w1 & 0xffffu), c1 = (int16_t)(w1 >> 16),
                      c2 = (int16_t)(w2 & 0xffffu), c3 = (int16_t)(w2 >> 16);
        const int32_t t3 = c2 + c3;
        if (t3 > 511 || t3 < -512) continue;
        const uint32_t r = L1C_CAL_RESULT(i);
        if ((REG32(r + 0x90u) & 0xffu) == 3u && REG32(r + 0xb0u)) {
            REG32(r + 0x90u) = (REG32(r + 0x90u) & ~0xffu) | 2u;
            REG32(r + 0x94u) = 0u;
            REG32(r + 0x98u) = (uint32_t)c0;
            REG32(r + 0x9cu) = (uint32_t)c1;
            REG32(r + 0xa0u) = (uint32_t)t3;
        }
        REG32(L1C_CAL_MODE(i) + 4u) = (uint32_t)c0 << 16;
        REG32(L1C_CAL_MODE(i) + 8u) = ((uint32_t)c1 & 0xffffu) | ((uint32_t)t3 << 16);
        REG32(L1C_CAL_MODE(i)) = (e & ~0xff0000u) | (2u << 16);
        changed = 1u;
    }
    if (changed) __asm__ volatile("dsb sy" ::: "memory");
    return changed;
}
__attribute__((noinline, minsize))
static uint32_t tune_5g(uint32_t nf, uint32_t bw_arg, uint32_t *out_ms) {
    uint32_t bw = bw_arg & 0xffu;
    uint32_t do_hold = (bw_arg & 0x100u) ? 0u : 1u; /* bit 8 = no-hold fast scan mode */

    if (l1c_lite_on()) {
        REG32(L1C_CTRL_BASE + 0x90u) = 0u;
        uint32_t t0 = XTASK_GET_TICK();
        uint32_t rate = (bw == 5u) ? FPVOS_L1C_RATE_22M4 : FPVOS_L1C_RATE_15M36;
        uint32_t st = l1c_lite_rpc(FPVOS_L1C_CMD_TUNE, nf, 0x03u | (rate << 8), FPVOS_L1C_GAIN_DB_MAX);
        if (out_ms) *out_ms = XTASK_GET_TICK() - t0;
        volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
        return (st == FPVOS_L1C_OK) ? (mb->cur_nf & 0xffffu) : 0u;
    }

    search_release();
    REG32(L1C_CTRL_BASE + 8u) = 0u; /* release L1C scan-lock while retuning */
    REG32(L1C_CTRL_BASE + 0x90u) = 0u; /* the stock rate, until the stream sees the search held again */
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    uint32_t win_old = cal_align() ? 2u : 0u;
    if (REG32(L1C_RX_COUNT) == L1C_RX_COUNT_STOCK) {
        REG32(L1C_RX_COUNT) = L1C_RX_COUNT_ALL;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
        win_old = 2u;
    }

    uint32_t bw_hi = (bw == 4u || bw == 5u) ? (bw << 16) : (REG32(G3_SCAN_SLOT0_A) & 0xffff0000u);
    if (bw_hi == 0u) bw_hi = (4u << 16);

    uint32_t cur = 0u, ms = 0u;
    for (; ms < 2500u; ms++) {
        /* Re-apply scan slots if CP/L1C cold-boot init overwrote them with stock 0x0a00. */
        if (REG32(G3_SCAN_SLOT0_A) != (bw_hi | nf)) {
            if (bw == 4u || bw == 5u) REG32(G3_SCAN_SLOT1_BW) = bw;
            uint32_t flg = REG32(G3_SCAN_SLOT1_A) & 0x0000ffffu;
            if (flg == 0u) flg = 1u;
            REG32(G3_SCAN_SLOT0_A) = bw_hi | nf;
            REG32(G3_SCAN_SLOT1_A) = flg | (nf << 16);
            REG32(G3_SCAN_SLOT0_B) = bw_hi | nf;
            REG32(G3_SCAN_SLOT1_B) = bw_hi | nf;
            __asm__ volatile("dsb sy\n\t" ::: "memory");
        }
        cur = REG32(L1C_RF_CUR_NF) & 0xffffu;
        if (cur == nf) break;
        VTASK_DELAY(1u);
    }
    if (cur == nf) {
        /* Engage native L1C Band-4 scan-lock at target nf (zero retunes, zero RXDFE stalls!) */
        REG32(L1C_CTRL_BASE + 8u) = nf;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
        VTASK_DELAY(35u); /* wait for RFIC PLL/AGC unmute */
        if (win_old || do_hold) {
            /* Wait for 2 unheld windows to close after cal_align()/RX_COUNT change (RXDFE_TICKS(0)
             * standing still >= 3 ms) and 3 consecutive active ms before holding. */
            uint32_t last_t = REG32(RXDFE_TICKS(0u)), still = 0u, run = 0u;
            uint32_t lim = win_old ? 400u : 150u;
            for (uint32_t w = 0u; w < lim && (win_old || run < 3u); w++) {
                VTASK_DELAY(1u);
                uint32_t t = REG32(RXDFE_TICKS(0u));
                if (t != last_t) { run++; still = 0u; last_t = t; }
                else { run = 0u; if (++still == 3u && win_old) win_old--; }
            }
            if (do_hold && run >= 3u) search_hold();
        }
    }
    if (out_ms) *out_ms = ms;
    return cur;
}

__attribute__((noinline, minsize))
static void fill_rx_stats(uint32_t out[11], uint32_t second_word) {
    int lite = l1c_lite_on();
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    out[0]  = lite ? mb->cur_nf : REG32(L1C_RF_CUR_NF);
    out[1]  = second_word;
    for (uint32_t i = 0u; i < 4u; i++) {
        out[2u + i] = lite ? mb->rx_power[i] : REG32(RXDFE_POWER(i));
    }
    out[6]  = REG32(RXDFE_TICKS(0u));
    out[7]  = REG32(RXDFE_TICKS(1u));
    out[8]  = REG32(RXDFE_TICKS(2u));
    out[9]  = REG32(RXDFE_TICKS(3u));
    out[10] = lite ? L1C_SEARCH_HOLD : REG32(L1C_SEARCH_BR);
}

static uint32_t g_tx_staged_samples;
static uint32_t g_tx_last_hb_tick;
static uint32_t g_stream_tx_ok;
static uint32_t g_stream_tx_err;
static uint32_t g_duplex_writes;
static volatile uint32_t g_duplex_end;
static uint32_t g_duplex_rejects;
static int usb_recv_all(void *dev, uint8_t *dst, uint32_t len);

#define SCHED ((struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE)

static void sched_stop(void) {
    SCHED->enable = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void sched_hb(void) {
    SCHED->heartbeat++;
}

/* A write of [addr, addr+len) is allowed only inside one configured scheduler slot (within the
 * TXDFE DMA window). Returns 1 = ok, 0 = reject, 2 = slot still PLAYING after waiting wait_ms. */
__attribute__((noinline, minsize))
static int sched_slot_write_chk(uint32_t addr, uint32_t len, uint32_t wait_ms) {
    struct fpvos_sched *sc = SCHED;
    if ((addr & 3u) != 0u || (len & 3u) != 0u || len == 0u) return 0;
    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t b = sc->slot[k].addr;
        if (b < TXDFE_WIN_MIN || b + TX_BUF_MAX_BYTES > TXDFE_WIN_END) continue;
        if (addr < b || addr + len < addr || addr + len > b + TX_BUF_MAX_BYTES) continue;
        for (uint32_t w = 0u; w < wait_ms && sc->slot[k].state == FPVOS_SLOT_PLAYING; w++) VTASK_DELAY(1u);
        if (sc->slot[k].state == FPVOS_SLOT_PLAYING) return 2;
        if (sc->slot[k].state == FPVOS_SLOT_READY) sc->slot[k].state = FPVOS_SLOT_FREE; /* rewrite */
        return 1;
    }
    return 0;
}

__attribute__((noinline, minsize))
static int sched_set_ready(uint32_t k, uint32_t seq) {
    struct fpvos_sched *sc = SCHED;
    if (k > 1u || sc->slot[k].state == FPVOS_SLOT_PLAYING) return -1;
    sc->slot[k].seq = seq;
    __asm__ volatile("dsb sy" ::: "memory");
    sc->slot[k].state = FPVOS_SLOT_READY;
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

/* CONFIG payload (words): flags, period_q8, lat_total, burst_ticks, spi_cnt, desc_cnt,
 * slot_addr[2], slot_nsamp[2], spi[spi_cnt], desc[desc_cnt], txdfe[2][36] (LIVE only). */
__attribute__((noinline, minsize))
static uint32_t sched_config(const uint32_t *p, uint32_t nwords) {
    struct fpvos_sched *sc = SCHED;
    if (nwords < 10u) return 0xe0000020u;
    uint32_t flags = p[0], period = p[1], lat = p[2], burst = p[3], scnt = p[4], dcnt = p[5];
    uint32_t live = flags & FPVOS_SCHED_F_LIVE;
    if (scnt < 2u || scnt > 64u || dcnt < 5u || dcnt > 32u) return 0xe0000021u;
    if (nwords != 10u + scnt + dcnt + (live ? 72u : 0u)) return 0xe0000022u;
    if (period < (4000u * 123u * 256u) || period > (8000u * 123u * 256u)) return 0xe0000023u;
    if (lat > 4u * FPVOS_SCHED_TICKS_SF || burst > SCHED_MAX_BURST) return 0xe0000024u;
    const uint32_t *spi = p + 10u, *desc = spi + scnt, *td = desc + dcnt;
    if ((flags & FPVOS_SCHED_F_WAIT) && dcnt < FPVOS_SCHED_WAIT_IDX + FPVOS_SCHED_WAIT_WORDS) return 0xe0000025u;
    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t a = p[6u + k], n = p[8u + k];
        if ((a & 7u) != 0u || a < TXDFE_WIN_MIN || a + TX_BUF_MAX_BYTES > TXDFE_WIN_END) return 0xe0000026u;
        if (n == 0u || n > TX_MAX_SAMPLES || (n & 1023u) != 0u) return 0xe0000027u;
        if (live) {
            if (!fpvos_sched_txdfe_ok(td + 36u * k, a, n)) return 0xe0000028u;
            if (n * 8u > burst) return 0xe0000029u;
        }
    }
    if (live && !fpvos_sched_spi_safe(spi, scnt)) return 0xe000002au;

    sched_stop();
    volatile uint32_t *rcmd = (volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE;
    for (uint32_t w = 0u; w < 10u && rcmd[6] >= 2u; w++) VTASK_DELAY(1u); /* let a burst finish */
    rcmd[0] = 0u;
    if (rcmd[6] < 2u) rcmd[6] = 0u;
    rcmd[2] = scnt;
    rcmd[3] = dcnt;
    for (uint32_t i = 0u; i < scnt; i++) rcmd[8u + i] = spi[i];
    for (uint32_t i = 0u; i < dcnt; i++) rcmd[72u + i] = desc[i];
    volatile uint32_t *z = (volatile uint32_t *)(uintptr_t)FPVOS_SCHED_BASE;
    for (uint32_t i = 0u; i < FPVOS_SCHED_SIZE / 4u; i++) z[i] = 0u;
    sc->flags = flags;
    sc->period_q8 = period;
    sc->lat_total = lat;
    sc->burst_ticks = burst;
    for (uint32_t k = 0u; k < 2u; k++) {
        sc->slot[k].addr = p[6u + k];
        sc->slot[k].nsamp = p[8u + k];
        if (live) for (uint32_t i = 0u; i < 36u; i++) sc->txdfe[k][i] = td[36u * k + i];
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return 0u;
}

__attribute__((noinline, minsize))
static void sched_anchor(uint32_t tx, uint32_t frac) {
    struct fpvos_sched *sc = SCHED;
    sc->anchor_tx = tx % FPVOS_SCHED_WRAP;
    sc->anchor_frac = frac & 0xffu;
    sc->period_q8 = fpvos_sched_anchor_period(sc->period_q8, frac); /* track the measured cycle */
    __asm__ volatile("dsb sy" ::: "memory");
    sc->anchor_gen++;
}

/* 14 L1C telemetry words + enable + packed slot states/seqs. */
__attribute__((noinline, minsize))
static void sched_tlm(volatile uint32_t *out) {
    const volatile uint32_t *t = (const volatile uint32_t *)(uintptr_t)(FPVOS_SCHED_BASE + FPVOS_SCHED_TLM_OFF);
    for (uint32_t i = 0u; i < FPVOS_SCHED_TLM_WORDS; i++) out[i] = t[i];
    out[14] = SCHED->enable;
    out[15] = SCHED->slot[0].state | (SCHED->slot[1].state << 4) |
              ((SCHED->slot[0].seq & 0x3fffu) << 8) | ((SCHED->slot[1].seq & 0x3ffu) << 22);
}

/* Duplex receiver: never sleeps inside the stream loop. A WRITE payload is pulled in pieces as
 * it arrives (state kept across polls), so a 16 KiB packet whose USB data is still in flight
 * does not stall FIQ1 streaming for whole 1 ms RTOS ticks. A WRITE to a slot that is still
 * PLAYING is deferred (header kept) until the burst has finished; order is preserved. */
static uint32_t g_dx_addr, g_dx_left, g_dx_sink; /* sink: 1 = nowhere, 2 = the DSP's table, 3 = g_loop.in */
static fpvos_bins_sched g_bins;     /* which symbols are in which block */
static fpvos_bins_step  g_bins_step;
static uint32_t         g_bins_words; /* the DSP goes on to the data bits */
static int32_t          g_bins_period;
static fpvos_track      g_track;    /* then: keeps it on the bursts */
static uint32_t         g_tab_new, g_block_lin, g_ul_known, g_rr_fast;
static int32_t          g_ul_after; /* the replies' time after the bursts */
static fpvos_seek       g_seek;     /* finds the bursts, if the host has ordered that */
static uint32_t         g_seek_on, g_seek_new, g_muted;
static fpvos_comb       g_comb;     /* 2 or 4 antennas to one */
static uint32_t         g_comb_want, g_comb_on, g_comb_took, g_comb_new, g_comb_tlm, g_comb_tlm2; /* new: blocks until the noise is another */
static uint32_t g_dx_hold, g_dx_hold_addr, g_dx_hold_len;
static uint32_t g_dx_nb_fallback;
static uint32_t g_dx_prof[8]; /* [0] empty hdr reads [1] ms in them [2] max ms [3] empty payload reads [4] ms in them [5] max [6] idle-no-slot ms [7] frames */

/* Non-blocking bulk-OUT read via f_bulk.c IOCTL_DEV_READ_TIMEOUT (timeout_us=0 -> -110 on
 * empty, avoiding DEV_READ's 10 ms blocking timeout). Falls back cleanly to DEV_READ if the
 * ioctl reports unsupported (-5) or uninitialized cqueue (-3). */
__attribute__((noinline, minsize))
static int dx_read(void *dev, void *dst, uint32_t len, uint32_t k) {
    uint32_t t0 = XTASK_GET_TICK();
    int n;
    if (!g_dx_nb_fallback) {
        uint32_t arg[5] = { 0u, (uint32_t)(uintptr_t)dst, len, 0u, 0u };
        n = DEV_CONTROL(dev, IOCTL_DEV_READ_TIMEOUT, arg);
        if (n == -110) {
            n = 0;
        } else if (n == -5 || n == -3) {
            g_dx_nb_fallback = 1u;
            n = DEV_READ(dev, 0u, dst, len);
        }
    } else {
        n = DEV_READ(dev, 0u, dst, len);
    }
    if (n <= 0) {
        uint32_t dt = XTASK_GET_TICK() - t0;
        g_dx_prof[k]++;
        g_dx_prof[k + 1u] += dt;
        if (dt > g_dx_prof[k + 2u]) g_dx_prof[k + 2u] = dt;
    }
    return n;
}

static fpvos_reply_loop g_loop;
static uint32_t g_say, g_make, g_make_seq, g_make_sym; /* the order arriving; a reply is being made, which, its next symbol */
static uint32_t g_lite_pwr[4];

__attribute__((noinline, minsize))
static void duplex_reset(void) {
    g_make = 0u;
    fpvos_loop_reset(&g_loop);
    g_dx_addr = g_dx_left = g_dx_sink = 0u;
    g_bins.on = g_bins.run = g_bins.renew = g_bins_words = g_tab_new = g_ul_known = 0u;
    g_seek_on = g_seek_new = g_muted = 0u;
    g_seek.good = 0;
    g_dx_hold = g_dx_hold_addr = g_dx_hold_len = 0u;
    g_dx_nb_fallback = 0u;
    g_lite_pwr[0] = g_lite_pwr[1] = g_lite_pwr[2] = g_lite_pwr[3] = 0u;
    for (uint32_t i = 0u; i < 8u; i++) g_dx_prof[i] = 0u;
}

__attribute__((noinline, minsize))
static int duplex_begin_write(uint32_t addr, uint32_t len) {
    int ok = (len <= DUPLEX_MAX_CHUNK) ? sched_slot_write_chk(addr, len, 0u) : 0;
    if (ok == 2) { /* slot still playing: keep the header, take the payload later */
        g_dx_hold = 1u;
        g_dx_hold_addr = addr;
        g_dx_hold_len = len;
        return 0;
    }
    g_dx_hold = 0u;
    g_dx_addr = addr;
    g_dx_left = (len < (1u << 20)) ? len : (1u << 20);
    g_dx_sink = (ok == 1) ? 0u : 1u;
    if (g_dx_sink) g_duplex_rejects++;
    return 1;
}

static uint32_t reply_step(void);
static uint32_t bb_now(void);

/* ---- RX gain ----
 * A direct write of the RFIC's gain register takes effect within two samples and without a new receive
 * window (method: tinkerglass mods/analog/hook/hook.c). SPI port 0 drives ANT0/1, SPI port 1 drives ANT2/3
 * (and is shared with timed 5.8 GHz TX bursts, while port 0 is shared with rx_mute): all writes wait for
 * fpvos_sched_spi0_free() away from our reply. Touches bank-0 RX gain registers 0x25/0x2d only, never TX ones. */
#define RXGAIN_STEPS        FPVOS_GAIN_TABLE_STEPS
#define RF_GPIO_BANK2       ((uint32_t)TG_S2DSP_RF_GPIO_BANK2_MMIO)
#define RXGAIN_WORD(i)      REG32((uint32_t)TG_S2DSP_L1C_RX_GAIN_WORD + 4u * (i)) /* [24:17] = gain byte */
#define RXGAIN_EVERY        8u /* frames (1 ms) between rewrites */
#define RXGAIN_AUTO         0xffffffffu
#define RXGAIN_OURS         79872u      /* 650 us: half a ms, and the switching */
static uint32_t g_rxg_on, g_rxg_fix, g_rxg_ctl, g_rxg_fem_set, g_rxg_base[4], g_rxg_n, g_rxg_err, g_rxg_tlm[4], g_rxg_due;
static fpvos_rx_gain g_rxg[4];

__attribute__((noinline, minsize))
static uint32_t rfspi_write(uint32_t port, uint32_t word) {
    const uint32_t base = (uint32_t)TG_S2DSP_RFC_SPI_BASE + port * (uint32_t)TG_S2DSP_RFC_SPI_STRIDE;
    const uint32_t comp = (uint32_t)TG_S2DSP_RFC_SPI_COMPANION_BASE + port * (uint32_t)TG_S2DSP_RFC_SPI_COMPANION_STRIDE;
    REG32(base + 0x50u) = 2u;
    REG32(base + 0x14u) = word;
    REG32(base + 0x1cu) = ((comp >> 8) << 1) | 1u;
    for (uint32_t k = 0u; k < 2000u; k++) {
        if (REG32(base + 0x44u) & 2u) {
            REG32(base + 0x50u) = 2u;
            return 0u;
        }
    }
    return 1u;
}

/* Antennas 0..1 (2-ant) or 0..3 (4-ant): g_rxg[].down (or g_rxg_fix) steps below the stock L1C gain */
__attribute__((noinline, minsize))
static void rxgain_apply(void) {
    const int lite = l1c_lite_on();
    const uint32_t n_ant = g_comb_on == 2u ? 4u : 2u;
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (lite) {
        uint32_t packed = 0u;
        for (uint32_t a = 0u; a < n_ant; a++) {
            if (!g_rxg_on) {
                uint32_t idx = mb->gain_idx[a];
                if (idx >= RXGAIN_STEPS) idx = RXGAIN_STEPS - 1u;
                g_rxg_base[a] = (idx > 16u) ? (idx - 16u) : 0u;
                g_rxg[a].down = idx - g_rxg_base[a];
            } else if (g_rxg_fix == RXGAIN_AUTO) {
                uint32_t k = g_rxg_base[a] + g_rxg[a].down;
                if (g_rxg[a].down >= FPVOS_GAIN_MAX_DOWN && k < RXGAIN_STEPS - 1u) {
                    uint32_t shift = (RXGAIN_STEPS - 1u) - k;
                    if (shift > 8u) shift = 8u;
                    g_rxg_base[a] += shift;
                    g_rxg[a].down -= shift;
                } else if (g_rxg[a].down == 0u && g_rxg_base[a] > 0u) {
                    uint32_t shift = g_rxg_base[a];
                    if (shift > 8u) shift = 8u;
                    g_rxg_base[a] -= shift;
                    g_rxg[a].down += shift;
                }
            }
            uint32_t base = (g_rxg_fix == RXGAIN_AUTO) ? g_rxg_base[a] : 0u;
            uint32_t down = (g_rxg_fix == RXGAIN_AUTO) ? g_rxg[a].down : (g_rxg_fix & 63u);
            packed |= fpvos_rx_gain_index(base, down, fpvos_rxgain_ctl_trim(g_rxg_ctl, a), RXGAIN_STEPS) << (a << 3);
        }
        g_rxg_on = 1u;
        uint32_t bad = (l1c_lite_rpc(FPVOS_L1C_CMD_SET_GAIN_STEPS, n_ant == 4u ? 0x0fu : 0x03u, packed, 0u) != FPVOS_L1C_OK);
        for (uint32_t a = 0u; a < n_ant; a++) {
            uint32_t k = mb->gain_idx[a], byte = mb->gain_byte[a];
            g_rxg_tlm[a] = 0x80000000u | (k & 0x7fu) << 24 | (g_rxg_err & 0xffu) << 16 | k << 8 | byte;
            if (!bad) {
                if (g_rxg[a].wait) g_comb_new = 4u;
                fpvos_rx_gain_written(&g_rxg[a]);
            }
        }
        g_rxg_err += bad;
    } else {
        const uint32_t t = REG32((uint32_t)TG_S2DSP_L1C_RX_GAIN_TABLE_PTR);
        if (t < 0x73002b54u || t > 0x73003000u || (t & 3u)) { g_rxg_err++; return; }
        for (uint32_t a = 0u; !g_rxg_on && a < 4u; a++) {
            uint32_t byte = (RXGAIN_WORD(a) >> 17) & 0xffu, k = 0u;
            while (k < RXGAIN_STEPS && (REG32(t + 4u * k) & 0xffu) != byte) k++;
            if (k == RXGAIN_STEPS) {
                if (a >= 2u) k = g_rxg_base[a & 1u];
                else { g_rxg_err++; return; }
            }
            g_rxg_base[a] = k;
        }
        g_rxg_on = 1u;
        const uint32_t n_ports = n_ant >> 1;
        for (uint32_t p = 0u; p < n_ports; p++) {
            uint32_t bad = rfspi_write(p, 0x7c00u); /* register bank 0, as the stock lists do */
            for (uint32_t ch = 0u; ch < 2u; ch++) {
                const uint32_t a = 2u * p + ch;
                const uint32_t down = g_rxg_fix == RXGAIN_AUTO ? g_rxg[a].down : g_rxg_fix & 63u;
                const uint32_t k = fpvos_rx_gain_index(g_rxg_base[a], down, fpvos_rxgain_ctl_trim(g_rxg_ctl, a), RXGAIN_STEPS);
                const uint32_t byte = REG32(t + 4u * k) & 0xffu;
                if (!bad) bad = rfspi_write(p, (ch ? 0x2d00u : 0x2500u) | byte);
                g_rxg_tlm[a] = 0x80000000u | down << 24 | (g_rxg_err & 0xffu) << 16 | k << 8 | byte;
                if (!bad && g_rxg[a].wait) g_comb_new = 4u; /* blocks from before are still in the ring */
                if (!bad) fpvos_rx_gain_written(&g_rxg[a]);
            }
            g_rxg_err += bad;
        }
    }
    const uint32_t byp = fpvos_rxgain_ctl_fem_bypass(g_rxg_ctl);
    if (byp || g_rxg_fem_set) {
        REG32(RF_GPIO_BANK2) = (REG32(RF_GPIO_BANK2) & ~FPVOS_RXGAIN_FEM_BYP_MASK) | byp;
        g_rxg_fem_set = byp;
    }
}

/* Once a frame. The stock L1C now and then writes its own gain back, without a trace in RXGAIN_WORD. Written only between two
 * bursts, as far as they are known: within one the channel would no longer be the one its header told. */
__attribute__((noinline, minsize))
__attribute__((noinline, minsize))
static void rxgain_keep(void) {
    /* The reading is of the ms after the block at hand. Switching the receivers on again after our reply reads 62 dB whatever the
     * gain: such a ms does not count. */
    const uint32_t mid = (g_block_lin + FPVOS_SCHED_TICKS_SF * 3u / 2u + 12288u) % FPVOS_SCHED_WRAP;
    const uint32_t ours = g_rr_fast && SCHED->enable == FPVOS_SCHED_MAGIC &&
                          !fpvos_sched_clear(mid, SCHED->next_tx, SCHED->period_q8, SCHED->burst_ticks, RXGAIN_OURS);
    const int lite = l1c_lite_on();
    const uint32_t n_ant = g_comb_on == 2u ? 4u : 2u;
    for (uint32_t a = 0u; g_rxg_fix == RXGAIN_AUTO && g_rxg_on && a < n_ant; a++) {
        uint32_t pwr = lite ? g_lite_pwr[a] : (ours ? 0u : REG32(RXDFE_POWER(a)));
        if (fpvos_rx_gain_ms(&g_rxg[a], pwr)) g_rxg_due = 1u;
    }
    if (!lite && g_rxg_on && ++g_rxg_n % RXGAIN_EVERY == 0u) g_rxg_due = 1u;
    if (!g_rxg_due || g_rxg_err >= 16u) return;
    const uint32_t now = bb_now();
    if (!fpvos_sched_spi0_free(now, SCHED->next_tx, SCHED->period_q8, SCHED->burst_ticks)) return;
    if (g_bins_words && g_bins.on && g_track.taken && !g_track.missed && !fpvos_track_pause(&g_bins, g_block_lin, now)) return;
    g_rxg_due = 0u;
    rxgain_apply();
}

/* ---- Streaming from the IQ dump ring ----
 * Six blocks of one subframe at 15.36 MS/s, written by the radio itself: two antennas' samples in turn, with one
 * antenna chosen zeros in place of the second. Unlike the RXDFE banks the
 * L1C copies from, the ring goes on while the stock search is held. Once our DSP image runs the rate is 11.2 MS/s, twice the
 * AR8030's, and the ring has eight blocks. The radio writes
 * a finished subframe in one go in the first ~270 us of the next, so the subframe in which the write
 * pointer is seen inside a block gives its time. Stamped as the L1C stamps its copy of the same samples. */
#define STREAM_F_RING       0x100u
#define STREAM_F_HOLD       0x200u
#define STREAM_F_BOTH       0x1000u /* with both: antennas 0 and 1 combined (16-bit) */
#define STREAM_F_QUAD       0x2000u /* all 4 antennas combined (native 4x8-bit) */
#define STREAM_F_DDC        0x800u /* with the ring: our DSP image resamples; such a slot is one chunk */
#define DDC_BYTES           22400u
#define RX_RATE2            REG32(L1C_CTRL_BASE + 0x90u) /* FIQ_MAGIC: the L1C receives at 11.2 MS/s */
#define RING_BLOCK          (g_rr_fast ? 89600u : IQ_RING_SUBFRAME)
#define RING_BLOCKS         (g_rr_fast ? 8u : 6u)
#define RING_BLOCKS_MAX     8u
#define RING_BEHIND_MAX     (RING_BLOCKS - 2u)
#define HOLD_MIN_C44B       600u
#define SEARCH_IS_HELD()    ((l1c_lite_on() || REG32(L1C_SEARCH_BR) == L1C_SEARCH_HOLD) ? 1u : 0u)
#define RING_INSIDE         12288u /* the pointer enters a block, by ~4 KiB, before its subframe is over */
#define RING_WRITTEN_TICKS  36864u /* 300 us into a subframe: the block of the one before is there */
#define RING_STAMP_TICKS    5560u  /* where the receiver settled for the L1C's stamps: keeps the reply timing */
static uint32_t g_rr_rd, g_rr_seq, g_rr_sf[RING_BLOCKS_MAX], g_rr_ptr, g_rr_bb, g_rr_behind, g_rr_unsure; /* g_rr_sf: 0 = not known, else 1 + the sf it was written in */

/* The stock L1C keeps searching and closes the receiver for 8 ms each time (method and words: tinkerglass
 * mods/analog/hook/hook.c). Only once the receiver has run in the wanted mode for a while: a window prepared before
 * a change would stay open for good. A new tune or a radio restart lets it go. */
__attribute__((noinline, minsize))
static void search_hold_poll(const volatile uint32_t *l1c) {
    if (l1c[6] >= HOLD_MIN_C44B && (l1c[31] & 0xffffu) == 0x0404u &&
        (REG32(L1C_RF_CUR_NF) & 0xffffu) == (l1c[2] & 0xffffu)) search_hold();
}

__attribute__((noinline, minsize))
static uint32_t ring_watch(uint32_t base) {
    uint32_t c1, c2, bb, tries = 0u;
    do {
        c1 = REG32(base + 0x5cu);
        bb = REG32(BB_TIMER_0);
        c2 = REG32(base + 0x5cu);
    } while (c2 - c1 > 64u && ++tries < 8u);
    uint32_t off = c1 - IQ_RING_BASE;
    if (off >= RING_BLOCKS * RING_BLOCK) return RING_BLOCKS;
    g_rr_ptr = off;
    g_rr_bb = bb;
    uint32_t blk = off / RING_BLOCK, pos = off % RING_BLOCK;
    uint32_t sf1 = 1u + ((bb >> 20) & 0x3ffu), prev = (blk + RING_BLOCKS - 1u) % RING_BLOCKS;
    if (pos >= RING_INSIDE) g_rr_sf[blk] = sf1;
    else if ((bb & 0xfffffu) >= RING_WRITTEN_TICKS && g_rr_sf[prev] == 0u && blk != g_rr_rd) g_rr_sf[prev] = sf1; /* not one already sent */
    return blk;
}

/* The next whole block: its address, or 0. *end_bb28 is the bb28 time of its end. */
__attribute__((noinline, minsize))
static uint32_t ring_next(uint32_t base, uint32_t *end_bb28) {
    uint32_t blk = ring_watch(base);
    g_rr_unsure = 0u;
    if (blk >= RING_BLOCKS || blk == g_rr_rd) return 0u;
    uint32_t avail = (blk + RING_BLOCKS - g_rr_rd) % RING_BLOCKS;
    if (avail > RING_BEHIND_MAX) {
        g_rr_seq += avail - 4u;
        for (; g_rr_rd != (blk + RING_BLOCKS - 4u) % RING_BLOCKS; g_rr_rd = (g_rr_rd + 1u) % RING_BLOCKS) g_rr_sf[g_rr_rd] = 0u;
        avail = 4u;
    }
    uint32_t sf = g_rr_sf[g_rr_rd];
    if (sf == 0u) { /* finished unseen: count back from the block being written, or from the last whole one */
        uint32_t back = avail, at = g_rr_sf[blk];
        if (at == 0u) {
            back--;
            at = g_rr_sf[(blk + RING_BLOCKS - 1u) % RING_BLOCKS];
        }
        if (at == 0u) { /* for 300 us at most. Do not sleep: a tick is as long as a block, it would look the same again */
            g_rr_unsure = 1u;
            return 0u;
        }
        sf = 1u + (at - 1u + 1024u - back) % 1024u;
    }
    *end_bb28 = ((sf % 1024u) << 20) | RING_STAMP_TICKS; /* the L1C hands a block on one subframe after this write */
    g_rr_behind = avail - 1u;
    uint32_t src = IQ_RING_BASE + g_rr_rd * RING_BLOCK;
    g_rr_sf[g_rr_rd] = 0u;
    g_rr_rd = (g_rr_rd + 1u) % RING_BLOCKS;
    g_rr_seq++;
    if (g_rr_seq == 0u) g_rr_seq = 1u;
    return src;
}

/* ---- Our own DSP image ----
 * Replaces the stock DSP firmware while the stock L1C runs on. The host stages the image's loader and sections in
 * SHARERAM that is free in ring mode; the swap happens in the stream, once the search is held. Sequence: tinkerglass-mod-
 * open-ofdm hook/s2/s2_dsp.h (MIT). The stock DSP comes back with the stock radio. */
#define DSP_CTL_ARM         0u
#define DSP_CTL_STATUS      1u
#define DSP_CTL(o)          REG32((uint32_t)TG_S2DSP_DSP_CTL_BASE + (o))
#define DSP_DMEM(o)         REG32((uint32_t)TG_S2DSP_DSP_DMEM_AXI + (o))
#define DSP_PMU_UNLOCK      0x00736867u
#define DSP_PLL_MULT_780    63u         /* stock 780 MHz DSP_PLL multiplier (0x8524203f) */
#define DSP_BOOT_TIMEOUT    614400u     /* 5 ms at 122.88 MHz */
#define DSP_MB              0x100u      /* in DMEM: magic, op, a0..a4, jobs done (dsp/ceva/build_fpvos_dsp.py) */
#define DSP_MB_MAGIC        ((uint32_t)TG_S2DSP_DSP_MAGIC)
#define DSP_OP_RING_BLOCK   1u
#define DSP_OP_RESAMPLE     2u          /* a0 = block, a1 = where the 5,600 samples go */
#define DSP_OP_BINS         3u          /* and a2 = first window, a3 = symbols, a4 = its place in the cycle of 35 */
#define DSP_OP_SEEK         4u          /* a1 = where FPVOS_SEEK_* go, a3 = 0 */
#define DSP_OP_GATHER       5u          /* two antennas (16-bit) of a block and COV; then WEIGHTS, and op with COMB=1 */
#define DSP_OP_REPLY        6u          /* a symbol of a reply: a0 = its message, a1 = where it goes, a2 = the carrier's turns */
#define DSP_OP_GATHER4      7u          /* four antennas (4x8-bit) of a block and 4x4 COV; then WEIGHTS, and op with COMB=2 */
#define DSP_COMB            0x138u
#define DSP_MEAN_OF         0x13cu      /* a bit for each tenth of a block the DSP takes the mean of, and 2^26 / their samples */
#define DSP_MEAN_BY         0x140u
#define DSP_COV             0x3c0u      /* 4 x 9 (2-ant) or 4 x 29 (4-ant) raw words */
#define DSP_WEIGHTS         0x5c0u      /* 4 x 5 words: less, w0, w1, w2, w3 */
#define RX_SETTLES          9216u       /* 75 us before and after our reply in which the receivers may click */
#define DSP_TAB             0x1e000u    /* in DMEM: op 3's table, FPVOS_TAB_* */
#define BINS_BYTES          22528u      /* of 11 symbols; behind them where they belong (S2_FIQ_BINS_OFF) */
#define DSP_UNTOUCHED       0x80008000u /* no resampled value: they stay below 3/4 of full scale */
#define WIRE_WORDS          3072u       /* a slot with data bits on USB (S2_WIRE_WORDS), its telemetry */
#define WIRE_WORDS_TLM      2752u
_Static_assert(64u + FPVOS_WORDS_END + 16u <= WIRE_WORDS_TLM && WIRE_WORDS_TLM + 132u <= WIRE_WORDS, "short slot");
#define TRACK_SURE          32u         /* bursts until the bridge times the replies */
#define TRACK_ANCHOR        128u        /* bursts from one correction of theirs to the next */
#define TRACK_REPLIES       0x80000000u /* S2_FIQ_TRACK_REPLIES */
#define DSP_JOB_MAX         686400u     /* 1,100 us at 624 MHz: half a burst's correction takes the longest; the ring waits */
enum { DSP_STOCK, DSP_ARMED, DSP_RUNS, DSP_FAILED };
static uint32_t g_dsp_state, g_dsp_boot, g_dsp_boot_ticks, g_dsp_jobs, g_dsp_late, g_dsp_bad, g_dsp_ticks, g_dsp_max,
                g_dsp_c44b, g_dsp_at_bb, g_dsp_t0, g_dsp_tries;

/* ---- Replies ----
 * Made here, up to two ahead: the message by fpvos_reply_loop.h, then each symbol as a DSP job of its own, about 12 us, so that
 * a block that comes in between waits no longer than that. */
__attribute__((noinline, minsize))
__attribute__((noinline, minsize))
static uint32_t reply_begin(void) {
    struct fpvos_sched *sc = SCHED;
    if (!g_loop.on || g_dsp_state != DSP_RUNS || sc->enable != FPVOS_SCHED_MAGIC) return 0u;
    for (uint32_t n = sc->consume_seq, i = 0u; i < 2u; i++, n++) {
        const uint32_t k = n & 1u, state = sc->slot[k].state;
        if (state == FPVOS_SLOT_PLAYING) return 0u; /* of the reply before: soon over */
        if (state == FPVOS_SLOT_READY && sc->slot[k].seq == n) continue;
        sc->slot[k].state = FPVOS_SLOT_FREE;
        fpvos_loop_next(&g_loop, (volatile uint32_t *)(uintptr_t)(sc->slot[k].addr + FPVOS_SLOT_MSG_AT));
        g_make_seq = n;
        g_make_sym = 0u;
        g_make = 1u;
        return 1u;
    }
    return 0u;
}

/* The next symbol if the DSP is free; the slot is ready when the last one is done. 0 = nothing to do. */
__attribute__((noinline, minsize))
static uint32_t reply_step(void) {
    if (!g_make && !reply_begin()) return 0u;
    if (DSP_DMEM(DSP_MB + 4u) != 0u) return 1u;
    const uint32_t k = g_make_seq & 1u, s = g_make_sym++, slot = SCHED->slot[k].addr;
    if (s == FPVOS_SLOT_SYMBOLS) {
        g_make = 0u;
        if (sched_set_ready(k, g_make_seq) != 0) g_duplex_rejects++;
        return 1u;
    }
    DSP_DMEM(DSP_MB + 0x08u) = slot + FPVOS_SLOT_MSG_AT + 4u * FPVOS_SLOT_MSG_WORDS * s;
    DSP_DMEM(DSP_MB + 0x0cu) = slot + FPVOS_SLOT_SYM_AT + FPVOS_SLOT_SYM_BYTES * s;
    DSP_DMEM(DSP_MB + 0x10u) = slot + FPVOS_SLOT_TURNS_AT;
    __asm__ volatile("dsb sy" ::: "memory");
    DSP_DMEM(DSP_MB + 0x04u) = DSP_OP_REPLY;
    __asm__ volatile("dsb sy" ::: "memory");
    return 1u;
}

__attribute__((noinline, minsize))
static uint32_t bb_now(void) {
    REG32(BB_TIMER_0_LATCH) |= 1u;
    __asm__ volatile("dsb sy" ::: "memory");
    return fpvos_sched_lin(REG32(BB_TIMER_0));
}

__attribute__((noinline, minsize))
static uint32_t bb_since(uint32_t t0) {
    return fpvos_sched_sub(bb_now(), t0);
}

__attribute__((noinline, minsize))
static void dsp_wr(uint32_t addr, uint32_t val, uint32_t wait) {
    REG32(addr) = val;
    __asm__ volatile("dsb sy" ::: "memory");
    if (wait) {
        uint32_t t0 = bb_now(), c0 = REG32(DWT_CYCCNT);
        while (bb_since(t0) < 500u && (uint32_t)(REG32(DWT_CYCCNT) - c0) < 62400u) { }
    }
}

__attribute__((minsize))
static void dsp_clk_init(void) {
    const uint32_t pmu = (uint32_t)TG_S2DSP_DSP_PMU_BASE;
    dsp_wr(pmu + 0x008u, DSP_PMU_UNLOCK, 0u);
    uint32_t pll = REG32(pmu + 0x020u), want = pll | (1u << 24);
    if ((want & 0xfffu) < DSP_PLL_MULT_780) want = (want & ~0xfffu) | DSP_PLL_MULT_780;
    if (want != pll) dsp_wr(pmu + 0x020u, want & ~0x80000000u, 1u);
    uint32_t t0 = bb_now(), c0 = REG32(DWT_CYCCNT);
    while ((REG32(pmu + 0x020u) & 0x80000000u) == 0u &&
           bb_since(t0) < 245760u && (uint32_t)(REG32(DWT_CYCCNT) - c0) < 1872000u) { } /* 2 ms lock cap */
    dsp_wr(pmu + 0x114u, 0xf0001000u, 0u); /* DSP_CLK_DIV: stock full speed (/1) */
    dsp_wr(pmu + 0x0fcu, 0x00c00080u, 0u); /* DSP_CLK_SEL: select DSP_PLL */
    dsp_wr(pmu + 0x008u, 0u, 0u);          /* relock PMU */
}

__attribute__((noinline, minsize))
static void dsp_boot(void) {
    const uint32_t ctl = (uint32_t)TG_S2DSP_DSP_CTL_BASE;
    const uint32_t crg = (uint32_t)TG_S2DSP_DSP_CRG_BASE;
    const uint32_t mb  = (uint32_t)TG_S2DSP_DSP_DMEM_AXI + DSP_MB;
    g_dsp_at_bb = bb_now();
    dsp_wr(ctl + 8u, 1u, 1u);               /* stall */
    dsp_wr(crg + 0x18u, 0x40u, 1u);         /* assert reset 0 */
    dsp_wr(crg + 0x1cu, 0x40u, 1u);         /* assert reset 1 */
    dsp_clk_init();                         /* guarantee 780 MHz DSP_PLL locked while in reset */
    dsp_wr(ctl + 4u, g_dsp_boot, 0u);       /* boot vector */
    dsp_wr(ctl + 8u, 1u, 1u);               /* hold stall */
    dsp_wr(crg + 0x90u, 3u, 1u);            /* release reset 0 */
    dsp_wr(crg + 0x94u, 3u, 1u);            /* release reset 1 */
    REG32(mb) = 0u;                         /* clear mailbox only when DMEM is out of reset and core stalled */
    REG32(mb + 4u) = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    dsp_wr(ctl + 8u, 0u, 1u);               /* unstall */
    uint32_t tk = bb_now(), c0 = REG32(DWT_CYCCNT);
    dsp_wr(ctl + 0xcu, 0x20u, 0u);          /* kick */
    while (REG32(mb) != DSP_MB_MAGIC && bb_since(tk) < DSP_BOOT_TIMEOUT &&
           (uint32_t)(REG32(DWT_CYCCNT) - c0) < 3744000u) { }
    __asm__ volatile("dsb sy" ::: "memory");
    g_dsp_boot_ticks = bb_since(tk);
    g_dsp_state = REG32(mb) == DSP_MB_MAGIC ? DSP_RUNS : DSP_FAILED;
}

static void dwt_enable(void);

__attribute__((noinline, minsize))
static void dsp_swap(const volatile uint32_t *l1c) {
    dwt_enable();
    g_dsp_c44b = l1c[6];
    const uint32_t d0 = l1c[35]; /* dsp_dropped (+0x8c) */
    REG32(L1C_CTRL_BASE + 0x88u) = FIQ_MAGIC; /* dsp_ours: no more messages to the stock DSP; let it finish the last one */
    __asm__ volatile("dsb sy" ::: "memory");
    if (!l1c_lite_on()) {
        for (uint32_t w = 0u; w < 10u && l1c[35] == d0; w++) VTASK_DELAY(1u);
    }
    VTASK_DELAY(2u);
    g_dsp_tries = 0u;
    do dsp_boot(); while (g_dsp_state != DSP_RUNS && ++g_dsp_tries < 3u);
}

/* Whether our reply is in this part of the block at hand, or the receivers' going off and coming back around it */
__attribute__((noinline, minsize))
static uint32_t block_has_reply(uint32_t from, uint32_t ticks) {
    return SCHED->enable == FPVOS_SCHED_MAGIC &&
           !fpvos_sched_clear((g_block_lin + from + ticks / 2u) % FPVOS_SCHED_WRAP, SCHED->next_tx, SCHED->period_q8,
                              SCHED->burst_ticks, ticks / 2u + RX_SETTLES);
}

/* 2 or 4 antennas' samples of a block to the DSP, and the weights for them. 0 = no luck. */
__attribute__((noinline, minsize))
static uint32_t comb_block(uint32_t src) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB + 4u) != 0u) return 0u;
    const uint32_t n = g_comb_on == 2u ? 4u : 2u;
    const uint32_t stride = n == 4u ? FPVOS_COMB_RAW4_WORDS : FPVOS_COMB_RAW_WORDS;
    const uint32_t t0 = REG32(DWT_CYCCNT);
    DSP_DMEM(DSP_MB + 0x08u) = src;
    __asm__ volatile("dsb sy" ::: "memory");
    DSP_DMEM(DSP_MB + 0x04u) = n == 4u ? DSP_OP_GATHER4 : DSP_OP_GATHER;
    __asm__ volatile("dsb sy" ::: "memory");
    while (DSP_DMEM(DSP_MB + 4u) != 0u) if (REG32(DWT_CYCCNT) - t0 >= DSP_JOB_MAX / 2u) return 0u;
    fpvos_comb_cov r[FPVOS_COMB_PARTS];
    const volatile int32_t *raw = (const volatile int32_t *)(uintptr_t)((uint32_t)TG_S2DSP_DSP_DMEM_AXI + DSP_COV);
    int32_t w[FPVOS_COMB_PARTS][FPVOS_COMB_MAX][2], less[FPVOS_COMB_PARTS][2], from = 1, to = 0;
    uint32_t deaf = 0u;
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        fpvos_comb_read_n(raw + k * stride, n, &r[k]);
        if (block_has_reply(k * 30720u, 30720u)) deaf |= 1u << k;
    }
    for (uint32_t a = 0u; a < n; a++) {
        uint32_t acc = 0u, cnt = 0u;
        for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
            if (deaf & (1u << k)) continue;
            acc += fpvos_l1c_comb_cov_power(r[k].p[a]);
            cnt++;
        }
        g_lite_pwr[a] = cnt ? (acc / cnt) : 0u;
    }
    if (g_bins_words && g_bins.on && g_track.taken && !g_track.missed) {
        const int32_t period = g_bins.period / FPVOS_BINS_ONE;
        from = fpvos_track_mod(g_bins.pos / FPVOS_BINS_ONE - 16, period);
        if (from >= FPVOS_BINS_BLOCK) from -= period;
        to = from + FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL;
    }
    if (g_comb_new && --g_comb_new == 0u) fpvos_comb_forget(&g_comb);
    fpvos_comb_block(&g_comb, r, from, to, deaf, w);
    fpvos_comb_offset_n(raw, stride, n, deaf, (const int32_t (*)[FPVOS_COMB_MAX][2])w, less);
    for (uint32_t p = 0u; p < FPVOS_COMB_PARTS; p++) {
        const uint32_t off = DSP_WEIGHTS + 20u * p;
        DSP_DMEM(off) = ((uint32_t)less[p][0] & 0xffffu) | ((uint32_t)less[p][1] << 16);
        for (uint32_t i = 0u; i < n; i++) {
            DSP_DMEM(off + 4u + 4u * i) = ((uint32_t)w[p][i][0] & 0xffffu) | ((uint32_t)w[p][i][1] << 16);
        }
    }
    if (g_comb.in_burst) {
        uint32_t s[4] = { 0u, 0u, 0u, 0u };
        for (uint32_t i = 0u; i < n; i++) s[i] = (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[i], 1u);
        g_comb_tlm  = s[0] | (s[1] << 16);
        g_comb_tlm2 = s[2] | (s[3] << 16);
    }
    g_comb_took = REG32(DWT_CYCCNT) - t0;
    return 1u;
}

/* The DSP brings a block of the ring to the two USB buffers, or its resampled form or its symbols to the first.
 * 0 = it is still busy with the one before. */
__attribute__((noinline, minsize))
static uint32_t dsp_start(uint32_t src, uint32_t dst0, uint32_t dst1, uint32_t ddc, uint32_t len) {
    if (g_dsp_state != DSP_RUNS || !g_rr_fast) return 0u; /* it knows only the one rate */
    if (DSP_DMEM(DSP_MB + 4u) != 0u) { g_dsp_late++; return 0u; }
    if (len) REG32(dst0) = REG32(dst0 + len - 4u) = DSP_UNTOUCHED;
    g_dsp_t0 = REG32(DWT_CYCCNT) - g_comb_took; /* all of the block's work counts */
    DSP_DMEM(DSP_COMB) = g_comb_took != 0u ? g_comb_on : 0u;
    uint32_t of = 0u, n = 0u;
    for (uint32_t k = 0u; k < 10u; k++) if (!block_has_reply(k * 12288u, 12288u)) of |= 1u << k, n++;
    if (n < 4u) of = 0x3ffu, n = 10u; /* next to nothing of a burst in there */
    DSP_DMEM(DSP_MEAN_OF) = of;
    DSP_DMEM(DSP_MEAN_BY) = (1u << 26) / 560u / n;
    DSP_DMEM(DSP_MB + 0x08u) = src;
    DSP_DMEM(DSP_MB + 0x0cu) = dst0;
    DSP_DMEM(DSP_MB + 0x10u) = dst1;
    if (ddc == DSP_OP_BINS) {
        DSP_DMEM(DSP_MB + 0x10u) = (uint32_t)g_bins_step.first;
        DSP_DMEM(DSP_MB + 0x14u) = g_bins_step.count;
        DSP_DMEM(DSP_MB + 0x18u) = g_bins_step.place;
        DSP_DMEM(DSP_MB + 0x24u) = g_bins_words ? 64u : 0u;
        DSP_DMEM(DSP_MB + 0x28u) = g_bins_step.k;
    }
    if (ddc == DSP_OP_SEEK) DSP_DMEM(DSP_MB + 0x14u) = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    DSP_DMEM(DSP_MB + 0x04u) = ddc ? ddc : DSP_OP_RING_BLOCK;
    __asm__ volatile("dsb sy" ::: "memory");
    return 1u;
}

__attribute__((noinline, minsize))
static uint32_t dsp_done(uint32_t src, uint32_t dst0, uint32_t ddc, uint32_t len) {
    uint32_t dt;
    do dt = REG32(DWT_CYCCNT) - g_dsp_t0; while (DSP_DMEM(DSP_MB + 4u) != 0u && dt < DSP_JOB_MAX);
    if (dt >= DSP_JOB_MAX) { g_dsp_late++; return 0u; }
    g_dsp_jobs++;
    g_dsp_ticks += dt >> 3;
    if (dt > g_dsp_max) g_dsp_max = dt;
    if (ddc) {
        /* (numbers: only the last one is always written) */
        uint32_t words = ddc == DSP_OP_BINS && g_bins_words;
        if (!len || ((words || REG32(dst0) != DSP_UNTOUCHED) && REG32(dst0 + len - 4u) != DSP_UNTOUCHED)) return 1u;
        g_dsp_bad++;
        return 0u;
    }
    for (uint32_t o = 0u; o < FIQ_CHUNK_BYTES - 64u; o += 8172u) {
        if (REG32(dst0 + o) != REG32(src + 2u * o)) { g_dsp_bad++; return 0u; }
    }
    return 1u;
}

/* The first of each two samples; n: bytes written, a multiple of 64
 * (not r7 in these copies: clang may reserve it as the frame pointer) */
__attribute__((noinline))
static void ring_copy(uint32_t dst, uint32_t src, uint32_t n) {
    uint32_t end = dst + n;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "cmp   %1, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src), "+r"(dst)
        : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory"
    );
}

/* Its table for another carrier offset. Between two bursts only. */
__attribute__((noinline, minsize))
static void dsp_table(void) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB + 4u) != 0u) return;
    for (uint32_t i = 0u; i < FPVOS_TAB_MAPS; i++) DSP_DMEM(DSP_TAB + 4u * i) = fpvos_tab_word(g_track.step, i);
    __asm__ volatile("dsb sy" ::: "memory");
    g_track.table = g_track.step;
    g_tab_new = 0u;
}

/* What the DSP measured in this block; after a burst's last: on to the next, and the replies with it */
__attribute__((noinline, minsize))
static void track_block(uint32_t num) {
    if (g_bins_step.count == 0u) return;
    fpvos_burst_add(&g_track.b, (const volatile uint32_t *)(uintptr_t)num, g_bins_step.k, g_bins_step.count, g_bins_step.place);
    fpvos_loop_heard(&g_loop, (const volatile uint32_t *)(uintptr_t)(num + FPVOS_WORDS_AT), g_bins_step.k, g_bins_step.count);
    if (g_bins_step.k + g_bins_step.count != FPVOS_BINS_SYMS) return;
    fpvos_track_burst(&g_track, &g_bins);
    if (g_seek_on) {
        const int right = fpvos_words_right((const volatile uint32_t *)(uintptr_t)(num + FPVOS_WORDS_AT));
        if (fpvos_seek_burst(&g_seek, g_rr_seq, &g_bins, &g_track, right) && SCHED->enable == FPVOS_SCHED_MAGIC) {
            if (!g_ul_known) {
                const uint32_t cg = SCHED->cur_gen;
                const uint32_t tx = cg ? SCHED->next_tx : SCHED->anchor_tx;
                const uint32_t fr = cg ? SCHED->next_frac : SCHED->anchor_frac;
                g_ul_after = fpvos_track_reply_after(&g_bins, g_block_lin, tx, fr & 0xffu);
                g_ul_known = 1u;
            }
            sched_stop(); /* our replies are louder than the air unit: none while looking for it */
            g_muted = 1u;
        }
        if (g_seek.state != FPVOS_SEEK_HAS) return;
        if (g_muted && g_track.missed == 0u && g_track.taken == TRACK_SURE) { /* found again: go on as before */
            uint32_t frac, soon = g_block_lin + 2u * (uint32_t)(fpvos_track_ticks(g_bins.period) >> 8);
            if (soon >= FPVOS_SCHED_WRAP) soon -= FPVOS_SCHED_WRAP;
            const uint32_t tx = fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, soon, &frac);
            sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
            SCHED->enable = FPVOS_SCHED_MAGIC;
            g_muted = 0u;
        }
    }
    g_bins_period = g_bins.period;
    if (g_track.missed || !g_ul_known || g_muted || g_track.taken % TRACK_ANCHOR != 0u) return;
    uint32_t frac, tx = fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, SCHED->next_tx, &frac);
    sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
}

/* Returns the slot's size on USB: a chunk or less if the DSP has worked on the block, else two with the samples as they are */
__attribute__((noinline, minsize))
static uint32_t ring_fill_slot(uint32_t b0, uint32_t b1, uint32_t src, uint32_t ant, uint32_t end_bb28, uint32_t ddc) {
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0;
    uint32_t len = 0u;
    if (g_make) { /* a reply's symbol may be at work: 100 us is far more than it takes */
        const uint32_t t0 = REG32(DWT_CYCCNT);
        while (DSP_DMEM(DSP_MB + 4u) != 0u && REG32(DWT_CYCCNT) - t0 < DSP_JOB_MAX / 9u) { }
    }
    if (ddc) {
        if (g_seek_new) {
            fpvos_seek_reset(&g_seek, &g_bins);
            g_seek_new = 0u;
        }
        if (g_bins.k == 0u && (g_tab_new || fpvos_track_retune(&g_track))) dsp_table();
        ddc = g_seek_on && g_seek.state == FPVOS_SEEK_ING ? DSP_OP_SEEK :
              fpvos_bins_next(&g_bins, g_rr_seq, &g_bins_step) ? DSP_OP_BINS : DSP_OP_RESAMPLE;
        g_block_lin = fpvos_sched_sub(fpvos_sched_lin(end_bb28), FPVOS_SCHED_TICKS_SF + 24u * 8u); /* the resampler's delay */
        len = ddc == DSP_OP_SEEK ? 4u * FPVOS_SEEK_WORDS : ddc != DSP_OP_BINS ? DDC_BYTES : !g_bins_step.count ? 0u :
              g_bins_words ? FPVOS_NUM_BYTES : g_bins_step.count * 2048u;
    }
    g_comb_took = 0u;
    uint32_t by_dsp = (!g_comb_on || comb_block(src)) && dsp_start(src, b0 + 64u, b1, ddc, len);
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = end_bb28;
    h[4] = 0u;
    h[5] = IQ_RING_BASE;
    h[6] = ant;
    h[7] = RING_BLOCK / 2u;
    const int lite = l1c_lite_on();
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (lite && !g_comb_on) {
        if (block_has_reply(0u, 122880u)) {
            g_lite_pwr[0] = g_lite_pwr[1] = g_lite_pwr[2] = g_lite_pwr[3] = 0u;
        } else {
            uint64_t s0 = 0u, s1 = 0u;
            uint32_t st = (RING_BLOCK / 32u) & ~7u;
            for (uint32_t k = 0u; k < 32u; k++) {
                const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(src + k * st);
                s0 += fpvos_l1c_iq16_pwr_sample(p[0], p[1]);
                s1 += fpvos_l1c_iq16_pwr_sample(p[2], p[3]);
            }
            g_lite_pwr[0] = fpvos_l1c_mean_power_iq16(s0 << 2);
            g_lite_pwr[1] = fpvos_l1c_mean_power_iq16(s1 << 2);
        }
    }
    for (uint32_t i = 0u; i < 4u; i++) {
        h[12u + i] = lite ? ((i < 2u || g_comb_on == 2u) ? g_lite_pwr[i] : mb->rx_power[i]) : REG32(RXDFE_POWER(i));
    }
    h[8] = g_rr_ptr;
    h[9] = g_rr_bb;
    h[10] = src - IQ_RING_BASE;
    h[11] = SEARCH_IS_HELD();
    uint32_t n0 = FIQ_CHUNK_BYTES - 64u, wire = 2u * FIQ_CHUNK_BYTES;
    if (by_dsp && dsp_done(src, b0 + 64u, ddc, len)) {
        if (ddc) {
            h[7] = DDC_BYTES;
            wire = FIQ_CHUNK_BYTES;
            if (ddc == DSP_OP_SEEK) {
                h[7] = 4u * FPVOS_SEEK_WORDS;
                wire = WIRE_WORDS;
                if (fpvos_seek_block(&g_seek, g_rr_seq, (const volatile uint32_t *)(uintptr_t)(b0 + 64u))) {
                    fpvos_seek_try(&g_seek, g_rr_seq, &g_bins, &g_track);
                }
            }
            if (ddc == DSP_OP_BINS) {
                h[7] = g_bins_words ? FPVOS_WORDS_END : BINS_BYTES;
                volatile uint32_t *w = (volatile uint32_t *)(uintptr_t)(b0 + 64u + h[7]);
                w[0] = (uint32_t)g_bins_step.pos;
                w[1] = g_bins_step.k | g_bins_step.count << 8 | g_bins_step.burst << 16;
                w[2] = (uint32_t)g_track.table;
                w[3] = g_track.taken | (g_ul_known ? TRACK_REPLIES : 0u);
                if (g_bins_words) {
                    wire = WIRE_WORDS;
                    track_block(b0 + 64u);
                }
            }
            b1 = b0 + wire - FIQ_CHUNK_BYTES;
        }
    } else {
        g_bins.hist = 0u; /* the DSP has not seen this block */
        if (g_comb_on == 1u) src += 4u * ant;
        ring_copy(b0 + 64u, src, n0);
        ring_copy(b1, src + 2u * n0, RING_BLOCK / 2u - n0);
    }
    REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = g_rr_seq;
    __asm__ volatile("dmb sy" ::: "memory");
    return wire;
}

/* Handle host packets already waiting on bulk-OUT (non-blocking); at most `max_pkts` headers
 * and ~112 KiB of payload per call. Returns nonzero if anything was consumed. */
__attribute__((noinline, minsize))
static uint32_t duplex_poll(void *dev, uint32_t max_pkts) {
    static uint32_t order_seek; /* of the order that is arriving */
    uint32_t handled = 0u, budget = 114688u, moved = 0u;
    const uint32_t making = reply_step();
    if (g_duplex_end) return 0u; /* after END the next OUT packet is a bridge command: leave it queued */
    for (;;) {
        if (g_dx_hold && !duplex_begin_write(g_dx_hold_addr, g_dx_hold_len)) break;
        if (g_dx_left) {
            uint32_t c = g_dx_left > MAX_SHM_XFER ? MAX_SHM_XFER : g_dx_left;
            uint8_t *dst = g_dx_sink % 3u ? g_tx : (uint8_t *)(uintptr_t)g_dx_addr;
            int n = dx_read(dev, dst, c, 3u);
            if (n <= 0) break;
            if ((uint32_t)n > c) n = (int)c;
            if (!g_dx_sink) {
                dcache_clean_range(g_dx_addr, (uint32_t)n);
                g_dx_addr += (uint32_t)n;
            }
            if (g_dx_sink == 3u) {
                g_dx_addr += (uint32_t)n;
                if (g_dx_left == (uint32_t)n) (void)fpvos_loop_order(&g_loop, g_say);
            }
            if (g_dx_sink == 2u) { /* what is for the bridge, then the DSP's table */
                const uint32_t *v = (const uint32_t *)g_tx;
                for (uint32_t i = 0u; i < (uint32_t)n / 4u; i++, g_dx_addr += 4u) {
                    const uint32_t k = g_dx_addr / 4u;
                    if (k >= FPVOS_ORDER_TAB) DSP_DMEM(DSP_TAB + 4u * (FPVOS_TAB_MAPS + k - FPVOS_ORDER_TAB)) = v[i];
                    else if (k == FPVOS_ORDER_WORDS_ON) g_bins_words = v[i] & 1u, order_seek = v[i] & FPVOS_ORDER_SEEK;
                    else if (k == FPVOS_ORDER_PERIOD) g_bins_period = (int32_t)v[i];
                    else if (k == FPVOS_ORDER_STEP && !order_seek) fpvos_track_start(&g_track, (int32_t)v[i]);
                    else if (k == FPVOS_ORDER_STEP && !g_seek_on) g_seek.good = (int32_t)v[i];
                }
                if (g_dx_left == (uint32_t)n) {
                    g_tab_new = 1u;
                    g_seek_new = order_seek && !g_seek_on;
                    g_seek_on = order_seek;
                }
                __asm__ volatile("dsb sy" ::: "memory");
            }
            g_dx_left -= (uint32_t)n;
            moved = 1u;
            if (g_dx_left == 0u && !g_dx_sink) {
                __asm__ volatile("dsb sy" ::: "memory");
                g_duplex_writes++;
            }
            if (budget <= (uint32_t)n) break;
            budget -= (uint32_t)n;
            continue;
        }
        if (handled >= max_pkts) break;
        int n = dx_read(dev, g_rx, (uint32_t)sizeof(g_rx), 0u);
        if (n < (int)sizeof(struct fpvs_req)) break;
        const struct fpvs_req *h = (const struct fpvs_req *)g_rx;
        if (h->magic != DUPLEX_MAGIC) continue;
        handled++;
        sched_hb();
        if (h->cmd == DUPLEX_OP_WRITE) {
            (void)duplex_begin_write(h->a0, h->a1);
        } else if (h->cmd == DUPLEX_OP_READY) {
            if (sched_set_ready(h->a0, h->a1) != 0) g_duplex_rejects++;
        } else if (h->cmd == DUPLEX_OP_SAY) {
            g_say = h->a0;
            if (h->a1 == sizeof g_loop.in) {
                g_dx_addr = (uint32_t)(uintptr_t)g_loop.in;
                g_dx_left = h->a1;
                g_dx_sink = 3u;
            } else {
                (void)fpvos_loop_order(&g_loop, g_say);
            }
        } else if (h->cmd == DUPLEX_OP_ANCHOR) {
            sched_anchor(h->a0, h->a1);
            if (g_bins_words && g_bins.on && g_track.taken >= TRACK_SURE) {
                g_ul_after = fpvos_track_reply_after(&g_bins, g_block_lin, h->a0, h->a1 & 0xffu);
                g_ul_known = 1u;
            }
        } else if (h->cmd == DUPLEX_OP_RXGAIN) {
            if (h->a0 & FPVOS_RXGAIN_CTL_VALID) g_rxg_ctl = h->a0;
            g_rxg_fix = h->a1;
            g_rxg_due = 1u;
        } else if (h->cmd == DUPLEX_OP_TURN && h->a1 == 4u * FPVOS_ORDER_WORDS && g_dsp_state == DSP_RUNS) {
            g_dx_addr = 0u;
            g_dx_left = h->a1;
            g_dx_sink = 2u;
        } else if (h->cmd == DUPLEX_OP_BINS && !g_seek_on) {
            fpvos_bins_order(&g_bins, h->a0, (int32_t)h->a1, g_bins_period);
        } else if (h->cmd == DUPLEX_OP_END) {
            g_duplex_end = 1u;
            break;
        } else if (h->cmd == DUPLEX_OP_HB) {
            /* The host keeps one HB queued behind its real packets: stop here instead of issuing a
             * DEV_READ on an empty bulk-OUT, which blocks the stream loop for a 10 ms timeout. */
            break;
        }
    }
    return handled + moved + making;
}

static void async_pkt_free_cb(void *raw_hdr) {
    struct ap_async_desc *d = (struct ap_async_desc *)raw_hdr;
    d->w[15] = 0u;
    __asm__ volatile("dmb sy" ::: "memory");
}

__attribute__((noinline, minsize))
static void async_pool_init(void) {
    struct ap_async_desc *pool = (struct ap_async_desc *)(uintptr_t)AP_ASYNC_DESC_BASE;
    for (uint32_t i = 0u; i < AP_ASYNC_NUM_DESCS; i++) {
        for (uint32_t j = 0u; j < 16u; j++) pool[i].w[j] = 0u;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

__attribute__((noinline, minsize))
static int async_pool_drain(void) {
    struct ap_async_desc *pool = (struct ap_async_desc *)(uintptr_t)AP_ASYNC_DESC_BASE;
    for (uint32_t wait = 0u; wait < 50u; wait++) {
        uint32_t busy = 0u;
        for (uint32_t i = 0u; i < AP_ASYNC_NUM_DESCS; i++) {
            if (pool[i].w[15] != 0u) busy++;
        }
        if (busy == 0u) return 0;
        VTASK_DELAY(1u);
    }
    return -1;
}

__attribute__((noinline, minsize))
static int async_alloc_pair(void *dev, uint32_t duplex, uint32_t *out_i0, uint32_t *out_i1) {
    struct ap_async_desc *pool = (struct ap_async_desc *)(uintptr_t)AP_ASYNC_DESC_BASE;
    for (uint32_t wait = 0u; wait < 200u; wait++) {
        uint32_t found = 0u, idx[2] = { 0u, 0u };
        for (uint32_t i = 0u; i < AP_ASYNC_NUM_DESCS && found < 2u; i++) {
            if (pool[i].w[15] == 0u) idx[found++] = i;
        }
        if (found == 2u) {
            *out_i0 = idx[0];
            *out_i1 = idx[1];
            return 0;
        }
        if (duplex) (void)duplex_poll(dev, 4u);
        VTASK_DELAY(1u);
    }
    return -1;
}

__attribute__((noinline, minsize))
static int async_submit(void *dev, uint32_t desc_idx, uint32_t baddr, uint32_t len) {
    struct ap_async_desc *pool = (struct ap_async_desc *)(uintptr_t)AP_ASYNC_DESC_BASE;
    struct ap_async_desc *d = &pool[desc_idx];
    STOCK_PKT_INIT((void *)d, (void *)(uintptr_t)baddr, len);
    d->w[2]  = baddr;
    d->w[3]  = 0u;
    d->w[4]  = len;
    d->w[5]  = len;
    d->w[12] = (uint32_t)(uintptr_t)&async_pkt_free_cb;
    d->w[15] = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
    int rc = DEV_CONTROL(dev, IOCTL_USB_BULK_IN_Z, (void *)&d->w[2]);
    if (rc != 0) {
        STOCK_PKT_FREE((void *)&d->w[2]);
        d->w[15] = 0u;
        __asm__ volatile("dmb sy" ::: "memory");
        return -1;
    }
    return 0;
}

__attribute__((noinline))
static void fast_copy32(uint32_t dst_addr, uint32_t src_addr, uint32_t nbytes_mult128) {
    uint32_t end = src_addr + nbytes_mult128;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "cmp   %0, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src_addr), "+r"(dst_addr)
        : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory"
    );
}

__attribute__((noinline, minsize))
static void dwt_enable(void) {
    REG32(COREDEBUG_DEMCR) |= (1u << 24);
    REG32(DWT_LAR)          = 0xc5acce55u;
    REG32(DWT_CTRL)        |= 1u;
}

__attribute__((noinline, minsize))
static void iq_ring_stop(uint32_t base) {
    if (!l1c_lite_on()) REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* All but the last write, which starts it: L1C_RXDFE_DUMP_CTL = IQ_RING_GO(antennas) */
#define IQ_RING_GO(mask) (1u | (1u << 8) | ((mask) << 16))
__attribute__((noinline, minsize))
static void iq_ring_prepare(uint32_t base) {
    iq_ring_stop(base);
    VTASK_DELAY(2u);

    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = 0x00103100u;
    REG32(base + 0x28u) = RING_BLOCKS * RING_BLOCK;
    REG32(base + 0x2cu) = IQ_RING_BASE;
    (void)REG32(base + 0x5cu);
    REG32(base + 0x5cu) = 0u;
    REG32(base + 0x30u) = 1u;
    __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
    REG32(base + 0x30u) = 0u;

    REG32(L1C_RXDFE_DUMP_CTL + 0x04u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x08u) = 0xffffu;
    REG32(L1C_RXDFE_DUMP_CTL + 0x0cu) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x10u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x14u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x20u) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}

/* Live RXDFE w39 + ring head snapshot (8 words in unused L1C_CTRL_BASE+0xc0..0xdf) while IQ_RING_GO is active. */
#define L1C_RXDFE_SNAP_SHM  (L1C_CTRL_BASE + 0xc0u)
static uint32_t g_snap_cnt;

__attribute__((noinline, minsize))
static void rxdfe_snap(uint32_t blk_addr) {
    volatile uint32_t *out = (volatile uint32_t *)(uintptr_t)L1C_RXDFE_SNAP_SHM;
    uint32_t idx0 = REG32(TG_S2DSP_L1C_RXDFE_IDX_AXI), idx1 = REG32(TG_S2DSP_L1C_RXDFE_IDX_AXI + 4u);
    for (uint32_t p = 0u; p < 4u; p++) {
        uint32_t next = ((p < 2u ? idx0 : idx1) >> ((p & 1u) * 16u)) & 0xffffu;
        out[p] = REG32((uint32_t)TG_S2DSP_L1C_RXDFE_DESC_AXI + fpvos_rxdfe_last_off(p, next) + 39u * 4u);
    }
    for (uint32_t i = 0u; i < 4u; i++) out[4u + i] = REG32(blk_addr + 4u * i);
    __asm__ volatile("dsb sy" ::: "memory");
}

/* The dump ring from its start, one antenna, two (16-bit), or four (4x8-bit) if wanted and DSP runs */
__attribute__((noinline, minsize))
static void ring_begin(uint32_t base, uint32_t ant) {
    const int lite = l1c_lite_on();
    if (!lite) iq_ring_prepare(base);
    for (uint32_t i = 0u; i < RING_BLOCKS_MAX; i++) g_rr_sf[i] = 0u;
    g_rr_rd = 0u;
    g_snap_cnt = 0u;
    g_comb_on = (g_rr_fast && g_dsp_state == DSP_RUNS) ? g_comb_want : 0u;
    g_comb_tlm = g_comb_tlm2 = 0u;
    fpvos_comb_init_n(&g_comb, g_comb_on == 2u ? 4u : 2u, ant);
    if (!lite) {
        REG32(L1C_RXDFE_DUMP_CTL) = IQ_RING_GO(g_comb_on == 2u ? 0x0fu : g_comb_on ? 3u : 1u << ant);
    } else {
        uint32_t want_mask = g_comb_on == 2u ? 0x0fu : 0x03u;
        uint32_t want_rate = g_rr_fast ? FPVOS_L1C_RATE_11M2 : FPVOS_L1C_RATE_15M36;
        (void)l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, want_rate, want_mask, 0u);
    }
}

__attribute__((noinline, minsize))
static int usb_send_all(void *dev, const uint8_t *src, uint32_t len) {
    uint32_t sent = 0u, retries = 0u;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > 4096u) chunk = 4096u;
        int n = DEV_WRITE(dev, 0u, src + sent, chunk);
        if (n > 0) {
            sent += (uint32_t)n;
            retries = 0u;
        } else {
            if (++retries > 500u) return -1;
            VTASK_DELAY(1u);
        }
    }
    return 0;
}

__attribute__((noinline, minsize))
static int usb_recv_all(void *dev, uint8_t *dst, uint32_t len) {
    uint32_t got = 0u, retries = 0u;
    while (got < len) {
        uint32_t chunk = len - got;
        if (chunk > 4096u) chunk = 4096u;
        int n = DEV_READ(dev, 0u, dst + got, chunk);
        if (n > 0) {
            got += (uint32_t)n;
            retries = 0u;
        } else {
            if (++retries > 500u) return -1;
            VTASK_DELAY(1u);
        }
    }
    return 0;
}

__attribute__((noinline, minsize))
static void send_rsp(void *dev, uint32_t cmd, uint32_t status,
                     const void *payload, uint32_t len) {
    struct fpvs_rsp hdr = { FPVS_MAGIC, cmd, status, len };
    if (usb_send_all(dev, (const uint8_t *)&hdr, (uint32_t)sizeof(hdr)) < 0) return;
    if (len > 0u && payload) (void)usb_send_all(dev, (const uint8_t *)payload, len);
}

__attribute__((minsize))
static void fpvos_ap_task(void *arg) {
    (void)arg;
    VTASK_DELAY(300u);

    void *dev = NULL;
    for (int i = 0; i < 50 && !dev; i++) {
        dev = DEV_FIND_NAME("usb0bulk10");
        if (!dev) VTASK_DELAY(200u);
    }
    if (!dev) {
        for (;;) VTASK_DELAY(1000u);
    }

    uint32_t dev_id = *(uint32_t *)((uint8_t *)dev + 12u);
    void *opened = DEV_OPEN_ID(dev_id, 3u);
    if (!opened) {
        for (;;) VTASK_DELAY(1000u);
    }

    for (;;) {
        int n = DEV_READ(opened, 0u, g_rx, (uint32_t)sizeof(g_rx));
        if (n < 0) {
            VTASK_DELAY(20u);
            continue;
        }
        if (n < (int)sizeof(struct fpvs_req)) continue;

        const struct fpvs_req *req = (const struct fpvs_req *)g_rx;
        if (req->magic != FPVS_MAGIC) continue;

        switch (req->cmd) {
        case CMD_READ_SHM: {
            uint32_t addr = req->a0 & ~3u;
            uint32_t len  = req->a1 & ~3u;
            int in_shm  = (addr >= SHM_MIN && addr <= SHM_MAX - len);
            int in_itcm = (addr >= L1C_ITCM_RO_MIN && addr <= L1C_ITCM_RO_MAX - len);
            int in_l1c  = (addr >= L1C_DTCM_RO_MIN && addr <= L1C_DTCM_RO_MAX - len);
            int in_rf   = (addr >= 0x52000000u && addr <= 0x52090000u - len);
            int in_afe  = (addr >= 0x48058000u && addr <= 0x4805a000u - len);
            /* read-only: stock L1C assert flag/file/line in cross-core SHM */
            int in_asrt = (addr >= 0x61000400u && addr <= 0x61000600u - len);
            int in_dmem = (addr >= (uint32_t)TG_S2DSP_DSP_DMEM_AXI && addr <= (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x80000u - len);
            const uint32_t pmu = (uint32_t)TG_S2DSP_DSP_PMU_BASE;
            int in_pmu  = (len == 4u && (addr == pmu + 0x020u || addr == pmu + 0x0fcu || addr == pmu + 0x114u));
            if (len == 0u || len > MAX_SHM_XFER ||
                (!in_shm && !in_itcm && !in_l1c && !in_rf && !in_afe && !in_asrt && !in_dmem && !in_pmu)) {
                send_rsp(opened, CMD_READ_SHM, 0xe0000001u, NULL, 0u);
                break;
            }
            const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)addr;
            uint32_t *dst = (uint32_t *)g_tx;
            for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
            send_rsp(opened, CMD_READ_SHM, 0u, g_tx, len);
            break;
        }
        case CMD_TUNE_5G: {
            uint32_t nf = req->a0 & 0xffffu;
            uint32_t bw = req->a1;
            if (!is_valid_nf(nf)) {
                send_rsp(opened, CMD_TUNE_5G, 0xe0000003u, NULL, 0u);
                break;
            }
            uint32_t settle_ms = 0u;
            uint32_t cur = tune_5g(nf, bw, &settle_ms);
            uint32_t stats[11];
            fill_rx_stats(stats, settle_ms);
            send_rsp(opened, CMD_TUNE_5G, (cur == nf) ? 0u : 0xe0000004u,
                     stats, (uint32_t)sizeof(stats));
            break;
        }
        case CMD_WRITE_SHM: {
            uint32_t addr = req->a0 & ~3u;
            uint32_t len  = req->a1 & ~3u;
            /* the L1C's ring of copies: idle outside a stream; holds the DSP image until it runs, and its loader is on a page of its own,
             * as is the second part of the code words' tables */
            const uint32_t boot = (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE;
            int in_img  = (addr >= FIQ_RING_BASE && addr <= FIQ_RING_BASE + FIQ_RING_SLOTS * FIQ_SLOT_BYTES - len) ||
                          (addr >= boot && addr <= boot + MAX_SHM_XFER - len) ||
                          (addr >= (uint32_t)TG_S2DSP_DSP_MAPS2_BASE && addr <= (uint32_t)TG_S2DSP_DSP_MAPS2_BASE + 0x10000u - len);
            if (len == 0u || len > MAX_SHM_XFER || !in_img) {
                send_rsp(opened, CMD_WRITE_SHM, 0xe0000009u, NULL, 0u);
                break;
            }
            if (usb_recv_all(opened, g_tx, len) < 0) {
                send_rsp(opened, CMD_WRITE_SHM, 0xe000000au, NULL, 0u);
                break;
            }
            volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)addr;
            const uint32_t *src = (const uint32_t *)g_tx;
            for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
            dcache_clean_range(addr, len);
            send_rsp(opened, CMD_WRITE_SHM, 0u, NULL, 0u);
            break;
        }
        case CMD_TX_INFO: {
            dwt_enable();
            g_tx_last_hb_tick = XTASK_GET_TICK();
            REG32(BB_TIMER_0_LATCH) |= 1u;
            __asm__ volatile("dsb sy" ::: "memory");
            uint32_t out[11];
            out[0]  = TX_BUF_BASE;
            out[1]  = TX_BUF_MAX_BYTES;
            out[2]  = REG32(DWT_CYCCNT);
            out[3]  = g_tx_last_hb_tick;
            out[4]  = REG32(BB_TIMER_0);
            out[5]  = REG32(BB_TIMER_0_CYCLE);
            out[6]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 0u) * 4u);
            out[7]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 1u) * 4u);
            out[8]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 2u) * 4u);
            out[9]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 3u) * 4u);
            out[10] = g_tx_staged_samples;
            send_rsp(opened, CMD_TX_INFO, 0u, out, (uint32_t)sizeof(out));
            break;
        }
        case CMD_TX_STAGE: {
            uint32_t off = req->a0;
            uint32_t len = req->a1;
            if (len == 0u || len > MAX_SHM_XFER || (off & 3u) != 0u || (len & 3u) != 0u ||
                off > TX_BUF_MAX_BYTES || len > TX_BUF_MAX_BYTES - off) {
                send_rsp(opened, CMD_TX_STAGE, 0xe0000010u, NULL, 0u);
                break;
            }
            if (usb_recv_all(opened, g_tx, len) < 0) {
                send_rsp(opened, CMD_TX_STAGE, 0xe000000au, NULL, 0u);
                break;
            }
            volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)(TX_BUF_BASE + off);
            const uint32_t *src = (const uint32_t *)g_tx;
            for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
            dcache_clean_range(TX_BUF_BASE + off, len);
            uint32_t end_samples = (off + len) / 4u;
            if (off == 0u || end_samples > g_tx_staged_samples) g_tx_staged_samples = end_samples;
            g_tx_last_hb_tick = XTASK_GET_TICK();
            send_rsp(opened, CMD_TX_STAGE, 0u, &g_tx_staged_samples, 4u);
            break;
        }
        case CMD_L1C_STAT: {
            /* Return 32 words: 30 words of L1C telemetry (0x733f8110..0x733f8187) + AP stream counters */
            const volatile uint32_t *l1c = (const volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
            uint32_t out[32];
            for (uint32_t i = 0u; i < 30u; i++) out[i] = l1c[4u + i];
            out[30] = g_stream_tx_ok;
            out[31] = g_stream_tx_err;
            send_rsp(opened, CMD_L1C_STAT, 0u, out, (uint32_t)sizeof(out));
            break;
        }
        case CMD_RFC_SPLICE: {
            /* a0 = spi_cnt | (desc_cnt << 16) | (has_txdfe << 30), a1 = target_sf.
             * Follows with (spi_cnt + desc_cnt + (has_txdfe ? 36 : 0)) * 4 bytes on bulk-OUT. */
            uint32_t sc = req->a0 & 0xffffu;
            uint32_t dc = (req->a0 >> 16) & 0x3fffu;
            uint32_t has_txdfe = (req->a0 >> 30) & 1u;
            uint32_t tgt_sf = req->a1;
            uint32_t pay_words = sc + dc + (has_txdfe ? 36u : 0u);
            uint32_t pay_len = pay_words * 4u;
            if (sc < 2u || sc > 64u || dc < 5u || dc > 32u || pay_len > sizeof(g_tx)) {
                send_rsp(opened, CMD_RFC_SPLICE, 0xe0000015u, NULL, 0u);
                break;
            }
            if (usb_recv_all(opened, g_tx, pay_len) < 0) {
                send_rsp(opened, CMD_RFC_SPLICE, 0xe0000016u, NULL, 0u);
                break;
            }
            volatile uint32_t *rcmd = (volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE;
            const uint32_t *pw = (const uint32_t *)g_tx;
            rcmd[0] = 0u; /* disarm first */
            __asm__ volatile("dsb sy" ::: "memory");
            rcmd[1] = tgt_sf;
            rcmd[2] = sc;
            rcmd[3] = dc;
            rcmd[4] = 0u;
            rcmd[5] = 0u;
            rcmd[6] = has_txdfe;
            rcmd[7] = 0u;
            rcmd[0x1a4u / 4u] = 0u; /* req_bb28 */
            for (uint32_t i = 0u; i < sc; i++) rcmd[8u + i] = pw[i];
            for (uint32_t i = 0u; i < dc; i++) rcmd[72u + i] = pw[sc + i];
            if (has_txdfe) {
                volatile uint32_t *td = (volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_SHM;
                for (uint32_t i = 0u; i < 36u; i++) td[i] = pw[sc + dc + i];
            }
            __asm__ volatile("dsb sy" ::: "memory");
            rcmd[0] = RFC_ARM_MAGIC;
            __asm__ volatile("dsb sy" ::: "memory");
            if (tgt_sf & 0x40000000u) {
                /* Non-blocking arm: reply 'armed' (2) at once; poll the mailbox via CMD_READ_SHM. */
                uint32_t out[6] = { 2u, 0u, 0u, 0u, 0u, 0u };
                send_rsp(opened, CMD_RFC_SPLICE, 0u, out, (uint32_t)sizeof(out));
                break;
            }

            uint32_t done = 0u;
            for (uint32_t w = 0u; w < 60u; w++) {
                if (rcmd[0] == 0u) { done = 1u; break; }
                VTASK_DELAY(1u);
            }
            if (!done) {
                rcmd[0] = 0u;
                __asm__ volatile("dsb sy" ::: "memory");
            }
            const volatile uint32_t *l1c = (const volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
            uint32_t out[6];
            out[0] = done ? rcmd[4] : 0xe0000017u;
            out[1] = rcmd[5];  /* exec_bb28 */
            out[2] = l1c[18u]; /* rfc_calls */
            out[3] = l1c[19u]; /* rfc_idle_slots */
            out[4] = l1c[20u]; /* rfc_splices_ok */
            out[5] = l1c[21u]; /* rfc_splices_err */
            send_rsp(opened, CMD_RFC_SPLICE, (done && rcmd[4] == 1u) ? 0u : out[0], out, (uint32_t)sizeof(out));
            break;
        }
        case CMD_TX_STAGE_AT: {
            uint32_t addr = req->a0, len = req->a1;
            if (len > DUPLEX_MAX_CHUNK || sched_slot_write_chk(addr, len, 5u) != 1) {
                send_rsp(opened, CMD_TX_STAGE_AT, 0xe0000030u, NULL, 0u);
                break;
            }
            if (usb_recv_all(opened, (uint8_t *)(uintptr_t)addr, len) < 0) {
                send_rsp(opened, CMD_TX_STAGE_AT, 0xe000000au, NULL, 0u);
                break;
            }
            dcache_clean_range(addr, len);
            sched_hb();
            send_rsp(opened, CMD_TX_STAGE_AT, 0u, NULL, 0u);
            break;
        }
        case CMD_DSP_CTL: {
            if (req->a0 == DSP_CTL_ARM) {
                g_dsp_boot = req->a1;
                g_dsp_state = DSP_ARMED;
            }
            int lite = l1c_lite_on();
            int dmem_ok = !lite || g_dsp_state == DSP_RUNS;
            REG32(BB_TIMER_0_LATCH) |= 1u;
            __asm__ volatile("dsb sy" ::: "memory");
            uint32_t w[16] = { g_dsp_state | g_dsp_tries << 8, g_dsp_boot_ticks, g_dsp_jobs, g_dsp_late, g_dsp_bad, g_dsp_ticks, g_dsp_max,
                               g_dsp_c44b, g_dsp_at_bb,
                               dmem_ok ? DSP_DMEM(DSP_MB) : 0u, dmem_ok ? DSP_DMEM(DSP_MB + 4u) : 0u, dmem_ok ? DSP_DMEM(DSP_MB + 0x1cu) : 0u,
                               DSP_CTL(4u), DSP_CTL(8u),
                               lite ? REG32((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL + 8u) : REG32(L1C_CTRL_BASE + 0x18u),
                               REG32(BB_TIMER_0) };
            send_rsp(opened, CMD_DSP_CTL, 0u, w, (uint32_t)sizeof(w));
            break;
        }
        case CMD_SCHED_CTL: {
            uint32_t op = req->a0, plen = req->a1;
            if ((plen & 3u) != 0u || plen > MAX_SHM_XFER ||
                (plen > 0u && usb_recv_all(opened, g_tx, plen) < 0)) {
                send_rsp(opened, CMD_SCHED_CTL, 0xe0000031u, NULL, 0u);
                break;
            }
            const uint32_t *pw = (const uint32_t *)g_tx;
            uint32_t st = 0u;
            if (op == SCHED_OP_CONFIG) {
                st = sched_config(pw, plen / 4u);
            } else if (op == SCHED_OP_START || op == SCHED_OP_ANCHOR) {
                if (plen < 8u || (op == SCHED_OP_START && plen < 12u)) {
                    st = 0xe0000032u;
                } else {
                    if (op == SCHED_OP_START) {
                        SCHED->consume_seq = pw[2];
                        sched_hb();
                    }
                    sched_anchor(pw[0], pw[1]);
                    if (op == SCHED_OP_START) SCHED->enable = FPVOS_SCHED_MAGIC;
                }
            } else if (op == SCHED_OP_STOP) {
                sched_stop();
            } else if (op == SCHED_OP_READY) {
                st = (plen >= 8u && sched_set_ready(pw[0], pw[1]) == 0) ? 0u : 0xe0000033u;
            } else if (op != SCHED_OP_STATUS) {
                st = 0xe0000034u;
            }
            if (op != SCHED_OP_STOP) sched_hb();
            uint32_t out[20];
            sched_tlm(out);
            out[16] = g_duplex_writes;
            out[17] = g_duplex_rejects;
            out[18] = ((volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE)[6]; /* txdfe_en hold */
            out[19] = SCHED->heartbeat;
            send_rsp(opened, CMD_SCHED_CTL, st, out, (uint32_t)sizeof(out));
            break;
        }
        case CMD_STREAM_FIQ:
        case CMD_STREAM_DUPLEX: {
            /* a0 = ant_select (0..3 fixed, 0xff auto), a1 = n_frames (each 65,536 B = 1.000 ms;
             * <= 4096, or <= 65535 for DUPLEX, which also takes host packets on bulk-OUT). */
            uint32_t duplex   = (req->cmd == CMD_STREAM_DUPLEX);
            uint32_t ant_sel  = req->a0 & 0xffu;
            uint32_t n_frames = req->a1;
            if (n_frames == 0u || n_frames > (duplex ? 65535u : 4096u)) {
                send_rsp(opened, req->cmd, 0xe0000014u, NULL, 0u);
                break;
            }
            volatile uint32_t *l1c = (volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
            /* Clear FIQ1 ring headers and arm L1C 1 kHz copy */
            uint32_t ring = req->a0 & STREAM_F_RING, hold = req->a0 & STREAM_F_HOLD;
            uint32_t ddc = req->a0 & STREAM_F_DDC;
            g_comb_want = !ddc ? 0u : (req->a0 & STREAM_F_QUAD) ? 2u : (ant_sel < 2u && (req->a0 & STREAM_F_BOTH)) ? 1u : 0u;
            for (uint32_t s = 0u; !ring && s < FIQ_RING_SLOTS; s++) { /* else our DSP image may be staged there */
                REG32(FIQ_RING_BASE + s * FIQ_SLOT_BYTES) = 0u;
            }
            async_pool_init();
            uint32_t last_seq = l1c[8u]; /* st->last_seq at +0x20 */
            l1c[1u] = ant_sel;
            l1c[37u] = (req->a0 >> 14) & 3u; /* rxdfe_ctl: DCOC_OFF (bit 0 = 0x4000), IQMC_OFF (bit 1 = 0x8000) */
            __asm__ volatile("dsb sy" ::: "memory");
            uint32_t dump = get_live_dump_base();
            if (ring) {
                if (ant_sel > 3u) ant_sel = 1u;
                g_rr_fast = RX_RATE2 == FIQ_MAGIC;
                ring_begin(dump, ant_sel);
            } else {
                l1c[0u] = FIQ_MAGIC;
            }
            __asm__ volatile("dsb sy" ::: "memory");

            /* Send 16-byte FPVS response header committing exact stream length */
            struct fpvs_rsp hdr = { FPVS_MAGIC, req->cmd, 0u, n_frames * FIQ_SLOT_BYTES };
            if (usb_send_all(opened, (const uint8_t *)&hdr, (uint32_t)sizeof(hdr)) < 0) {
                l1c[0u] = 0u;
                __asm__ volatile("dsb sy" ::: "memory");
                break;
            }

            uint32_t sent = 0u, idle_ms = 0u, no_yield = 0u, exit_why = 0u, unsure = 0u;
            uint32_t t_start = XTASK_GET_TICK();
            uint32_t max_ms = n_frames * 4u + 500u;
            g_duplex_end = 0u;
            duplex_reset();
            while (sent < n_frames && !g_duplex_end && idle_ms < 500u &&
                   (uint32_t)(XTASK_GET_TICK() - t_start) < max_ms) {
                /* Pick the oldest unpublished complete FIQ1 slot with seq > last_seq */
                uint32_t best_seq = 0u, best_base = 0u;
                __asm__ volatile("dmb sy" ::: "memory");
                uint32_t end_bb28 = 0u;
                if (ring) {
                    best_base = ring_next(dump, &end_bb28);
                    best_seq = g_rr_seq;
                }
                for (uint32_t s = 0u; !ring && s < FIQ_RING_SLOTS; s++) {
                    uint32_t base = FIQ_RING_BASE + s * FIQ_SLOT_BYTES;
                    const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)base;
                    uint32_t sh = p[0];
                    if (sh == 0u || (int32_t)(sh - last_seq) <= 0) continue;
                    if (p[1] != FIQ_MAGIC || p[2] != sh || REG32(base + FIQ_SEQ_TAIL_OFF) != sh) continue;
                    if (best_base == 0u || (int32_t)(sh - best_seq) < 0) {
                        best_seq = sh;
                        best_base = base;
                    }
                }
                if (best_base == 0u) {
                    if (ring && g_rr_unsure && ++unsure < 2000u) continue; /* limited: with the radio stopped it never ends */
                    /* The ring holds 4 ms more: sleep now, when nothing is waiting, not after a fixed number of blocks */
                    uint32_t rest = ring && no_yield >= 16u;
                    /* The next symbol of a reply, or an order that is half here. New orders are looked for after each block:
                     * the host always has a packet waiting, and taking that at once kept both sides busy with it. Not while the
                     * loop stands still: then its orders come one after the other, and each one's answer counts. */
                    if (duplex && !rest && (reply_step() != 0u || ((!g_loop.on || (g_dx_left | g_dx_hold)) && duplex_poll(opened, 8u) != 0u))) continue;
                    VTASK_DELAY(1u);
                    no_yield = 0u;
                    idle_ms++;
                    g_dx_prof[6]++;
                    if (idle_ms == 1u) SCHED->rsv0[1] = l1c[6u]; /* c44b at stall start */
                    SCHED->rsv0[0] = l1c[0u];                    /* stream_en during stall */
                    SCHED->rsv0[2] = l1c[6u];                    /* c44b at stall end */
                    continue;
                }
                idle_ms = unsure = 0u;

                uint32_t i0 = 0u, i1 = 0u;
                if (async_alloc_pair(opened, duplex, &i0, &i1) != 0) {
                    g_stream_tx_err++;
                    exit_why = 5u;
                    break;
                }
                uint32_t b0 = AP_BOUNCE_BASE + i0 * FIQ_CHUNK_BYTES;
                uint32_t b1 = AP_BOUNCE_BASE + i1 * FIQ_CHUNK_BYTES, wire = 2u * FIQ_CHUNK_BYTES;
                if (ring) {
                    if (hold) search_hold_poll(l1c);
                    if (!g_rr_fast && SEARCH_IS_HELD()) {
                        if (g_dsp_state == DSP_ARMED) {
                            iq_ring_stop(dump);
                            dsp_swap(l1c);
                            if (g_dsp_state != DSP_RUNS) {
                                ring_begin(dump, ant_sel);
                                continue;
                            }
                        }
                        if (g_dsp_state == DSP_RUNS) { /* it takes the samples at 11.2 MS/s */
                            RX_RATE2 = FIQ_MAGIC;
                            __asm__ volatile("dsb sy" ::: "memory");
                            if (!l1c_lite_on()) {
                                iq_ring_stop(dump);
                                VTASK_DELAY(4u);
                            }
                            g_rr_fast = 1u;
                            ring_begin(dump, ant_sel);
                            g_rr_seq += 16u; /* the host goes by the time stamps */
                            continue;
                        }
                    }
                    if (g_rr_fast && !l1c_lite_on() && ++g_snap_cnt == 16u) rxdfe_snap(best_base);
                    wire = ring_fill_slot(b0, b1, best_base, ant_sel, end_bb28, ddc);
                    goto filled;
                }
                /* Copy active 64 B header + 61,440 B IQ (61,504 B = 32,768 + 28,736; multiple of 128 B) + seq_tail */
                fast_copy32(b0, best_base, FIQ_CHUNK_BYTES);
                fast_copy32(b1, best_base + FIQ_CHUNK_BYTES, 28800u);
                REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = REG32(best_base + FIQ_SEQ_TAIL_OFF);
                __asm__ volatile("dmb sy" ::: "memory");
                const volatile uint32_t *bh = (const volatile uint32_t *)(uintptr_t)b0;
                uint32_t btail = REG32(b1 + (FIQ_CHUNK_BYTES - 4u));
                if (bh[0] != best_seq || bh[1] != FIQ_MAGIC || bh[2] != best_seq ||
                    btail != best_seq || REG32(best_base) != best_seq) {
                    /* Slot overwritten mid-copy: snap ahead to freshest L1C slot (full 3 ms margin) */
                    uint32_t cur_seq = l1c[8u];
                    last_seq = ((int32_t)(cur_seq - best_seq) > 1) ? (cur_seq - 1u) : best_seq;
                    if (++no_yield >= 8u) {
                        VTASK_DELAY(1u);
                        no_yield = 0u;
                    }
                    continue;
                }
            filled:
                if (duplex) {
                    volatile uint32_t *tw = (volatile uint32_t *)(uintptr_t)(
                        wire == WIRE_WORDS ? b0 + WIRE_WORDS_TLM : (wire == FIQ_CHUNK_BYTES ? b0 : b1) + (FIQ_TLM_OFF - FIQ_CHUNK_BYTES));
                    sched_tlm(tw);
                    g_dx_prof[7]++;
                    for (uint32_t i = 0u; i < 8u; i++) tw[16u + i] = g_dx_prof[i]; /* S2_FIQ_DXPROF_OFF (pad) */
                    rxgain_keep();
                    tw[24] = g_rxg_tlm[0]; /* S2_FIQ_RXGAIN_OFF */
                    tw[25] = g_rxg_tlm[1];
                    tw[26] = g_comb_tlm; /* S2_FIQ_COMB_OFF */
                    tw[27] = FPVOS_SAY_REPORT(g_loop.last, g_loop.packet, g_loop.falls); /* S2_FIQ_SAY_OFF */
                    tw[28] = g_rxg_tlm[2]; /* S2_FIQ_RXGAIN2_OFF */
                    tw[29] = g_rxg_tlm[3];
                    tw[30] = g_comb_tlm2; /* S2_FIQ_COMB2_OFF */
                    tw[31] = g_comb.excl; /* S2_FIQ_COMB_EXCL_OFF */
                }
                if (async_submit(opened, i0, b0, wire > FIQ_CHUNK_BYTES ? FIQ_CHUNK_BYTES : wire) != 0 ||
                    (wire > FIQ_CHUNK_BYTES && async_submit(opened, i1, b1, FIQ_CHUNK_BYTES) != 0)) {
                    g_stream_tx_err++;
                    exit_why = 6u;
                    break;
                }
                last_seq = best_seq;
                sent++;
                g_stream_tx_ok++;
                /* Not after the last frame: the host may already have queued its next bridge command,
                 * and duplex_poll() would read and drop it (the epoch restart then failed). */
                /* A poll may block until the host's next packet: while behind on the ring only after every other block. */
                if (duplex && sent < n_frames && (!ring || g_rr_behind == 0u || (sent & 1u))) (void)duplex_poll(opened, 8u);
                if (++no_yield >= 16u && (!ring || no_yield >= 200u)) {
                    VTASK_DELAY(1u); /* feed FreeRTOS watchdog only if we ran 16 frames without idling */
                    no_yield = 0u;
                }
            }
            if (exit_why == 0u) {
                if (sent >= n_frames) exit_why = 1u;
                else if (g_duplex_end) exit_why = 2u;
                else if (idle_ms >= 250u) exit_why = 3u;
                else exit_why = 4u;
            }
            g_stream_tx_err = (g_stream_tx_err & 0x0fffffffu) | (exit_why << 28);

            l1c[0u] = 0u;
            __asm__ volatile("dsb sy" ::: "memory");
            if (ring) iq_ring_stop(dump);
            (void)async_pool_drain();
            sched_stop(); /* no host left to feed the heartbeat: never leave the scheduler armed */
            break;
        }
        default:
            send_rsp(opened, req->cmd, 0xdead0001u, NULL, 0u);
            break;
        }
    }
}

__attribute__((section(".text.entry")))
int fpvos_ap_entry(void) {
    map_shareram_mpu_r12();

    extern uint32_t __bss_start, __bss_end;
    for (uint32_t *p = &__bss_start; p < &__bss_end; p++) *p = 0u;

    int ret = STOCK_OMC_INIT();

    struct kal_task_attr attr = {
        .name       = "fpvos_ap",
        .stack_buf  = NULL,
        .stack_size = 0x1000u,
        .priority   = 0x1au,
        .flags      = 0u,
        .entry      = fpvos_ap_task,
        .arg        = NULL,
        .rsv        = { 0u, 0u, 0u },
    };
    (void)KAL_TASK_CREATE(&g_task, &attr);
    return ret;
}
