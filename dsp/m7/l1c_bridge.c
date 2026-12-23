/*
 * l1c_bridge.c — Volatile Sparrow2 L1C Cortex-M7 1 kHz RXDFE + RFC sequencer bridge
 * (DJI Goggles 3 zv902, fw 01.00.1600 / build 38460).
 *
 * Linked at 0x73069000 (empty L1C2 tail, MPU R8 RWX) with fixed Thumb-2 entry vectors:
 *   0x73069000: b.w fpvos_l1c_ipc_body    (BL @ 0x730572e4 -> 0x73069000)
 *   0x73069004: b.w fpvos_l1c_rfc_body    (BLLK veneer @ 0x0004d000 -> 0x73069005, BL @ 0x00017abc)
 *   0x73069008: b.w fpvos_l1c_rxdfe_body  (BLLK veneer @ 0x0004d010 -> 0x73069009, BL @ 0x0001523e)
 *
 * Design invariants (adapted from MIT helmi-mod/device/s2 primitives):
 *   - Zero .data/.bss (all state in SHARERAM 0x733f8100..0x733f86ff incl. the TX scheduler
 *     @ 0x733f8500, include/fpvos_tx_sched.h; ping-pong shadow RFC requests @ 0x7306d000/d800).
 *   - Tiny stack frame (L1C DSP-IPC and RFC tasks have minimal stack headroom).
 *   - Always invalidates Cortex-M7 D-cache (SCB->DCIMVAC) before reading RXDFE banks, and cleans
 *     (SCB->DCCMVAC) ping-pong shadow RFC buffers before handing them to async RFC DMA.
 *   - Always chains untouched to STOCK_L1C_DSP_IPC_SEND (0x00044535) and
 *     STOCK_L1C_RFC_COMMIT (0x0000d331), without mutating DTCM RFC requests in place.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdint.h>

#include "../../include/fpvos_rxdfe.h"
#include "../../include/fpvos_tx_sched.h"
#if defined(__has_include)
#if __has_include("../../gen/tg_fpvos_contract.h")
#include "../../gen/tg_fpvos_contract.h"
#endif
#endif
#ifndef TG_S2DSP_RFC_START_LATENCY_TICKS
#define TG_S2DSP_RFC_START_LATENCY_TICKS 0
#endif
#ifndef TG_S2DSP_TXDFE_5G_WIDX_DTCM
#define TG_S2DSP_TXDFE_5G_WIDX_DTCM 0x2000bd88
#endif
#ifndef TG_S2DSP_TXDFE_5G_RING_DTCM
#define TG_S2DSP_TXDFE_5G_RING_DTCM 0x2000c700
#endif
#ifndef TG_S2DSP_TXDFE_5G_MMIO
#define TG_S2DSP_TXDFE_5G_MMIO      0x52087000
#endif
#ifndef TG_S2DSP_AFE_TX_5G_MMIO
#define TG_S2DSP_AFE_TX_5G_MMIO     0x48059600
#endif
#ifndef TG_S2DSP_TXDFE_TAIL_TICKS
#define TG_S2DSP_TXDFE_TAIL_TICKS   8192
#endif
#ifndef TG_S2DSP_L1C_RXDFE_DESC_AXI
#define TG_S2DSP_L1C_RXDFE_DESC_AXI 0x7120ec80u
#endif
#ifndef TG_S2DSP_L1C_RXDFE_IDX_AXI
#define TG_S2DSP_L1C_RXDFE_IDX_AXI  0x71200704u
#endif

typedef void (*fn_dsp_ipc_send_t)(void *msg);
typedef void (*fn_rfc_commit_t)(void *req);
typedef int  (*fn_rxdfe_commit_t)(uint32_t path, void *cfg, void *desc);

#define STOCK_L1C_DSP_IPC_SEND  ((fn_dsp_ipc_send_t)0x00044535u)
#define STOCK_L1C_RFC_COMMIT    ((fn_rfc_commit_t)0x0000d331u)
#define STOCK_L1C_RXDFE_COMMIT  ((fn_rxdfe_commit_t)0x730192ffu)
#define M7_SCB_DCIMVAC          (*(volatile uint32_t *)0xe000ef5cu)
#define M7_SCB_DCCMVAC          (*(volatile uint32_t *)0xe000ef68u)
#define M7_SCB_DCCIMVAC         (*(volatile uint32_t *)0xe000ef70u)
#define REG32(addr)             (*(volatile uint32_t *)(uintptr_t)(addr))

#define BB_TIMER_0              0x52000028u
#define RXDFE_POWER(i)          (0x52041038u + 0x1000u * (i))

#define L1C_IPC_MSG_C44A        0x0000c44au
#define L1C_IPC_MSG_C44B        0x0000c44bu
#define L1C_IPC_MSG_C44C        0x0000c44cu
#define L1C_DTCM_CUR_NF         0x20048f7cu
#define L1C_DTCM_RFIC0_CH_CACHE 0x200360bcu
#define L1C_RXDFE_DESC_DTCM     ((uint32_t)TG_S2DSP_L1C_RXDFE_DESC_AXI - 0x51200000u)
#define L1C_RXDFE_IDX_DTCM      ((uint32_t)TG_S2DSP_L1C_RXDFE_IDX_AXI  - 0x51200000u)
#define RXDFE_POOL_MIN          0x73200000u
#define RXDFE_POOL_MAX          0x73270000u

/* Shared SHARERAM control/telemetry (0x733f8100) + one-shot RFC cmd mailbox (0x733f8200).
 * On Goggles 3 (zv902, L1C board profile B), 5.8 GHz TX ch0 routes TXDFE 2 -> AFE_TX 2 -> the RFIC on
 * SPI port 1 (stock path table 0x20000478; -91 -> -29 dBm on air versus lane 0 / port 0). */
#define L1C_CTRL_BASE           0x733f8100u
#define L1C_RFC_CMD_BASE        0x733f8200u
#define L1C_TXDFE_DESC_SHM      0x733f8400u /* 144 B (36-word) TXDFE CFG descriptor staged by AP */
#define L1C_RFC_SHADOW_BASE     0x7306d000u /* 2 x 2 KiB ping-pong shadow RFC reqs (0x7306d000/d800) */
#define TXDFE_5G_WIDX_DTCM      ((uint32_t)TG_S2DSP_TXDFE_5G_WIDX_DTCM) /* 0x2000bd88 (lane 2) */
#define TXDFE_5G_CFG_RING_DTCM  ((uint32_t)TG_S2DSP_TXDFE_5G_RING_DTCM) /* 0x2000c700 (8 x 144 B) */
#define TXDFE_5G_DOORBELL_MMIO  ((uint32_t)TG_S2DSP_TXDFE_5G_MMIO + 0x64u) /* 0x52087064 */
#define AFE_TX_5G_MMIO          ((uint32_t)TG_S2DSP_AFE_TX_5G_MMIO)      /* 0x48059600 (AFE_TX 2) */
#define TXDFE_TAIL_TICKS        ((uint32_t)TG_S2DSP_TXDFE_TAIL_TICKS)
#define L1C_STAT_MAGIC          0x43314c46u /* 'FL1C' */
#define FIQ_MAGIC               0x31514946u /* 'FIQ1' */
#define RFC_ARM_MAGIC           0x31434652u /* 'RFC1' */

#define RFC_MAX_SPI_WORDS       64u
#define RFC_MAX_DESC_WORDS      32u

/* 4-slot x 64 KiB continuous IQ ring (0x73280000..0x732bffff, 256 KiB = 4 ms; strictly below stock 0x732f7300) */
#define FIQ_RING_BASE           0x73280000u
#define FIQ_RING_SLOTS          4u
#define FIQ_SLOT_BYTES          0x10000u
#define FIQ_HDR_BYTES           64u
#define FIQ_PAYLOAD_BYTES       0xf000u
#define FIQ_SEQ_TAIL_OFF        0xfffcu

struct fpvos_l1c_shm {
    /* AP -> L1C control words (+0x00..+0x0f) */
    volatile uint32_t stream_en;      /* +0x00: FIQ_MAGIC enables 1 kHz ring copy */
    volatile uint32_t ant_select;     /* +0x04: 0..3 = fixed ant, 0xff = auto strongest */
    volatile uint32_t target_nf;      /* +0x08: Band-4 target nf (freq_mhz - 3186) to lock */
    volatile uint32_t scan_lock_cnt;  /* +0x0c: count of Band-4 scan-lock holds applied */

    /* L1C -> AP/Host telemetry (+0x10..+0x7f) */
    volatile uint32_t magic;          /* +0x10: 'FL1C' */
    volatile uint32_t ipc_calls;      /* +0x14: total calls to 0x730572e4 */
    volatile uint32_t c44b_calls;     /* +0x18: total 0xc44b calls */
    volatile uint32_t iq_frames;      /* +0x1c: completed 60 KiB ring publishes */
    volatile uint32_t last_seq;       /* +0x20: latest published FIQ1 seq */
    volatile uint32_t last_bb28;      /* +0x24: 122.88 MHz BB timer at latest 0xc44b */
    volatile uint32_t last_msg_id;    /* +0x28: most recent IPC msg_id */
    volatile uint32_t last_src;       /* +0x2c: last copied RXDFE bank addr */
    volatile uint32_t last_banks[4];  /* +0x30..+0x3f: m[7..10] bank pointers */
    volatile uint32_t last_ant;       /* +0x40: active antenna index (0..3) */
    volatile uint32_t bad_banks;      /* +0x44: count of 0xc44b without valid bank */
    volatile uint32_t rfc_calls;      /* +0x48: total 1 kHz calls to STOCK_L1C_RFC_COMMIT */
    volatile uint32_t rfc_idle_slots; /* +0x4c: count of idle RFC slots */
    volatile uint32_t rfc_splices_ok; /* +0x50: completed one-shot RFC splices */
    volatile uint32_t rfc_splices_err;/* +0x54: rejected RFC splice requests */
    volatile uint32_t rfc_last_bb28;  /* +0x58: 122.88 MHz bb28 at last RFC splice */
    volatile uint32_t rfc_last_dcnt;  /* +0x5c: last observed stock RFC desc_cnt */
    volatile uint32_t rfc_sample[6];  /* +0x60..+0x77: sample stock RFC descriptor words */
    volatile uint32_t rxdfe_calls;    /* +0x78: total RXDFE_COMMIT calls */
    volatile uint32_t rxdfe_cfg0;     /* +0x7c: *(u16*)cfg | (c[0x0f]<<16) | (c[0x11]<<24) */
    volatile uint32_t rxdfe_desc1c;   /* +0x80: RXDFE desc+0x1c (after optional rate=6 force) */
    volatile uint32_t rxdfe_forced;   /* +0x84: count of rate=6 overrides applied */
    volatile uint32_t dsp_ours;       /* +0x88: AP -> L1C: our DSP image runs, drop the messages to the stock one */
    volatile uint32_t dsp_dropped;    /* +0x8c: messages dropped */
    volatile uint32_t rx_rate2;       /* +0x90: AP -> L1C: FIQ_MAGIC: receive at 11.2 MS/s */
    volatile uint32_t rx_4ant;        /* +0x94: AP -> L1C: FIQ_MAGIC: 4-antenna native 4x8-bit packed RXDFE dump */
};

struct fpvos_rfc_cmd {
    volatile uint32_t arm_magic;                   /* +0x00: 'RFC1' arms one-shot; L1C clears to 0 */
    volatile uint32_t target_sf;                   /* +0x04: 0 = immediate idle slot, bit31|sf = wait sf */
    volatile uint32_t spi_cnt;                     /* +0x08: 2..64 SPI words */
    volatile uint32_t desc_cnt;                    /* +0x0c: 5..32 RFC descriptor words */
    volatile uint32_t status;                      /* +0x10: 1 = ok, 0xe000xxxx = error */
    volatile uint32_t exec_bb28;                   /* +0x14: live bb28 when RFC_COMMIT executed */
    volatile uint32_t txdfe_en;                    /* +0x18: 1 = also submit 144B TXDFE desc @ 0x733f8400 */
    volatile uint32_t txdfe_widx;                  /* +0x1c: ring slot index submitted */
    volatile uint32_t spi_words[RFC_MAX_SPI_WORDS];  /* +0x20..+0x11f */
    volatile uint32_t desc_words[RFC_MAX_DESC_WORDS];/* +0x120..+0x19f */
    volatile uint32_t stock_mid;                   /* +0x1a0: non-idle stock programs passed through mid-burst */
    volatile uint32_t req_bb28;                    /* +0x1a4: stock req+0x714 hardware TP start sf:tick */
    volatile uint32_t burst_end_lin;               /* +0x1a8: linear tick when active TX TP finishes */
};

#define L1C_SHM     ((struct fpvos_l1c_shm *)(uintptr_t)L1C_CTRL_BASE)
#define L1C_RFC_CMD ((struct fpvos_rfc_cmd *)(uintptr_t)L1C_RFC_CMD_BASE)
#define L1C_SCHED   ((struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE)

static inline void dsb_sy(void) {
    __asm__ volatile("dsb sy" ::: "memory");
}

__attribute__((noinline, minsize))
static void shm_ensure_init(struct fpvos_l1c_shm *st) {
    if (st->magic != L1C_STAT_MAGIC) {
        st->magic           = L1C_STAT_MAGIC;
        st->ipc_calls       = 0u;
        st->c44b_calls      = 0u;
        st->iq_frames       = 0u;
        st->last_seq        = 0u;
        st->last_src        = 0u;
        st->last_ant        = 0u;
        st->bad_banks       = 0u;
        st->rfc_calls       = 0u;
        st->rfc_idle_slots  = 0u;
        st->rfc_splices_ok  = 0u;
        st->rfc_splices_err = 0u;
        st->rfc_last_bb28   = 0u;
        st->rfc_last_dcnt   = 0u;
        st->rxdfe_calls     = 0u;
        st->rxdfe_cfg0      = 0u;
        st->rxdfe_desc1c    = 0u;
        st->rxdfe_forced    = 0u;
        st->scan_lock_cnt   = 0u;
    }
}

__attribute__((noinline, minsize))
static void dcache_op_range(uint32_t reg_addr, uint32_t addr, uint32_t len) {
    uint32_t p = addr & ~31u;
    uint32_t end = addr + len;
    dsb_sy();
    while (p < end) {
        REG32(reg_addr) = p;
        p += 32u;
    }
    dsb_sy();
}

static inline void dcache_inv_range(uint32_t a, uint32_t l)       { dcache_op_range(0xe000ef5cu, a, l); }
static inline void dcache_clean_range(uint32_t a, uint32_t l)     { dcache_op_range(0xe000ef68u, a, l); }
static inline void dcache_clean_inv_range(uint32_t a, uint32_t l) { dcache_op_range(0xe000ef70u, a, l); }

/* 8-word AXI burst copy (128 B/iter, ~0.29 ms for 61,440 B). */
__attribute__((noinline))
static void axi_burst_copy(uint32_t dst_addr, uint32_t src_addr, uint32_t nbytes) {
    uint32_t end = src_addr + nbytes;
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

__attribute__((noinline, used, minsize))
void fpvos_l1c_ipc_body(void *msg) {
    uint32_t *m = (uint32_t *)msg;
    uint32_t msg_id  = m[3];
    uint32_t desc_ts = m[4];
    uint32_t b0 = m[7], b1 = m[8], b2 = m[9], b3 = m[10];
    uint32_t bb28 = REG32(BB_TIMER_0);

    struct fpvos_l1c_shm *st = L1C_SHM;
    shm_ensure_init(st);

    st->ipc_calls++;
    st->last_msg_id   = msg_id;
    st->last_bb28     = bb28;
    st->last_banks[0] = b0;
    st->last_banks[1] = b1;
    st->last_banks[2] = b2;
    st->last_banks[3] = b3;

    if (msg_id == L1C_IPC_MSG_C44B) {
        st->c44b_calls++;
        if (st->stream_en == FIQ_MAGIC) {
            uint32_t banks[4] = { b0, b1, b2, b3 };
            uint32_t sel = st->ant_select;
            uint32_t chosen_ant = 0u;
            uint32_t src = 0u;

            if (sel < 4u && banks[sel] >= RXDFE_POOL_MIN && banks[sel] <= RXDFE_POOL_MAX) {
                chosen_ant = sel;
                src = banks[sel];
            } else {
                uint32_t best_pwr = 0u;
                int best_sat = 1;
                for (uint32_t a = 0u; a < 4u; a++) {
                    if (banks[a] < RXDFE_POOL_MIN || banks[a] > RXDFE_POOL_MAX) continue;
                    uint32_t p = REG32(RXDFE_POWER(a));
                    int is_sat = (p >= 0x600000u); /* avoid near-field LNA/ADC clipping */
                    if (src == 0u || (best_sat && !is_sat) ||
                        (is_sat == best_sat && p > best_pwr)) {
                        best_pwr = p;
                        best_sat = is_sat;
                        chosen_ant = a;
                        src = banks[a];
                    }
                }
            }

            if (src != 0u) {
                uint32_t next_seq = st->last_seq + 1u;
                if (next_seq == 0u) next_seq = 1u;
                uint32_t slot_idx = (next_seq - 1u) & (FIQ_RING_SLOTS - 1u);
                uint32_t slot_base = FIQ_RING_BASE + slot_idx * FIQ_SLOT_BYTES;
                volatile uint32_t *hdr = (volatile uint32_t *)(uintptr_t)slot_base;

                hdr[0] = 0u;
                dsb_sy();

                dcache_inv_range(src, FIQ_PAYLOAD_BYTES);
                axi_burst_copy(slot_base + FIQ_HDR_BYTES, src, FIQ_PAYLOAD_BYTES);

                hdr[1]  = FIQ_MAGIC;
                hdr[2]  = next_seq;
                hdr[3]  = bb28;
                hdr[4]  = desc_ts;
                hdr[5]  = src;
                hdr[6]  = chosen_ant;
                hdr[7]  = FIQ_PAYLOAD_BYTES;
                hdr[8]  = b0;
                hdr[9]  = b1;
                hdr[10] = b2;
                hdr[11] = b3;
                hdr[12] = REG32(RXDFE_POWER(0u));
                hdr[13] = REG32(RXDFE_POWER(1u));
                hdr[14] = REG32(RXDFE_POWER(2u));
                hdr[15] = REG32(RXDFE_POWER(3u));
                REG32(slot_base + FIQ_SEQ_TAIL_OFF) = next_seq;
                dsb_sy();
                hdr[0] = next_seq;
                dsb_sy();

                st->last_seq = next_seq;
                st->last_src = src;
                st->last_ant = chosen_ant;
                st->iq_frames++;
            } else {
                st->bad_banks++;
            }
        }
    }

    if (st->dsp_ours == FIQ_MAGIC) {
        /* The stock send waits until the DSP takes the message: with nobody there the L1C would hang and its
         * watchdog stop the radio (0x232:0x24df). The DSP's answer (0xd00d) is only logged. */
        st->dsp_dropped++;
        return;
    }
    STOCK_L1C_DSP_IPC_SEND(msg);
}

__attribute__((noinline, minsize))
static void afe_tx_power(uint32_t on) {
    if (on) {
        REG32(AFE_TX_5G_MMIO + 0x10u) = 1u;
        REG32(AFE_TX_5G_MMIO + 0x00u) = 1u;
        REG32(AFE_TX_5G_MMIO + 0x14u) = 1u;
        dsb_sy();
        /* ~10 us DAC analog pre-warm (stock -3830 -> -2600 ticks @ 122.88 MHz) */
        for (volatile uint32_t d = 0u; d < 1600u; d++) {}
        REG32(AFE_TX_5G_MMIO + 0x04u) = 1u;
        REG32(AFE_TX_5G_MMIO + 0x08u) = 1u;
        REG32(AFE_TX_5G_MMIO + 0x80u) = 1u;
        REG32(AFE_TX_5G_MMIO + 0x84u) = 1u;
        dsb_sy();
    } else {
        REG32(AFE_TX_5G_MMIO + 0x84u) = 0u;
        REG32(AFE_TX_5G_MMIO + 0x80u) = 0u;
        REG32(AFE_TX_5G_MMIO + 0x08u) = 0u;
        REG32(AFE_TX_5G_MMIO + 0x04u) = 0u;
        dsb_sy();
        REG32(AFE_TX_5G_MMIO + 0x14u) = 0u;
        REG32(AFE_TX_5G_MMIO + 0x00u) = 0u;
        REG32(AFE_TX_5G_MMIO + 0x10u) = 0u;
        dsb_sy();
    }
}

__attribute__((noinline, minsize))
static void copy36_u32(volatile uint32_t *dst, const volatile uint32_t *src) {
    for (uint32_t i = 0u; i < 36u; i++) dst[i] = src[i];
}

/* Stage the 2-descriptor TXDFE pair at the live ring slots (widx & 7 = payload,
 * (widx + 1) & 7 = end-of-burst flush matching stock FUN_00017fb4), power AFE_TX DAC,
 * advance widx by 2, and ring doorbell = 2 BEFORE arming the RFC TP so 0x3005xxxx never
 * races an empty TXDFE FIFO (0x5208001c -> assert 0x400, 0x449/0x44a). */
__attribute__((noinline, minsize))
static void txdfe_submit(const volatile uint32_t *src, struct fpvos_rfc_cmd *cmd) {
    afe_tx_power(1u);
    dcache_clean_inv_range((uint32_t)(uintptr_t)src, 144u);
    uint32_t widx = REG32(TXDFE_5G_WIDX_DTCM);
    uint32_t s0 = widx & 7u;
    uint32_t s1 = (widx + 1u) & 7u;
    volatile uint32_t *d0 = (volatile uint32_t *)(uintptr_t)(TXDFE_5G_CFG_RING_DTCM + s0 * 0x90u);
    volatile uint32_t *d1 = (volatile uint32_t *)(uintptr_t)(TXDFE_5G_CFG_RING_DTCM + s1 * 0x90u);
    copy36_u32(d0, src);
    copy36_u32(d1, d0);
    d1[1]  = (d0[1] & 0xff000000u) | (1u << 14); /* keep d0 sym-size code & scale; 1-symbol flush */
    d1[6]  = (1u << 12);
    d1[7] |= (1u << 24) | (1u << 23);
    d1[9] &= ~((1u << 31) | (1u << 15) | (1u << 5)); /* burst_en=0, dma=0 */
    d1[11] = (d0[11] & ~(0xfffu << 12)) | (0x16u << 12); /* end-of-burst tail=0x16 on d1 */
    d1[16] |= (1u << 15) | (1u << 14) | (1u << 13) | (1u << 12) |
              (1u << 11) | (1u << 9) | (1u << 27) | (1u << 28);
    d1[28] = (1u << 24) | (1u << 25) | (1u << 29) | 0x00800800u; /* report_en=0 (FUN_00017fb4) */
    d1[35] = (d0[35] & 0xff000000u) | (0x2au << 18) | 1024u; /* keep seq tag; 1-symbol flush count */
    uint32_t next_w = widx + 2u;
    if (next_w > 0x7ffffu) next_w &= 7u;
    REG32(TXDFE_5G_WIDX_DTCM) = next_w;
    __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
    REG32(TXDFE_5G_DOORBELL_MMIO) = 2u;
    dsb_sy();
    cmd->txdfe_widx = s0;
}

static inline uint32_t req_start_bb28(const uint32_t *rw) {
    return ((rw[0x718u / 4u] & 0x3ffu) << 20) | (rw[0x71cu / 4u] & 0xfffffu);
}

static inline uint32_t req_start_lin(const uint32_t *rw) {
    return (rw[0x718u / 4u] & 0x3ffu) * FPVOS_SCHED_TICKS_SF + (rw[0x71cu / 4u] & 0xfffffu);
}

/* Stock FUN_000179c8 asserts (0x260, 0x23b0) if < 300 ticks remain before req+0x714.
 * Require >= 1500 ticks (~12.2 us) so txdfe_submit() + shadow commit never eat the margin. */
__attribute__((noinline, minsize))
static int req_has_margin(const uint32_t *rw) {
    uint32_t rem = fpvos_sched_sub(req_start_lin(rw), fpvos_sched_lin(REG32(BB_TIMER_0)));
    return rem >= 1500u && rem < (FPVOS_SCHED_WRAP / 2u);
}

__attribute__((noinline, minsize))
static void arm_tx_hold(const uint32_t *rw, struct fpvos_rfc_cmd *cmd, uint32_t exec_bb,
                        uint32_t w_lead, uint32_t b_ticks) {
    uint32_t r_lin = req_start_lin(rw);
    uint32_t end_lin = r_lin + w_lead + b_ticks + 6000u;
    while (end_lin >= FPVOS_SCHED_WRAP) end_lin -= FPVOS_SCHED_WRAP;
    cmd->req_bb28 = req_start_bb28(rw);
    cmd->burst_end_lin = end_lin;
    uint32_t sf_base = ((exec_bb >> 20) & 0x3ffu) * FPVOS_SCHED_TICKS_SF;
    uint32_t lat_act = fpvos_sched_sub(r_lin, sf_base) + 6000u;
    if (lat_act > FPVOS_SCHED_TICKS_SF * 2u) lat_act = FPVOS_SCHED_TICKS_SF;
    cmd->txdfe_en = fpvos_sched_hold(lat_act, w_lead, b_ticks);
}

/* Commit an RFC program via the 2-slot ping-pong shadow request in SHARERAM (0x7306d000/d800)
 * so STOCK_L1C_RFC_COMMIT's async AXI DMA ch2 never races a DTCM restore of `rw` or an
 * in-flight multi-subframe TX program in the other slot. Returns bb28 at commit. */
__attribute__((noinline, minsize))
static uint32_t commit_shadow(uint32_t *rw, const volatile uint32_t *spi, uint32_t sc,
                              const volatile uint32_t *desc, uint32_t dc, uint32_t slot_flags) {
    uint32_t sh_addr = L1C_RFC_SHADOW_BASE + ((slot_flags & 1u) << 11);
    uint32_t *sh = (uint32_t *)(uintptr_t)sh_addr;

    sh[0] = rw[0];
    sh[1] = rw[1];
    sh[0x08u / 4u] = (rw[0x08u / 4u] & 0xffff0000u) | sc;
    for (uint32_t i = 0u; i < sc; i++) sh[(0x0cu / 4u) + i] = spi[i];
    ((uint8_t *)sh)[0x40cu] = ((const uint8_t *)rw)[0x40cu];
    for (uint32_t i = 0u; i < dc; i++) sh[(0x410u / 4u) + i] = desc[i];
    if (slot_flags & 2u) (void)fpvos_sched_strip_fem1(&sh[0x410u / 4u], dc);
    sh[0x710u / 4u] = (rw[0x710u / 4u] & 0xffff0000u) | dc;
    for (uint32_t i = 0x714u / 4u; i <= 0x738u / 4u; i++) sh[i] = rw[i];

    dcache_clean_range(sh_addr, 12u + sc * 4u);
    dcache_clean_range(sh_addr + 0x400u, 0x10u + dc * 4u);
    dcache_clean_range(sh_addr + 0x710u, 0x2cu);

    uint32_t exec_bb = REG32(BB_TIMER_0);
    STOCK_L1C_RFC_COMMIT(sh);

    ((uint8_t *)rw)[0x40cu] = ((const uint8_t *)sh)[0x40cu];
    ((uint8_t *)rw)[0x728u] = ((const uint8_t *)sh)[0x728u];
    dsb_sy();
    return exec_bb;
}

__attribute__((noinline, minsize))
static uint32_t splice_commit(uint32_t *rw, struct fpvos_rfc_cmd *cmd, uint32_t sc, uint32_t dc,
                              const volatile uint32_t *txdfe_src) {
    if (txdfe_src) txdfe_submit(txdfe_src, cmd);
    uint32_t slot = (L1C_SHM->rfc_splices_ok + L1C_SCHED->fires) & 1u;
    return commit_shadow(rw, cmd->spi_words, sc, cmd->desc_words, dc, slot);
}

__attribute__((noinline, minsize))
static int prog_counts_ok(const struct fpvos_rfc_cmd *cmd) {
    uint32_t sc = cmd->spi_cnt, dc = cmd->desc_cnt;
    return sc >= 2u && sc <= RFC_MAX_SPI_WORDS && dc >= 5u && dc <= RFC_MAX_DESC_WORDS;
}

/* Autonomous one-reply-per-cycle scheduler (idle slot, no one-shot armed, no burst in flight).
 * Returns 1 if it committed the request itself. */
__attribute__((noinline, minsize))
static int sched_slot(uint32_t *rw, struct fpvos_rfc_cmd *cmd, struct fpvos_sched *sc) {
    if (sc->anchor_gen != sc->cur_gen) {
        sc->next_tx   = sc->anchor_tx;
        sc->next_frac = sc->anchor_frac;
        sc->cur_gen   = sc->anchor_gen;
    }
    uint32_t sf = (REG32(BB_TIMER_0) >> 20) & 0x3ffu;
    uint32_t lat = sc->lat_total;
    uint32_t tx = sc->next_tx, frac = sc->next_frac;
    uint32_t w = 0u;
    int d = FPVOS_SCHED_MISSED;
    for (uint32_t n = 0u; n < 4u; n++) {
        w = fpvos_sched_wait(tx, sf, lat);
        d = fpvos_sched_decide(w);
        if (d != FPVOS_SCHED_MISSED) break;
        sc->late++;
        fpvos_sched_advance(&tx, &frac, sc->period_q8);
    }
    int fired = 0;
    if (d == FPVOS_SCHED_FIRE) {
        uint32_t seq = sc->consume_seq;
        uint32_t k = seq & 1u;
        struct fpvos_sched_slot *sl = &sc->slot[k];
        if (sl->state == FPVOS_SLOT_READY && sl->seq == seq && prog_counts_ok(cmd) &&
            req_has_margin(rw)) {
            uint32_t live = sc->flags & FPVOS_SCHED_F_LIVE;
            if (sc->flags & FPVOS_SCHED_F_WAIT) {
                fpvos_sched_split(w, &cmd->desc_words[FPVOS_SCHED_WAIT_IDX]);
            }
            sl->state = live ? FPVOS_SLOT_PLAYING : FPVOS_SLOT_FREE;
            sc->last_slot = k;
            sc->last_wait = w;
            sc->consume_seq = seq + 1u;
            sc->fires++;
            sc->last_bb28 = splice_commit(rw, cmd, cmd->spi_cnt, cmd->desc_cnt,
                                          live ? sc->txdfe[k] : (const volatile uint32_t *)0);
            if (live) {
                uint32_t w_eff = w;
                if (!(sc->flags & FPVOS_SCHED_F_WAIT)) {
                    w_eff = 0u;
                    for (uint32_t i = 0u; i < FPVOS_SCHED_WAIT_WORDS; i++)
                        w_eff += cmd->desc_words[FPVOS_SCHED_WAIT_IDX + i];
                }
                arm_tx_hold(rw, cmd, sc->last_bb28, w_eff, sc->burst_ticks);
            }
            fired = 1;
        } else {
            sc->misses++;
            if (sl->state != FPVOS_SLOT_READY) sc->miss_slot += (sl->state == FPVOS_SLOT_PLAYING) ? 0x10001u : 1u;
            else if (sl->seq != seq) sc->miss_seq++;
            else {
                uint32_t rem = fpvos_sched_sub(req_start_lin(rw), fpvos_sched_lin(REG32(BB_TIMER_0)));
                sc->miss_margin = (sc->miss_margin & 0xffff0000u) + 0x10000u + ((rem >> 4) & 0xffffu);
            }
        }
        fpvos_sched_advance(&tx, &frac, sc->period_q8);
    }
    sc->next_tx = tx;
    sc->next_frac = frac;
    dsb_sy();
    return fired;
}

__attribute__((noinline, used, minsize))
void fpvos_l1c_rfc_body(void *req) {
    struct fpvos_l1c_shm *st = L1C_SHM;
    struct fpvos_sched *sc = L1C_SCHED;
    shm_ensure_init(st);
    st->rfc_calls++;

    /* Host heartbeat watchdog: no AP-relayed heartbeat for ~200 ms -> scheduler off. */
    if (sc->enable == FPVOS_SCHED_MAGIC) {
        uint32_t hb = sc->heartbeat;
        if (hb != sc->hb_seen) {
            sc->hb_seen = hb;
            sc->hb_age = 0u;
        } else if (++sc->hb_age > FPVOS_SCHED_HB_MAX) {
            sc->enable = 0u;
            sc->wd_trips++;
        }
    }

    if (req != 0) {
        struct fpvos_rfc_cmd *cmd = L1C_RFC_CMD;
        uint32_t *rw = (uint32_t *)req;
        uint32_t desc_cnt = rw[0x710u / 4u] & 0xffffu;
        int is_idle = (desc_cnt == 5u &&
                       rw[0x410u / 4u] == 0x383c0028u &&
                       rw[0x414u / 4u] == 0x0000000au &&
                       rw[0x418u / 4u] == 0x10000000u);
        uint32_t en = cmd->txdfe_en;
        /* While a TX burst (with its leading wait) is still in flight, count down the AFE hold and
         * chain every stock request untouched. Never substitute a stub: 0x383c0028 is the strobe
         * that starts an RXDFE slot on all four lanes, and non-idle stock programs do not carry
         * exactly one of them (the 6-word RFIC1 gain program has none, the 13-word program starts
         * this slot and the next). One strobe too many or too few stops RXDFE within 1-2 subframes
         * -> assert 0x250/0x69b or a silent stall. Each request runs on its own TP (16, round
         * robin), so our in-flight program is not overwritten. */
        if (cmd->arm_magic != RFC_ARM_MAGIC && en >= 3u) {
            uint32_t r_lin = req_start_lin((const uint32_t *)req);
            uint32_t rem_burst = fpvos_sched_sub(cmd->burst_end_lin, r_lin);
            int active = (en >= 4u) || (rem_burst > 0u && rem_burst < (FPVOS_SCHED_WRAP / 2u));
            uint32_t next_en = en - 1u;
            if (active && next_en < 3u) next_en = 3u;
            cmd->txdfe_en = next_en;
            if (active && !is_idle) {
                cmd->stock_mid++;
                uint32_t spi_c = rw[0x08u / 4u] & 0xffffu;
                if (desc_cnt <= RFC_MAX_DESC_WORDS && spi_c <= RFC_MAX_SPI_WORDS) {
                    uint32_t has_fem1 = 0u;
                    for (uint32_t i = 0u; i < desc_cnt; i++)
                        if ((rw[(0x410u / 4u) + i] >> 24) == 0x29u) has_fem1 = 1u;
                    if (has_fem1) {
                        uint32_t alt = ((st->rfc_splices_ok + sc->fires) ^ 1u) & 1u;
                        dsb_sy();
                        (void)commit_shadow(rw, &rw[0x0cu / 4u], spi_c, &rw[0x410u / 4u], desc_cnt, alt | 2u);
                        return;
                    }
                }
            }
            dsb_sy();
            STOCK_L1C_RFC_COMMIT(req);
            return;
        }
        if (cmd->arm_magic != RFC_ARM_MAGIC && en == 2u) {
            afe_tx_power(0u);
            cmd->txdfe_en = 0u;
            struct fpvos_sched_slot *sl = &sc->slot[sc->last_slot & 1u];
            if (sl->state == FPVOS_SLOT_PLAYING) {
                sl->state = FPVOS_SLOT_FREE;
                sc->done++;
            }
        }
        /* Expire targeted one-shot splices cleanly if both want_sf and want_sf+1 were non-idle. */
        if (cmd->arm_magic == RFC_ARM_MAGIC && (cmd->target_sf & 0x80000000u)) {
            uint32_t bb_now = REG32(BB_TIMER_0);
            uint32_t cur_sf = (bb_now >> 20) & 0x3ffu;
            uint32_t want_sf = cmd->target_sf & 0x3ffu;
            uint32_t diff = (cur_sf - want_sf) & 0x3ffu;
            if (diff > 1u && diff < 512u) {
                cmd->exec_bb28 = bb_now;
                cmd->status = 0xe0000018u;
                cmd->arm_magic = 0u;
                st->rfc_splices_err++;
                dsb_sy();
            }
        }

        st->rfc_last_dcnt = desc_cnt;
        if (st->rfc_calls <= 4u || desc_cnt != 5u) {
            for (uint32_t i = 0u; i < 6u; i++) {
                st->rfc_sample[i] = rw[(0x410u / 4u) + i];
            }
        }

        if (is_idle) {
            st->rfc_idle_slots++;
            if (cmd->arm_magic == RFC_ARM_MAGIC) {
                uint32_t bb28 = REG32(BB_TIMER_0);
                uint32_t tgt = cmd->target_sf;
                int fire_now = 1;
                if (tgt & 0x80000000u) {
                    uint32_t cur_sf = (bb28 >> 20) & 0x3ffu;
                    uint32_t want_sf = tgt & 0x3ffu;
                    uint32_t diff = (cur_sf - want_sf) & 0x3ffu;
                    fire_now = (diff <= 1u);
                }
                if (fire_now && req_has_margin(rw)) {
                    if (!prog_counts_ok(cmd)) {
                        cmd->status = 0xe0000001u;
                        cmd->arm_magic = 0u;
                        st->rfc_splices_err++;
                        dsb_sy();
                    } else {
                        int tx = (cmd->txdfe_en == 1u);
                        const volatile uint32_t *td =
                            (const volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_SHM;
                        uint32_t exec_bb = splice_commit(rw, cmd, cmd->spi_cnt, cmd->desc_cnt,
                                                         tx ? td : (const volatile uint32_t *)0);
                        cmd->req_bb28 = req_start_bb28(rw);
                        if (tx) {
                            uint32_t n_syms = (td[1] >> 14) & 0x3ffu;
                            uint32_t b_ticks = ((n_syms + 1u) << 13) + TXDFE_TAIL_TICKS;
                            uint32_t w_lead = 0u;
                            for (uint32_t i = 0u; i < FPVOS_SCHED_WAIT_WORDS; i++) {
                                uint32_t ww = cmd->desc_words[FPVOS_SCHED_WAIT_IDX + i];
                                if ((ww >> 16) == 0u) w_lead += ww;
                            }
                            arm_tx_hold(rw, cmd, exec_bb, w_lead, b_ticks);
                        }
                        cmd->exec_bb28 = exec_bb;
                        cmd->status = 1u;
                        cmd->arm_magic = 0u;
                        st->rfc_last_bb28 = exec_bb;
                        st->rfc_splices_ok++;
                        dsb_sy();
                        return;
                    }
                }
            } else if (sc->enable == FPVOS_SCHED_MAGIC && cmd->txdfe_en == 0u) {
                if (sched_slot(rw, cmd, sc)) return;
            }
        }
    }

    STOCK_L1C_RFC_COMMIT(req);
}

__attribute__((noinline, used, minsize))
int fpvos_l1c_rxdfe_body(uint32_t path, void *cfg, void *desc) {
    struct fpvos_l1c_shm *st = L1C_SHM;
    shm_ensure_init(st);
    st->rxdfe_calls++;
    uint32_t want4 = 0u;
    if (cfg != 0 && desc != 0) {
        const uint8_t *c = (const uint8_t *)cfg;
        volatile uint32_t *d = (volatile uint32_t *)desc;
        uint16_t mode = (uint16_t)c[0] | ((uint16_t)c[1] << 8);
        st->rxdfe_cfg0 = (uint32_t)mode | ((uint32_t)c[0x0fu] << 16) | ((uint32_t)c[0x11u] << 24);
        /* Match Band 4 5.8 GHz 4-RX 15.36 MS/s raw IQ mode (desc+0x1c[31:29] = 6) */
        if (mode == 0x0404u && c[0x74u] == 0u && c[0x0fu] == 0u && c[0x11u] == 0u) {
            d[0x1cu / 4u] = (d[0x1cu / 4u] & 0x1fffffffu) | (6u << 29);
            st->rxdfe_forced++;
            /* 11.2 MS/s, twice the AR8030's. The window is in samples: 10 symbols of 1024 + 96 are 1 ms again (stock: 14 of
             * 1024 + 72 / 80). Only with the search held and the stock DSP out of the way: it waits for its own captures. */
            if (st->rx_rate2 == FIQ_MAGIC) {
                d[0]  = (96u << 17) | (6u << 13) | 96u;
                d[1]  = 0x100a0000u;
                d[32] = 0x2c1b6db6u; /* 247 MHz / 16 / 11.2 MHz, times 2^29 */
                if (st->rx_4ant == FIQ_MAGIC) want4 = 1u;
            }
        }
        st->rxdfe_desc1c = d[0x1cu / 4u];
    }
    int r = STOCK_L1C_RXDFE_COMMIT(path, cfg, desc);
    /* STOCK_L1C_RXDFE_COMMIT rewrites d[39] in the live DTCM descriptor ring from L1C_RXDFE_DUMP_CTL (16-bit
     * 0x31/0x39). Convert the just-committed slot to native 4x8-bit post-ChFIR packing (0x30 | path<<2) right
     * after commit, 1-2 ms before RXDFE hardware executes it, preserving upper tag/seq and leaving dump off
     * untouched when dump is disabled. */
    if (want4 && path < 4u) {
        uint32_t next = ((const volatile uint16_t *)(uintptr_t)L1C_RXDFE_IDX_DTCM)[path];
        volatile uint32_t *slot = (volatile uint32_t *)(uintptr_t)(L1C_RXDFE_DESC_DTCM +
                                                                   fpvos_rxdfe_last_off(path, next));
        volatile uint32_t *d = (volatile uint32_t *)desc;
        uint32_t tag = 0x30u | (path << 2);
        if ((slot[39] & 0xffu) != 0u) slot[39] = (slot[39] & ~0xffu) | tag;
        if ((d[39] & 0xffu) != 0u) d[39] = (d[39] & ~0xffu) | tag;
        dsb_sy();
    }
    return r;
}

__attribute__((noinline, used, minsize))
uint32_t fpvos_l1c_scan_lock_c(const uint8_t *r4, uint32_t busy, uint32_t sb, uint32_t sl) {
    struct fpvos_l1c_shm *st = L1C_SHM;
    shm_ensure_init(st);

    uint32_t want_nf = st->target_nf & 0xffffu;
    if (want_nf == 0u || st->c44b_calls < 50u || busy == 1u) {
        return ((sl & 0xffu) << 16) | (sb & 0xffu);
    }

    uint32_t cur_band   = (uint32_t)r4[0x0du];
    uint32_t cur_sub    = (uint32_t)r4[0x0eu];
    uint32_t rxdfe_mode = st->rxdfe_cfg0 & 0xffffu;
    uint32_t cur_nf     = REG32(L1C_DTCM_CUR_NF) & 0xffffu;

    if (rxdfe_mode == 0x0404u) {
        if (cur_nf == want_nf) {
            /* Locked on Band 4 (0x0404, 15.36 MS/s) at target_nf: hold forever with zero retunes! */
            st->scan_lock_cnt++;
            return ((cur_sub & 0xffu) << 16) | (cur_band & 0xffu);
        }
        /* Trigger one in-band retune keeping 0x0404 so scan table lands on target_nf */
        uint32_t new_sb = (cur_band == 1u) ? 2u : 1u;
        return new_sb & 0xffu;
    }

    /* Currently on 0x0504 (30.72 MS/s): jump straight into Band 4 (0x0404) */
    ((volatile uint8_t *)r4)[0x0cu] = 0u;
    ((volatile uint8_t *)r4)[0x0eu] = 0u;
    *(volatile uint16_t *)(uintptr_t)L1C_DTCM_RFIC0_CH_CACHE = 0xffffu;
    return 0x80000000u | ((cur_sub & 0xffu) << 16) | (cur_band & 0xffu);
}

__attribute__((naked, used))
void fpvos_l1c_scan_lock_entry(void) {
    __asm__ volatile(
        "push {r0, r2, r3, lr}\n\t"
        "mov  r0, r4\n\t"
        "ldr  r1, [sp, #0x74]\n\t"
        "ldrb r1, [r1]\n\t"
        "mov  r2, r9\n\t"
        "mov  r3, r10\n\t"
        "bl   fpvos_l1c_scan_lock_c\n\t"
        "and  r9, r0, #0xff\n\t"
        "ubfx r10, r0, #16, #8\n\t"
        "lsrs r1, r0, #31\n\t"
        "pop  {r0, r2, r3, lr}\n\t"
        "cbnz r1, 1f\n\t"
        "ldrb r1, [r4, #0xd]\n\t"
        "cmp  r1, r9\n\t"
        "bx   lr\n\t"
        "1:\n\t"
        "add  lr, lr, #0x18\n\t"
        "bx   lr\n\t"
    );
}

__attribute__((section(".text.entry"), naked))
void fpvos_l1c_vectors(void) {
    __asm__ volatile(
        "b.w fpvos_l1c_ipc_body\n\t"
        "b.w fpvos_l1c_rfc_body\n\t"
        "b.w fpvos_l1c_rxdfe_body\n\t"
        "b.w fpvos_l1c_scan_lock_entry\n\t"
    );
}
