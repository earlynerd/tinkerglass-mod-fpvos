/* SPDX-License-Identifier: MIT */
/*
 * s2_dwc3.h — Standalone bare-metal Synopsys DWC3 USB 3.0 SuperSpeed / High-Speed
 * vendor bulk device driver for DJI Sparrow2 AP (Cortex-M7).
 *
 * Design:
 *   - Pure polled event-ring driver (zero RTOS / NVIC IRQ complexity).
 *   - Places all DMA-accessed structures (event ring, TRBs, EP0 buffers, and
 *     20 KiB bulk-OUT / 4 KiB bulk-IN staging buffers) in globally AXI-visible
 *     non-cacheable SRAM (TG_S2DSP_DWC3_DMA_POOL_BASE = 0x61128000, free once
 *     AP chains out of LK) so DWC3 AXI DMA never touches AP-local DTCM (0x200xxxxx).
 *   - Exposes a single vendor-class USB 3.0 SuperSpeed (5 Gbps, 1024 B MPS,
 *     MaxBurst=15 -> 16 KiB bursts, with High-Speed 512 B fallback) interface
 *     with EP1 OUT (0x01, phys ep 2) and EP1 IN (0x81, phys ep 3) supporting
 *     zero-copy DMA directly from SHARERAM (e.g. 0x732c0000 ping-pong buffers)
 *     and optional automatic ZLP termination on short-slot IN transfers.
 */
#ifndef S2_DWC3_H
#define S2_DWC3_H

#include <stdint.h>
#include "s2_cm7.h"

#ifndef S2_DWC3_BASE
#ifdef TG_S2DSP_DWC3_BASE
#define S2_DWC3_BASE            ((uint32_t)TG_S2DSP_DWC3_BASE)
#else
#define S2_DWC3_BASE            0x49000000u
#endif
#endif

#ifndef S2_USB3_PHY_BASE
#ifdef TG_S2DSP_USB3_PHY_BASE
#define S2_USB3_PHY_BASE        ((uint32_t)TG_S2DSP_USB3_PHY_BASE)
#else
#define S2_USB3_PHY_BASE        0x49310000u
#endif
#endif

#define S2_USB3_PHY_TUNE30      0x0f19e9cdu
#define S2_USB3_PHY_TUNE34      0x66038e7fu

#ifndef S2_DWC3_DMA_POOL_BASE
#ifdef TG_S2DSP_DWC3_DMA_POOL_BASE
#define S2_DWC3_DMA_POOL_BASE   ((uint32_t)TG_S2DSP_DWC3_DMA_POOL_BASE)
#else
#define S2_DWC3_DMA_POOL_BASE   0x61128000u
#endif
#endif

#ifndef S2_USB_VID
#ifdef TG_S2DSP_USB_VID
#define S2_USB_VID              ((uint32_t)TG_S2DSP_USB_VID)
#else
#define S2_USB_VID              0x1209u
#endif
#endif

#ifndef S2_USB_PID
#ifdef TG_S2DSP_USB_PID
#define S2_USB_PID              ((uint32_t)TG_S2DSP_USB_PID)
#else
#define S2_USB_PID              0x5332u
#endif
#endif

/* DWC3 Global registers */
#define DWC3_GSBUSCFG0          (S2_DWC3_BASE + 0xc100u)
#define DWC3_GSBUSCFG1          (S2_DWC3_BASE + 0xc104u)
#define DWC3_GCTL               (S2_DWC3_BASE + 0xc110u)
#define DWC3_GSTS               (S2_DWC3_BASE + 0xc118u)
#define DWC3_GSNPSID            (S2_DWC3_BASE + 0xc120u)
#define DWC3_GUSB2PHYCFG0       (S2_DWC3_BASE + 0xc200u)
#define DWC3_GUSB3PIPECTL0      (S2_DWC3_BASE + 0xc2c0u)
#define DWC3_GEVNTADRLO0        (S2_DWC3_BASE + 0xc400u)
#define DWC3_GEVNTADRHI0        (S2_DWC3_BASE + 0xc404u)
#define DWC3_GEVNTSIZ0          (S2_DWC3_BASE + 0xc408u)
#define DWC3_GEVNTCOUNT0        (S2_DWC3_BASE + 0xc40cu)

/* DWC3 Device registers */
#define DWC3_DCFG               (S2_DWC3_BASE + 0xc700u)
#define DWC3_DCTL               (S2_DWC3_BASE + 0xc704u)
#define DWC3_DEVTEN             (S2_DWC3_BASE + 0xc708u)
#define DWC3_DSTS               (S2_DWC3_BASE + 0xc70cu)
#define DWC3_DALEPENA           (S2_DWC3_BASE + 0xc720u)

/* DWC3 Physical Endpoint command registers (ep = 0..31) */
#define DWC3_DEPCMDPAR2(ep)     (S2_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x00u)
#define DWC3_DEPCMDPAR1(ep)     (S2_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x04u)
#define DWC3_DEPCMDPAR0(ep)     (S2_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x08u)
#define DWC3_DEPCMD(ep)         (S2_DWC3_BASE + 0xc800u + ((uint32_t)(ep) << 4) + 0x0cu)

/* DWC3 DEPCMD command codes */
#define DWC3_DEPCMD_SETEPCONFIG     1u
#define DWC3_DEPCMD_SETTRANSFRES    2u
#define DWC3_DEPCMD_GETEPSTATE      3u
#define DWC3_DEPCMD_SETSTALL        4u
#define DWC3_DEPCMD_CLEARSTALL      5u
#define DWC3_DEPCMD_STARTTRANSFER   6u
#define DWC3_DEPCMD_UPDATETRANSFER  7u
#define DWC3_DEPCMD_ENDTRANSFER     8u
#define DWC3_DEPCMD_STARTCFG        9u

#define DWC3_DEPCMD_CMDACT          (1u << 10)
#define DWC3_DEPCMD_HIPRI_FORCERM   (1u << 11)
#define DWC3_DEPCMD_PARAM(x)        (((uint32_t)(x) & 0xffffu) << 16)
#define DWC3_DEPCMD_GET_RSC_IDX(r)  (((r) >> 16) & 0x7fu)

/* DWC3 TRB control flags */
#define DWC3_TRB_HWO                (1u << 0)
#define DWC3_TRB_LST                (1u << 1)
#define DWC3_TRB_CHN                (1u << 2)
#define DWC3_TRB_CSP                (1u << 3)
#define DWC3_TRB_TRBCTL(n)          (((uint32_t)(n) & 0x3fu) << 4)
#define DWC3_TRB_ISP_IMI            (1u << 10)
#define DWC3_TRB_IOC                (1u << 11)

#define DWC3_TRBCTL_NORMAL          1u
#define DWC3_TRBCTL_CONTROL_SETUP   2u
#define DWC3_TRBCTL_CONTROL_STATUS2 3u
#define DWC3_TRBCTL_CONTROL_STATUS3 4u
#define DWC3_TRBCTL_CONTROL_DATA    5u

/* DWC3 DSTS speeds */
#define DWC3_SPEED_HIGH             0u
#define DWC3_SPEED_FULL             1u
#define DWC3_SPEED_SUPER            4u

/* DWC3 event types */
#define DWC3_DEVT_DISCONN           0u
#define DWC3_DEVT_USBRST            1u
#define DWC3_DEVT_CONNECTDONE       2u
#define DWC3_DEVT_ULSTCNG           3u
#define DWC3_DEPEVT_XFERCOMPLETE    1u
#define DWC3_DEPEVT_XFERINPROGRESS  2u
#define DWC3_DEPEVT_XFERNOTREADY    3u

struct __attribute__((packed, aligned(16))) s2_dwc3_trb {
    volatile uint32_t bpl;
    volatile uint32_t bph;
    volatile uint32_t size;
    volatile uint32_t ctrl;
};

struct __attribute__((packed)) s2_usb_setup {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
};

/* Layout placed at S2_DWC3_DMA_POOL_BASE (26 KiB in AXI SRAM, 100% DMA-visible) */
#define S2_DWC3_EVBUF_WORDS 256u   /* 1024 B event ring */
#define S2_DWC3_BULK_RX_CAP 20480u /* 20 KiB: holds [16 B hdr | 16 KiB payload] + MPS headroom */
#define S2_DWC3_BULK_TX_CAP 4096u  /* 4 KiB: response headers & small command replies */

struct s2_dwc3_dma_area {
    volatile uint32_t      evbuf[S2_DWC3_EVBUF_WORDS]; /* +0x000: 1024 B event ring */
    struct s2_dwc3_trb     ep0_trb;                    /* +0x400: 16 B */
    struct s2_dwc3_trb     ep1_out_trb;                /* +0x410: 16 B */
    struct s2_dwc3_trb     ep1_in_trb[2];              /* +0x420: 32 B */
    struct s2_usb_setup    setup_pkt;                  /* +0x440: 8 B */
    uint8_t                pad1[56];
    uint8_t                ep0_buf[512];               /* +0x480: 512 B control data */
    uint8_t                bulk_rx_buf[S2_DWC3_BULK_RX_CAP]; /* +0x680: 20 KiB EP1 OUT buffer */
    uint8_t                bulk_tx_buf[S2_DWC3_BULK_TX_CAP]; /* +0x5680: 4 KiB EP1 IN buffer */
};

enum s2_ep0_state {
    S2_EP0_SETUP = 0,
    S2_EP0_DATA_IN,
    S2_EP0_DATA_OUT,
    S2_EP0_STATUS_2,
    S2_EP0_STATUS_3_IN,
    S2_EP0_STATUS_3_OUT
};

struct s2_dwc3_dev {
    volatile struct s2_dwc3_dma_area *dma;
    uint32_t ev_idx;
    uint32_t gsnpsid;
    uint32_t speed;           /* DWC3_SPEED_SUPER (4) or DWC3_SPEED_HIGH (0) */
    uint32_t ep0_mps;         /* 512 in SS, 64 in HS */
    uint32_t bulk_mps;        /* 1024 in SS, 512 in HS */
    uint32_t configured;      /* 1 once SET_CONFIGURATION(1) completed */
    uint32_t ep0_state;
    uint32_t ep0_rsc[2];
    uint32_t ep1_out_rsc;
    uint32_t ep1_in_rsc;
    volatile uint32_t ep1_out_busy;
    volatile uint32_t ep1_out_done;
    volatile uint32_t ep1_out_len;
    volatile uint32_t ep1_in_busy;
    volatile uint32_t ep1_in_done;
    volatile uint32_t ep1_in_need_zlp;
    volatile uint32_t ep1_in_req_len;
    volatile uint32_t ep1_in_rem;
    /* Diagnostic counters */
    uint32_t n_resets;
    uint32_t n_connects;
    uint32_t n_setups;
    uint32_t n_events;
    uint32_t last_devt;
    uint32_t last_setup_req;
};

static inline void s2_dwc3_delay_ms(uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; i++) {
        cm7_delay_cycles(400000u);
    }
}

/* Issue a DWC3 physical endpoint command and wait for CMDACT to clear. */
static inline int s2_dwc3_ep_cmd(uint32_t ep, uint32_t cmd,
                                 uint32_t p0, uint32_t p1, uint32_t p2,
                                 uint32_t *out_reg)
{
    S2_REG32(DWC3_DEPCMDPAR2(ep)) = p2;
    S2_REG32(DWC3_DEPCMDPAR1(ep)) = p1;
    S2_REG32(DWC3_DEPCMDPAR0(ep)) = p0;
    cm7_dsb();
    S2_REG32(DWC3_DEPCMD(ep)) = cmd | DWC3_DEPCMD_CMDACT;
    cm7_dsb();

    for (uint32_t i = 0u; i < 200000u; i++) {
        uint32_t v = S2_REG32(DWC3_DEPCMD(ep));
        if ((v & DWC3_DEPCMD_CMDACT) == 0u) {
            if (out_reg) *out_reg = v;
            return ((v >> 12) & 0xfu) ? -2 : 0;
        }
        cm7_nop();
    }
    return -1;
}

/* Sparrow2 USB3 PHY / glue init. */
static inline void s2_usb3_phy_init(void)
{
    S2_REG32(S2_USB3_PHY_BASE + 0x54u) = 0xffu;
    S2_REG32(S2_USB3_PHY_BASE + 0x38u) &= ~0x1800u;
    cm7_dsb();
    s2_dwc3_delay_ms(10u);
    S2_REG32(S2_USB3_PHY_BASE + 0x58u) |= 2u;
    cm7_dsb();

    S2_REG32(S2_USB3_PHY_BASE + 0x54u) = 0xffffffffu;
    S2_REG32(S2_USB3_PHY_BASE + 0x24u) |= 0x80000000u;
    S2_REG32(S2_USB3_PHY_BASE + 0x58u) |= 3u;
    S2_REG32(S2_USB3_PHY_BASE + 0x30u) = S2_USB3_PHY_TUNE30;
    S2_REG32(S2_USB3_PHY_BASE + 0x34u) = S2_USB3_PHY_TUNE34;
    cm7_dsb();
}

static inline int s2_dwc3_config_ep0(struct s2_dwc3_dev *d, uint32_t mps, int modify)
{
    uint32_t action = modify ? (2u << 30) : (0u << 30); /* 0=INIT, 2=MODIFY */
    uint32_t p0_out = action | ((mps & 0x7ffu) << 3) | (0u << 1);
    uint32_t p1_out = (0u << 25) | (1u << 10) | (1u << 8);
    if (s2_dwc3_ep_cmd(0u, DWC3_DEPCMD_SETEPCONFIG, p0_out, p1_out, 0u, 0) != 0) return -1;

    uint32_t p0_in = action | (0u << 17) | ((mps & 0x7ffu) << 3) | (0u << 1);
    uint32_t p1_in = (1u << 25) | (1u << 10) | (1u << 8);
    if (s2_dwc3_ep_cmd(1u, DWC3_DEPCMD_SETEPCONFIG, p0_in, p1_in, 0u, 0) != 0) return -2;

    if (!modify) {
        if (s2_dwc3_ep_cmd(0u, DWC3_DEPCMD_SETTRANSFRES, 1u, 0u, 0u, 0) != 0) return -3;
        if (s2_dwc3_ep_cmd(1u, DWC3_DEPCMD_SETTRANSFRES, 1u, 0u, 0u, 0) != 0) return -4;
    }
    d->ep0_mps = mps;
    return 0;
}

static inline int s2_dwc3_ep0_start_trb(struct s2_dwc3_dev *d, uint32_t phys_ep,
                                        uint32_t buf_addr, uint32_t len, uint32_t trbctl)
{
    volatile struct s2_dwc3_trb *t = &d->dma->ep0_trb;
    t->bpl  = buf_addr;
    t->bph  = 0u;
    t->size = len & 0x00ffffffu;
    t->ctrl = DWC3_TRB_HWO | DWC3_TRB_LST | DWC3_TRB_IOC | DWC3_TRB_TRBCTL(trbctl);
    cm7_dsb();

    uint32_t trb_addr = (uint32_t)(uintptr_t)t;
    uint32_t reg = 0u;
    int rc = s2_dwc3_ep_cmd(phys_ep, DWC3_DEPCMD_STARTTRANSFER, 0u, trb_addr, 0u, &reg);
    if (rc == 0) {
        d->ep0_rsc[phys_ep & 1u] = DWC3_DEPCMD_GET_RSC_IDX(reg);
    }
    return rc;
}

static inline void s2_dwc3_ep0_arm_setup(struct s2_dwc3_dev *d)
{
    d->ep0_state = S2_EP0_SETUP;
    uint32_t setup_addr = (uint32_t)(uintptr_t)&d->dma->setup_pkt;
    (void)s2_dwc3_ep0_start_trb(d, 0u, setup_addr, 8u, DWC3_TRBCTL_CONTROL_SETUP);
}

static inline void s2_dwc3_ep0_stall(struct s2_dwc3_dev *d)
{
    (void)s2_dwc3_ep_cmd(0u, DWC3_DEPCMD_SETSTALL, 0u, 0u, 0u, 0);
    s2_dwc3_ep0_arm_setup(d);
}

static inline void s2_dwc3_stop_ep_if_active(uint32_t phys_ep, uint32_t *rsc)
{
    if (*rsc != 0u) {
        uint32_t cmd = DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
                       DWC3_DEPCMD_PARAM(*rsc);
        (void)s2_dwc3_ep_cmd(phys_ep, cmd, 0u, 0u, 0u, 0);
        *rsc = 0u;
        cm7_delay_cycles(40000u); /* ~100 us per DWC3 databook */
    }
}

static inline void s2_dwc3_bulk_tx_abort(struct s2_dwc3_dev *d)
{
    s2_dwc3_stop_ep_if_active(3u, &d->ep1_in_rsc);
    d->ep1_in_busy     = 0u;
    d->ep1_in_done     = 0u;
    d->ep1_in_need_zlp = 0u;
}

static inline int s2_dwc3_enable_bulk_eps(struct s2_dwc3_dev *d)
{
    int is_ss = (d->speed == DWC3_SPEED_SUPER);
    uint32_t mps = is_ss ? 1024u : 512u;
    uint32_t burst = is_ss ? 15u : 0u; /* 16-packet SS burst = 16 KiB */
    d->bulk_mps = mps;

    /* Disable before re-initializing (required on SET_INTERFACE / SET_CONFIGURATION re-init) */
    S2_REG32(DWC3_DALEPENA) &= ~((1u << 2) | (1u << 3));
    cm7_dsb();

    if (s2_dwc3_ep_cmd(0u, DWC3_DEPCMD_STARTCFG | DWC3_DEPCMD_PARAM(2u), 0u, 0u, 0u, 0) != 0) {
        return -1;
    }

    /* EP1 OUT: phys 2, USB ep 0x01 (epnum = 2: num=1, dir=0 OUT), Bulk type = 2 */
    uint32_t p0_out = (burst << 22) | ((mps & 0x7ffu) << 3) | (2u << 1);
    uint32_t p1_out = (2u << 25) | (1u << 8); /* XferComplete only */
    if (s2_dwc3_ep_cmd(2u, DWC3_DEPCMD_SETEPCONFIG, p0_out, p1_out, 0u, 0) != 0) return -2;
    if (s2_dwc3_ep_cmd(2u, DWC3_DEPCMD_SETTRANSFRES, 1u, 0u, 0u, 0) != 0) return -3;

    /* EP1 IN: phys 3, USB ep 0x81 (epnum = 3: num=1, dir=1 IN), Bulk type = 2, TxFIFO = 1 */
    uint32_t p0_in = (burst << 22) | (1u << 17) | ((mps & 0x7ffu) << 3) | (2u << 1);
    uint32_t p1_in = (3u << 25) | (1u << 8); /* XferComplete only */
    if (s2_dwc3_ep_cmd(3u, DWC3_DEPCMD_SETEPCONFIG, p0_in, p1_in, 0u, 0) != 0) return -4;
    if (s2_dwc3_ep_cmd(3u, DWC3_DEPCMD_SETTRANSFRES, 1u, 0u, 0u, 0) != 0) return -5;

    S2_REG32(DWC3_DALEPENA) |= (1u << 2) | (1u << 3);
    cm7_dsb();

    /* Explicitly reset SS sequence numbers / HS data toggles to 0 per DWC3 Databook §8.1.5 */
    (void)s2_dwc3_ep_cmd(2u, DWC3_DEPCMD_CLEARSTALL, 0u, 0u, 0u, 0);
    (void)s2_dwc3_ep_cmd(3u, DWC3_DEPCMD_CLEARSTALL, 0u, 0u, 0u, 0);

    d->ep1_out_rsc     = 0u;
    d->ep1_in_rsc      = 0u;
    d->ep1_out_busy    = 0u;
    d->ep1_out_done    = 0u;
    d->ep1_in_busy     = 0u;
    d->ep1_in_done     = 0u;
    d->ep1_in_need_zlp = 0u;
    d->configured      = 1u;
    return 0;
}

/* Arm EP1 OUT (0x01) to receive up to `max_len` bytes directly into any DMA-visible AXI address. */
static inline int s2_dwc3_bulk_rx_start(struct s2_dwc3_dev *d, uint32_t axi_addr, uint32_t max_len)
{
    if (!d->configured || d->ep1_out_busy || max_len == 0u || max_len > 0x00040000u) return -1;
    uint32_t mps = d->bulk_mps ? d->bulk_mps : 1024u;
    max_len = (max_len + mps - 1u) & ~(mps - 1u);

    volatile struct s2_dwc3_trb *t = &d->dma->ep1_out_trb;
    t->bpl  = axi_addr;
    t->bph  = 0u;
    t->size = max_len & 0x00ffffffu;
    t->ctrl = DWC3_TRB_HWO | DWC3_TRB_LST | DWC3_TRB_IOC | DWC3_TRB_ISP_IMI |
              DWC3_TRB_TRBCTL(DWC3_TRBCTL_NORMAL);
    cm7_dsb();

    d->ep1_out_busy = 1u;
    d->ep1_out_done = 0u;
    d->ep1_out_len  = max_len;
    uint32_t reg = 0u;
    int rc = s2_dwc3_ep_cmd(2u, DWC3_DEPCMD_STARTTRANSFER, 0u, (uint32_t)(uintptr_t)t, 0u, &reg);
    if (rc != 0) {
        d->ep1_out_busy = 0u;
        return rc;
    }
    d->ep1_out_rsc = DWC3_DEPCMD_GET_RSC_IDX(reg);
    return 0;
}

/* Arm EP1 OUT (0x01) to receive up to `max_len` bytes into dma->bulk_rx_buf (<= S2_DWC3_BULK_RX_CAP). */
static inline int s2_dwc3_bulk_rx_arm(struct s2_dwc3_dev *d, uint32_t max_len)
{
    if (max_len == 0u || max_len > S2_DWC3_BULK_RX_CAP) {
        max_len = S2_DWC3_BULK_RX_CAP;
    }
    uint32_t mps = d->bulk_mps ? d->bulk_mps : 1024u;
    max_len = (max_len + mps - 1u) & ~(mps - 1u);
    if (max_len > S2_DWC3_BULK_RX_CAP) max_len = S2_DWC3_BULK_RX_CAP;
    return s2_dwc3_bulk_rx_start(d, (uint32_t)(uintptr_t)d->dma->bulk_rx_buf, max_len);
}

/* Start a zero-copy bulk IN DMA transfer on EP1 IN (0x81) from ANY AXI-visible address.
 * If `zlp != 0` and `len` is a multiple of `bulk_mps`, a trailing 0-byte ZLP TRB is automatically
 * transmitted upon completion so xHCI flushes larger host IN URBs immediately. */
static inline int s2_dwc3_bulk_tx_start_zlp(struct s2_dwc3_dev *d, uint32_t axi_addr,
                                            uint32_t len, int zlp)
{
    if (!d->configured || d->ep1_in_busy || len == 0u || len > 0x00ff0000u) return -1;

    uint32_t mps = d->bulk_mps ? d->bulk_mps : 1024u;
    volatile struct s2_dwc3_trb *t = &d->dma->ep1_in_trb[0];
    t->bpl  = axi_addr;
    t->bph  = 0u;
    t->size = len & 0x00ffffffu;
    t->ctrl = DWC3_TRB_HWO | DWC3_TRB_LST | DWC3_TRB_IOC |
              DWC3_TRB_TRBCTL(DWC3_TRBCTL_NORMAL);
    cm7_dsb();

    d->ep1_in_busy     = 1u;
    d->ep1_in_done     = 0u;
    d->ep1_in_need_zlp = (zlp && (len % mps) == 0u) ? 1u : 0u;
    d->ep1_in_req_len  = len;
    d->ep1_in_rem      = len;
    uint32_t reg = 0u;
    int rc = s2_dwc3_ep_cmd(3u, DWC3_DEPCMD_STARTTRANSFER, 0u, (uint32_t)(uintptr_t)t, 0u, &reg);
    if (rc != 0) {
        d->ep1_in_busy     = 0u;
        d->ep1_in_need_zlp = 0u;
        return rc;
    }
    d->ep1_in_rsc = DWC3_DEPCMD_GET_RSC_IDX(reg);
    return 0;
}

static inline int s2_dwc3_bulk_tx_start(struct s2_dwc3_dev *d, uint32_t axi_addr, uint32_t len)
{
    return s2_dwc3_bulk_tx_start_zlp(d, axi_addr, len, 0);
}

/* ---- USB 3.0 / 2.0 Descriptors ---- */
static inline uint32_t s2_dwc3_build_dev_desc(uint8_t *out, int is_ss)
{
    static const uint8_t tpl[18] = {
        18, 0x01,           /* bLength, DEVICE */
        0x00, 0x03,         /* bcdUSB (patched to 0x0200 in HS) */
        0xff, 0x00, 0x00,   /* Vendor-specific class */
        9,                  /* bMaxPacketSize0 (9 -> 512 B in SS; 64 in HS) */
        (uint8_t)(S2_USB_VID & 0xffu), (uint8_t)(S2_USB_VID >> 8),
        (uint8_t)(S2_USB_PID & 0xffu), (uint8_t)(S2_USB_PID >> 8),
        0x00, 0x01,         /* bcdDevice 1.00 */
        1, 2, 3,            /* iManufacturer, iProduct, iSerialNumber */
        1                   /* bNumConfigurations */
    };
    for (uint32_t i = 0u; i < 18u; i++) out[i] = tpl[i];
    if (!is_ss) {
        out[2] = 0x00u; out[3] = 0x02u;
        out[7] = 64u;
    }
    return 18u;
}

static inline uint32_t s2_dwc3_build_bos_desc(uint8_t *out)
{
    static const uint8_t bos[22] = {
        5, 0x0f, 22, 0, 2,
        7, 0x10, 0x02, 0x02, 0x00, 0x00, 0x00,
        10, 0x10, 0x03, 0x00, 0x0c, 0x00, 0x02, 0x0a, 0xff, 0x07
    };
    for (uint32_t i = 0u; i < 22u; i++) out[i] = bos[i];
    return 22u;
}

static inline uint32_t s2_dwc3_build_cfg_desc(uint8_t *out, int is_ss)
{
    static const uint8_t cfg_ss[44] = {
        9, 0x02, 44, 0, 1, 1, 0, 0x80, 0x00,
        9, 0x04, 0, 0, 2, 0xff, 0x53, 0x32, 0,
        7, 0x05, 0x01, 0x02, 0x00, 0x04, 0,
        6, 0x30, 15, 0, 0, 0,
        7, 0x05, 0x81, 0x02, 0x00, 0x04, 0,
        6, 0x30, 15, 0, 0, 0
    };
    static const uint8_t cfg_hs[32] = {
        9, 0x02, 32, 0, 1, 1, 0, 0x80, 0x00,
        9, 0x04, 0, 0, 2, 0xff, 0x53, 0x32, 0,
        7, 0x05, 0x01, 0x02, 0x00, 0x02, 0,
        7, 0x05, 0x81, 0x02, 0x00, 0x02, 0
    };
    const uint8_t *src = is_ss ? cfg_ss : cfg_hs;
    uint32_t len = is_ss ? 44u : 32u;
    for (uint32_t i = 0u; i < len; i++) out[i] = src[i];
    return len;
}

static inline uint32_t s2_dwc3_build_str_desc(uint8_t *out, uint8_t idx)
{
    if (idx == 0u) {
        out[0] = 4u; out[1] = 0x03u; out[2] = 0x09u; out[3] = 0x04u; /* en-US */
        return 4u;
    }
    const char *s = "S2FPV001";
    if (idx == 1u) s = "tinkerglass";
    else if (idx == 2u) s = "Sparrow2 fpvOS USB3";
    uint32_t n = 0u;
    while (s[n] != '\0' && n < 32u) {
        out[2u + n * 2u]      = (uint8_t)s[n];
        out[2u + n * 2u + 1u] = 0u;
        n++;
    }
    out[0] = (uint8_t)(2u + n * 2u);
    out[1] = 0x03u;
    return 2u + n * 2u;
}

static inline void s2_dwc3_handle_setup(struct s2_dwc3_dev *d)
{
    struct s2_usb_setup s = d->dma->setup_pkt;
    d->n_setups++;
    d->last_setup_req = ((uint32_t)s.bmRequestType << 24) | ((uint32_t)s.bRequest << 16) | s.wValue;

    uint8_t *buf = (uint8_t *)d->dma->ep0_buf;
    int is_ss = (d->speed == DWC3_SPEED_SUPER);

    if ((s.bmRequestType & 0x60u) == 0x00u) {
        switch (s.bRequest) {
        case 0x00u: /* GET_STATUS */
            buf[0] = 0u; buf[1] = 0u;
            d->ep0_state = S2_EP0_DATA_IN;
            (void)s2_dwc3_ep0_start_trb(d, 1u, (uint32_t)(uintptr_t)buf,
                                        (s.wLength < 2u) ? s.wLength : 2u,
                                        DWC3_TRBCTL_CONTROL_DATA);
            return;

        case 0x01u: /* CLEAR_FEATURE */
            if ((s.bmRequestType & 0x1fu) == 0x02u && s.wValue == 0u) {
                uint32_t pep = ((s.wIndex & 0x0fu) << 1) | ((s.wIndex & 0x80u) ? 1u : 0u);
                if (pep == 2u || pep == 3u) {
                    (void)s2_dwc3_ep_cmd(pep, DWC3_DEPCMD_CLEARSTALL, 0u, 0u, 0u, 0);
                }
            }
            d->ep0_state = S2_EP0_STATUS_2;
            return;

        case 0x03u: /* SET_FEATURE */
            d->ep0_state = S2_EP0_STATUS_2;
            return;

        case 0x05u: { /* SET_ADDRESS */
            uint32_t dcfg = S2_REG32(DWC3_DCFG);
            dcfg = (dcfg & ~(0x7fu << 3)) | (((uint32_t)(s.wValue & 0x7fu)) << 3);
            S2_REG32(DWC3_DCFG) = dcfg;
            cm7_dsb();
            d->ep0_state = S2_EP0_STATUS_2;
            return;
        }

        case 0x06u: { /* GET_DESCRIPTOR */
            uint8_t dtype = (uint8_t)(s.wValue >> 8);
            uint8_t didx  = (uint8_t)(s.wValue & 0xffu);
            uint32_t len = 0u;
            if (dtype == 0x01u)      len = s2_dwc3_build_dev_desc(buf, is_ss);
            else if (dtype == 0x02u) len = s2_dwc3_build_cfg_desc(buf, is_ss);
            else if (dtype == 0x03u) len = s2_dwc3_build_str_desc(buf, didx);
            else if (dtype == 0x0fu) len = s2_dwc3_build_bos_desc(buf);
            else {
                s2_dwc3_ep0_stall(d);
                return;
            }
            if (len > s.wLength) len = s.wLength;
            cm7_dsb();
            d->ep0_state = S2_EP0_DATA_IN;
            (void)s2_dwc3_ep0_start_trb(d, 1u, (uint32_t)(uintptr_t)buf, len,
                                        DWC3_TRBCTL_CONTROL_DATA);
            return;
        }

        case 0x08u: /* GET_CONFIGURATION */
            buf[0] = (uint8_t)(d->configured ? 1u : 0u);
            d->ep0_state = S2_EP0_DATA_IN;
            (void)s2_dwc3_ep0_start_trb(d, 1u, (uint32_t)(uintptr_t)buf, 1u,
                                        DWC3_TRBCTL_CONTROL_DATA);
            return;

        case 0x09u: /* SET_CONFIGURATION */
            if ((s.wValue & 0xffu) == 1u) {
                s2_dwc3_stop_ep_if_active(2u, &d->ep1_out_rsc);
                s2_dwc3_stop_ep_if_active(3u, &d->ep1_in_rsc);
                (void)s2_dwc3_enable_bulk_eps(d);
            } else if ((s.wValue & 0xffu) == 0u) {
                s2_dwc3_stop_ep_if_active(2u, &d->ep1_out_rsc);
                s2_dwc3_stop_ep_if_active(3u, &d->ep1_in_rsc);
                S2_REG32(DWC3_DALEPENA) &= ~((1u << 2) | (1u << 3));
                d->configured      = 0u;
                d->ep1_in_need_zlp = 0u;
            } else {
                s2_dwc3_ep0_stall(d);
                return;
            }
            d->ep0_state = S2_EP0_STATUS_2;
            return;

        case 0x0au: /* GET_INTERFACE */
            buf[0] = 0u;
            d->ep0_state = S2_EP0_DATA_IN;
            (void)s2_dwc3_ep0_start_trb(d, 1u, (uint32_t)(uintptr_t)buf, 1u,
                                        DWC3_TRBCTL_CONTROL_DATA);
            return;

        case 0x0bu: /* SET_INTERFACE */
            if ((s.wValue & 0xffu) != 0u || (s.wIndex & 0xffu) != 0u) {
                s2_dwc3_ep0_stall(d);
                return;
            }
            if (d->configured) {
                /* Linux usbfs close(fd) sends SET_INTERFACE(0, 0) and resets xHCI SS
                 * packet sequence numbers to 0: stop active EP1 transfers and re-init
                 * EP1 OUT/IN so DWC3 hardware SeqNum / data toggle resets to 0 too. */
                s2_dwc3_stop_ep_if_active(2u, &d->ep1_out_rsc);
                s2_dwc3_stop_ep_if_active(3u, &d->ep1_in_rsc);
                (void)s2_dwc3_enable_bulk_eps(d);
            }
            d->ep0_state = S2_EP0_STATUS_2;
            return;

        case 0x30u: { /* SET_SEL (USB 3.0 mandatory 6-byte OUT data stage) */
            uint32_t rxlen = d->ep0_mps ? d->ep0_mps : 512u;
            d->ep0_state = S2_EP0_DATA_OUT;
            (void)s2_dwc3_ep0_start_trb(d, 0u, (uint32_t)(uintptr_t)buf, rxlen,
                                        DWC3_TRBCTL_CONTROL_DATA);
            return;
        }

        case 0x31u: /* SET_ISOCH_DELAY (USB 3.0) */
            d->ep0_state = S2_EP0_STATUS_2;
            return;

        default:
            break;
        }
    }

    s2_dwc3_ep0_stall(d);
}

static inline void s2_dwc3_handle_ep0_event(struct s2_dwc3_dev *d, uint32_t ep, uint32_t etype)
{
    if (etype == DWC3_DEPEVT_XFERCOMPLETE) {
        d->ep0_rsc[ep & 1u] = 0u;
        if (d->ep0_state == S2_EP0_SETUP && ep == 0u) {
            s2_dwc3_handle_setup(d);
        } else if (d->ep0_state == S2_EP0_DATA_IN && ep == 1u) {
            d->ep0_state = S2_EP0_STATUS_3_OUT;
        } else if (d->ep0_state == S2_EP0_DATA_OUT && ep == 0u) {
            d->ep0_state = S2_EP0_STATUS_3_IN;
        } else {
            s2_dwc3_ep0_arm_setup(d);
        }
    } else if (etype == DWC3_DEPEVT_XFERNOTREADY) {
        uint32_t addr = (uint32_t)(uintptr_t)d->dma->ep0_buf;
        if (d->ep0_state == S2_EP0_STATUS_2 && ep == 1u) {
            (void)s2_dwc3_ep0_start_trb(d, 1u, addr, 0u, DWC3_TRBCTL_CONTROL_STATUS2);
        } else if (d->ep0_state == S2_EP0_STATUS_3_IN && ep == 1u) {
            (void)s2_dwc3_ep0_start_trb(d, 1u, addr, 0u, DWC3_TRBCTL_CONTROL_STATUS3);
        } else if (d->ep0_state == S2_EP0_STATUS_3_OUT && ep == 0u) {
            (void)s2_dwc3_ep0_start_trb(d, 0u, addr, 0u, DWC3_TRBCTL_CONTROL_STATUS3);
        }
    }
}

static inline void s2_dwc3_handle_device_event(struct s2_dwc3_dev *d, uint32_t evt)
{
    uint32_t dtype = (evt >> 8) & 0x0fu;
    d->last_devt = evt;

    if (dtype == DWC3_DEVT_USBRST) {
        d->n_resets++;
        d->configured = 0u;
        s2_dwc3_stop_ep_if_active(2u, &d->ep1_out_rsc);
        s2_dwc3_stop_ep_if_active(3u, &d->ep1_in_rsc);
        d->ep1_out_busy    = 0u;
        d->ep1_out_done    = 0u;
        d->ep1_in_busy     = 0u;
        d->ep1_in_done     = 0u;
        d->ep1_in_need_zlp = 0u;
        S2_REG32(DWC3_DALEPENA) &= ~((1u << 2) | (1u << 3));
        S2_REG32(DWC3_DCFG) &= ~(0x7fu << 3);
        S2_REG32(DWC3_DCTL) &= ~((1u << 12) | (1u << 10));
        cm7_dsb();
        if (d->ep0_state != S2_EP0_SETUP) {
            s2_dwc3_stop_ep_if_active(0u, &d->ep0_rsc[0]);
            s2_dwc3_stop_ep_if_active(1u, &d->ep0_rsc[1]);
            s2_dwc3_ep0_arm_setup(d);
        }
    } else if (dtype == DWC3_DEVT_CONNECTDONE) {
        d->n_connects++;
        uint32_t dsts = S2_REG32(DWC3_DSTS);
        uint32_t spd = dsts & 0x07u;
        d->speed = spd;
        uint32_t mps = (spd == DWC3_SPEED_SUPER) ? 512u : 64u;
        (void)s2_dwc3_config_ep0(d, mps, 1);
    } else if (dtype == DWC3_DEVT_DISCONN) {
        d->configured = 0u;
        s2_dwc3_stop_ep_if_active(2u, &d->ep1_out_rsc);
        s2_dwc3_stop_ep_if_active(3u, &d->ep1_in_rsc);
        d->ep1_out_busy    = 0u;
        d->ep1_out_done    = 0u;
        d->ep1_in_busy     = 0u;
        d->ep1_in_done     = 0u;
        d->ep1_in_need_zlp = 0u;
    }
}

/* Poll and process all pending DWC3 hardware events. Call continuously from main/wait loops. */
static inline uint32_t s2_dwc3_poll(struct s2_dwc3_dev *d)
{
    uint32_t processed = 0u;
    for (uint32_t iter = 0u; iter < 64u; iter++) {
        uint32_t cnt = S2_REG32(DWC3_GEVNTCOUNT0) & 0xfffcu;
        if (cnt == 0u) break;

        cm7_dsb();
        uint32_t evt = d->dma->evbuf[d->ev_idx];
        d->ev_idx = (d->ev_idx + 1u) & (S2_DWC3_EVBUF_WORDS - 1u);
        S2_REG32(DWC3_GEVNTCOUNT0) = 4u;
        cm7_dsb();

        d->n_events++;
        processed++;

        if (evt & 1u) {
            s2_dwc3_handle_device_event(d, evt);
        } else {
            uint32_t ep    = (evt >> 1) & 0x1fu;
            uint32_t etype = (evt >> 6) & 0x0fu;
            if (ep == 0u || ep == 1u) {
                s2_dwc3_handle_ep0_event(d, ep, etype);
            } else if (ep == 2u && etype == DWC3_DEPEVT_XFERCOMPLETE) {
                if (!d->ep1_out_busy) continue;
                uint32_t rem = d->dma->ep1_out_trb.size & 0x00ffffffu;
                d->ep1_out_len  = (d->ep1_out_len >= rem) ? (d->ep1_out_len - rem) : 0u;
                d->ep1_out_rsc  = 0u;
                d->ep1_out_busy = 0u;
                d->ep1_out_done = 1u;
            } else if (ep == 3u && etype == DWC3_DEPEVT_XFERCOMPLETE) {
                if (!d->ep1_in_busy) continue;
                d->ep1_in_rem = d->dma->ep1_in_trb[0].size & 0x00ffffffu;
                d->ep1_in_rsc = 0u;
                if (d->ep1_in_need_zlp) {
                    d->ep1_in_need_zlp = 0u;
                    volatile struct s2_dwc3_trb *t = &d->dma->ep1_in_trb[0];
                    t->bpl  = (uint32_t)(uintptr_t)d->dma->bulk_tx_buf;
                    t->bph  = 0u;
                    t->size = 0u;
                    t->ctrl = DWC3_TRB_HWO | DWC3_TRB_LST | DWC3_TRB_IOC |
                              DWC3_TRB_TRBCTL(DWC3_TRBCTL_NORMAL);
                    cm7_dsb();
                    uint32_t reg = 0u;
                    if (s2_dwc3_ep_cmd(3u, DWC3_DEPCMD_STARTTRANSFER, 0u,
                                       (uint32_t)(uintptr_t)t, 0u, &reg) == 0) {
                        d->ep1_in_rsc = DWC3_DEPCMD_GET_RSC_IDX(reg);
                    } else {
                        d->ep1_in_busy = 0u;
                        d->ep1_in_done = 1u;
                    }
                } else {
                    d->ep1_in_busy = 0u;
                    d->ep1_in_done = 1u;
                }
            }
        }
    }
    return processed;
}

/* Full standalone DWC3 USB 3.0 SuperSpeed bring-up (takes over cleanly from LK). */
static inline int s2_dwc3_init(struct s2_dwc3_dev *d, uint32_t dma_pool_addr)
{
    uint8_t *zp = (uint8_t *)d;
    for (uint32_t i = 0u; i < sizeof(*d); i++) zp[i] = 0u;

    d->dma = (volatile struct s2_dwc3_dma_area *)(uintptr_t)dma_pool_addr;
    volatile uint32_t *dp = (volatile uint32_t *)(uintptr_t)dma_pool_addr;
    for (uint32_t i = 0u; i < sizeof(struct s2_dwc3_dma_area) / 4u; i++) dp[i] = 0u;
    cm7_dsb();

    /* 1. Cleanly disconnect any prior LK Fastboot USB session */
    S2_REG32(DWC3_DCTL) &= ~(1u << 31); /* clear RUN_STOP */
    cm7_dsb();
    for (uint32_t w = 0u; w < 200u; w++) {
        if (S2_REG32(DWC3_DSTS) & (1u << 22)) break; /* DEVCTRLHLT */
        s2_dwc3_delay_ms(1u);
    }
    s2_dwc3_delay_ms(40u); /* ensure E3T xHCI observes clean disconnect */

    /* 2. Sparrow2 USB3 PHY / glue init */
    s2_usb3_phy_init();

    /* 3. Verify Synopsys DWC3 core ID (0x5533xxxx / 0x3331xxxx) */
    uint32_t id = S2_REG32(DWC3_GSNPSID);
    d->gsnpsid = id;
    if ((id >> 16) != 0x5533u && (id >> 16) != 0x3331u) {
        return -10;
    }

    /* 4. Device soft reset (DCTL.CSFTRST = bit 30) */
    S2_REG32(DWC3_DCTL) = (1u << 30);
    cm7_dsb();
    uint32_t rwait = 0u;
    for (; rwait < 500u; rwait++) {
        if ((S2_REG32(DWC3_DCTL) & (1u << 30)) == 0u) break;
        s2_dwc3_delay_ms(1u);
    }
    if (rwait >= 500u) return -11;
    s2_dwc3_delay_ms(10u);

    /* 5. Configure GCTL: Device mode (PRTCAPDIR = 2 << 12), disable clock gating */
    uint32_t gctl = S2_REG32(DWC3_GCTL);
    gctl &= ~(3u << 12);
    gctl |=  (2u << 12);
    gctl &= ~((1u << 5) | (1u << 4) | (1u << 1));
    gctl |=  (1u << 0);  /* DSBLCLKGTNG = 1 */
    S2_REG32(DWC3_GCTL) = gctl;

    /* Enable AXI INCR4/8/16 bursts for >100 MB/s zero-copy DMA */
    S2_REG32(DWC3_GSBUSCFG0) |= 0x0eu;

    /* Keep USB2/USB3 PHYs awake (clear SUSPHY bits) */
    S2_REG32(DWC3_GUSB2PHYCFG0)  &= ~(1u << 6);
    S2_REG32(DWC3_GUSB3PIPECTL0) &= ~(1u << 17);
    cm7_dsb();

    /* 6. Set up 1024 B event ring 0 in AXI SRAM (polled: keep INTMASK bit 31 = 1) */
    uint32_t ev_addr = (uint32_t)(uintptr_t)d->dma->evbuf;
    S2_REG32(DWC3_GEVNTADRLO0) = ev_addr;
    S2_REG32(DWC3_GEVNTADRHI0) = 0u;
    S2_REG32(DWC3_GEVNTSIZ0)   = (1u << 31) | (S2_DWC3_EVBUF_WORDS * 4u);
    S2_REG32(DWC3_GEVNTCOUNT0) = 0u;
    d->ev_idx = 0u;

    /* 7. Configure DCFG: SuperSpeed (DEVSPD = 4), NUMP = 15 (16-pkt burst) */
    uint32_t dcfg = S2_REG32(DWC3_DCFG);
    dcfg &= ~(0x07u | (0x7fu << 3) | (0x1fu << 17));
    dcfg |= (DWC3_SPEED_SUPER & 0x07u) | (15u << 17);
    S2_REG32(DWC3_DCFG) = dcfg;
    cm7_dsb();

    /* 8. Initialize EP0 OUT (phys 0) and EP0 IN (phys 1) with initial 512 B MPS */
    if (s2_dwc3_ep_cmd(0u, DWC3_DEPCMD_STARTCFG | DWC3_DEPCMD_PARAM(0u), 0u, 0u, 0u, 0) != 0) {
        return -12;
    }
    if (s2_dwc3_config_ep0(d, 512u, 0) != 0) {
        return -13;
    }
    S2_REG32(DWC3_DALEPENA) = (1u << 0) | (1u << 1);

    /* 9. Enable Device events (DISCONN=0, USBRST=1, CONNECTDONE=2, ULSTCNG=3) */
    S2_REG32(DWC3_DEVTEN) = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3);

    /* 10. Arm initial EP0 SETUP TRB and assert RUN_STOP */
    s2_dwc3_ep0_arm_setup(d);
    cm7_dsb();
    S2_REG32(DWC3_DCTL) |= (1u << 31);
    cm7_dsb();
    return 0;
}

#endif /* S2_DWC3_H */
