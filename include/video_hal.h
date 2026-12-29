/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The codec library's structures: shared by the program with the screen and the one with the decoder. */
#ifndef FPVOS_VIDEO_HAL_H
#define FPVOS_VIDEO_HAL_H

#include <stdint.h>

/* VC8000D / DUSS HAL descriptor layout (zv902 fw 01.00.1600) */
#define STRM_DESC_SZ  0x1c8u
#define STRM_MEM      0x20u
#define STRM_W        0x30u
#define STRM_H        0x34u
#define STRM_LEN      0x40u
#define STRM_PTS      0x1c0u

#define FRM_DESC_SZ   0x330u
#define FRM_MEM       0x20u
#define FRM_FMT       0x28u
#define FRM_PTS       0x30u
#define FRM_W         0x38u
#define FRM_H         0x3cu
#define FRM_STRIDE    0x40u
#define FRM_LUMA_H    0x4cu
#define FRM_VALID_A   0x50u
#define FRM_UV_STRIDE 0x5cu
#define FRM_UV_OFF    0x60u
#define FRM_UV_H      0x68u
#define FRM_VALID_B   0x6cu
#define FRM_PLANES    0xb0u
#define PIXFMT_NV12   2u

/* What describes the picture: no pointers in there, so it can go to another program */
#define FRM_SAID      FRM_FMT
#define FRM_SAID_SZ   0x90u

#define U32(p, o) (*(uint32_t *)((uint8_t *)(p) + (o)))
#define U64(p, o) (*(uint64_t *)((uint8_t *)(p) + (o)))
#define PTR(p, o) (*(void **)((uint8_t *)(p) + (o)))

typedef struct { const char *name; void *attach, *detach, *rsv; } hal_dev_t;

typedef struct __attribute__((packed)) {
    uint32_t codec, one;
    void *strm_empty_cb, *frame_start_cb, *frame_full_cb, *error_cb;
    void *user[4];
    uint8_t pad[0x50 - 72];
} vdec_open_cfg_t;

typedef struct { void **frames, **strms; uint32_t nframes, nstrm; } vdec_pool_t;

typedef struct __attribute__((packed)) {
    uint64_t z0, z1;
    vdec_pool_t *pool;
    uint32_t scale_w, scale_h;
    uint32_t stride_align;
    uint32_t flag24;
    uint8_t  no_reorder;
    uint8_t  pad29[3];
    uint32_t val2c;
} vdec_start_cfg_t;

/* A description of w x h NV12 in the descriptor `f`; its memory is not touched */
static inline void hal_frame_describe(void *f, int w, int h, int stride) {
    U32(f, FRM_FMT) = PIXFMT_NV12;
    U32(f, FRM_W) = (uint32_t)w;
    U32(f, FRM_H) = (uint32_t)h;
    U32(f, FRM_STRIDE) = (uint32_t)stride;
    U32(f, FRM_LUMA_H) = (uint32_t)h;
    U32(f, FRM_UV_STRIDE) = (uint32_t)stride;
    U32(f, FRM_UV_OFF) = (uint32_t)(h * stride);
    U32(f, FRM_UV_H) = (uint32_t)(h / 2);
    U32(f, FRM_PLANES) = 2u;
}

#endif
