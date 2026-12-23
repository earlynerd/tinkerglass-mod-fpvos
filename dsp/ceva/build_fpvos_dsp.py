#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
build_fpvos_dsp.py: our own image for the Sparrow2 radio DSP (assets/fpvos_dsp_boot.bin, assets/fpvos_dsp.bin).

It replaces the stock DSP firmware while the stock L1C runs on (dsp/m7/ap_bridge.c, dsp_swap). The AP's Cortex-M7 gives it
jobs through a mailbox in DMEM; `op` goes back to 0 when a job is done.

    build_fpvos_dsp.py            simulate every job with the timing checks on, then write the two files
    build_fpvos_dsp.py --check    the same, but only compare with the files in assets/
"""
from __future__ import annotations

import argparse
import cmath
import dataclasses
import json
import math
from pathlib import Path
import random
import struct
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.dont_write_bytecode = True
sys.path[:0] = [str(HERE), str(HERE / "sdk")]

import ceva_asm as ca  # noqa: E402
import ceva_sim  # noqa: E402
import dsp_container  # noqa: E402
import dsp_kernels as kern  # noqa: E402
import ldpc_kernel as ldpc  # noqa: E402
import words_kernel  # noqa: E402
from words_kernel import fill, fill_const, if_negative, if_zero, jump, load, pointer, repeat, store  # noqa: E402

K = {k: int(str(v), 0) for k, v in json.loads((ROOT / "contract.json").read_text())["s2dsp"].items()
     if k in ("dsp_image_boot_base", "dsp_image_base", "dsp_maps_base", "dsp_magic")}
BOOT_BASE, STAGE_BASE, MAGIC = K["dsp_image_boot_base"], K["dsp_image_base"], K["dsp_magic"]

PMEM_BASE, ENTRY = 0x2C0, 0x2D0
# Mailbox in DMEM
MB_MAGIC, MB_OP, MB_A0, MB_JOBS, MB_DC = 0x100, 0x104, 0x108, 0x11C, 0x120  # a0..a4 follow each other
MB_SOFT, MB_K = 0x124, 0x128    # op_bins: 64 to go on to the data bits, else 0; the first window's symbol in the burst
# Making a reply's symbol (include/fpvos_reply_layout.h): a0 = its part of the message, a1 = where it goes, a2 = the carrier's turns
OP_REPLY = 6
REPLY_IN, REPLY_SYM, REPLY_TURNS, REPLY_MSG = 0x20000, 0x20800, 0x21200, 0x21C00     # in RAW
REPLY_CP, REPLY_TONES, REPLY_WORDS = 32, 216, 12
MB_COMB = 0x138                 # not 0: take what op 5 gathered. The same in C, bit for bit: include/fpvos_combine.h
MB_MEAN_OF, MB_MEAN_BY = 0x13C, 0x140    # a bit for each tenth of the block the mean is made of, and 2^26 / their samples
MEAN_BY = (1 << 26) // 560
COV, WEIGHTS = 0x3C0, 0x5C0     # 2-ant: 4x9 words, 4-ant: 4x29 words; WEIGHTS: 4x5 words (less, w0..w3)
PARTS, COV_BYTES, COV4_BYTES, WEIGHTS_BYTES = 4, 36, 116, 20
UP, NUM_AT = 0x12C, 0x134        # the burst's shift; where the next symbol's pilots' sum goes
FFT_IN, FFT_OUT, FFT_LEFT, FFT_ARG = 0x180, 0x184, 0x188, 0x18C     # op_bins's own cells: the next window, its place, how many more
OP_RING_BLOCK, OP_RESAMPLE, OP_BINS = 1, 2, 3
OPS = {OP_RING_BLOCK: "op_ring_block", OP_RESAMPLE: "op_resample", OP_BINS: "op_bins"}
OP_GATHER = 5                   # two antennas' 16-bit samples and COV; then WEIGHTS, and ops 2..4 with MB_COMB=1
OP_GATHER4 = 7                  # four antennas' 4x8-bit packed samples and 4x4 COV; then WEIGHTS, and ops 2..4 with MB_COMB=2
OP_SEEK = 4                     # op_bins without symbols (a3 = 0), and then the numbers for finding the air unit to a1

# One block of the IQ dump ring: 11,200 samples at 11.2 MS/s, each followed by a zero word of the antenna that is off
RING_BLOCK = 89600
RAW, IQ = 0x20000, 0x44100      # DMEM: as fetched; one antenna's samples, the last 64 of the block before ahead of them
N0 = 32768 - 64                 # the first USB buffer has a 64-byte header
N1 = RING_BLOCK // 2 - N0

# Resampling to 5.6 MS/s; service/ar8030_dsp_rx.c, ar8030_slot_ddc_run() is the same in C, bit for bit.
# 70 samples give 35, and 16 such pieces are worked on at once: lane n of every vector belongs to piece n.
PHASES, TAPS, LANES, STEP, HIST = 35, 36, 16, 70, 64
PIECE = LANES * STEP
OUT = 0x10000                   # 350 vectors
X8 = 0x50000                    # samples times 8, history ahead of them
ROWS = 0x60000                  # row t: sample t - 48 of each lane's piece
COEF = 0x62800                  # a vector per tap, each coefficient 16 times
OUT_BYTES = PIECE * 10 // STEP * PHASES * 4

# The symbols' transforms: 512 bins each, 1/32 of the plain sum, of samples turned by TURN (its conjugate is stored; the
# host writes it). TURN has one entry a sample, from the first window's place in the resampler's cycle of 35 on.
SYMBOL, BINS_MAX = 544, 11
TAB = 0x1E000                   # the host's table (include/fpvos_bins_sched.h, FPVOS_TAB_*)
TAB_WORDS, MARKS = 1568, 12
TURN = TAB                      # 35 + 512 + 15 words
TAB_LEAD, TAB_MAPS, TAB_MARKS, TAB_SYM0 = (TAB + 4 * i for i in (576, 688, 689, 704))
TIME = 0x2000                   # samples in time order, TIME_HIST of the block before ahead of them
TIME_HIST = 576
BINS = 0x9000
TURNED = 0x1D000                # one window
SUMS = 0x1D800                  # (soft values: the window's first vector goes here, behind its last)

# Soft values; service/ar8030_dsp_rx.c, ar8030_slot_soft() is the same in C, bit for bit. Kept from block to block: the three
# header symbols and the channel they give. A row is the 432 used tones.
ROW, ROW_VECS = 1728, 27
CHAN = 0x1000
PILOTS = 0x1700                 # 24 symbols x 24: the tone's place in a row in bytes << 16 | its sign
HEAD, HEAD_STEP = 0xE800, 0x700
# In RAW, which is free once the samples are out of it
TONES = 0x20000                 # the symbol at work, and 8 words more
SUM = 0x20840                   # with room for 5 words on both sides
CHAN0 = 0x21000
SIGNED = 0x21700                # symbol 0 times its signs
NUM = 0x22000                   # as it goes out: FPVOS_NUM_*
NUM_BYTES, NUM_UP, NUM_SLOPE, NUM_POWER, NUM_ALONG, NUM_ALL, NUM_SIGNS, NUM_END = 256, 33, 34, 36, 37, 38, 39, 63
SAID = NUM + NUM_BYTES          # the header symbols by the channel
SMOOTH = (10922, 10191, 8192, 5461, 2731, 732)
# The SDK's 512 halves only from its third stage on, and noise at full scale wraps there. One halving moved from the
# second pass (its last radix-4 stage is the /2 one, under the /4 label the SDK calls) to the first.
FFT512 = dataclasses.replace(next(sp for sp in kern.FFT_SPECS if sp.n == 512), s1=(False, True, True, False, True))
FFT_TABLES = kern.build_fft_tables(base_dmem=0x15780, specs=(FFT512,))

# Error correction, of half a burst as soon as it is there (words_kernel.py): its rows are kept from block to block
KEEP, INFO, HALF_ROWS, RATE_AT = 0x16B00, 0x200, 0x264, 0x268    # ..., how many of them there are, the burst's rate
SIGNS, TRY, ALONG1, ALL1 = 0x26C, 0x270, 0x274, 0x278   # which symbol 0 it was last; while looking for it
WORDS = words_kernel.Where(keep=KEEP, info=INFO, chan=CHAN, consts=0x8100, decode=0x1BC00, cells=0x280, big=0x29000, more=IQ + RING_BLOCK // 2)
WORDS_AT, WORDS_BYTES = NUM_BYTES, words_kernel.RESULT_BYTES      # where the result goes in the payload: FPVOS_WORDS_*
# Finding the air unit; service/ar8030_dsp_rx.c, ar8030_slot_seek() is the same in C, bit for bit. Also in RAW
SEEK_X, SEEK_FOLD, SEEK_POWER, SEEK_NUM = 0x20000, 0x28000, 0x29000, 0x2A000
SEEK_N, SEEK_PIECES, SEEK_SYMS, SEEK_BOX = TIME_HIST + 5600, 25, 10, 32
SEEK_UP, SEEK_AT, SEEK_RE, SEEK_IM, SEEK_BEST, SEEK_ALL, SEEK_POWERS, SEEK_WORDS = 0, 1, 2, 3, 4, 5, 8, 64      # FPVOS_SEEK_*
COEF_ONCE = 0x29000             # the filter as it is loaded: each coefficient once
assert SAID + 3 * ROW <= WORDS.planes and WORDS.big_end <= IQ + RING_BLOCK // 2 - HIST * 4 and WORDS.more_end <= COEF

DMEM_USE = [(0x100, 0x190), (INFO, ALL1 + 4), (WORDS.half, WORDS.cells_end), (COV, WEIGHTS), (WEIGHTS, WEIGHTS + PARTS * WEIGHTS_BYTES), (CHAN, CHAN + ROW + 4), (PILOTS, PILOTS + 576 * 4), (TIME, TIME + (TIME_HIST + 5600 + 13) * 4),
            (WORDS.signs, WORDS.signs + len(WORDS.blob)),
            (BINS, BINS + BINS_MAX * 2048), (HEAD, HEAD + 3 * HEAD_STEP), (OUT, OUT + OUT_BYTES),
            (FFT_TABLES.base_dmem, FFT_TABLES.base_dmem + len(FFT_TABLES.blob)), (KEEP, KEEP + 12 * ROW),
            (WORDS.decode, WORDS.decode + len(WORDS.code_blob)),
            (kern.CLEAN_FFT_SCRATCH_A, kern.CLEAN_FFT_SCRATCH_A + 2048), (TURNED, TURNED + 2048), (SUMS, SUMS + 256), (TAB, TAB + TAB_WORDS * 4), (RAW, RAW + RING_BLOCK + 128), (IQ - HIST * 4, IQ + RING_BLOCK // 2),
            (X8 - HIST * 4, X8 + RING_BLOCK // 2 + 64), (ROWS, ROWS + 144 * 64), (COEF, COEF + PHASES * TAPS * 64),
            (0x7D000, 0x7F000)]     # the last: the transpose's scratch and the stack
assert all(a[1] <= b[0] for a, b in zip(DMEM_USE, DMEM_USE[1:]))


def bessel_i0(x: float) -> float:
    s = t = 1.0
    for k in range(1, 40):
        v = x / (2.0 * k)
        t *= v * v
        s += t
    return s


LEFT = [p * 96 // 35 % 32 for p in range(PHASES)]     # 32nds of a turn: what is left for TURN to do (fpvos_tab_word())


def filter_taps() -> tuple[list[int], list[list[tuple[int, int]]]]:
    """Per output phase: the oldest sample's place in the piece; its 36 coefficients, oldest first, conjugated."""
    i0b = bessel_i0(4.5)
    first, coef = [], []
    for p in range(PHASES):
        at = 2 * p - (TAPS - 1)
        v = []
        for k in range(TAPS):
            m = k - (TAPS - 1) / 2
            x, u = math.pi * m / 2.0, 2.0 * m / TAPS
            v.append(math.sin(x) / x * bessel_i0(4.5 * math.sqrt(1.0 - u * u)) / i0b)
        g = [32767.0 * x / sum(v) for x in v]
        w = [2.0 * math.pi * (3.0 * (at + k) / 70.0 - LEFT[p] / 32.0) for k in range(TAPS)]
        coef.append([(math.floor(g[k] * math.cos(w[k]) + 0.5), math.floor(-g[k] * math.sin(w[k]) + 0.5)) for k in range(TAPS)])
        first.append(at)
    return first, coef


FIRST, TAPS_Q15 = filter_taps()


def pilots() -> list[list[tuple[int, int]]]:
    """ar8030_gen_pilots_5m(): each data symbol's (tone, sign)."""
    seq = [0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0]
    for n in range(11, 2047):
        seq.append(seq[n - 2] ^ seq[n - 3] ^ seq[n - 10] ^ seq[n - 11])
    out = []
    for sym in range(24):
        j = sym + 2
        p = j // 2
        if j % 2 == 0:
            phi, parity = 1903 + 1364 * p // 3, int(p % 3 != 2)
        else:
            phi, parity = 1903 + 1364 * (p - 1) // 3 - (p % 3 == 1), int(p % 3 == 2)
        near = [t for t in range(-216, 217) if t and t % 9 == (8 + 3 * p) % 9]
        out.append([(t + 216 if t < 0 else t + 215, 1 if seq[(phi + 144 + m) % 2047] else -1)
                    for m, t in enumerate(near) if t % 2 == parity][:24])
        assert len(out[-1]) == 24
    return out


PILOT_TONES = pilots()


def pilot_blob() -> bytes:
    return b"".join(struct.pack("<hH", sg, t * 4) for row in PILOT_TONES for t, sg in row)


def coef_blob() -> bytes:
    return b"".join(struct.pack("<2h", *c) for row in TAPS_Q15 for c in row)


def emit_sub_times8(a: ca.CevaAsm, label: str, src: int, dst: int, nbytes: int) -> None:
    assert nbytes % 128 == 0
    a.label(label)
    a.mov32_r(src, 0)
    a.mov32_r(dst, 1)
    a.mov32_r(64, "s0")
    a.vmovi(3, 0)
    a.mov32_d(nbytes // 128 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    a.vlddw(0, "vi0", mode="s0", unit=1)
    a.pkt(ca.enc_vb_vshiftw("vi0", 0, "vi0", logical=True), ca.enc_vlddw(0, "vi1", mode="s0", unit=1))
    a.pkt(ca.enc_vstdw("vi0", 1, mode="s0"), ca.enc_vb_vshiftw("vi1", 0, "vi1", logical=True))
    a.label(f"{label}_end")
    a.vstdw("vi1", 1, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_fir(a: ca.CevaAsm, label: str) -> None:
    """One piece: 35 vectors from ROWS to (r2)+. Two packets a tap: multiply and load the next sample row, add and load
    the next coefficient. The sums alternate between two registers, and those between odd and even outputs."""
    a.label(label)
    step = [b - c for b, c in zip(FIRST[1:], FIRST)] + [0]
    assert set(step[:-1]) == {2}
    back = {n: (n - (TAPS - 1)) * 64 & 0xFFFFFFFF for n in (2,)}
    a.mov32_r(ROWS + (FIRST[0] + 48) * 64, 0)
    a.mov32_r(COEF, 1)
    a.mov32_r(64, "s0")
    a.mov32_r(back[2], "s1")
    a.nop(3)
    n_all = PHASES * TAPS
    row = lambda i: ca.enc_vlddw(0, f"vi{8 + i % 2}", unit=0,
                                 mode="s0" if i % TAPS != TAPS - 1 else {2: "s1", 0: "s0"}[step[i // TAPS]])
    acc = lambda i: f"vi{2 * (i // TAPS % 2) + i % 2}"
    prod = lambda i: acc(i) if i % TAPS < 2 else f"vi{4 + i % 3}"
    for i in range(n_all + 4):
        ops = []
        if 1 <= i <= n_all:
            ops.append(ca.enc_va_vmpyxp_conj(f"vi{8 + (i - 1) % 2}", "vi10", prod(i - 1)))
        if i < n_all:
            ops.append(row(i))
        done = i - 4                            # the last tap summed so far
        if i >= 5 and done % TAPS == 0:         # the output before is complete
            o = acc(done - 1)
            a.vadd16(acc(done - 2), o, "vi11")
            a.vstdw("vi11", 2, mode="s0")
        if ops:
            a.pkt(*ops)
        else:
            a.nop(1)
        ops = []
        j = i - 3                               # product j is ready
        if 0 <= j < n_all and j % TAPS >= 2:
            ops.append(ca.enc_vb_alu("vadd16", acc(j), prod(j), acc(j)))
        if i < n_all:
            ops.append(ca.enc_vlddw(1, "vi10", mode="s0", unit=0))
        if ops:
            a.pkt(*ops)
        else:
            a.nop(1)
    a.nop(2)
    a.vadd16(acc(n_all - 2), acc(n_all - 1), "vi11")
    a.vstdw("vi11", 2, mode="s0")
    a.ret()
    a.nop(2)


def emit_sub_pick_even(a: ca.CevaAsm, label: str, src: int, dst: int, nbytes: int) -> None:
    """dst[k] = src[2k] (32-bit words), nbytes of input, a multiple of 512.

    Per pass 512 bytes in, 256 out. Each vector unit works on its own 64 bytes of every 128: two 4x8 transposes keep the
    even columns, the third puts them back into rows."""
    assert nbytes % 512 == 0

    def ld(v: str, step: str) -> None:
        a.pkt(ca.enc_vlddw(0, v, mode=step, unit=0, vu=0), ca.enc_vlddw(1, v, mode=step, unit=1, vu=1))

    a.label(label)
    a.mov32_r(src, 0)
    a.mov32_r(src + 64, 1)
    a.mov32_r(dst, 2)
    a.mov32_r(64, "s0")
    a.mov32_r(128, "s1")
    a.mov32_r(0xFFFFFFA0, "s2")     # -96
    a.mov32_r(96, "s3")
    a.mov32_d(nbytes // 512 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    for off in (0, 1):              # rows at +0, +128, +32, +160 (of 512), then the same 256 further on
        ld("vi0", "s1")
        ld("vi1", "s2")
        ld("vi2", "s1")
        ld("vi3", "s3")
        a.nop(1)
        a.vtransdw(0, 1, 2, 3, 0, "vi7", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 2, "vi4", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 4, "vi5", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 6, "vi6", "vi11", off)
    a.nop(2)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 0, "vi8", "vi9", 0)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 2, "vi8", "vi9", 1)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 4, "vi10", "vo0", 0)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 6, "vi10", "vo0", 1)
    a.nop(1)
    a.vstdw("vi8", 2, mode="s0")
    a.vstdw("vi9", 2, mode="s0")
    a.vstdw("vi10", 2, mode="s0")
    a.label(f"{label}_end")
    a.vstdw("vo0", 2, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_less_mean(a: ca.CevaAsm, label: str) -> None:
    """Take the mean of the 5,600 samples at OUT off them; it also goes to MB_DC. MB_MEAN_OF leaves tenths out of it: the receivers
    come back after our reply with a click, whose share would make a step at the block's end, in the middle of a burst's header."""
    n = OUT_BYTES // 64
    a.label(label)
    a.mov32_r(OUT, 0)
    a.mov32_r(SUMS, 1)
    a.mov32_r(64, "s0")
    a.vmovi(16, 0)              # shift counts: left (or up), right with sign
    a.vmovi(-16, 1)
    a.vxor("vi4", "vi4", "vi4")
    a.vxor("vi5", "vi5", "vi5")
    load(a, MB_MEAN_OF, 7)
    for p in range(n // PHASES):
        a.mov32_d(1 << p, 8)
        a.nop(5)
        a.band(7, 8)
        a.nop(5)
        if_zero(a, 8, f"{label}_not{p}")
        a.mov32_r(OUT + p * PHASES * 64, 0)
        a.nop(3)
        repeat(a, PHASES, f"{label}_sum{p}")
        a.vlddw(0, "vi0", mode="s0")
        a.nop(1)
        a.vshift("vi0", 0, "vi1")           # I alone
        a.vshift("vi0", 1, "vi2")           # Q
        a.nop(1)
        a.vshift("vi1", 1, "vi1")
        a.vadd32("vi5", "vi2", "vi5")
        a.nop(1)
        a.label(f"{label}_sum{p}")
        a.vadd32("vi4", "vi1", "vi4")
        a.nop(3)
        a.label(f"{label}_not{p}")
        a.nop(2)
    a.vstdw("vi4", 1, mode="s0")
    a.vstdw("vi5", 1, mode="s0")
    a.nop(2)
    a.mov32_r(SUMS, 1)
    for d in (4, 5):                    # a4, a5 = the sums over the 16 lanes
        a.mov32_d(0, d)
        a.mov32_d(15, 1)
        a.nop(7)
        a.mov_lci0(1)
        a.nop(3)
        a.bkrep(f"{label}_lanes{d}")
        a.ldw(1, 2, post_inc=True)
        a.nop(4)
        a.label(f"{label}_lanes{d}")
        a.add(d, 2, d)
        a.nop(4)
    load(a, MB_MEAN_BY, 6)
    a.shift(4, -12, 4)
    a.shift(5, -12, 5)
    a.nop(4)
    a.mpy(4, False, 6, False, 7)
    a.mpy(5, False, 6, False, 8)
    a.nop(6)
    a.shift(7, -14, 7)
    a.shift(8, -14, 8)
    a.mov32_d(0xFFFF, 9)
    a.nop(4)
    a.band(9, 7)
    a.shift(8, 16, 8)
    a.nop(5)
    a.bor(7, 8)
    a.mov32_r(MB_DC, 1)
    a.nop(5)
    a.stw(8, 1)
    a.mov_a_to_a(0, 8)
    a.nop(5)
    a.vmova_a0_vc0()
    a.mov32_r(OUT, 0)
    a.mov32_r(OUT, 1)
    a.nop(3)
    a.vfill(0, "vi3")
    a.mov32_d(n // 2 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(0, "vi1", mode="s0")
    a.vsub16("vi0", "vi3", "vi0")
    a.vsub16("vi1", "vi3", "vi1")
    a.vstdw("vi0", 1, mode="s0")
    a.label(f"{label}_end")
    a.vstdw("vi1", 1, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_turn(a: ca.CevaAsm, label: str, to: int, n: int) -> None:
    """to[k] = a0[k] * conj(a1[k]), n samples (in steps of 64); both may start at any sample."""
    a.label(label)
    a.mov_d_to_r(0, 0)
    a.mov_d_to_r(1, 1)
    a.mov32_r(to, 2)
    a.mov32_r(64, "s0")
    a.mov32_d((n + 63) // 64 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    for k in range(4):
        ops = [ca.enc_vlddw(0, f"vi{k}", mode="s0", unit=0), ca.enc_vlddw(1, f"vi{4 + k}", mode="s0", unit=1)]
        a.pkt(*ops)
    for k in range(4):
        a.vmpyxp_conj(f"vi{k}", f"vi{4 + k}", f"vi{8 + k}")
    a.nop(2)
    for k in range(4):
        if k == 3:
            a.label(f"{label}_end")
        a.vstdw(f"vi{8 + k}", 2, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def rows(a: ca.CevaAsm, label: str, src: list[int], dst: int | None, body, n: int = ROW_VECS) -> None:
    """For each vector of a row: load vi0 (and vi1) from r0 (and r1), run body, store vi2 at r2. None: r2 is set."""
    for i, at in enumerate(src):
        a.mov32_r(at, i)
    if dst is not None:
        a.mov32_r(dst, 2)
    rows_at(a, label, len(src), body, n)


def rows_at(a: ca.CevaAsm, label: str, n_src: int, body, n: int = ROW_VECS, store: bool = True) -> None:
    a.mov32_r(64, "s0")
    a.mov32_d(n - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    for i in range(n_src):
        a.vlddw(i, f"vi{i}", mode="s0")
    a.nop(2)
    body()
    a.label(f"{label}_end")
    if store:
        a.vstdw("vi2", 2, mode="s0")
    else:
        a.nop(1)
    a.nop(2)


def times_rows(a: ca.CevaAsm, label: str, by: int | None) -> None:
    """A row from r0 times the conjugates of the row at `by` (0: r1 is set), or of vi9 in every place, to r2. Three vectors a pass."""
    if by:
        a.mov32_r(by, 1)
    a.mov32_r(64, "s0")
    a.mov32_d(ROW_VECS // 3 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    for i in range(3):
        if by is None:
            a.vlddw(0, f"vi{i}", mode="s0")
        else:
            a.pkt(ca.enc_vlddw(0, f"vi{i}", mode="s0", unit=0), ca.enc_vlddw(1, f"vi{3 + i}", mode="s0", unit=1))
    for i in range(3):
        a.vmpyxp_conj(f"vi{i}", "vi9" if by is None else f"vi{3 + i}", f"vi{6 + i}")
    a.nop(2)
    for i in range(3):
        if i == 2:
            a.label(f"{label}_end")
        a.vstdw(f"vi{6 + i}", 2, mode="s0")
    a.nop(2)


def emit_smooth(a: ca.CevaAsm, label: str, dst: int) -> None:
    """dst = SUM over 11 tones, mirrored at the ends."""
    n = ROW // 4
    for i in range(1, 6):
        for to, of in ((-i, i), (n - 1 + i, n - 1 - i)):
            load(a, SUM + 4 * of, 2)
            store(a, 2, SUM + 4 * to)

    def first() -> None:
        a.vmpyxp_conj("vi0", "vi3", "vi2")
        a.nop(4)

    def more() -> None:
        a.vadd16("vi0", "vi1", "vi4")
        a.vlddw(3, "vi5", mode="s0")
        a.nop(1)
        a.vmpyxp_conj("vi4", "vi3", "vi6")
        a.nop(4)
        a.vadd16("vi5", "vi6", "vi2")
        a.nop(2)

    for i, w in enumerate(SMOOTH):
        a.mov32_d(w, 0)
        fill(a, 0, "vi3")
        if i:
            a.mov32_r(dst, 3)
            rows(a, f"{label}_{i}", [SUM - 4 * i, SUM + 4 * i], dst, more)
        else:
            rows(a, f"{label}_{i}", [SUM], dst, first)


def emit_sums(a: ca.CevaAsm, label: str, src: list[int], body) -> None:
    """a4, a5: the sums of the low and of the high halves of what body makes in vi2 of the rows at `src`."""
    a.vmovi(16, 0)
    a.vmovi(-16, 1)
    a.vxor("vo0", "vo0", "vo0")
    a.vxor("vo1", "vo1", "vo1")
    a.nop(2)

    def add() -> None:
        body()
        a.vshift("vi2", 0, "vi6")
        a.vshift("vi2", 1, "vi7")
        a.nop(2)
        a.vshift("vi6", 1, "vi6")
        a.vadd32("vo1", "vi7", "vo1")
        a.nop(2)
        a.vadd32("vo0", "vi6", "vo0")
        a.nop(2)

    for i, at in enumerate(src):
        a.mov32_r(at, i)
    a.nop(2)
    rows_at(a, label, len(src), add, store=False)
    a.mov32_r(SUMS, 3)
    a.nop(3)
    a.vstdw("vo0", 3, mode="s0")
    a.vstdw("vo1", 3, mode="s0")
    a.nop(2)
    a.mov32_r(SUMS, 3)
    a.mov32_d(0, 4)
    a.mov32_d(0, 5)
    a.nop(5)
    for i in range(32):
        a.ldw(3, 2, post_inc=True)
        a.nop(4)
        a.add(4 + i // 16, 2, 4 + i // 16)
        a.nop(4)
    a.nop(1)


def emit_highest(a: ca.CevaAsm, label: str, src: int, n: int, top: int, downs: int) -> None:
    """a7: how far to shift n vectors up (< 0: down, by `downs` at most) for their highest bit to be `top`."""
    a.vmovi(-15, 1)
    a.vxor("vi4", "vi4", "vi4")
    a.nop(2)

    def seen() -> None:
        a.vshiftw("vi0", 1, "vi1")
        a.nop(3)
        a.vxor("vi0", "vi1", "vi1")
        a.nop(2)
        a.vand("vi4", "vi1", "vi5")
        a.vxor("vi4", "vi1", "vi4")
        a.nop(2)
        a.vxor("vi4", "vi5", "vi4")
        a.nop(2)

    a.mov32_r(src, 0)
    a.nop(3)
    rows_at(a, label, 1, seen, n, store=False)
    emit_highest_of(a, top, downs)


def emit_highest_of(a: ca.CevaAsm, top: int, downs: int) -> None:
    """The same from the bits seen, in vi4."""
    a.mov32_r(SUMS, 1)
    a.nop(3)
    a.vstdw("vi4", 1)
    a.nop(2)
    a.mov32_r(SUMS, 1)
    a.mov32_d(0, 4)
    a.nop(5)
    for _ in range(16):
        a.ldw(1, 2, post_inc=True)
        a.nop(4)
        a.bor(2, 4)
        a.nop(4)
    a.shift(4, -16, 5, logical=True)
    a.mov32_d(0xFFFF, 6)
    a.nop(5)
    a.bor(5, 4)
    a.nop(5)
    a.band(6, 4)
    a.mov32_d(top, 6)
    a.mov32_d(0, 7)
    a.nop(5)
    for _ in range(6):
        a.sub(4, 6, 5)
        a.nop(5)
        a.shift(5, -31, 5)              # all ones: not there yet
        a.nop(5)
        a.sub(7, 5, 7)
        a.band(4, 5)
        a.nop(5)
        a.add(4, 5, 4)
        a.nop(5)
    for i in range(downs):              # more than that: down
        a.mov32_d((top << i + 1) - 1, 5)
        a.nop(5)
        a.sub(5, 4, 5)
        a.nop(5)
        a.shift(5, -31, 5)
        a.nop(5)
        a.add(7, 5, 7)
        a.nop(5)


def emit_measure(a: ca.CevaAsm) -> None:
    """How the antennas' samples at IQ and RAW go together, to COV: fpvos_comb_measure()."""
    size = RING_BLOCK // 2 // PARTS
    for p in range(PARTS):
        src = [IQ + p * size, RAW + p * size]
        n, step = (size // 64 + 1) // 2, 128        # every other vector
        assert n % 2 == 0
        a.vmovi(-15, 1)
        a.vxor("vi8", "vi8", "vi8")
        for i, at in enumerate(src):
            a.mov32_r(at, i)
        a.mov32_r(step, "s0")
        repeat(a, n // 2, f"comb_seen{p}")
        for k in (0, 2):
            a.pkt(ca.enc_vlddw(0, f"vi{k}", mode="s0", unit=0), ca.enc_vlddw(1, f"vi{k + 1}", mode="s0", unit=1))
        a.nop(1)
        for k in range(4):
            a.vshiftw(f"vi{k}", 1, f"vi{4 + k}")
        a.nop(1)
        for k in range(4):
            a.vxor(f"vi{k}", f"vi{4 + k}", f"vi{k}")
        a.nop(1)
        # x | y = x ^ y ^ (x & y)
        for x, y, tmp in ((0, 1, 4), (2, 3, 5)):
            a.vand(f"vi{x}", f"vi{y}", f"vi{tmp}")
            a.vxor(f"vi{x}", f"vi{y}", f"vi{x}")
        a.nop(1)
        a.vxor("vi0", "vi4", "vi0")
        a.vxor("vi2", "vi5", "vi2")
        a.nop(2)
        a.vand("vi0", "vi2", "vi4")
        a.vxor("vi0", "vi2", "vi0")
        a.nop(2)
        a.vxor("vi0", "vi4", "vi0")
        a.nop(2)
        a.vand("vi8", "vi0", "vi4")
        a.vxor("vi8", "vi0", "vi8")
        a.nop(2)
        a.label(f"comb_seen{p}")
        a.vxor("vi8", "vi4", "vi8")
        a.nop(3)
        a.vxor("vi5", "vi5", "vi5")
        a.nop(2)
        a.vxor("vi8", "vi5", "vi4")
        a.nop(2)
        emit_highest_of(a, 1024, 0)
        a.add_imm(7, 3, 7)
        a.nop(5)
        store(a, 7, COV + COV_BYTES * p)
        a.mov_a_to_a(0, 7)
        a.nop(5)
        a.vmova_a0_vc0()
        a.vmovi(16, 1)
        a.vmovi(-16, 2)
        for k in range(4):
            a.vxor(f"vi{8 + k}", f"vi{8 + k}", f"vi{8 + k}")
        for i, at in enumerate(src):
            a.mov32_r(at, i)
        a.nop(3)

        # Two vectors at once: vi0, vi1 of the one, vi2, vi3 of the next
        a.mov32_r(step, "s0")
        repeat(a, n // 2, f"comb_add{p}")
        for k in (0, 2):
            a.pkt(ca.enc_vlddw(0, f"vi{k}", mode="s0", unit=0), ca.enc_vlddw(1, f"vi{k + 1}", mode="s0", unit=1))
        a.nop(1)
        for k in range(4):
            a.vshiftw(f"vi{k}", 0, f"vi{k}", logical=True)
        a.nop(3)
        for k in (0, 2):
            a.vmpyxp_conj(f"vi{k}", f"vi{k + 1}", f"vi{4 + k}")
        for k in range(4):                          # no imaginary part, and below 2^15: a word is the real one
            a.vmpyxp_conj(f"vi{k}", f"vi{k}", f"vi{k}")
        a.vshift("vi4", 1, "vi5")
        a.vshift("vi6", 1, "vi7")
        a.vshift("vi4", 2, "vi4")
        a.vshift("vi6", 2, "vi6")
        a.vshift("vi5", 2, "vi5")
        a.vshift("vi7", 2, "vi7")
        for k in (0, 2):
            for m, v in enumerate((f"vi{k}", f"vi{k + 1}", f"vi{5 + k}", f"vi{4 + k}")):
                if (k, m) == (2, 3):
                    a.label(f"comb_add{p}")
                a.vadd32(f"vi{8 + m}", v, f"vi{8 + m}")
        a.nop(3)

        def lanes(first: int) -> None:              # vi8..vi11, each its 16 lanes together, to the words from `first` on
            a.mov32_r(SUMS, 1)
            a.mov32_r(64, "s0")
            a.nop(3)
            for k in range(4):
                a.vstdw(f"vi{8 + k}", 1, mode="s0")
            a.nop(2)
            a.mov32_r(SUMS, 1)
            a.nop(3)
            for k in range(first, first + 4):
                a.mov32_d(0, 5)
                repeat(a, 16, f"comb_lanes{p}_{k}")
                a.ldw(1, 2, post_inc=True)
                a.nop(4)
                a.label(f"comb_lanes{p}_{k}")
                a.add(5, 2, 5)
                a.nop(4)
                store(a, 5, COV + COV_BYTES * p + 4 * k)

        lanes(1)
        # The samples themselves, for the antennas' offsets
        for k in range(4):
            a.vxor(f"vi{8 + k}", f"vi{8 + k}", f"vi{8 + k}")
        for i, at in enumerate(src):
            a.mov32_r(at, i)
        a.nop(3)
        a.mov32_r(step, "s0")
        repeat(a, n // 2, f"comb_mean{p}")
        for k in (0, 2):
            a.pkt(ca.enc_vlddw(0, f"vi{k}", mode="s0", unit=0), ca.enc_vlddw(1, f"vi{k + 1}", mode="s0", unit=1))
        a.nop(1)
        for i in range(2):                          # 12 bits: two fit
            a.vadd16(f"vi{i}", f"vi{2 + i}", f"vi{i}")
        a.nop(3)
        for i in range(2):
            a.vshift(f"vi{i}", 1, f"vi{4 + 2 * i}")
            a.vshift(f"vi{i}", 2, f"vi{5 + 2 * i}")
        a.nop(3)
        for i in range(2):
            a.vshift(f"vi{4 + 2 * i}", 2, f"vi{4 + 2 * i}")
        a.nop(3)
        for k in range(4):
            if k == 3:
                a.label(f"comb_mean{p}")
            a.vadd32(f"vi{8 + k}", f"vi{4 + k}", f"vi{8 + k}")
        a.nop(3)
        lanes(5)


def emit_combine(a: ca.CevaAsm) -> None:
    """The weighted sum of IQ and RAW to X8, behind the end of the block before: fpvos_comb_add()."""
    copy = lambda src, dst, name: rows(a, name, [src], dst, lambda: (a.vadd16("vi0", "vi3", "vi2"), a.nop(2)), HIST * 4 // 64)
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    copy(IQ - HIST * 4, X8 - HIST * 4, "comb_before")
    size, at_once = RING_BLOCK // 2 // PARTS, 5
    assert size % (64 * at_once) == 0
    for p in range(PARTS):
        for i in range(2):
            load(a, WEIGHTS + WEIGHTS_BYTES * p + 4 + 4 * i, 0)
            fill(a, 0, f"vi{10 + i}")
        load(a, WEIGHTS + WEIGHTS_BYTES * p, 0)         # the offset waits in memory: all twelve vectors are taken
        fill(a, 0, "vi0")
        a.mov32_r(SUMS, 3)
        a.nop(3)
        a.vstdw("vi0", 3)
        a.nop(2)
        a.vmovi(4, 0)
        for r, at in enumerate((IQ, RAW, X8)):
            a.mov32_r(at + p * size, r)
        a.mov32_r(64, "s0")
        repeat(a, size // (64 * at_once), f"comb_sum{p}")
        for k in range(at_once):
            a.pkt(ca.enc_vlddw(0, f"vi{k}", mode="s0", unit=0), ca.enc_vlddw(1, f"vi{5 + k}", mode="s0", unit=1))
        a.nop(1)
        for k in range(2 * at_once):
            a.vshiftw(f"vi{k}", 0, f"vi{k}", logical=True)
        a.nop(3)
        for k in range(at_once):
            a.vmpyxp(f"vi{k}", "vi10", f"vi{k}", conj=False)
            a.vmpyxp(f"vi{5 + k}", "vi11", f"vi{5 + k}", conj=False)
        a.nop(4)
        for k in range(at_once):
            a.vadd16(f"vi{k}", f"vi{5 + k}", f"vi{k}")
        a.vlddw(3, "vi5")
        a.nop(2)
        for k in range(at_once):
            a.vsub16(f"vi{k}", "vi5", f"vi{k}")
        a.nop(2)
        for k in range(at_once):
            if k == at_once - 1:
                a.label(f"comb_sum{p}")
            a.vstdw(f"vi{k}", 2, mode="s0")
        a.nop(2)
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    copy(X8 + RING_BLOCK // 2 - HIST * 4, IQ + RING_BLOCK // 2 - HIST * 4, "comb_after")    # X8 does not outlive the block


Q4_VECS = 88                    # 1,408 measured samples per quarter = 88 x 16-sample vectors
Q4_BYTES = Q4_VECS * 64         # 5,632 B per antenna in X8 scratch during OP_GATHER4
COMB4_PAIRS = ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))


def emit_sum16_inline(a: ca.CevaAsm, label: str) -> None:
    """Inline leaf helper (0 nested calls): a5 = sum of 16 uint32 words at (r1)+."""
    a.mov32_d(0, 5)
    repeat(a, 16, f"{label}_end")
    a.ldw(1, 2, post_inc=True)
    a.nop(4)
    a.label(f"{label}_end")
    a.add(5, 2, 5)
    a.nop(4)


def emit_sub_unpack4_q(a: ca.CevaAsm, label: str = "sub_unpack4_q") -> None:
    """Unpack one quarter's 88 measured 16-sample 4x8-bit groups from r0 to X8 + a * Q4_BYTES (b8 << 4)."""
    a.label(label)
    a.mov32_r(X8, 1)
    a.mov32_r(X8 + Q4_BYTES, 2)
    a.mov32_r(X8 + 2 * Q4_BYTES, 3)
    a.mov32_r(X8 + 3 * Q4_BYTES, 4)
    a.mov32_r(64, "s0")
    a.mov32_r(192, "s1")        # skip 128 B unmeasured group after second 64 B vector
    a.mov32_d(0xFF000000, 0, unsigned=True)
    a.nop(4)
    a.vmova_a0_vc0()
    a.nop(2)
    a.vfill(0, "vo2")
    a.mov32_d(0x0000FF00, 0, unsigned=True)
    a.nop(4)
    a.vmova_a0_vc0()
    a.nop(2)
    a.vfill(0, "vo3")
    a.vmovi(-4, 0)
    a.vmovi(8, 1)
    a.vmovi(-8, 2)
    a.vmovi(16, 3)
    repeat(a, Q4_VECS // 2, f"{label}_end")
    for k in range(4):
        a.vlddw(0, "vi8", mode="s0" if k % 2 == 0 else "s1")
        a.nop(1)
        a.vshift("vi8", 3, "vi9", logical=True)
        a.vshift("vi8", 1, "vi10", logical=True)
        a.vand("vi8", "vo2", "vi11")
        a.vshift("vi8", 2, "vo0", logical=True)
        a.vand("vi9", "vo2", "vi9")
        a.vand("vi10", "vo3", "vi10")
        a.vand("vo0", "vo3", "vo0")
        a.nop(1)
        a.vadd32("vi9", "vi10", "vi9")
        a.vadd32("vi11", "vo0", "vi11")
        a.nop(2)
        a.vshiftw("vi9", 0, f"vi{k}", logical=False)
        a.vshiftw("vi11", 0, f"vi{4 + k}", logical=False)
    a.nop(2)
    a.vtransdw(0, 1, 2, 3, 0, "vi8", "vi9", 0)
    a.vtransdw(0, 1, 2, 3, 2, "vi8", "vi9", 1)
    a.vtransdw(0, 1, 2, 3, 4, "vi10", "vi11", 0)
    a.vtransdw(0, 1, 2, 3, 6, "vi10", "vi11", 1)
    a.vstdw("vi8", 1, mode="s0")
    a.vstdw("vi9", 3, mode="s0")
    a.vstdw("vi10", 1, mode="s0")
    a.vstdw("vi11", 3, mode="s0")
    a.vtransdw(4, 5, 6, 7, 0, "vi8", "vi9", 0)
    a.vtransdw(4, 5, 6, 7, 2, "vi8", "vi9", 1)
    a.vtransdw(4, 5, 6, 7, 4, "vi10", "vi11", 0)
    a.vtransdw(4, 5, 6, 7, 6, "vi10", "vi11", 1)
    a.vstdw("vi8", 2, mode="s0")
    a.vstdw("vi9", 4, mode="s0")
    a.vstdw("vi10", 2, mode="s0")
    a.label(f"{label}_end")
    a.vstdw("vi11", 4, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_seen_clip_mean1(a: ca.CevaAsm, label: str = "sub_seen_clip_mean1") -> None:
    """One antenna (88 vectors at r0): ORs abs-like bits into vo0, stores sum_I/Q to (r5)+ and clip count to (r6)."""
    a.label(label)
    a.mov32_r(64, "s0")
    a.mov32_d(0x78407840, 0, unsigned=True)   # 0x8000 - 0x07c0 per 16-bit halfword
    a.nop(4)
    a.vmova_a0_vc0()
    a.nop(2)
    a.vfill(0, "vo2")
    a.vmovi(-15, 0)
    a.vmovi(16, 1)
    a.vmovi(-16, 2)
    for v in ("vi8", "vi9", "vi10"):
        a.vxor(v, v, v)
    repeat(a, Q4_VECS // 2, f"{label}_end")
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(0, "vi1", mode="s0")
    a.vadd16("vi0", "vi1", "vi2")
    a.vshiftw("vi0", 0, "vi3", logical=False)
    a.vshiftw("vi1", 0, "vi4", logical=False)
    a.vshift("vi2", 1, "vi5")
    a.vshift("vi2", 2, "vi6")
    a.vxor("vi0", "vi3", "vi0")
    a.vxor("vi1", "vi4", "vi1")
    a.vshift("vi5", 2, "vi5")
    a.vadd32("vi9", "vi6", "vi9")
    a.vadd16("vi0", "vo2", "vi3")
    a.vadd16("vi1", "vo2", "vi4")
    a.vadd32("vi8", "vi5", "vi8")
    a.vand("vi0", "vi1", "vi7")
    a.vxor("vi0", "vi1", "vi0")
    a.vshiftw("vi3", 0, "vi3", logical=True)
    a.vshiftw("vi4", 0, "vi4", logical=True)
    a.vxor("vi0", "vi7", "vi0")
    a.nop(1)
    a.vadd16("vi3", "vi4", "vi3")
    a.vand("vo0", "vi0", "vi7")
    a.vxor("vo0", "vi0", "vo0")
    a.vadd16("vi10", "vi3", "vi10")
    a.label(f"{label}_end")
    a.vxor("vo0", "vi7", "vo0")
    a.nop(3)
    a.mov32_r(SUMS, 1)
    a.nop(3)
    a.vstdw("vi8", 1, mode="s0")
    a.vstdw("vi9", 1, mode="s0")
    a.vstdw("vi10", 1, mode="s0")
    a.nop(2)
    a.mov32_r(SUMS, 1)
    a.nop(3)
    emit_sum16_inline(a, f"{label}_si")
    a.stw(5, 5, post_inc=True)
    emit_sum16_inline(a, f"{label}_sq")
    a.stw(5, 5, post_inc=True)
    emit_sum16_inline(a, f"{label}_sc")
    a.shift(5, -16, 6, logical=True)
    a.mov32_d(0xFFFF, 7)
    a.nop(4)
    a.band(7, 5)
    a.nop(5)
    a.add(5, 6, 5)
    a.nop(5)
    a.stw(5, 6)
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_shift_all4(a: ca.CevaAsm, label: str = "sub_shift_all4") -> None:
    """Shift all 4 * 88 vectors at X8 left in-place by vc0 (logical)."""
    a.label(label)
    a.mov32_r(X8, 0)
    a.mov32_r(X8, 1)
    a.mov32_r(64, "s0")
    repeat(a, 4 * Q4_VECS // 2, f"{label}_end")
    a.vlddw(0, "vi0", mode="s0")
    a.pkt(ca.enc_vb_vshiftw("vi0", 0, "vi0", logical=True), ca.enc_vlddw(0, "vi1", mode="s0", unit=1))
    a.pkt(ca.enc_vstdw("vi0", 1, mode="s0"), ca.enc_vb_vshiftw("vi1", 0, "vi1", logical=True))
    a.label(f"{label}_end")
    a.vstdw("vi1", 1, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_pow1(a: ca.CevaAsm, label: str = "sub_pow1") -> None:
    """Real power of 88 shifted vectors at r0 -> store to (r5)+."""
    a.label(label)
    a.mov32_r(64, "s0")
    a.vxor("vi8", "vi8", "vi8")
    repeat(a, Q4_VECS // 2, f"{label}_end")
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(0, "vi1", mode="s0")
    a.vmpyxp_conj("vi0", "vi0", "vi0")
    a.vmpyxp_conj("vi1", "vi1", "vi1")
    a.nop(3)
    a.vadd32("vi8", "vi0", "vi8")
    a.nop(2)
    a.label(f"{label}_end")
    a.vadd32("vi8", "vi1", "vi8")
    a.nop(3)
    a.mov32_r(SUMS, 1)
    a.nop(3)
    a.vstdw("vi8", 1)
    a.nop(2)
    emit_sum16_inline(a, f"{label}_s")
    a.stw(5, 5, post_inc=True)
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_cross1(a: ca.CevaAsm, label: str = "sub_cross1") -> None:
    """Complex cross-sum of 88 shifted vectors at r0 * conj(r1) -> store re, im to (r5)+."""
    a.label(label)
    a.mov32_r(64, "s0")
    a.vmovi(16, 1)
    a.vmovi(-16, 2)
    a.vxor("vi8", "vi8", "vi8")
    a.vxor("vi9", "vi9", "vi9")
    repeat(a, Q4_VECS // 2, f"{label}_end")
    a.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi2", mode="s0", unit=1))
    a.pkt(ca.enc_vlddw(0, "vi1", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))
    a.vmpyxp_conj("vi0", "vi2", "vi4")
    a.vmpyxp_conj("vi1", "vi3", "vi6")
    a.nop(3)
    a.vshift("vi4", 1, "vi5")
    a.vshift("vi6", 1, "vi7")
    a.vshift("vi4", 2, "vi4")
    a.vshift("vi6", 2, "vi6")
    a.vshift("vi5", 2, "vi5")
    a.vshift("vi7", 2, "vi7")
    a.vadd32("vi9", "vi4", "vi9")
    a.vadd32("vi8", "vi5", "vi8")
    a.nop(1)
    a.vadd32("vi9", "vi6", "vi9")
    a.label(f"{label}_end")
    a.vadd32("vi8", "vi7", "vi8")
    a.nop(3)
    a.mov32_r(SUMS, 1)
    a.nop(3)
    a.vstdw("vi8", 1, mode="s0")
    a.vstdw("vi9", 1, mode="s0")
    a.nop(2)
    a.mov32_r(SUMS, 1)
    a.nop(3)
    emit_sum16_inline(a, f"{label}_sr")
    a.stw(5, 5, post_inc=True)
    emit_sum16_inline(a, f"{label}_si")
    a.stw(5, 5, post_inc=True)
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_measure4(a: ca.CevaAsm) -> None:
    """4-antenna 8-bit covariance, DC sums, and clip counts to COV (4 x 29 words): fpvos_comb_measure4().
    Runs inline inside op_gather4 (depth 0) and calls only leaf subroutines (depth 1 -> hardware lr safe)."""
    q_raw = RING_BLOCK // PARTS
    for cell, val in ((FFT_IN, RAW), (FFT_OUT, COV), (FFT_LEFT, PARTS)):
        a.mov32_d(val, 0)
        store(a, 0, cell)
    a.label("gather4_q")
    load(a, FFT_IN, 0)
    a.nop(1)
    a.mov_d_to_r(0, 0)
    a.nop(3)
    a.call_label("sub_unpack4_q")
    a.nop(2)
    a.vxor("vo0", "vo0", "vo0")
    a.nop(2)
    for ant in range(4):
        load(a, FFT_OUT, 2)
        a.mov32_d(4 * (17 + 2 * ant), 3)
        a.mov32_d(4 * (25 + ant), 4)
        a.nop(5)
        a.add(2, 3, 3)
        a.add(2, 4, 4)
        a.nop(5)
        a.mov_d_to_r(5, 3)
        a.mov_d_to_r(6, 4)
        a.mov32_r(X8 + ant * Q4_BYTES, 0)
        a.nop(3)
        a.call_label("sub_seen_clip_mean1")
        a.nop(2)
    a.vxor("vi5", "vi5", "vi5")
    a.nop(2)
    a.vxor("vo0", "vi5", "vi4")
    a.nop(2)
    emit_highest_of(a, 1024, 0)
    a.add_imm(7, 3, 7)
    load(a, FFT_OUT, 2)
    a.nop(5)
    a.mov_d_to_r(5, 2)
    a.nop(4)
    a.stw(7, 5, post_inc=True)
    a.mov_a_to_a(0, 7)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    a.call_label("sub_shift_all4")
    a.nop(2)
    load(a, FFT_OUT, 2)
    a.nop(1)
    a.add_imm(2, 4, 2)
    a.nop(5)
    a.mov_d_to_r(5, 2)
    a.nop(3)
    for ant in range(4):
        a.mov32_r(X8 + ant * Q4_BYTES, 0)
        a.nop(3)
        a.call_label("sub_pow1")
        a.nop(2)
    for i, j in COMB4_PAIRS:
        a.mov32_r(X8 + i * Q4_BYTES, 0)
        a.mov32_r(X8 + j * Q4_BYTES, 1)
        a.nop(3)
        a.call_label("sub_cross1")
        a.nop(2)
    for cell, step in ((FFT_IN, q_raw), (FFT_OUT, COV4_BYTES)):
        load(a, cell, 2)
        a.mov32_d(step, 3)
        a.nop(5)
        a.add(2, 3, 2)
        a.nop(5)
        store(a, 2, cell)
    load(a, FFT_LEFT, 2)
    a.nop(1)
    a.sub_imm(2, 1, 2)
    a.nop(5)
    store(a, 2, FFT_LEFT)
    a.cmp_eq_zero(2, pr=0)
    a.nop(3)
    a.br("gather4_done", cc="pr0")
    a.nop(2)
    jump(a, "gather4_q")
    a.label("gather4_done")
    a.nop(2)


def emit_combine4(a: ca.CevaAsm) -> None:
    """Weighted sum of 4x8-bit packed RAW to X8, behind previous block's history: fpvos_comb_add4().
    Strictly leaf (zero nested SQ.call -> safe on single-lr CEVA-XC silicon)."""
    copy = lambda src, dst, name: rows(a, name, [src], dst, lambda: (a.vadd16("vi0", "vi3", "vi2"), a.nop(2)), HIST * 4 // 64)
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    copy(IQ - HIST * 4, X8 - HIST * 4, "comb4_before")
    q_raw, q_out = RING_BLOCK // PARTS, RING_BLOCK // 2 // PARTS
    for cell, val in ((FFT_IN, RAW), (FFT_OUT, X8), (FFT_ARG, WEIGHTS), (FFT_LEFT, PARTS)):
        a.mov32_d(val, 0)
        store(a, 0, cell)
    a.label("comb4_q")
    load(a, FFT_IN, 6)
    load(a, FFT_OUT, 7)
    load(a, FFT_ARG, 8)
    a.nop(1)
    a.add_imm(6, 64, 9)
    a.mov_d_to_r(0, 6)
    a.mov_d_to_r(2, 7)
    a.mov_d_to_r(4, 8)
    a.nop(4)
    a.mov_d_to_r(1, 9)
    a.nop(3)
    # Build SUMS+0 = less[16], SUMS+64 = [w0, w2]x8, SUMS+128 = [w1, w3]x8
    a.ldw(4, 0, post_inc=True)          # less
    a.ldw(4, 2, post_inc=True)          # w0 (a1 is clobbered by repeat())
    a.ldw(4, 3, post_inc=True)          # w1
    a.ldw(4, 4, post_inc=True)          # w2
    a.ldw(4, 5, post_inc=True)          # w3
    a.nop(4)
    a.vmova_a0_vc0()
    a.mov32_r(SUMS, 5)
    a.nop(2)
    a.vfill(0, "vi0")
    a.nop(2)
    a.vstdw("vi0", 5)
    a.mov32_r(SUMS + 64, 5)
    a.mov32_r(SUMS + 128, 6)
    repeat(a, 8, "comb4_wfill")
    a.stw(2, 5, post_inc=True)
    a.stw(4, 5, post_inc=True)
    a.stw(3, 6, post_inc=True)
    a.label("comb4_wfill")
    a.stw(5, 6, post_inc=True)
    a.nop(3)
    a.mov32_r(SUMS, 3)
    a.mov32_r(SUMS + 64, 5)
    a.mov32_r(SUMS + 128, 6)
    a.mov32_r(64, "s0")
    a.mov32_r(128, "s1")
    a.mov32_r(0xFFFFFFA0, "s2")         # -96
    a.mov32_r(96, "s3")
    a.nop(3)
    a.vlddw(5, "vi10")                  # W02 = [w0, w2, ...]
    a.vlddw(6, "vi11")                  # W13 = [w1, w3, ...]
    a.mov32_d(0xFF000000, 0, unsigned=True)
    a.nop(4)
    a.vmova_a0_vc0()
    a.nop(2)
    a.vfill(0, "vo2")
    a.mov32_d(0x0000FF00, 0, unsigned=True)
    a.nop(4)
    a.vmova_a0_vc0()
    a.nop(2)
    a.vfill(0, "vo3")
    a.vmovi(8, 1)
    a.vmovi(-8, 2)
    a.vmovi(16, 3)
    # 88 iterations x 32 samples = 2,816 samples (covers all 2,800 samples of quarter p; next quarter overwrites 16-sample tail)
    repeat(a, 88, "comb4_end")
    for k, step in enumerate(("s1", "s2", "s1", "s3")):
        a.pkt(ca.enc_vlddw(0, "vi8", mode=step, unit=0, vu=0), ca.enc_vlddw(1, "vi8", mode=step, unit=1, vu=1))
        a.nop(1)
        a.vshift("vi8", 3, "vi9", logical=True)
        a.vshift("vi8", 1, "vi5", logical=True)
        a.vand("vi8", "vo2", "vi4")
        a.vshift("vi8", 2, "vi6", logical=True)
        a.vand("vi9", "vo2", "vi9")
        a.vand("vi5", "vo3", "vi5")
        a.vand("vi6", "vo3", "vi6")
        a.nop(1)
        a.vadd32("vi9", "vi5", "vi9")               # P02_q8 = b8 << 8 = 16 * s12
        a.vadd32("vi4", "vi6", "vi4")               # P13_q8 = b8 << 8 = 16 * s12
        a.nop(2)
        a.vmpyxp("vi9", "vi10", "vi9", conj=False)
        a.vmpyxp("vi4", "vi11", "vi4", conj=False)
        a.nop(4)
        a.vadd16("vi9", "vi4", f"vi{k}")            # S[k] = [P0+P1, P2+P3, ...]
    a.nop(2)
    a.vtransdw(0, 1, 2, 3, 0, "vi8", "vi9", 0)
    a.vtransdw(0, 1, 2, 3, 2, "vo0", "vo1", 0)
    a.nop(1)
    a.vadd16("vi8", "vi9", "vi4")                   # T0 = P0+P1+P2+P3
    a.vadd16("vo0", "vo1", "vi5")                   # T1
    a.vtransdw(0, 1, 2, 3, 4, "vi8", "vi9", 0)
    a.vtransdw(0, 1, 2, 3, 6, "vo0", "vo1", 0)
    a.nop(1)
    a.vadd16("vi8", "vi9", "vi6")                   # T2
    a.vadd16("vo0", "vo1", "vi7")                   # T3
    a.vlddw(3, "vi0")                               # less
    a.nop(1)
    a.vtransdw(4, 5, 6, 7, 0, "vi8", "vi9", 0)
    a.vtransdw(4, 5, 6, 7, 2, "vi8", "vi9", 1)
    a.nop(2)
    a.vsub16("vi8", "vi0", "vi8")
    a.vsub16("vi9", "vi0", "vi9")
    a.vstdw("vi8", 2, mode="s0")
    a.label("comb4_end")
    a.vstdw("vi9", 2, mode="s0")
    a.nop(2)
    for cell, step in ((FFT_IN, q_raw), (FFT_OUT, q_out), (FFT_ARG, WEIGHTS_BYTES)):
        load(a, cell, 2)
        a.mov32_d(step, 3)
        a.nop(5)
        a.add(2, 3, 2)
        a.nop(5)
        store(a, 2, cell)
    load(a, FFT_LEFT, 2)
    a.nop(1)
    a.sub_imm(2, 1, 2)
    a.nop(5)
    store(a, 2, FFT_LEFT)
    a.cmp_eq_zero(2, pr=0)
    a.nop(3)
    a.br("comb4_done", cc="pr0")
    a.nop(2)
    jump(a, "comb4_q")
    a.label("comb4_done")
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    copy(X8 + RING_BLOCK // 2 - HIST * 4, IQ + RING_BLOCK // 2 - HIST * 4, "comb4_after")


def emit_seek(a: ca.CevaAsm) -> None:
    """The numbers of include/fpvos_search.h from the samples at TIME, to SEEK_NUM."""
    num = lambda i: SEEK_NUM + 4 * i
    vecs = SEEK_N // 16
    a.mov32_r(SEEK_NUM, 2)
    a.vxor("vi2", "vi2", "vi2")
    a.nop(3)
    for _ in range(SEEK_WORDS // 16):
        a.vstdw("vi2", 2, mode="s0")
    a.nop(2)
    # Shifted: 12 bits at most
    emit_highest(a, "seek_seen", TIME, vecs, 2048, 3)
    store(a, 7, num(SEEK_UP))
    store(a, 7, num(SEEK_WORDS - 1))
    a.mov_a_to_a(0, 7)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)

    def shift(up: bool) -> None:
        a.vshiftw("vi0", 0, "vi2", logical=up)
        a.nop(3)

    if_negative(a, 7, "seek_down", 3)
    rows(a, "seek_up", [TIME], SEEK_X, lambda: shift(True), vecs)
    jump(a, "seek_shifted")
    a.label("seek_down")
    rows(a, "seek_dn", [TIME], SEEK_X, lambda: shift(False), vecs)
    a.label("seek_shifted")
    a.nop(2)

    # The power of each piece
    def power() -> None:
        a.vmpyxp_conj("vi0", "vi0", "vi3")
        a.nop(4)
        a.vadd16("vi4", "vi3", "vi4")
        a.nop(1)

    a.mov32_r(SEEK_X + TIME_HIST * 4, 0)
    a.nop(3)
    n = 5600 // SEEK_PIECES // 16
    for p in range(SEEK_PIECES):
        a.vxor("vi4", "vi4", "vi4")
        a.nop(2)
        rows_at(a, f"seek_power{p}", 1, power, n, store=False)
        a.mov32_r(SEEK_POWER, 3)
        a.nop(3)
        a.vstdw("vi4", 3)
        a.nop(2)
        a.mov32_r(SEEK_POWER, 3)
        a.mov32_d(0, 5)
        repeat(a, 16, f"seek_lanes{p}")
        a.ldw(3, 2, post_inc=True)
        a.nop(4)
        a.add(5, 2, 5)
        a.nop(3)
        a.label(f"seek_lanes{p}")
        a.nop(3)
        store(a, 5, num(SEEK_POWERS + p))

    # Each sample by the one 512 before it, conjugated, one symbol's length upon the other
    def product(more: bool) -> None:
        a.vmpyxp_conj("vi0", "vi1", "vi4" if more else "vi2")
        if more:
            a.vlddw(3, "vi5", mode="s0")
            a.nop(4)
            a.vadd16("vi4", "vi5", "vi2")
            a.nop(2)
        else:
            a.nop(4)

    for sym in range(SEEK_SYMS):
        a.mov32_r(SEEK_FOLD, 3)
        rows(a, f"seek_fold{sym}", [SEEK_X + (sym * SYMBOL + 512) * 4, SEEK_X + sym * SYMBOL * 4], SEEK_FOLD,
             lambda more=sym > 0: product(more), SYMBOL // 16)
    fill_const(a, 4096, "vi3")

    def eighth() -> None:
        a.vmpyxp_conj("vi0", "vi3", "vi2")
        a.nop(4)

    rows(a, "seek_eighth", [SEEK_FOLD], SEEK_FOLD, eighth, SYMBOL // 16)

    # Sums over 32 of them, going round
    def copy() -> None:
        a.vadd16("vi0", "vi4", "vi2")
        a.nop(2)

    def both() -> None:
        a.vadd16("vi0", "vi1", "vi2")
        a.nop(2)

    a.vxor("vi4", "vi4", "vi4")
    a.nop(2)
    rows(a, "seek_round", [SEEK_FOLD], SEEK_FOLD + SYMBOL * 4, copy, SEEK_BOX // 16)
    by = 1
    while by < SEEK_BOX:
        rows(a, f"seek_box{by}", [SEEK_FOLD, SEEK_FOLD + 4 * by], SEEK_FOLD, both, (SYMBOL + SEEK_BOX) // 16)
        by *= 2

    # The largest: a5 its square, a6 where, a9 the sum; a7 all of them
    a.mov32_r(SEEK_FOLD, 3)
    for reg, v in ((5, 0xFFFFFFFF), (6, 0), (7, 0), (8, 0), (9, 0)):
        a.mov32_d(v, reg)
    repeat(a, SYMBOL, "seek_most")
    a.ldw(3, 2, post_inc=True)
    a.nop(4)
    a.mpy(2, False, 2, False, 10)
    a.mpy(2, True, 2, True, 11)
    a.nop(6)
    a.add(10, 11, 10)
    a.nop(5)
    a.shift(10, -10, 10, logical=True)
    a.nop(5)
    a.add(7, 10, 7)
    a.sub(5, 10, 11)
    a.sub(10, 5, 12)
    a.sub(8, 6, 13)
    a.sub(2, 9, 14)
    a.nop(5)
    a.shift(11, -31, 11)                # all ones: larger
    a.nop(5)
    for d in (12, 13, 14):
        a.band(11, d)
    a.nop(5)
    a.add(5, 12, 5)
    a.add(6, 13, 6)
    a.add(9, 14, 9)
    a.add_imm(8, 1, 8)
    a.nop(4)
    a.label("seek_most")
    a.nop(1)
    a.nop(5)
    a.shift(9, 16, 10)
    a.shift(9, -16, 11)
    a.nop(5)
    a.shift(10, -16, 10)
    a.nop(5)
    for reg, i in ((5, SEEK_BEST), (6, SEEK_AT), (7, SEEK_ALL), (10, SEEK_RE), (11, SEEK_IM)):
        store(a, reg, num(i))


def emit_soft_symbol(a: ca.CevaAsm) -> None:
    """The symbol transformed last (its bins at FFT_OUT, its place in the cycle of 35 in a4) to a row of soft values, or into
    the channel. MB_K and NUM_AT go on by one."""
    def copy() -> None:
        a.vxor("vi3", "vi0", "vi2")
        a.nop(2)

    def up() -> None:
        a.vshiftw("vi0", 0, "vi2", logical=True)
        a.nop(3)

    num = lambda i: NUM + 4 * i
    # The used tones, -216..-1 and 1..216, side by side, shifted up; symbol 0 first as it is
    load(a, MB_K, 2)
    load(a, UP, 0)
    a.sub_imm(2, 1, 3)
    a.shift(0, -31, 4)
    a.nop(5)
    a.shift(3, -31, 3)                  # all ones for symbol 0, or if it is to go down
    a.nop(5)
    a.bor(4, 3)
    a.nop(5)
    a.band(0, 3)
    a.nop(5)
    a.sub(0, 3, 0)
    a.nop(5)
    a.vmova_a0_vc0()
    for part, (first, at) in enumerate(((512 - 216, 0), (1, 216))):
        load(a, FFT_OUT, 2)
        a.mov32_d(first * 4, 3)
        a.nop(5)
        a.add(2, 3, 2)
        a.nop(5)
        a.mov_d_to_r(0, 2)
        a.mov32_r(TONES + at * 4, 2)
        a.nop(3)
        a.mov32_r(64, "s0")
        a.mov32_d(6, 1)
        a.nop(7)
        a.mov_lci0(1)
        a.nop(3)
        a.bkrep(f"tones{part}_end")
        a.vlddw(0, "vi0", mode="s0")
        a.vlddw(0, "vi1", mode="s0")
        a.vshiftw("vi0", 0, "vi2", logical=True)
        a.vshiftw("vi1", 0, "vi3", logical=True)
        a.nop(2)
        a.vstdw("vi2", 2, mode="s0")
        a.label(f"tones{part}_end")
        a.vstdw("vi3", 2, mode="s0")
        a.nop(2)
    load(a, MB_K, 2)
    a.cmp_eq_zero(2, pr=0)
    a.nop(3)
    a.br("peak", cc="pr0")
    a.nop(2)
    a.label("maybe_down")
    load(a, UP, 0)
    a.shift(0, -31, 3)
    a.nop(5)
    a.cmp_eq_zero(3, pr=0)
    a.nop(3)
    a.br("scaled", cc="pr0")
    a.nop(4)
    a.vmova_a0_vc0()
    a.nop(3)

    def down() -> None:
        a.vshiftw("vi0", 0, "vi2")
        a.nop(3)

    rows(a, "down", [TONES], TONES, down)
    a.br("scaled")
    a.nop(4)

    # Symbol 0: its highest bit goes to bit 12
    a.label("peak")
    emit_highest(a, "seen", TONES, ROW_VECS, 4096, 2)
    store(a, 7, UP)
    a.shift(7, -31, 3)
    a.nop(5)
    a.cmp_eq_zero(3, pr=0)
    a.nop(3)
    a.br("up", cc="pr0")
    a.nop(2)
    a.br("maybe_down")
    a.nop(4)
    a.label("up")
    load(a, UP, 0)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    rows(a, "scale", [TONES], TONES, up)
    a.label("scaled")
    load(a, MB_K, 2)
    a.sub_imm(2, 3, 3)
    a.nop(5)
    a.shift(3, -31, 3)
    a.nop(5)
    a.cmp_eq_zero(3, pr=0)
    a.nop(3)
    a.br("data", cc="pr0")
    a.nop(4)

    # Header: into step with symbol 0's window; symbol 0 also times its own signs
    def product(label: str, src: int, by: int | None, dst: int | None) -> None:
        a.mov32_r(src, 0)
        if dst is not None:
            a.mov32_r(dst, 2)
        times_rows(a, label, by)

    a.mov32_d(35, 3)
    load(a, MB_A0 + 16, 4)
    a.mov32_d(TAB_LEAD, 5)
    a.nop(5)
    a.mpy(2, False, 3, False, 6)
    a.nop(6)
    a.add(4, 6, 4)
    a.nop(5)
    a.shift(4, 2, 4)
    a.nop(5)
    a.add(4, 5, 4)
    a.nop(5)
    a.mov_d_to_r(4, 4)
    a.nop(4)
    a.ldw(4, 0)
    a.nop(4)
    fill(a, 0, "vi9")
    load(a, MB_K, 2)
    a.mov32_d(HEAD_STEP, 3)
    a.mov32_d(HEAD, 5)
    a.nop(6)
    a.mpy(2, False, 3, False, 6)
    a.nop(6)
    a.add(5, 6, 5)
    a.nop(5)
    a.mov_d_to_r(2, 5)
    a.nop(4)
    product("lead", TONES, None, None)
    load(a, MB_K, 2)
    a.cmp_eq_zero(2, pr=0)
    a.cmp_eq_imm4(2, 2, pr=1)
    a.nop(3)
    a.br("head0", cc="pr0")
    a.nop(2)
    a.br("head2", cc="pr1")
    a.nop(2)
    a.br("symbol_done")
    a.nop(4)
    a.label("head0")
    a.mov32_d(0, 2)
    a.nop(5)
    store(a, 2, RATE_AT)
    a.br("symbol_done")
    a.nop(4)

    # The channel by symbol 0 tells the other two's signs, then all three together give it again
    a.label("head2")
    a.mov32_d(0, 2)
    a.nop(5)
    store(a, 2, TRY)
    store(a, 2, CHAN + ROW)             # (behind its last tone)
    a.label("head_try")
    load(a, SIGNS, 5)
    a.nop(1)
    pointer(a, 1, TAB_SYM0, 5, ROW)
    product("signs", HEAD, 0, SIGNED)
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    rows(a, "sum0", [SIGNED], SUM, copy)
    emit_smooth(a, "chan0", CHAN0)
    a.vmovi(16, 0)
    a.vmovi(-31, 1)
    a.nop(3)

    def add_signed() -> None:
        a.vlddw(3, "vi4", mode="s0")
        a.vmpyxp_conj("vi0", "vi1", "vi5")
        a.nop(4)
        a.vshift("vi5", 0, "vi5")
        a.nop(3)
        a.vshift("vi5", 1, "vi5")
        a.nop(3)
        a.vxor("vi0", "vi5", "vi6")
        a.nop(2)
        a.vsub16("vi6", "vi5", "vi6")
        a.nop(2)
        a.vadd16("vi4", "vi6", "vi2")
        a.nop(2)

    for sym in (1, 2):
        a.mov32_r(SUM, 3)
        rows(a, f"sum{sym}", [HEAD + sym * HEAD_STEP, CHAN0], SUM, add_signed)
    emit_smooth(a, "chan", CHAN)
    for sym in range(3):
        product(f"said{sym}", HEAD + sym * HEAD_STEP if sym else SIGNED, CHAN, SAID + sym * ROW)

    def slope() -> None:
        a.vmpyxp_conj("vi1", "vi0", "vi2")
        a.nop(4)

    def power() -> None:
        a.vmpyxp_conj("vi0", "vi0", "vi2")
        a.nop(4)

    def size() -> None:
        a.vshiftw("vi0", 2, "vi1")
        a.nop(3)
        a.vxor("vi0", "vi1", "vi2")
        a.nop(2)
        a.vsub16("vi2", "vi1", "vi2")
        a.nop(2)

    emit_sums(a, "slope", [CHAN, CHAN + 4], slope)
    store(a, 4, num(NUM_SLOPE))
    store(a, 5, num(NUM_SLOPE + 1))
    emit_sums(a, "power", [CHAN], power)
    store(a, 4, num(NUM_POWER))
    a.vmovi(-15, 2)
    emit_sums(a, "size", [SAID], size)
    a.add(4, 5, 4)
    a.nop(5)
    store(a, 4, num(NUM_ALL))
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    emit_sums(a, "along", [SAID], copy)
    store(a, 4, num(NUM_ALONG))

    # Is it that symbol 0? If it is not clear the other signs, and then the ones that fit better
    load(a, num(NUM_ALL), 5)
    load(a, TRY, 6)
    a.nop(1)
    a.cmp_eq_zero(6, pr=0)
    a.cmp_eq_imm4(6, 1, pr=1)
    a.nop(3)
    a.br("try_first", cc="pr0")
    a.nop(4)
    a.br("try_other", cc="pr1")
    a.nop(4)
    jump(a, "head_known")
    a.label("try_first")
    a.shift(4, 2, 7)
    a.shift(5, 2, 8)
    a.nop(5)
    a.add(4, 7, 7)
    a.nop(5)
    a.sub(8, 7, 7)                      # below 0: sure
    a.nop(5)
    if_negative(a, 7, "head_known", 8)
    a.shift(4, -9, 4)
    a.shift(5, -9, 5)
    a.nop(5)
    store(a, 4, ALONG1)
    store(a, 5, ALL1)
    a.label("try_signs")
    load(a, SIGNS, 2)
    load(a, TRY, 6)
    a.mov32_d(1, 3)
    a.nop(5)
    a.bxor(3, 2)
    a.add(6, 3, 6)
    a.nop(5)
    store(a, 2, SIGNS)
    store(a, 6, TRY)
    jump(a, "head_try")
    a.label("try_other")
    load(a, ALONG1, 7)
    load(a, ALL1, 8)
    a.shift(4, -9, 4)
    a.shift(5, -9, 5)
    a.nop(5)
    a.mpy(4, False, 8, False, 9)
    a.mpy(7, False, 5, False, 10)
    a.nop(6)
    a.sub(9, 10, 9)
    a.nop(5)
    if_negative(a, 9, "try_signs", 10)
    a.label("head_known")
    load(a, SIGNS, 2)
    a.nop(1)
    store(a, 2, num(NUM_SIGNS))
    emit_rate(a)
    a.br("symbol_done")
    a.nop(4)

    # Data: times the channel's conjugate, then times that of the pilots' sum
    a.label("data")
    product("by_chan", TONES, CHAN, TONES)
    load(a, MB_K, 2)
    a.mov32_d(24 * 4, 3)
    a.mov32_d(PILOTS - 3 * 24 * 4, 5)
    a.nop(6)
    a.mpy(2, False, 3, False, 6)
    a.nop(6)
    a.add(5, 6, 5)
    a.nop(5)
    a.mov_d_to_r(0, 5)
    a.mov32_d(TONES, 7)
    for d in (2, 3, 4, 5):
        a.mov32_d(0, d)
    a.mov32_d(5, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep("pilots_end")
    for d in (8, 9, 10, 11):
        a.ldw(0, d, post_inc=True)
    a.nop(4)
    for d in (8, 9, 10, 11):
        a.shift(d, -16, d + 4, logical=True)
    a.nop(5)
    for d in (12, 13, 14, 15):
        a.add(7, d, d)
    a.nop(5)
    for i in range(4):
        a.mov_d_to_r(4 + i, 12 + i)
    a.nop(4)
    for i in range(4):
        a.ldw(4 + i, 12 + i)
    a.nop(4)
    for i in range(4):                  # two pairs of sums by turns: a sum is ready after 5
        if i == 2:
            a.nop(3)
        if i == 3:
            a.label("pilots_end")
        re, im = ((4, 5), (2, 3))[i % 2]
        a.pkt(ca.enc_mac(12 + i, False, 8 + i, False, re, unit=0), ca.enc_mac(12 + i, True, 8 + i, False, im, unit=1))
    a.nop(6)
    a.add(4, 2, 4)
    a.add(5, 3, 5)
    a.nop(5)
    load(a, NUM_AT, 2)
    a.nop(5)
    a.mov_d_to_r(1, 2)
    a.nop(5)
    a.stw(4, 1, post_inc=True)
    a.nop(2)
    a.stw(5, 1, post_inc=True)
    a.shift(4, -4, 4)
    a.shift(5, -4, 5)
    a.mov32_d(0, 14)
    a.nop(5)
    a.mov_a_to_a(12, 4)                 # a12, a13: as it is, a14: how often it is doubled
    a.mov_a_to_a(13, 5)
    a.shift(4, -31, 6)
    a.shift(5, -31, 7)
    a.nop(5)
    a.bxor(4, 6)
    a.bxor(5, 7)
    a.nop(5)
    a.bor(7, 6)                         # a6: the bits either has
    a.mov32_d(8192, 7)
    a.nop(5)
    for _ in range(6):
        a.sub(6, 7, 8)
        a.nop(5)
        a.shift(8, -31, 8)
        a.nop(5)
        a.sub(14, 8, 14)
        for d in (4, 5, 6):
            a.mov_a_to_a(9 + d - 4, d)
        a.nop(5)
        for d in (9, 10, 11):
            a.band(8, d)
        a.nop(5)
        for d in (4, 5, 6):
            a.add(d, 9 + d - 4, d)
        a.nop(5)
    a.mov32_d(0xFFFF, 7)
    a.shift(5, 16, 5)
    a.nop(5)
    a.band(7, 4)
    a.nop(5)
    a.bor(5, 4)
    a.nop(5)
    a.stw(4, 1)
    a.nop(2)
    fill(a, 4, "vi9")

    # Kept for the error correction: row k - 3, or k - 15 in the burst's other half
    load(a, MB_K, 2)
    a.nop(1)
    a.sub_imm(2, 15, 3)
    a.mov32_d(12, 5)
    a.nop(5)
    a.shift(3, -31, 4)                  # all ones in the first half
    a.nop(5)
    a.band(4, 5)
    a.add_imm(4, 1, 6)
    a.nop(5)
    a.add(3, 5, 5)
    store(a, 6, WORDS.half)
    a.mov32_d(0xFFFF, 7)
    a.shift(13, 16, 13)
    a.nop(5)
    a.band(7, 12)
    a.nop(5)
    a.bor(13, 12)
    a.mov_a_to_a(9, 14)                 # (pointer() needs a14)
    pointer(a, 0, INFO, 5, 8)
    a.nop(2)
    a.stw(12, 0, post_inc=True)
    a.nop(2)
    a.stw(9, 0)
    a.nop(2)
    pointer(a, 2, KEEP, 5, ROW)
    product("keep", TONES, None, None)
    load(a, HALF_ROWS, 2)
    a.mov32_d(0, 6)
    a.nop(5)
    a.sub(6, 5, 6)
    a.nop(5)
    a.shift(6, -31, 6)
    a.nop(5)
    a.band(6, 2)
    a.nop(5)
    a.add_imm(2, 1, 2)
    a.nop(5)
    store(a, 2, HALF_ROWS)
    a.sub_imm(2, 12, 2)
    a.nop(5)
    a.cmp_eq_zero(2, pr=0)
    load(a, RATE_AT, 2)
    load(a, TAB_MAPS, 3)
    a.br("half_done", cc="pr0")
    a.nop(4)
    a.br("symbol_done")
    a.nop(4)
    a.label("half_done")
    a.cmp_eq_zero(2, pr=0)
    a.cmp_eq_zero(3, pr=1)
    a.nop(3)
    a.br("symbol_done", cc="pr0")
    a.nop(4)
    a.br("symbol_done", cc="pr1")
    a.nop(4)
    store(a, 2, WORDS.rate)
    store(a, 3, WORDS.maps)
    words_kernel.emit_words(a, WORDS, "dma_in")

    a.label("symbol_done")
    for cell, step in ((NUM_AT, 12), (MB_K, 1)):
        load(a, cell, 2)
        a.mov32_d(step, 3)
        a.nop(5)
        a.add(2, 3, 2)
        a.nop(5)
        store(a, 2, cell)


def emit_rate(a: ca.CevaAsm) -> None:
    """The burst's rate from its header: the one whose signs the marked tones follow best, by the sum of their sizes."""
    a.mov32_r(TAB_MARKS, 0)
    a.mov32_d(SAID + ROW, 7)
    a.mov32_d(0xFFFF, 15)
    sums = (4, 5, 6, 3, 14)
    for d in sums:
        a.mov32_d(0, d)
    a.mov32_d(MARKS - 1, 1)
    a.nop(8)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep("marks_end")
    a.ldw(0, 8, post_inc=True)
    a.nop(5)
    a.mov_a_to_a(10, 8)
    a.nop(5)
    a.band(15, 10)
    a.nop(5)
    a.add(7, 10, 10)
    a.nop(5)
    a.mov_d_to_r(1, 10)
    a.nop(4)
    a.ldw(1, 11)
    a.nop(5)
    a.shift(11, 16, 11)
    a.nop(5)
    a.shift(11, -16, 11)
    a.nop(5)
    for i, d in enumerate(sums):        # the sum + x, or - x where the rate's bit is set
        a.shift(8, 15 - i, 12)
        a.mov_a_to_a(13, 11)
        a.nop(5)
        a.shift(12, -31, 12)
        a.nop(5)
        a.band(12, 13)
        a.add(d, 11, d)
        a.nop(5)
        a.sub(d, 13, d)
        a.nop(5)
        a.sub(d, 13, d)
        a.nop(4)
    a.label("marks_end")
    a.nop(1)
    a.nop(5)
    # a4 = the best so far, a2 = its number
    a.mov32_d(1, 2)
    a.nop(5)
    for i in range(1, len(sums)):
        a.sub(4, sums[i], 8)
        a.mov32_d(1 + i, 9)
        a.nop(5)
        a.mov_a_to_a(10, 8)
        a.shift(8, -31, 8)              # all ones: this one is better
        a.sub(9, 2, 9)
        a.nop(5)
        a.band(8, 10)
        a.band(8, 9)
        a.nop(5)
        a.sub(4, 10, 4)
        a.add(2, 9, 2)
        a.nop(5)
    store(a, 2, RATE_AT)


def emit_reply(a: ca.CevaAsm) -> None:
    """The tones are the same value or its opposite. Put in backwards (carrier f at bin -f), the transform is the inverse one."""
    load_arg(a, 0, 0)
    a.mov32_d(REPLY_MSG, 1)
    a.mov32_d(REPLY_WORDS * 4, 2)
    dma(a, "dma_in")
    load_arg(a, 2, 0)
    a.mov32_d(REPLY_TURNS, 1)
    a.mov32_d(SYMBOL * 4, 2)
    dma(a, "dma_in")
    a.mov32_d(0, 0)
    a.mov32_r(REPLY_IN, 1)
    a.mov32_r(64, "s0")
    a.nop(5)
    fill(a, 0, "vi0")
    a.nop(3)
    for _ in range(32):
        a.vstdw("vi0", 1, mode="s0")
    a.nop(3)
    load(a, REPLY_MSG, 5)
    load(a, REPLY_MSG + 4, 6)
    a.mov32_r(REPLY_MSG + 8, 1)
    a.mov32_r(REPLY_IN + 4, 2)
    a.nop(3)
    for word in range(REPLY_TONES // 27):
        if word == REPLY_TONES // 54:
            a.mov32_r(REPLY_IN + (512 - REPLY_TONES // 2) * 4, 2)
        a.mov32_d(26, 2)
        a.ldw(1, 0, post_inc=True)
        a.nop(7)
        a.mov_lci0(2)
        a.nop(3)
        a.bkrep(f"reply_tones_{word}")
        a.shift(0, -31, 7)              # all ones for the opposite
        a.shift(0, 1, 0)
        a.nop(4)
        a.band(6, 7)
        a.nop(5)
        a.add(7, 5, 7)
        a.nop(5)
        a.label(f"reply_tones_{word}")
        a.stw(7, 2, post_inc=True)
        a.nop(2)
    a.nop(4)
    a.mov32_d(REPLY_IN, 0)
    a.mov32_d(REPLY_SYM + REPLY_CP * 4, 1)
    a.nop(5)
    store(a, 0, FFT_ARG)
    store(a, 1, FFT_OUT)
    kern.emit_fourstep_fft_body(a, FFT512, FFT_TABLES, FFT_ARG, FFT_OUT, 0)
    a.mov32_r(REPLY_SYM + SYMBOL * 4 - REPLY_CP * 4, 0)
    a.mov32_r(REPLY_SYM, 1)
    a.mov32_r(64, "s0")
    a.nop(5)
    for _ in range(REPLY_CP * 4 // 64):
        a.vlddw(0, "vi0", mode="s0")
        a.nop(1)
        a.vstdw("vi0", 1, mode="s0")
    a.nop(3)
    a.mov32_d(REPLY_SYM, 0)
    a.mov32_d(REPLY_TURNS, 1)
    dma(a, "reply_turn")
    a.mov32_d(REPLY_SYM, 0)
    load_arg(a, 1, 1)
    a.mov32_d(SYMBOL * 4, 2)
    dma(a, "dma_out")


def load_arg(a: ca.CevaAsm, i: int, areg: int) -> None:
    a.mov32_r(MB_A0 + 4 * i, 4)
    a.nop(2)
    a.ldw(4, areg)


def dma(a: ca.CevaAsm, sub: str) -> None:
    a.nop(4)
    a.call_label(sub)
    a.nop(2)


def build() -> tuple[bytes, bytes, ca.CevaAsm, list[int], list[int]]:
    boot, boot_words = kern.build_clean_bootstrap(boot_addr=BOOT_BASE, stage_addr=STAGE_BASE, entry_pmem=ENTRY)
    a = ca.CevaAsm(PMEM_BASE)
    a.pad_to(ENTRY)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(3)
    a.mov32_r(COEF_ONCE, 0)
    a.mov32_r(COEF, 1)
    a.mov32_r(64, "s0")
    a.mov32_d(PHASES * TAPS - 1, 2)
    a.nop(8)
    a.mov_lci0(2)
    a.nop(3)
    a.bkrep("coef_end")
    a.ldw(0, 0, post_inc=True)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    a.vfill(0, "vi0")
    a.nop(2)
    a.label("coef_end")
    a.vstdw("vi0", 1, mode="s0")
    a.nop(2)
    a.mov32_r(MB_OP, 0)
    a.mov32_r(MB_JOBS, 1)
    a.mov32_r(MB_MAGIC, 2)
    a.mov32_d(0, 0)
    a.mov32_d(MAGIC, 1)
    a.nop(4)
    a.stw(0, 0)
    a.stw(0, 1)
    a.nop(2)
    store(a, 0, SIGNS)
    store(a, 0, MB_COMB)
    for v, cell in ((0x3FF, MB_MEAN_OF), (MEAN_BY // 10, MB_MEAN_BY)):
        a.mov32_d(v, 0)
        store(a, 0, cell)
    a.mov32_d(0, 0)
    a.nop(2)
    a.mov32_r(MB_MAGIC, 2)
    a.nop(2)
    a.stw(1, 2)

    a.label("idle")
    a.mov32_r(MB_OP, 4)
    a.nop(2)
    a.ldw(4, 1)
    a.nop(4)
    a.cmp_eq_zero(1, pr=0)
    for op, _ in OPS.items():
        assert op < 4
        a.cmp_eq_imm4(1, op, pr=op)
    a.nop(2)
    a.br("idle", cc="pr0")
    a.nop(1)
    for op, name in OPS.items():
        a.br(name, cc=f"pr{op}")
        a.nop(1)
    a.cmp_eq_imm4(1, OP_GATHER, pr=0)
    a.nop(3)
    a.br("op_gather", cc="pr0")
    a.nop(1)
    a.cmp_eq_imm4(1, OP_GATHER4, pr=0)
    a.nop(3)
    a.br("op_gather4", cc="pr0")
    a.nop(1)
    a.cmp_eq_imm4(1, OP_REPLY, pr=0)
    a.nop(3)
    a.br("op_reply", cc="pr0")
    a.nop(1)
    a.br("op_bins")                     # OP_SEEK
    a.nop(2)

    a.label("op_reply")
    emit_reply(a)
    a.br("done")
    a.nop(2)

    def fetch() -> None:                # a0 = the block in the ring
        a.mov32_r(IQ + RING_BLOCK // 2 - HIST * 4, 0)
        a.mov32_r(IQ - HIST * 4, 1)
        a.mov32_r(64, "s0")
        a.nop(3)
        for _ in range(HIST * 4 // 64):
            a.vlddw(0, "vi0", mode="s0")
            a.nop(1)
            a.vstdw("vi0", 1, mode="s0")
        a.nop(2)
        load_arg(a, 0, 0)
        a.mov32_d(RAW, 1)
        a.mov32_d(RING_BLOCK, 2)
        dma(a, "dma_in")
        a.call_label("pick_ring")
        a.nop(2)

    # a1/a2 = where its first N0 and last N1 bytes of samples go
    a.label("op_ring_block")
    fetch()
    a.mov32_d(IQ, 0)
    load_arg(a, 1, 1)
    a.mov32_d(N0, 2)
    dma(a, "dma_out")
    a.mov32_d(IQ + N0, 0)
    load_arg(a, 2, 1)
    a.mov32_d(N1, 2)
    dma(a, "dma_out")
    a.br("done")
    a.nop(2)

    # a0 = the block in the ring, with two antennas' samples in turn
    a.label("op_gather")
    fetch()
    a.call_label("pick_second")
    a.nop(2)
    emit_measure(a)
    a.br("done")
    a.nop(2)

    # a0 = the block in the ring, 4 antennas packed 4x8-bit (89,600 B)
    a.label("op_gather4")
    a.mov32_r(IQ + RING_BLOCK // 2 - HIST * 4, 0)
    a.mov32_r(IQ - HIST * 4, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for _ in range(HIST * 4 // 64):
        a.vlddw(0, "vi0", mode="s0")
        a.nop(1)
        a.vstdw("vi0", 1, mode="s0")
    a.nop(2)
    load_arg(a, 0, 0)
    a.mov32_d(RAW, 1)
    a.mov32_d(RING_BLOCK, 2)
    dma(a, "dma_in")
    emit_measure4(a)
    a.br("done")
    a.nop(2)

    def resample(name: str) -> None:    # a0 = the block in the ring; 350 vectors to OUT
        load(a, MB_COMB, 1)
        if_zero(a, 1, f"{name}_one")
        a.cmp_eq_imm4(1, 2, pr=0)
        a.nop(3)
        a.br(f"{name}_four", cc="pr0")
        a.nop(2)
        a.call_label("combine")
        a.nop(2)
        jump(a, f"{name}_x8")
        a.label(f"{name}_four")
        a.call_label("combine4")
        a.nop(2)
        jump(a, f"{name}_x8")
        a.label(f"{name}_one")
        fetch()
        a.call_label("times8")
        a.nop(2)
        a.label(f"{name}_x8")
        a.nop(2)
        a.mov32_r(OUT, 2)
        for piece in range(RING_BLOCK // 8 // PIECE):
            a.mov32_r(OUT + piece * PHASES * 64, 12)    # g4: the transpose needs r0..r6
            a.mov32_d(X8 + (piece * PIECE - 48) * 4, 0)
            a.mov32_d(ROWS, 1)
            a.mov32_d(1, 2)
            a.mov32_d(8, 3)
            a.mov32_d(STEP * 4, 4)
            a.mov32_d(64, 5)
            dma(a, "sub_transpose_vtrans")
            a.adds_r(12, 0, 2)
            a.nop(3)
            a.call_label("fir")
            a.nop(2)

    # a1 = where the 5,600 samples at 5.6 MS/s go
    a.label("op_resample")
    resample("resample")
    a.mov32_d(OUT, 0)
    load_arg(a, 1, 1)
    a.mov32_d(OUT_BYTES, 2)
    dma(a, "dma_out")
    a.br("done")
    a.nop(2)

    # a1 = where the bins go, a2 = first sample of the first window in this block (from -TIME_HIST), a3 = how many symbols,
    # a4 = that window's place in the cycle of 35
    a.label("op_bins")
    resample("bins")
    a.call_label("less_mean")
    a.nop(2)
    a.mov32_r(TIME + 5600 * 4, 0)
    a.mov32_r(TIME, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for _ in range(TIME_HIST * 4 // 64):
        a.vlddw(0, "vi0", mode="s0")
        a.nop(1)
        a.vstdw("vi0", 1, mode="s0")
    a.nop(2)
    # A piece's 35 rows of 16 lanes to 16 runs of 35. The last tile writes 13 words too many a run: it goes first.
    for piece in range(RING_BLOCK // 8 // PIECE):
        for row, tiles in ((32, 1), (0, 2)):
            a.mov32_d(OUT + (piece * PHASES + row) * 64, 0)
            a.mov32_d(TIME + (TIME_HIST + piece * PHASES * LANES + row) * 4, 1)
            a.mov32_d(tiles, 2)
            a.mov32_d(1, 3)
            a.mov32_d(64, 4)
            a.mov32_d(PHASES * 4, 5)
            dma(a, "sub_transpose_vtrans")
    load_arg(a, 3, 1)
    a.nop(5)
    a.cmp_eq_zero(1, pr=0)
    a.nop(3)
    a.br("no_bins", cc="pr0")
    a.nop(2)
    load_arg(a, 2, 0)
    a.mov32_d(TIME + TIME_HIST * 4, 2)
    a.mov32_d(BINS, 3)
    a.nop(5)
    a.shift(0, 2, 0)
    a.nop(5)
    a.add(0, 2, 0)
    a.mov32_r(FFT_IN, 4)
    a.mov32_r(FFT_OUT, 5)
    a.mov32_r(FFT_LEFT, 6)
    a.nop(5)
    a.stw(0, 4)
    a.stw(3, 5)
    a.stw(1, 6)
    a.nop(2)
    for cell, at in ((NUM_AT, NUM), (WORDS.result, 0)):
        a.mov32_d(at, 2)
        store(a, 2, cell)

    a.label("bins_loop")                # a4 = the window's place in the cycle, kept in the mailbox
    a.mov32_r(FFT_IN, 4)
    a.nop(2)
    a.ldw(4, 0)
    load_arg(a, 4, 1)
    a.mov32_d(TURN, 2)
    a.nop(5)
    a.shift(1, 2, 1)
    a.nop(5)
    a.add(1, 2, 1)
    dma(a, "turn")
    # For soft values the transform begins at the symbol, 16 samples on: those before it are the same as its last
    a.mov32_r(TURNED, 0)
    a.mov32_r(TURNED + 2048, 1)
    a.nop(3)
    a.vlddw(0, "vi0")
    a.nop(2)
    a.vstdw("vi0", 1)
    load(a, MB_SOFT, 1)
    a.mov32_d(TURNED, 0)
    a.nop(5)
    a.add(0, 1, 0)
    a.nop(5)
    store(a, 0, FFT_ARG)
    kern.emit_fourstep_fft_body(a, FFT512, FFT_TABLES, FFT_ARG, FFT_OUT, 0)
    load(a, MB_SOFT, 1)
    a.cmp_eq_zero(1, pr=0)
    a.nop(3)
    a.br("bins_next", cc="pr0")
    a.nop(4)
    emit_soft_symbol(a)
    a.label("bins_next")
    # on to the next symbol
    a.mov32_r(FFT_IN, 4)
    a.mov32_r(FFT_OUT, 5)
    a.mov32_r(MB_A0 + 16, 6)
    a.mov32_r(FFT_LEFT, 7)
    a.nop(2)
    a.ldw(4, 0)
    a.ldw(5, 1)
    a.ldw(6, 2)
    a.ldw(7, 3)
    a.mov32_d(SYMBOL * 4, 4)
    a.mov32_d(2048, 5)
    a.mov32_d(35 - SYMBOL % 35, 6)
    a.nop(5)
    a.add(0, 4, 0)
    a.add(1, 5, 1)
    a.sub(2, 6, 2)                      # the place goes on by 544, less a cycle if it is past one
    a.sub_imm(3, 1, 3)
    a.nop(5)
    a.shift(2, -31, 7)                  # all ones if below 0
    a.mov32_d(35, 8)
    a.nop(5)
    a.band(7, 8)
    a.nop(5)
    a.add(2, 8, 2)
    a.stw(0, 4)
    a.stw(1, 5)
    a.stw(3, 7)
    a.nop(4)
    a.stw(2, 6)
    a.cmp_eq_zero(3, pr=0)
    a.nop(3)
    a.br("bins_out", cc="pr0")
    a.nop(2)
    a.br("bins_loop")
    a.nop(4)
    a.label("bins_out")
    load(a, MB_SOFT, 1)
    a.cmp_eq_zero(1, pr=0)
    a.nop(3)
    a.br("only_bins", cc="pr0")
    a.nop(4)
    a.mov32_d(WORDS.result, 0)
    load_arg(a, 1, 1)
    a.mov32_d(WORDS_AT, 2)
    a.nop(5)
    a.add(1, 2, 1)
    a.mov32_d(WORDS_BYTES, 2)
    a.nop(3)
    dma(a, "dma_out")
    load(a, UP, 1)
    a.nop(1)
    store(a, 1, NUM + 4 * NUM_UP)
    store(a, 1, NUM + 4 * NUM_END)      # (for the bridge: the job is done)
    a.mov32_d(NUM, 0)
    load_arg(a, 1, 1)
    a.mov32_d(NUM_BYTES, 2)
    a.nop(5)
    dma(a, "dma_out")
    a.br("done")
    a.nop(4)
    a.label("only_bins")
    a.mov32_d(BINS, 0)
    load_arg(a, 1, 1)
    load_arg(a, 3, 2)
    a.nop(5)
    a.shift(2, 11, 2)
    dma(a, "dma_out")
    a.br("done")
    a.nop(2)

    a.label("no_bins")
    load(a, MB_OP, 1)
    a.sub_imm(1, OP_SEEK, 1)
    a.nop(5)
    if_zero(a, 1, "seek")
    jump(a, "done")
    a.label("seek")
    emit_seek(a)
    a.mov32_d(SEEK_NUM, 0)
    load_arg(a, 1, 1)
    a.mov32_d(SEEK_WORDS * 4, 2)
    a.nop(5)
    dma(a, "dma_out")

    a.label("done")
    a.mov32_r(MB_JOBS, 4)
    a.mov32_r(MB_OP, 1)
    a.nop(2)
    a.ldw(4, 1)
    a.nop(4)
    a.add_imm(1, 1, 1)
    a.mov32_d(0, 0)
    a.nop(5)
    a.stw(1, 4)
    a.nop(2)
    a.stw(0, 1)
    a.nop(2)
    a.br("idle")
    a.nop(4)

    kern.emit_sub_ddma(a, is_out=False, label="dma_in")
    kern.emit_sub_ddma(a, is_out=True, label="dma_out")
    emit_sub_pick_even(a, "pick_ring", RAW, IQ, RING_BLOCK)
    emit_sub_pick_even(a, "pick_second", RAW + 4, RAW, RING_BLOCK)     # it writes behind what it has read
    a.label("combine")
    emit_combine(a)
    a.ret()
    a.nop(2)
    a.label("combine4")
    emit_combine4(a)
    a.ret()
    a.nop(2)
    emit_sub_unpack4_q(a)
    emit_sub_seen_clip_mean1(a)
    emit_sub_shift_all4(a)
    emit_sub_pow1(a)
    emit_sub_cross1(a)
    emit_sub_times8(a, "times8", IQ - HIST * 4, X8 - HIST * 4, RING_BLOCK // 2 + HIST * 4)
    kern.emit_sub_transpose_vtrans(a)
    emit_sub_fir(a, "fir")
    emit_sub_less_mean(a, "less_mean")
    emit_sub_turn(a, "turn", TURNED, 512)
    emit_sub_turn(a, "reply_turn", REPLY_SYM, SYMBOL)
    kern.emit_sub_bitrev_stage0(a, 1, "sub_stage0_v1")
    for div2 in (False, True):
        kern.emit_sub_fft_stage(a, 1, div2, f"sub_stage_v1_{'div2' if div2 else 'nosc'}")
    kern.emit_sub_twiddle_mul(a)
    kern.emit_sub_r4_stage0_v2(a, True, "sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div4")     # /2: see FFT512
    words_kernel.emit_subs(a, WORDS)
    code, words = a.finalize(align_bytes=32)
    assert len(code) < 0x3F000
    # PMEM in pieces of 4 KiB, as the stock loader does
    parts = [(1, PMEM_BASE + o, code[o:o + 4096]) for o in range(0, len(code), 4096)]
    return boot, dsp_container.pack_container(
        parts + [(2, COEF_ONCE, coef_blob()), (2, PILOTS, pilot_blob()), (2, WORDS.signs, WORDS.blob), (2, WORDS.decode, WORDS.code_blob), (2, FFT_TABLES.base_dmem, FFT_TABLES.blob)]), a, words, boot_words


class Sim(ceva_sim.CevaSim):
    """The simulator, with DMA that moves data."""

    def _exec_packet(self, idx: int, pc: int) -> int:
        self.cpm.pop(0x24, None)
        n = super()._exec_packet(idx, pc)
        assert len(self._ret_stack) <= 1, f"nested SQ.call at PC={pc:#x} (depth {len(self._ret_stack)}) clobbers hardware lr on silicon!"
        ctl = self.cpm.get(0x24)
        if ctl:
            ext, dm, size = self.cpm[0x1C], self.cpm[0x20], ctl & 0xFFFFFF
            assert ext % 16 == 0 and dm % 16 == 0 and size % 16 == 0
            src, dst = (dm, ext) if ctl >> 24 == 0x5C else (ext, dm)
            for o in range(0, size, 4):
                self.write_u32(dst + o, self.read_u32(src + o))
        return n


# size in the ring, the shift that gives, the rate (0: no code words), which of the two symbols 0 it is (2: neither)
SOFT_CASES = ((5.0, 3, 0, 1), (60.0, -1, 0, 2), (12.0, 1, 1, 0), (12.0, 1, 2, 0), (12.0, 1, 3, 1), (12.0, 1, 4, 1),
              (12.0, 1, 5, 0), (12.0, 1, 6, 0), (12.0, 1, 7, 0))


def verify(a: ca.CevaAsm, words: list[int], boot_words: list[int], image: bytes, part: int) -> None:
    """Part 0: loading, samples and bins; the others: a burst's soft values each, SOFT_CASES. Different processes can do them."""
    b = ceva_sim.CevaSim(boot_words, base_addr=BOOT_BASE, strict_timing=True, cpm_regs={0x10: 0, 0x24: 0})
    b.load_bytes(STAGE_BASE, image)
    try:
        b.run(start_addr=BOOT_BASE, max_packets=5000)
        raise AssertionError("the loader does not leave for the image")
    except ceva_sim.SimError as e:
        assert f"0x{ENTRY:08x}" in str(e), e

    idle = a.labels["idle"]
    s = Sim(words, base_addr=PMEM_BASE, strict_timing=True)
    for sec in dsp_container.parse_container(image)[0]:
        if sec.sec_type == 2:
            s.load_bytes(sec.dst_addr, sec.payload)
    s.run(start_addr=ENTRY, stop_at={idle}, max_packets=50000)
    assert s.read_u32(MB_MAGIC) == MAGIC and s.read_u32(MB_OP) == 0

    def job(op: int, *args: int) -> int:
        for i, v in enumerate(args):
            s.write_u32(MB_A0 + 4 * i, v)
        s.write_u32(MB_OP, op)
        p0, jobs = s.pkt, s.read_u32(MB_JOBS)
        nxt = s._exec_packet((idle - PMEM_BASE) // 2, idle)
        s.pkt += 1
        s.run(start_addr=PMEM_BASE + 2 * nxt, stop_at={idle}, max_packets=s.pkt + 600_000)
        assert s.read_u32(MB_OP) == 0 and s.read_u32(MB_JOBS) == jobs + 1
        return s.pkt - p0

    rnd = random.Random(1)
    src, d0, d1 = 0x732F0000 + 2 * RING_BLOCK, 0x732C0040, 0x732D0000
    if part == len(SOFT_CASES) + 1:
        verify_seek(s, job, src, d1)
        return
    if part:
        verify_soft(s, job, src, d1, *SOFT_CASES[part - 1])
        return

    def block(top: int = 2048, rest: int = 700) -> list[tuple[int, int]]:   # 12-bit samples, full scale in places
        iq = [(rnd.choice((top - 1, -top)), rnd.choice((top - 1, -top))) if k % 1000 < 40 else
              (rnd.randint(-rest, rest), rnd.randint(-rest, rest)) for k in range(RING_BLOCK // 8)]
        for k, (i, q) in enumerate(iq):
            s.write_u32(src + 8 * k, i & 0xFFFF | (q & 0xFFFF) << 16)
            s.write_u32(src + 8 * k + 4, 0xDEAD0000 | k)
        return iq

    iq = block()
    n = job(OP_RING_BLOCK, src, d0, d1)
    got = [s.read_u32(d0 + o) for o in range(0, N0, 4)] + [s.read_u32(d1 + o) for o in range(0, N1, 4)]
    assert got == [i & 0xFFFF | (q & 0xFFFF) << 16 for i, q in iq], "samples differ"
    assert s.read_u32(d0 + N0) == 0 and s.read_u32(d1 + N1) == 0 and s.read_u32(d0 - 4) == 0
    print(f"ring block: {n} packets without the DMA")

    def resampled(x: list[tuple[int, int]]) -> list[list[tuple[int, int]]]:    # [piece * 35 + output][lane]
        rows = []
        for piece in range(10):
            for p in range(PHASES):
                row = []
                for lane in range(LANES):
                    b = HIST + piece * PIECE + lane * STEP + FIRST[p]
                    sr = si = 0
                    for (i, q), (cr, ci) in zip(x[b:b + TAPS], TAPS_Q15[p]):
                        sr += (8 * i * cr + 8 * q * ci) >> 15
                        si += (8 * q * cr - 8 * i * ci) >> 15
                    row.append((sr, si))
                rows.append(row)
        return rows

    iq2 = block()
    n = job(OP_RESAMPLE, src, d1)
    at = 0
    for k, row in enumerate(resampled(iq[-HIST:] + iq2)):
        for lane, (sr, si) in enumerate(row):
            assert s.read_u32(d1 + at) == sr & 0xFFFF | (si & 0xFFFF) << 16, f"resampled: row {k} lane {lane} differs"
            at += 4
    assert at == OUT_BYTES and s.read_u32(d1 + at) == 0
    print(f"resample: {n} packets without the DMA")
    verify_combine(s, job, rnd, src, d1)
    verify_combine4(s, job, rnd, src, d1)
    before = block()
    job(OP_RESAMPLE, src, d1)
    iq2 = before
    s.write_u32(MB_SOFT, 0)
    verify_bins(s, job, block, resampled, iq2, src, d1)
    verify_reply(s, job, rnd, 0x73101870)


def verify_combine(s: Sim, job, rnd: random.Random, src: int, dst: int) -> None:
    """Three blocks: the measurement of loud, faint and full parts, and the weighted samples through the resampler."""
    s16 = lambda v: (v & 0xFFFF) - ((v & 0x8000) << 1)
    n = RING_BLOCK // 8
    before = None
    for tops in ((2047, 1023, 5, 0), (300, 40, 2047, 1), (3, 700, 60, 2047)):
        x = []
        for k in range(n):
            top = tops[k * PARTS // n]
            i, q = rnd.randint(-top - (top == 2047), top), rnd.randint(-top - (top == 2047), top)
            x.append((i, q, max(-2048, min(2047, q // 2 + rnd.randint(-9, 9))), rnd.randint(-top, top)))
            for m in range(2):
                s.write_u32(src + 8 * k + 4 * m, x[k][2 * m] & 0xFFFF | (x[k][2 * m + 1] & 0xFFFF) << 16)
        packets = job(OP_GATHER, src)
        for p in range(PARTS):
            part = [v for k, v in enumerate(x[p * n // PARTS:(p + 1) * n // PARTS]) if k % 32 < 16]
            seen, up = 0, 3
            for v in part:
                for c in v:
                    seen |= c ^ c >> 31
            while up < 9 and seen < 1024:
                up, seen = up + 1, seen * 2
            want = [up, 0, 0, 0, 0] + [sum(c) for c in zip(*part)]
            for v in part:
                a, b, c, d = (u << up for u in v)
                for m, y in enumerate((a * a + b * b, c * c + d * d, a * c + b * d, b * c - a * d)):
                    want[1 + m] += y >> 15
            got = [s.read_u32(COV + COV_BYTES * p + 4 * m) for m in range(9)]
            assert got == [w & 0xFFFFFFFF for w in want], (p, got, want)
        w = []
        for p in range(PARTS):
            r = [rnd.uniform(-1, 1) for _ in range(4)]
            size = 32000 / sum(abs(v) for v in r)
            w.append([int(v * size) for v in r] + [rnd.randint(-700, 700) for _ in range(2)])
            # Unified WEIGHTS layout: +0=less, +4=w0, +8=w1
            s.write_u32(WEIGHTS + WEIGHTS_BYTES * p, w[p][4] & 0xFFFF | (w[p][5] & 0xFFFF) << 16)
            for m in range(2):
                s.write_u32(WEIGHTS + WEIGHTS_BYTES * p + 4 + 4 * m, w[p][2 * m] & 0xFFFF | (w[p][2 * m + 1] & 0xFFFF) << 16)
        s.write_u32(MB_COMB, 1)
        more = job(OP_RESAMPLE, src, dst)
        s.write_u32(MB_COMB, 0)
        y = []
        for k, v in enumerate(x):
            a, b, c, d, *less = w[k * PARTS // n]
            i0, q0, i1, q1 = (16 * u for u in v)
            y.append((((i0 * a - q0 * b) >> 15) + ((i1 * c - q1 * d) >> 15) - less[0],
                      ((i0 * b + q0 * a) >> 15) + ((i1 * d + q1 * c) >> 15) - less[1]))
        if before:
            z = before[-HIST:] + y
            for o in range(5600):
                at = HIST + o // PHASES * STEP + FIRST[o % PHASES]
                sr = si = 0
                for (i, q), (cr, ci) in zip(z[at:at + TAPS], TAPS_Q15[o % PHASES]):
                    sr += (i * cr + q * ci) >> 15
                    si += (q * cr - i * ci) >> 15
                lane = o // PHASES % LANES + 0
                got = s.read_u32(dst + 4 * (o // (PHASES * LANES) * PHASES * LANES + o % PHASES * LANES + lane))
                assert (s16(got), s16(got >> 16)) == (s16(sr), s16(si)), f"combined: sample {o} differs"
        before = y
    print(f"two antennas: {packets} packets to gather, {more} to combine and resample, without the DMA, bit-exact")


def verify_combine4(s: Sim, job, rnd: random.Random, src: int, dst: int) -> None:
    """Three blocks of 4x8-bit packed IQ: loud, faint, full-scale clipping, and weighted sum through the resampler."""
    s16 = lambda v: (v & 0xFFFF) - ((v & 0x8000) << 1)
    n = RING_BLOCK // 8
    before = None
    for tops in ((127, 63, 2, 0), (40, 127, 15, 1), (1, 127, 30, 80)):
        x = []
        for k in range(n):
            top = tops[k * PARTS // n]
            lo = -top - (top == 127)
            row = [rnd.randint(lo, top) for _ in range(8)]
            if top == 127 and k % 5 == 0:
                row[0], row[1] = -128, 127   # force hard-rail clipping on ANT0
            x.append(tuple(row))
            w0 = (row[0] & 0xFF) | ((row[1] & 0xFF) << 8) | ((row[2] & 0xFF) << 16) | ((row[3] & 0xFF) << 24)
            w1 = (row[4] & 0xFF) | ((row[5] & 0xFF) << 8) | ((row[6] & 0xFF) << 16) | ((row[7] & 0xFF) << 24)
            s.write_u32(src + 8 * k, w0)
            s.write_u32(src + 8 * k + 4, w1)
        packets = job(OP_GATHER4, src)
        for p in range(PARTS):
            part = [v for k, v in enumerate(x[p * n // PARTS:(p + 1) * n // PARTS]) if k % 32 < 16]
            seen, up = 0, 3
            for v in part:
                for b in v:
                    c = b * 16
                    seen |= c ^ (c >> 31)
            while up < 9 and seen < 1024:
                up, seen = up + 1, seen * 2
            want = [up] + [0] * 28
            for v in part:
                vv = [b * 16 for b in v]
                xx = [c << up for c in vv]
                for i in range(8):
                    want[17 + i] += vv[i]
                    if (vv[i] ^ (vv[i] >> 31)) >= 0x07C0:
                        want[25 + (i >> 1)] += 1
                for i in range(4):
                    want[1 + i] += (xx[2 * i] * xx[2 * i] + xx[2 * i + 1] * xx[2 * i + 1]) >> 15
                for m, (i, j) in enumerate(COMB4_PAIRS):
                    want[5 + 2 * m] += (xx[2 * i] * xx[2 * j] + xx[2 * i + 1] * xx[2 * j + 1]) >> 15
                    want[5 + 2 * m + 1] += (xx[2 * i + 1] * xx[2 * j] - xx[2 * i] * xx[2 * j + 1]) >> 15
            got = [s.read_u32(COV + COV4_BYTES * p + 4 * m) for m in range(29)]
            assert got == [w & 0xFFFFFFFF for w in want], (p, [(m, got[m], want[m] & 0xFFFFFFFF) for m in range(29) if got[m] != (want[m] & 0xFFFFFFFF)])
        w = []
        for p in range(PARTS):
            r = [rnd.uniform(-1, 1) for _ in range(8)]
            size = 24000 / sum(abs(v) for v in r)
            wp = [int(v * size) for v in r] + [rnd.randint(-700, 700) for _ in range(2)]
            w.append(wp)
            s.write_u32(WEIGHTS + WEIGHTS_BYTES * p, (wp[8] & 0xFFFF) | ((wp[9] & 0xFFFF) << 16))
            for m in range(4):
                s.write_u32(WEIGHTS + WEIGHTS_BYTES * p + 4 + 4 * m, (wp[2 * m] & 0xFFFF) | ((wp[2 * m + 1] & 0xFFFF) << 16))
        s.write_u32(MB_COMB, 2)
        more = job(OP_RESAMPLE, src, dst)
        s.write_u32(MB_COMB, 0)
        y = []
        for k, v in enumerate(x):
            wp = w[k * PARTS // n]
            re, im = -wp[8], -wp[9]
            for i in range(4):
                a0, b0 = v[2 * i] * 256, v[2 * i + 1] * 256
                re += (a0 * wp[2 * i] - b0 * wp[2 * i + 1]) >> 15
                im += (a0 * wp[2 * i + 1] + b0 * wp[2 * i]) >> 15
            y.append((s16(re), s16(im)))
        if before:
            z = before[-HIST:] + y
            for o in range(5600):
                at = HIST + o // PHASES * STEP + FIRST[o % PHASES]
                sr = si = 0
                for (i, q), (cr, ci) in zip(z[at:at + TAPS], TAPS_Q15[o % PHASES]):
                    sr += (i * cr + q * ci) >> 15
                    si += (q * cr - i * ci) >> 15
                lane = o // PHASES % LANES
                got = s.read_u32(dst + 4 * (o // (PHASES * LANES) * PHASES * LANES + o % PHASES * LANES + lane))
                assert (s16(got), s16(got >> 16)) == (s16(sr), s16(si)), f"combined4: sample {o} differs"
        before = y
    print(f"four antennas: {packets} packets to gather, {more} to combine and resample, without the DMA, bit-exact")


def verify_reply(s: Sim, job, rnd: random.Random, dst: int) -> None:
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    word = lambda v: complex(s16(v & 0xFFFF), s16(v >> 16))
    pack = lambda z: round(z.real) & 0xFFFF | (round(z.imag) & 0xFFFF) << 16
    msg, turns = 0x73109000, 0x73108000
    turn = [cmath.exp(-2j * math.pi * 493312.5 / 5.6e6 * k) for k in range(SYMBOL)]
    for k, t in enumerate(turn):
        s.write_u32(turns + 4 * k, pack(32767 * t.conjugate()))
    for case in range(3):
        value = 32 * 500 / math.sqrt(REPLY_TONES) * cmath.exp(1j * (0.4 + 2 * case))
        minus = [[rnd.randint(0, 1), rnd.randint(0, 1), 0][case] for _ in range(REPLY_TONES)]   # the last: all the same, the highest peak
        if case == 2:
            value /= 4                  # (that peak would not fit)
        words = [pack(value), (pack(-value) - pack(value)) & 0xFFFFFFFF] + [0] * 10
        x = [0j] * 512
        for i, m in enumerate(minus):
            words[2 + i // 27] |= m << (31 - i % 27)
            x[1 + i if i < REPLY_TONES // 2 else 296 + i] = word(pack(-value if m else value)) / 32
        for i, w in enumerate(words):
            s.write_u32(msg + 4 * i, w)
        n = job(OP_REPLY, msg, dst, turns)
        y = fft(x)
        want = [v * t for v, t in zip(y[-REPLY_CP:] + y, turn)]
        have = [word(s.read_u32(dst + 4 * k)) for k in range(SYMBOL)]
        err = sum(abs(p - q) ** 2 for p, q in zip(want, have)) / sum(abs(p) ** 2 for p in want)
        print(f"reply symbol: {n} packets without the DMA, error {10 * math.log10(err):.1f} dB")
        assert err < (1e-4 if case < 2 else 1e-3) and s.read_u32(dst + 4 * SYMBOL) == 0


def verify_bins(s: Sim, job, block, resampled, before, src: int, dst: int) -> None:
    """Two blocks in a row: the second one's first window begins in the first.

    Not at full scale: the transform's first butterflies add and subtract samples 256 apart in 16 bits before they scale down,
    and wrap when the ADC is full at both (seen here with white samples at 2047, half of whose power is in the band)."""
    eps = 0.13
    turn = [cmath.exp(-2j * math.pi * (3 * k / 35 + eps * k / 512)) for k in range(562)]
    for k, t in enumerate(turn):
        s.write_u32(TURN + 4 * k, round(32767 * t.real) & 0xFFFF | (round(-32767 * t.imag) & 0xFFFF) << 16)
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    word = lambda v: complex(s16(v & 0xFFFF), s16(v >> 16))
    time: list[complex] = []
    for first, count, place, left_out in ((300, 9, 11, 0), (300 + 9 * 544 - 5600, 11, (11 + 9 * 19) % 35, 0x1C), (0, 0, 0, 0x3F)):
        iq = block(1748, 598)
        rows = resampled(before[-HIST:] + iq)
        before = iq
        x = [complex(*rows[t * PHASES + p][lane]) for t in range(10) for lane in range(LANES) for p in range(PHASES)]
        taken = [v for k, v in enumerate(x) if not left_out >> k // 560 & 1]
        s.write_u32(MB_MEAN_OF, 0x3FF & ~left_out)
        s.write_u32(MB_MEAN_BY, MEAN_BY * 560 // len(taken))
        n = job(OP_BINS, src, dst, first & 0xFFFFFFFF, count, place)
        dc = word(s.read_u32(MB_DC))
        want_dc = complex(*(((int(v) >> 12) * (MEAN_BY * 560 // len(taken))) >> 14 for v in (sum(taken).real, sum(taken).imag)))
        assert dc == want_dc, f"mean: {dc}, not {want_dc}; {sum(x) / 5600}"
        assert s.read_u32(MB_A0 + 8) == first & 0xFFFFFFFF
        time = time[-TIME_HIST:] + [v - dc for v in x]
        base = len(time) - 5600
        signal = noise = 0.0
        for sym in range(count):
            at, r = base + first + sym * SYMBOL, (place + sym * 19) % 35
            want = fft([time[at + k] * turn[r + k] / 32 for k in range(512)])
            for k in range(512):
                have = word(s.read_u32(dst + sym * 2048 + 4 * k))
                signal += abs(want[k]) ** 2
                noise += abs(want[k] - have) ** 2
        if count:
            print(f"bins: {count} symbols, {n} packets without the DMA, error {10 * math.log10(noise / signal):.1f} dB")
            assert noise < signal * 1e-5
        else:
            print(f"bins: no symbol, {n} packets without the DMA")


def verify_seek(s: Sim, job, src: int, dst: int) -> None:
    """Blocks of symbols with their prefixes, loud, faint and in noise: the numbers against the same integer steps from the
    DSP's own samples."""
    s16 = lambda v: (v & 0xFFFF) - ((v & 0x8000) << 1)
    rnd = random.Random(4)
    at15 = lambda x, t: x[int(t)] + (x[min(int(t) + 1, len(x) - 1)] - x[int(t)]) * (t - int(t))
    for size, noise in ((1500.0, 0.0), (400.0, 0.0), (12.0, 0.0), (30.0, 60.0)):
        x: list[complex] = []
        while len(x) < 5700:
            sym = [complex(rnd.gauss(0, size), rnd.gauss(0, size)) for _ in range(512)]
            x += sym[-32:] + sym
        for k in range(RING_BLOCK // 8):
            v = at15(x, k / 2) + complex(rnd.gauss(0, noise), rnd.gauss(0, noise))
            i, q = (max(-2048, min(2047, round(p))) for p in (v.real, v.imag))
            s.write_u32(src + 8 * k, i & 0xFFFF | (q & 0xFFFF) << 16)
            s.write_u32(src + 8 * k + 4, 0)
        packets = job(OP_SEEK, src, dst, 0, 0, 0)
        t = [s.read_u32(TIME + 4 * k) for k in range(SEEK_N)]
        t = [(s16(v), s16(v >> 16)) for v in t]
        seen = 0
        for i, q in t:
            seen |= (i ^ i >> 31) | (q ^ q >> 31)
        up = -sum(seen >= 4096 << n for n in range(3))
        while up < 6 and seen < 2048:
            up, seen = up + 1, seen * 2
        t = [(i >> -up, q >> -up) if up < 0 else (i << up, q << up) for i, q in t]
        want = [0] * SEEK_WORDS
        want[SEEK_UP] = want[-1] = up
        for k in range(5600):
            i, q = t[TIME_HIST + k]
            want[SEEK_POWERS + k // 224] += (i * i + q * q) >> 15
        c = [[0, 0] for _ in range(SYMBOL)]
        for k in range(SEEK_SYMS * SYMBOL):
            (ai, aq), (bi, bq) = t[k + 512], t[k]
            c[k % SYMBOL][0] += (ai * bi + aq * bq) >> 15
            c[k % SYMBOL][1] += (aq * bi - ai * bq) >> 15
        c = [[s16(v) >> 3 for v in p] for p in c]
        c = [[s16(sum(c[(k + n) % SYMBOL][part] for n in range(SEEK_BOX))) for part in (0, 1)] for k in range(SYMBOL)]
        m = [(i * i + q * q) >> 10 for i, q in c]
        at = m.index(max(m))
        want[SEEK_AT], want[SEEK_BEST], want[SEEK_ALL], (want[SEEK_RE], want[SEEK_IM]) = at, m[at], sum(m), c[at]
        got = [s.read_u32(dst + 4 * i) for i in range(SEEK_WORDS)]
        assert got == [v & 0xFFFFFFFF for v in want], [(i, g, v) for i, (g, v) in enumerate(zip(got, want)) if g != v & 0xFFFFFFFF]
        print(f"seek: shifted by {up}, symbols at {at}, {m[at] * SYMBOL / sum(m):.0f} times the mean, {packets} packets without the DMA, bit-exact")


def verify_soft(s: Sim, job, src: int, dst: int, size: float, shift: int, rate: int, which: int) -> None:
    """`size`: a tone's in the ring; the strong burst clips there, as a real one does. Three
    blocks with a burst: the DSP's rows and numbers against the same integer steps from the DSP's own bins. The tones lie on four points, so
    they must also come out as sent. With a rate, the tones carry code words, whose data bits must come out."""
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    wrap = lambda v: s16(v & 0xFFFF)
    pair = lambda v: (s16(v & 0xFFFF), s16(v >> 16 & 0xFFFF))
    mulc = lambda a, b: (wrap((a[0] * b[0] + a[1] * b[1]) >> 15), wrap((a[1] * b[0] - a[0] * b[1]) >> 15))
    word = lambda i, q: i & 0xFFFF | (q & 0xFFFF) << 16
    n = ROW // 4
    rnd = random.Random(3)

    def smooth(x: list[tuple[int, int]]) -> list[tuple[int, int]]:
        out = []
        for t in range(n):
            i, q = mulc(x[t], (SMOOTH[0], 0))
            for d in range(1, 6):
                lo, hi = x[abs(t - d)], x[t + d if t + d < n else 2 * n - 2 - t - d]
                p = mulc((wrap(lo[0] + hi[0]), wrap(lo[1] + hi[1])), (SMOOTH[d], 0))
                i, q = wrap(i + p[0]), wrap(q + p[1])
            out.append((i, q))
        return out

    # The host's table: no carrier offset but one tone; the mixer's last turn
    eps = -1.0
    sym0 = [rnd.choice((1, -1)) if t % 2 else 0 for t in range(n)]
    for k in range(562):
        t = cmath.exp(2j * math.pi * (LEFT[k % 35] / 32 - eps * k / 512))
        s.write_u32(TURN + 4 * k, word(round(32767 * t.real), round(-32767 * t.imag)))
    table = [sym0 if i == which else [rnd.choice((1, -1)) if t % 2 else 0 for t in range(n)] for i in (0, 1)]
    for i in (0, 1):
        for t, v in enumerate(table[i]):
            s.write_u32(TAB_SYM0 + 4 * (n * i + t), word(32767 * v, 0))
    lead = [[cmath.exp(-2j * math.pi * eps * (544 * sym - r) / 512) for r in range(35)] for sym in range(3)]
    for sym in range(3):
        for r in range(35):
            v = lead[sym][r]
            s.write_u32(TAB_LEAD + 4 * (35 * sym + r), word(round(16384 * v.real), round(-16384 * v.imag)))

    # The burst as the ring has it: a plain sum over the tones, 480 kHz below the middle
    sent = [[(sym0[t] * math.sqrt(2) if sym == 0 else rnd.choice((1, -1))) if sym < 3 else
             complex(rnd.choice((1, -1)), rnd.choice((1, -1))) / math.sqrt(2) for t in range(n)] for sym in range(27)]
    for sym in range(24):
        for t, sg in PILOT_TONES[sym]:
            sent[sym + 3][t] = sg
    coded, right = [], []
    if rate:
        with tempfile.TemporaryDirectory() as tmp:
            lib = words_kernel.c_code(tmp)
        code, _, pairs, at = words_kernel.RATES[rate]
        encode = words_kernel.encoder(ldpc.base_matrices()[code])
        places, idx = words_kernel.made_up_table(lib, rnd, rate)
        for i, v in enumerate(idx):
            s.write_u32(K["dsp_maps_base"] + 4 * (at + i) + (words_kernel.MAPS_GAP if at >= words_kernel.MAPS_FIRST else 0), v)
        named = rate if rate < words_kernel.BASE else 3        # what the header is nearest to at a base rate
        for i, at in enumerate(rnd.sample(range(2 * n), MARKS)):   # any two rates differ in 6 of them, one mark is wrong
            signs = (0, 0b110, 0b10101, 0b11011)[i % 4] ^ (0b01111 if i % 3 else 0)
            s.write_u32(TAB_MARKS + 4 * i, at * 4 | signs << 16)
            sent[1 + at // n][at % n] = -1 if (signs >> (named - 1) & 1) ^ (i == 5) else 1
        for half in (0, 1):
            words, points = words_kernel.coded_half(lib, rnd, rate, half, places, encode)
            coded.append(words)
            for i, row in enumerate(points):
                for t, v in row.items():
                    sent[3 + 12 * half + i][t] = v
    s.write_u32(TAB_MAPS, K["dsp_maps_base"] if rate else 0)
    chan = [0.8 * cmath.exp(1j * (0.7 + t / 90)) * (1 + 0.3 * math.cos(t / 60)) for t in range(n)]
    start, blocks = 700, 3
    fs, fs2 = 11.2e6, 5.6e6
    freq = [(t - 216 if t < 216 else t - 215) + eps for t in range(n)]
    total = blocks * RING_BLOCK // 8
    iq = [0j] * total
    for sym in range(27):
        t0 = (start + sym * 544) / fs2 - (TAPS - 1) / 2 / fs
        lo, hi = math.ceil(t0 * fs), math.ceil((t0 + 544 / fs2) * fs)
        step = [cmath.exp(2j * math.pi * f * fs2 / 512 / fs) for f in freq]
        cur = [chan[t] * sent[sym][t] * cmath.exp(2j * math.pi * freq[t] * fs2 / 512 * (lo / fs - t0 - 32 / fs2)) for t in range(n)]
        for m in range(lo, min(hi, total)):
            iq[m] += sum(cur) * size * cmath.exp(-2j * math.pi * m * 3 / 70)
            cur = [c * d for c, d in zip(cur, step)]

    state = {"head": [None] * 3}
    k = packets = 0
    first, wrong = start + 16, 0
    for b in range(blocks):
        for m in range(RING_BLOCK // 8):
            v = iq[b * RING_BLOCK // 8 + m]
            s.write_u32(src + 8 * m, word(max(-2048, min(2047, round(v.real))), max(-2048, min(2047, round(v.imag)))))
        count = 0
        while k + count < 27 and count < BINS_MAX and first + count * SYMBOL + 512 <= 5600:
            count += 1
        place = first % 35
        s.write_u32(MB_SOFT, 64)
        s.write_u32(MB_K, k)
        packets = max(packets, job(OP_BINS, src, dst, first & 0xFFFFFFFF, count, place))
        rd = lambda at, m: [pair(s.read_u32(at + 4 * i)) for i in range(m)]
        for m in range(count):
            r = (place + m * SYMBOL) % 35
            bins = rd(BINS + m * 2048, 512)
            x = [bins[512 - 216 + t] if t < 216 else bins[t - 215] for t in range(n)]
            if k == 0:
                seen = 0
                for i, q in x:
                    seen |= (i ^ i >> 15) | (q ^ q >> 15)
                state["up"] = -2 if seen >= 16384 else -1 if seen >= 8192 else 0
                while state["up"] < 6 and seen < 4096:
                    seen, state["up"] = 2 * seen, state["up"] + 1
            u = state["up"]
            x = [(i >> -u, q >> -u) if u < 0 else (wrap(i << u), wrap(q << u)) for i, q in x]
            if k < 3:
                by = pair(s.read_u32(TAB_LEAD + 4 * (35 * k + r)))
                x = [mulc(v, by) for v in x]
                state["head"][k] = x
                if k == 2:
                    def channel(signs: int) -> tuple[list, list, list]:
                        heads = [[mulc(v, (32767 * w, 0)) for v, w in zip(state["head"][0], table[signs])], *state["head"][1:]]
                        h, tot = smooth(heads[0]), list(heads[0])
                        for sym in (1, 2):
                            for t, v in enumerate(heads[sym]):
                                sg = -1 if mulc(v, h[t])[0] < 0 else 1
                                tot[t] = (wrap(tot[t][0] + sg * v[0]), wrap(tot[t][1] + sg * v[1]))
                        h = smooth(tot)
                        said = [[mulc(v, w) for v, w in zip(head, h)] for head in heads]
                        slope = [mulc(v, w) for v, w in zip(h[1:], h)]
                        return h, said, [sum(v[0] for v in slope), sum(v[1] for v in slope), sum(mulc(v, v)[0] for v in h),
                                         sum(v[0] for v in said[0]), sum(abs(v[0]) + abs(v[1]) for v in said[0]), signs]

                    tries = [channel(0)]
                    if 5 * tries[0][2][3] <= 4 * tries[0][2][4]:
                        tries.append(channel(1))
                        (al0, all0), (al1, all1) = ((v[2][3] >> 9, v[2][4] >> 9) for v in tries)
                        if al1 * all0 < al0 * all1:
                            tries.append(tries[0])
                    state["h"], said, numbers = tries[-1]
                    assert which == 2 or numbers[5] == which, "the wrong symbol 0"
                    tried = len(tries)
                    assert rd(CHAN, n) == state["h"], "channel differs"
                    for sym in range(3):
                        got = rd(SAID + sym * ROW, n)
                        assert got == said[sym], f"header {sym} differs"
                        if which < 2:
                            wrong += sum((got[t][0] > 0) != (sent[sym][t] * (sym0[t] if sym == 0 else 1) > 0)
                                         for t in range(n) if sent[sym][t])
                    got = [s.read_u32(dst + 4 * i) for i in range(NUM_SLOPE, NUM_SIGNS + 1)]
                    assert got == [v & 0xFFFFFFFF for v in numbers], (got, numbers)
            else:
                y = [mulc(v, w) for v, w in zip(x, state["h"])]
                c = [sum(y[t][part] * sg for t, sg in PILOT_TONES[k - 3]) for part in (0, 1)]
                re, im = c[0] >> 4, c[1] >> 4
                seen = (re ^ re >> 31) | (im ^ im >> 31)
                for _ in range(6):
                    if seen < 8192:
                        re, im, seen = 2 * re, 2 * im, 2 * seen
                have = [s.read_u32(dst + 12 * m + 4 * i) for i in range(3)]
                assert have == [c[0] & 0xFFFFFFFF, c[1] & 0xFFFFFFFF, word(re, im)], f"symbol {k}: pilots differ"
                got = rd(KEEP + (k - 3) % 12 * ROW, n)
                assert got == [mulc(v, (re, im)) for v in y], f"symbol {k}: row differs"
                for t in range(n):
                    if which < 2 and isinstance(sent[k][t], complex):
                        wrong += (got[t][0] > 0) != (sent[k][t].real > 0) or bool(sent[k][t].imag) and (got[t][1] > 0) != (sent[k][t].imag > 0)
            k += 1
        if count:
            assert s.read_u32(dst + 4 * NUM_UP) == s.read_u32(dst + 4 * NUM_END) == state["up"] & 0xFFFFFFFF
        head = [s.read_u32(dst + WORDS_AT + 4 * i) for i in range(16)]
        if count and head[0]:
            assert head[0] == rate and head[1] == len(right) and head[2] == pairs and not any(head[words_kernel.FAILS:words_kernel.TOOK]), head
            size = words_kernel.OUT_VECS[code] * 16
            for p in range(pairs):
                got = words_kernel.unpack([s.read_u32(dst + WORDS_AT + 64 + 4 * (p * size + i)) for i in range(size)], code)
                for i in (0, 1):
                    assert got[i] == [coded[head[1]][p + i * pairs] >> j & 1 for j in range(len(got[i]))], (head[1], p, i)
            right.append(head[words_kernel.TOOK:words_kernel.TOOK + pairs])
        first += count * SYMBOL - 5600
    assert k == 27 and state["up"] == shift, state["up"]
    print(f"soft values, shifted by {shift}, {tried} tries at the header: up to {packets} packets without the DMA, bit-exact, {wrong} of {27 * n} tones wrong"
          + (f"; rate {rate}: both halves' bits right, passes {right}" if rate else ""))
    assert len(right) == (2 if rate else 0)
    assert wrong <= (5 if rate else 0)


def fft(x: list[complex]) -> list[complex]:
    if len(x) == 1:
        return x
    even, odd = fft(x[::2]), fft(x[1::2])
    t = [cmath.exp(-2j * math.pi * k / len(x)) * v for k, v in enumerate(odd)]
    return [a + b for a, b in zip(even, t)] + [a - b for a, b in zip(even, t)]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--part", type=int, help="only this part of the check")
    args = ap.parse_args()
    boot, image, a, words, boot_words = build()
    assert STAGE_BASE + len(image) <= K["dsp_maps_base"], "the image reaches into the code words' tables"
    if args.part is not None:
        verify(a, words, boot_words, image, args.part)
        return 0
    parts = [subprocess.Popen([sys.executable, __file__, "--part", str(i)]) for i in range(len(SOFT_CASES) + 2)]
    if any([p.wait() for p in parts]):
        return 1
    rc = 0
    for name, data in (("fpvos_dsp_boot.bin", boot), ("fpvos_dsp.bin", image)):
        p = ROOT / "assets" / name
        if args.check:
            same = p.exists() and p.read_bytes() == data
            print(f"{name}: {len(data)} B {'as built' if same else 'DIFFERS'}")
            rc |= not same
        else:
            p.write_bytes(data)
            print(f"{name}: {len(data)} B")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
