/* SPDX-License-Identifier: MIT */
/*
 * s2_cm7.h — Minimal ARM Cortex-M7 architectural & MMIO primitives for standalone Sparrow2 L1C.
 */
#ifndef FPVOS_S2_CM7_H
#define FPVOS_S2_CM7_H

#include <stdint.h>

#define S2_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define S2_REG16(addr) (*(volatile uint16_t *)(uintptr_t)(addr))
#define S2_REG8(addr)  (*(volatile uint8_t  *)(uintptr_t)(addr))

#define CM7_SCB_VTOR   0xe000ed08u
#define CM7_SCB_CFSR   0xe000ed28u
#define CM7_SCB_HFSR   0xe000ed2cu
#define CM7_SCB_CPACR  0xe000ed88u

static inline void cm7_dsb(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static inline void cm7_isb(void) { __asm__ volatile("isb sy" ::: "memory"); }
static inline void cm7_dmb(void) { __asm__ volatile("dmb sy" ::: "memory"); }
static inline void cm7_nop(void) { __asm__ volatile("nop"); }
static inline void cm7_wfi(void) { __asm__ volatile("wfi" ::: "memory"); }

#endif /* FPVOS_S2_CM7_H */
