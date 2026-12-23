/* SPDX-License-Identifier: MIT */
/*
 * s2_crt0.h — Freestanding ARM Cortex-M7 startup for standalone Sparrow2 AP firmware.
 *
 * Works with LK `chain 0x400`: LK loads SP from [0x400] and jumps to [0x404].
 */
#ifndef S2_CRT0_H
#define S2_CRT0_H

#include <stddef.h>
#include <stdint.h>

extern uint32_t __stack_top;
extern uint32_t __data_load;
extern uint32_t __data_start;
extern uint32_t __data_end;
extern uint32_t __bss_start;
extern uint32_t __bss_end;

extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);

void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector"), used, aligned(128)))
const void *const g_isr_vector[64] = {
    [0]  = &__stack_top,
    [1]  = (const void *)Reset_Handler,
    [2]  = (const void *)NMI_Handler,
    [3]  = (const void *)HardFault_Handler,
    [4]  = (const void *)MemManage_Handler,
    [5]  = (const void *)BusFault_Handler,
    [6]  = (const void *)UsageFault_Handler,
    [11] = (const void *)SVC_Handler,
    [12] = (const void *)DebugMon_Handler,
    [14] = (const void *)PendSV_Handler,
    [15] = (const void *)SysTick_Handler,
    [16 ... 63] = (const void *)Default_Handler,
};

__attribute__((section(".text.Reset_Handler"), noreturn))
void Reset_Handler(void)
{
    __asm__ volatile("cpsid i" ::: "memory");

    /* Clean any leftover LK SysTick / NVIC IRQ enables when launched via `chain 0x400` */
    *(volatile uint32_t *)0xe000e010u = 0u; /* SYST_CSR = 0 */
    for (uint32_t i = 0u; i < 8u; i++) {
        ((volatile uint32_t *)0xe000e180u)[i] = 0xffffffffu; /* NVIC_ICER[0..7] */
        ((volatile uint32_t *)0xe000e280u)[i] = 0xffffffffu; /* NVIC_ICPR[0..7] */
    }
    *(volatile uint32_t *)0xe000ef50u = 0u; /* ICIALLU (invalidate I-cache) */
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");

    /* Point SCB->VTOR to our vector table */
    *(volatile uint32_t *)0xe000ed08u = (uint32_t)(uintptr_t)g_isr_vector;
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");

    /* Enable CP10/CP11 full access (Cortex-M7 FPU) */
    *(volatile uint32_t *)0xe000ed88u |= 0x00f00000u;
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");

    /* Copy .data from ITCM LMA to DTCM VMA */
    uint32_t *src = &__data_load;
    uint32_t *dst = &__data_start;
    while (dst < &__data_end) {
        *dst++ = *src++;
    }

    /* Zero .bss */
    dst = &__bss_start;
    while (dst < &__bss_end) {
        *dst++ = 0u;
    }

    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
    (void)main();

    for (;;) {
        __asm__ volatile("wfi" ::: "memory");
    }
}

/* Freestanding memset/memcpy for -fno-builtin -nostdlib single-TU images */
__attribute__((used))
void *memset(void *dst, int c, size_t n)
{
    uint8_t *p = (uint8_t *)dst;
    while (n--) *p++ = (uint8_t)c;
    return dst;
}

__attribute__((used))
void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n--) *d++ = *s++;
    return dst;
}

__attribute__((section(".text.Default_Handler"), noreturn))
void Default_Handler(void)
{
    for (;;) {
        __asm__ volatile("wfi" ::: "memory");
    }
}

#endif /* S2_CRT0_H */
