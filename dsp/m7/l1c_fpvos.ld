/* SPDX-License-Identifier: MIT */
/*
 * l1c_fpvos.ld — Standalone Sparrow2 L1C Cortex-M7 firmware linker script.
 *
 *   - Local ITCM: 0x00000000 (loaded by LK at global bus address 0x71000000, max 64 KiB)
 *   - Local DTCM: 0x20000000 (visible from AP at global bus address 0x71200000)
 *   - First 256 B of DTCM reserved for .mailbox (struct fpvos_l1c_mbox).
 */
ENTRY(Reset_Handler)

MEMORY
{
    ITCM    (rx)  : ORIGIN = 0x00000000, LENGTH = 0x0004c800
    MAILBOX (rw)  : ORIGIN = 0x20000000, LENGTH = 0x00000100
    DTCM    (rwx) : ORIGIN = 0x20000100, LENGTH = 0x0006ef00
}

__stack_top = ORIGIN(DTCM) + LENGTH(DTCM);

SECTIONS
{
    .text : ALIGN(128)
    {
        KEEP(*(.isr_vector))
        *(.text.Reset_Handler)
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > ITCM

    .mailbox (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.mailbox))
    } > MAILBOX

    .bss (NOLOAD) : ALIGN(4)
    {
        __data_load = .;
        __data_start = .;
        __data_end = .;
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > DTCM

    .data : ALIGN(4)
    {
        *(.data .data.*)
    } > DTCM AT > ITCM
    ASSERT(SIZEOF(.data) == 0, "l1c_fpvos must not have non-zero .data; initialize in main()")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
