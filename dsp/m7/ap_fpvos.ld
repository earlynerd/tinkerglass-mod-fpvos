/*
 * ap_fpvos.ld — Standalone bare-metal Sparrow2 AP Cortex-M7 linker script (zv902 01.00.1600).
 *
 * Replaces stock ap.img completely:
 *   - ITCM entry: 0x00000400 (LK `chain 0x400` loads SP=[0x400], PC=[0x404]), 160 KiB budget
 *   - DTCM:       0x20000000..0x2006e500 (441 KiB 0-wait-state RAM for .bss and stack)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
ENTRY(Reset_Handler)

MEMORY
{
    ITCM (rx)  : ORIGIN = 0x00000400, LENGTH = 0x00028000
    DTCM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x0006e500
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
    ASSERT(SIZEOF(.data) == 0, "ap_fpvos must not have non-zero .data; initialize in main()")

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
