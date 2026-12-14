/*
 * Minimal Linker Script for JieLi JL701N (br28 / pi32v2 r3 +fprev1) Skeleton
 *
 * Mirrors cpu/br28/sdk_ld.c memory geometry:
 *   - XIP Flash code0 : 0x06000120 (up to 4 MB)
 *   - Physical SRAM   : 0x00100000 .. 0x001A0000 (640 KB)
 *   - Usable ram0     : 0x00100000 .. 0x0019FB80 (below UPDATA + MaskROM + ISR)
 */

MEMORY
{
    code0 (rx)  : ORIGIN = 0x06000120, LENGTH = 4M - 0x120
    ram0  (rwx) : ORIGIN = 0x00100000, LENGTH = 0x0009FB80
}

ENTRY(_start)

SECTIONS
{
    .text : ALIGN(4)
    {
        *(.text.startup*)
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > code0

    .data : ALIGN(4)
    {
        _phon_br28_data_start = .;
        *(.data*)
        . = ALIGN(4);
        _phon_br28_data_end = .;
    } > ram0 AT > code0

    .bss (NOLOAD) : ALIGN(4)
    {
        _phon_br28_bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _phon_br28_bss_end = .;
    } > ram0

    .heap (NOLOAD) : ALIGN(16)
    {
        _phon_br28_heap_start = .;
    } > ram0

    _phon_br28_ram_end = ORIGIN(ram0) + LENGTH(ram0);
}
