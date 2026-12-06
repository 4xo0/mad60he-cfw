/* MAD60 HE Standard (STM32F405-compat) app linker script
 * Resident bootloader occupies 0x08000000..0x0801FFFF (128 KB).
 * App runs from 0x08020000 (Sector 5, 128 KB).
 * Last 16 bytes of 128 KB SRAM (0x2001FFF0..0x2001FFFF) are reserved so
 * the bootloader magic at 0x2001FFFC (0x96969696) is never clobbered.
 */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08020000, LENGTH = 128K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K - 16
    CCM   (rw)  : ORIGIN = 0x10000000, LENGTH = 64K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    _sidata = LOADADDR(.data);
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /* Zero-wait-state Core-Coupled Memory (CPU D-Bus only, zero DMA contention) */
    .ccm_bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sccm = .;
        *(.ccm_bss)
        *(.ccm_bss*)
        . = ALIGN(4);
        _eccm = .;
    } > CCM
}
