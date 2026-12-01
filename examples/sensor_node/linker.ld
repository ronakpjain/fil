ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 16K
    RAM (rw)   : ORIGIN = 0x20000000, LENGTH = 16K
}

PHDRS
{
    flash PT_LOAD FLAGS(5);
    ram   PT_LOAD FLAGS(6);
}

SECTIONS
{
    .text :
    {
        KEEP(*(.isr_vector))
        *(.text*)
        *(.rodata*)
    } > FLASH :flash

    .bss (NOLOAD) :
    {
        *(.bss*)
        *(COMMON)
    } > RAM :ram

    _estack = ORIGIN(RAM) + LENGTH(RAM);
}
