/* SPDX-License-Identifier: Apache-2.0 */
/*
 * grbl-wio - SAMD51P19A behind the Wio Terminal's 16 kB UF2 bootloader,
 * after Microchip's samd51g19a_flash.ld.
 *
 * The last 8 kB of flash (one erase block) hold grblHAL's settings, the
 * last word of the RAM is the bootloader's double tap flag and is left
 * alone: the RAM is shortened by 8 bytes, not 4, because the stack's top
 * must be 8-byte aligned (AAPCS; printf() of doubles breaks otherwise).
 * The heap goes from the end of the .bss up to the stack.
 */
MEMORY
{
  rom (rx)  : ORIGIN = 0x00004000, LENGTH = 0x00080000 - 0x4000 - 0x2000
  nvs (r)   : ORIGIN = 0x0007E000, LENGTH = 0x2000
  ram (rwx) : ORIGIN = 0x20000000, LENGTH = 0x00030000 - 8
}

STACK_SIZE = DEFINED(STACK_SIZE) ? STACK_SIZE : 0x2000;

_nvs_start = ORIGIN(nvs);
_nvs_size  = LENGTH(nvs);

SECTIONS
{
    .text :
    {
        . = ALIGN(4);
        _sfixed = .;
        KEEP(*(.vectors .vectors.*))
        *(.text .text.* .gnu.linkonce.t.*)
        *(.glue_7t) *(.glue_7)
        *(.rodata .rodata* .gnu.linkonce.r.*)
        *(.ARM.extab* .gnu.linkonce.armextab.*)

        . = ALIGN(4);
        KEEP(*(.init))
        . = ALIGN(4);
        __preinit_array_start = .;
        KEEP (*(.preinit_array))
        __preinit_array_end = .;

        . = ALIGN(4);
        __init_array_start = .;
        KEEP (*(SORT(.init_array.*)))
        KEEP (*(.init_array))
        __init_array_end = .;

        . = ALIGN(4);
        KEEP(*(.fini))

        . = ALIGN(4);
        __fini_array_start = .;
        KEEP (*(.fini_array))
        KEEP (*(SORT(.fini_array.*)))
        __fini_array_end = .;

        . = ALIGN(4);
        _efixed = .;
    } > rom

    PROVIDE_HIDDEN (__exidx_start = .);
    .ARM.exidx :
    {
      *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > rom
    PROVIDE_HIDDEN (__exidx_end = .);

    . = ALIGN(4);
    _etext = .;

    .relocate : AT (_etext)
    {
        . = ALIGN(4);
        _srelocate = .;
        *(.ramfunc .ramfunc.*);
        *(.data .data.*);
        . = ALIGN(4);
        _erelocate = .;
    } > ram

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = . ;
        _szero = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = . ;
        _ezero = .;
    } > ram

    . = ALIGN(8);
    end = .;
    _end = .;

    /* the stack at the top of the RAM, its size checked here */
    _estack = ORIGIN(ram) + LENGTH(ram);
    ASSERT((_estack & 7) == 0, "the stack must be 8-byte aligned")
    _sstack = _estack - STACK_SIZE;
    ASSERT(_end <= _sstack, "no room left for the stack")
}
