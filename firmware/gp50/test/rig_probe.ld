/* the DSP's memory as platform/dsp/link.ld places it, without the platform: hot code at its RAM address */
ENTRY(probe_init)
MEMORY {
    FLASH (rx) : ORIGIN = 0x4400, LENGTH = 0x40000
    VARS (rw)  : ORIGIN = 0x20000E00, LENGTH = 0x4E00
    LARGE (rwx) : ORIGIN = 0x10000000, LENGTH = 0x1E800
}
SECTIONS {
    .text : { *(.text*) *(.rodata*) *(.cold*) } > FLASH
    .data : { *(.data*) } > VARS
    .bss (NOLOAD) : { *(.bss*) *(COMMON) } > VARS
    .large (NOLOAD) : { *(.large) *(.large.*) *(.large_last*) } > LARGE
    .code_ram : { *(.code_ram*) } > LARGE
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.ARM.attributes) *(.comment) *(.init_array*) *(.fini_array*) }
}
