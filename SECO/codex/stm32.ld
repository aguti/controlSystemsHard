ENTRY(reset)
MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 512K
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS
{
    .vectors : { KEEP(*(.vectors)) } > FLASH
    .text : { *(.text*) *(.rodata*) } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    .mailbox 0x20000000 (NOLOAD) : { KEEP(*(.mailbox)) } > RAM
    .data : { *(.data*) *(.bss*) *(COMMON) } > RAM
}
ASSERT(SIZEOF(.data) == 0, "Unexpected global state");
