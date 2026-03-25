MEMORY { itcm (rwx): ORIGIN = 0x00000000, LENGTH = 0x00010000 }

SECTIONS
{
    .text :
    {
        KEEP(*(.entry))
        *(.text.*, .text)
    } > itcm
}
