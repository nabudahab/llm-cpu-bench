/* One benchmark program in Prism's application RAM.
   bench.py defines RAM_BASE and RAM_LIMIT (the end of RAM minus the boot
   service's stacks). The upload holds a load copy of .data; the runner copies
   it into place before every repeat. The harts' stacks share the RAM above
   .noinit equally; hart 0's is at the top. Single-threaded programs have one. */
OUTPUT_ARCH(riscv)
ENTRY(_start)
PHDRS { code PT_LOAD FLAGS(5); state PT_LOAD FLAGS(6); data PT_LOAD FLAGS(6); }
SECTIONS {
    . = RAM_BASE;
    .header : { KEEP(*(.header)) } :code
    .text ALIGN(4) : { *(.text.start) *(.text .text.*) . = ALIGN(4); } :code
    .rodata ALIGN(16) : { *(.rodata .rodata.* .srodata .srodata.*) . = ALIGN(8); } :code

    /* The runner's own state, outside the restored and checked area. */
    .runner ALIGN(8) : { KEEP(*(.runner)) . = ALIGN(16); } :state

    __data_load = .;
    .data (__data_load + SIZEOF(.data)) : AT (__data_load) {
        __data_start = .;
        *(.data .data.* .sdata .sdata.*)
        . = ALIGN(16);
        __data_end = .;
    } :data
    __image_end = __data_load + SIZEOF(.data);
    .bss (NOLOAD) : {
        __bss_start = .;
        *(.bss .bss.* .sbss .sbss.*) *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    } :data
    .noinit (NOLOAD) : { *(.noinit) . = ALIGN(16); __noinit_end = .; } :data
    __boot_bss_start = __noinit_end;
    __ram_limit = RAM_LIMIT;
    /DISCARD/ : { *(.comment .note.* .eh_frame .riscv.attributes) }
}
__thread_stack = ((__ram_limit - __noinit_end) / HARTS) & ~15;
ASSERT(__noinit_end + HARTS * STACK_BYTES <= __ram_limit, "too little RAM left for the stacks")
