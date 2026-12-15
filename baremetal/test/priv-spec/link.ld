OUTPUT_ARCH(riscv)
ENTRY(_start)

SECTIONS {
  . = 0x80000000;
  .text.init : { *(.text.init) }
  .text : { *(.text .text.*) }
  .rodata : { *(.rodata .rodata.* .srodata .srodata.*) }
  . = ALIGN(8);
  .data : {
    *(.data .data.* .sdata .sdata.*)
  }
  . = ALIGN(64);
  .tohost : { *(.tohost) }
  . = ALIGN(8);
  .bss (NOLOAD) : {
    __bss_start = .;
    *(.sbss .sbss.* .bss .bss.* COMMON)
    . = ALIGN(8);
    __bss_end = .;
  }
  . = ALIGN(4096);
  .sv39_pt (NOLOAD) : {
    *(.sv39_pt)
  }
  . = ALIGN(4096);
  . += 0x10000;
  _sp = .;
}
