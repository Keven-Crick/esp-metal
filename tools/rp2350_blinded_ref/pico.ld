/* SPDX-License-Identifier: MIT */
OUTPUT_ARCH(riscv)
ENTRY(start)
MEMORY { FLASH (rx) : ORIGIN = 0x10000000, LENGTH = 4096 }
SECTIONS {
  .image : {
    LONG(0xffffded3)
    LONG(0x11010142) /* RP2350, RISC-V, executable */
    LONG(0x00000344) /* PC and initial SP */
    LONG(start)
    LONG(0x20040000)
    LONG(0x000004ff) /* four item words */
    LONG(0)
    LONG(0xab123579)
    seed = .;
    QUAD(0)
  } > FLASH
  .text : { KEEP(*(.entry)) *(.text*) *(.rodata*) } > FLASH
  .unexpected : { *(.data*) *(.sdata*) *(.bss*) *(.sbss*) *(COMMON) } > FLASH
  ASSERT(SIZEOF(.unexpected) == 0, "no startup data initialization")
  ASSERT(start == 0x10000028, "entry moved")
}
