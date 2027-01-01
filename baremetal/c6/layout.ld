/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-C6 (RV32IMAC) freestanding linker layout (L2 compile/image-format verified).
 * Anchors: ESP32-C6 TRM Ch. System and Memory; ESP-IDF soc/esp32c6/include/soc/soc.h & ext_mem_defs.h:
 *   HP SRAM:     0x40800000..0x40880000 (512 KiB unified IRAM/DRAM; ROM stack 0x4087C610..0x4087E610)
 *   Flash XIP:   0x42000000..0x43000000 (unified I/D L1 cache MMU window, 64 KiB page 0)
 *   Flash image: offset 0x0 (ESP32-C6 ROM bootloader offset) */
ENTRY(_start)

MEMORY {
  I (rx) : ORIGIN = 0x40800000, LENGTH = 64K
  D (rw) : ORIGIN = 0x40810000, LENGTH = 128K
#ifndef XIP_OFF
#define XIP_OFF 0x6000
#endif
#ifndef XIP_TEXT_LEN
#define XIP_TEXT_LEN 0x1000
#endif
#ifndef XIP_RO_LEN
#define XIP_RO_LEN 0x1000
#endif
#ifdef XIP
  F (rx) : ORIGIN = 0x42000000 + XIP_OFF, LENGTH = XIP_TEXT_LEN
  R (r)  : ORIGIN = 0x42000000 + XIP_OFF + XIP_TEXT_LEN, LENGTH = XIP_RO_LEN
#endif
}

PHDRS {
  code PT_LOAD FLAGS(5);
  data PT_LOAD FLAGS(6);
#ifdef XIP
  flash PT_LOAD FLAGS(5);
  constants PT_LOAD FLAGS(4);
#endif
}

SECTIONS {
  .text : {
    . = ALIGN(256);
    KEEP(*(.vectors))
    KEEP(*(.entry))
    *(.literal .literal.* .text .text.*)
    . = ALIGN(16);
  } >I :code

  .data : {
    *(.rodata .rodata.* .srodata* .data .data.* .sdata*)
    . = ALIGN(16);
  } >D :data

  .bss (NOLOAD) : {
    _zero_begin = .;
    *(.bss* .sbss* COMMON)
    . = ALIGN(16);
    _zero_end = .;
  } >D :data

  _stack_top   = ORIGIN(D) + LENGTH(D);
  _stack_guard = _stack_top - 8192;
  ASSERT(_zero_end <= _stack_guard, "stack collision")

#ifdef XIP
  .xip_text : {
    _xip_text_begin = .;
    KEEP(*(.xcode.literal .xcode .xcode.*))
    _xip_text_end = .;
    . = ALIGN(16);
  } >F :flash

  .xip_rodata : {
    _xip_ro_begin = .;
    KEEP(*(.xconst .xconst.*))
    _xip_ro_end = .;
    . = ALIGN(16);
  } >R :constants
#endif

  /DISCARD/ : { *(.comment .note* .eh_frame*) }
}
