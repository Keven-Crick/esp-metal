/* SPDX-License-Identifier: MIT OR Apache-2.0 */
ENTRY(_start)
MEMORY {
#ifdef LX6
 I (rx) : ORIGIN = 0x400a4000, LENGTH = 64K
 D (rw) : ORIGIN = 0x3ffb4000, LENGTH = 104K
 /* Second code bank: functions marked EBM_SRAM0 (core/split_bank.h). The flash caches use the 64 KiB
    below this region, and drivers/smp_ipc.c copies a routine to 0x40098000, right above it. */
 SRAM0 (rx) : ORIGIN = 0x40080000, LENGTH = 96K
#elif defined(C5)
 I (rx) : ORIGIN = 0x40800000, LENGTH = 64K
 D (rw) : ORIGIN = 0x40810000, LENGTH = 128K
#else
 I (rx) : ORIGIN = 0x40380000, LENGTH = 64K
#ifdef S3
 D (rw) : ORIGIN = 0x3fca0000, LENGTH = 128K
#else
 D (rw) : ORIGIN = 0x3fc90000, LENGTH = 64K
#endif
#endif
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
#ifdef LX6
 F (rx) : ORIGIN = 0x400d0000 + XIP_OFF, LENGTH = XIP_TEXT_LEN
 R (r) : ORIGIN = 0x3f400000 + XIP_OFF + XIP_TEXT_LEN, LENGTH = XIP_RO_LEN
#else
 F (rx) : ORIGIN = 0x42000000 + XIP_OFF, LENGTH = XIP_TEXT_LEN
#ifdef C5
 R (r) : ORIGIN = 0x42000000 + XIP_OFF + XIP_TEXT_LEN, LENGTH = XIP_RO_LEN
#else
 R (r) : ORIGIN = 0x3c000000 + XIP_OFF + XIP_TEXT_LEN, LENGTH = XIP_RO_LEN
#endif
#endif
#endif
}
PHDRS {
 code PT_LOAD FLAGS(5); data PT_LOAD FLAGS(6);
#ifdef LX6
 sram0 PT_LOAD FLAGS(5);
#endif
#ifdef XIP
 flash PT_LOAD FLAGS(5); constants PT_LOAD FLAGS(4);
#endif
}
SECTIONS {
 .text : {
  KEEP(*(.vectors))
  KEEP(*(.entry))
  _iram1_begin = .;
  KEEP(*(.iram1.literal .iram1 .iram1.*))
  _iram1_end = .;
  *(.literal .literal.* .text .text.*)
  . = ALIGN(16);
 } >I :code
 .data : { *(.rodata .rodata.* .srodata* .data .data.* .sdata*) . = ALIGN(16); } >D :data
 .bss (NOLOAD) : { _zero_begin = .; *(.bss* .sbss* COMMON) . = ALIGN(16); _zero_end = .; } >D :data
#ifdef LX6
 .sram0 : { *(.sram0.literal .sram0) . = ALIGN(16); } >SRAM0 :sram0
#endif
 _stack_top = ORIGIN(D)+LENGTH(D);
 _stack1_top = _stack_top - 8192;
#if defined(C3) || defined(C5)
 ASSERT(_zero_end <= _stack1_top, "stack collision")
#else
 ASSERT(_zero_end <= _stack1_top-8192, "stack collision")
#endif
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
