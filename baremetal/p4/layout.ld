/* SPDX-License-Identifier: Apache-2.0 */
/* ESP32-P4 (RV32IMAFC) freestanding linker layout (L2 compile/image-format verified).
 * Anchors: ESP32-P4 TRM Ch. System and Memory; ESP-IDF components/soc/esp32p4/include/soc/{soc,ext_mem_defs}.h,
 * components/bootloader/subproject/main/ld/esp32p4/bootloader.memory.ld.in,
 * components/esp_system/ld/esp32p4/memory.ld.in, and esptool esp32p4.py:
 *   HP L2MEM:    0x4FF00000..0x4FFC0000 (768 KiB unified IRAM/DRAM)
 *   Safe window: 0x4FF40000..0x4FF80000 (256 KiB collision-free across ALL silicon revisions:
 *                  - rev <= ECO4: above ROM reserve 0x4FF40000, below max 256 KiB top L2 Cache 0x4FF80000
 *                  - rev >= ECO5: above max 256 KiB bottom L2 Cache 0x4FF40000, below ROM buffers 0x4FFA96B8
 *                  - esptool MEMORY_MAP IRAM/DRAM: [0x4FF00000, 0x4FFA0000))
 *   Flash XIP:   0x40000000..0x44000000 (64 KiB MMU page 0, SOC_MMU_FLASH_VALID = BIT(12))
 *   Flash image: offset 0x2000 (ESP32P4ROM.BOOTLOADER_FLASH_OFFSET) */
ENTRY(_start)

MEMORY {
  I (rx) : ORIGIN = 0x4FF40000, LENGTH = 64K
  D (rw) : ORIGIN = 0x4FF50000, LENGTH = 128K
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
  F (rx) : ORIGIN = 0x40000000 + XIP_OFF, LENGTH = XIP_TEXT_LEN
  R (r)  : ORIGIN = 0x40000000 + XIP_OFF + XIP_TEXT_LEN, LENGTH = XIP_RO_LEN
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
    . = ALIGN(64);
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
