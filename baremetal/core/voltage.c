/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2015-2026 Espressif Systems (Shanghai) CO LTD */
/* SPDX-FileCopyrightText: 2026 Keven Crick */
/* Core voltage of ESP32-S3 and ESP32-C3. After power-up it has one value for all chips, which is enough for the 40 MHz
 * of the boot ROM. At full speed some chips need more. Without it the CPU stops, while USB still answers the PC. The
 * factory measures what each chip needs and stores it in the eFuses. A USB reset keeps the setting, so whatever ran
 * before can hide a wrong one.
 *
 * Rewritten for this project after ESP-IDF v5.5.6, so this file is only under that project's licence.
 * From its components folder:
 *   esp_hw_support/port/esp32s3/rtc_init.c, rtc_clk.c, port/esp32c3/rtc_init.c   which value, and when
 *   hal/esp32s3/include/hal/efuse_ll.h, hal/esp32c3/include/hal/efuse_ll.h       the eFuse fields
 *   soc/esp32s3/include/soc/regi2c_dig_reg.h                                     the regulator settings
 *   esp_rom/patches/esp_rom_regi2c_esp32s2.c                                     a transfer on the internal bus
 * The bus source is for the ESP32-S2. S3 and C3 have the same bus, but there ESP-IDF calls the boot ROM to use it. */
#include "ebm.h"
#define BUS   REG(0x6000e000) /* block | register<<8 | data<<16, bit 24: write, 25: busy */
#define OFF   REG(0x6000e044) /* bits 22:8, one per block: not addressed */
#define ROUTE REG(0x6000e048) /* one bit per block: listens to this bus */
#define RTC   (4u<<8|0x6du)   /* bits 4:0 voltage code, bit 7 use it */
#define CORE  (6u<<8|0x6du)
#ifdef S3
#define FUSES 0x60007044
enum { FIRST=141, MARGIN=3, K_RTC=198, K_CORE=211, V_RTC=10181, V_CORE=10841 };
#else
#define FUSES 0x60008844
enum { FIRST=135, MARGIN=4, K_RTC=215, K_CORE=213, V_RTC=10800, V_CORE=10860 };
#endif

/* One transfer to the regulators (block 0x6d) or the sensors (0x69). Returns the register, or 0 without an answer. */
u32 analog_bus(u32 request) {
    u32 sensors=(request&255)==0x69;
    OFF|=0x7fffu<<8; OFF&=~BIT(sensors?18:14); ROUTE|=BIT(sensors?16:10);
    BUS=request;
    u32 t=cycles();
    while (BUS&BIT(25)) if (cycles()-t>CPU_MHZ*1000u) return 0;
    return BUS>>16&255;
}
/* A field of eFuse block 1. */
static int fuse(u32 bit,u32 bits) {
    u32 v=REG(FUSES+bit/32*4)>>bit%32;
    if (bit%32+bits>32) v|=REG(FUSES+bit/32*4+4)<<(32-bit%32);
    return (int)(v&(BIT(bits)-1));
}
/* The same with the sign in its top bit. */
static int offset(u32 bit,u32 bits) {
    int v=fuse(bit,bits-1);
    return fuse(bit+bits-1,1)?-v:v;
}
/* Returns the regulators' registers: core before << 16 | RTC now << 8 | core now. */
u32 core_voltage(void) {
    int core=28,rtc=28,need=fuse(FIRST+30,5); /* 0: not measured */
    if (need) {
        /* In 0.1 mV: the size of one step, and the voltage at code 20. */
        int step=K_CORE+offset(FIRST+7,7),  at20=V_CORE+20*offset(FIRST+22,8);
        int rstep=K_RTC+offset(FIRST,7),   rat20=V_RTC+20*offset(FIRST+14,8);
        core=need+MARGIN>31?31:need+MARGIN;
#ifdef S3
        while (core>15 && at20+step*(core-21)>=13000) core--; /* stop at the first code that gives 1.3 V */
#endif
        rtc=15; /* at most 25 mV below the core */
        while (rtc<31 && rat20+rstep*(rtc-20)<at20+step*(core-20)-250) rtc++;
    }
#ifdef S3
    REG(0x600081fc)&=~(63u<<13); /* all parts of the regulator on; ESP-IDF turns some off at lower speeds */
#endif
    u32 before=analog_bus(CORE);
    analog_bus(BIT(24)|(128u|(u32)rtc)<<16|RTC);
    analog_bus(BIT(24)|(128u|(u32)core)<<16|CORE);
    delay_us(40);
    return before<<16|analog_bus(RTC)<<8|analog_bus(CORE);
}
