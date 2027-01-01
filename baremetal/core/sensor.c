/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm.h"
/* S3 TRM 39.4; C3 TRM 34.19-21. In degrees Celsius the raw reading is 0.4386*raw-20.52 on S3 and C3, and (raw-32)/1.8 on the
 * classic ESP32. Chips differ by many degrees. */
#ifndef LX6
#define RANGE (6u<<8|0x69u) /* on the analog bus. Bits 3:0 are 15 for -10 to 80 degrees */
#endif
u32 temperature(void) {
#ifndef LX6
    /* The program before may have chosen another range, and a USB reset keeps it. */
    analog_bus(BIT(24)|(analog_bus(RANGE)|15u)<<16|RANGE);
#endif
#ifdef S3
#define TS REG(0x60008850)
#define GATE REG(0x60008904)
    u32 gate=GATE, ctrl=TS;
    GATE=gate|BIT(29);
    TS=(ctrl&~BIT(24))|BIT(23)|BIT(22);
    delay_us(500);
    TS|=BIT(24);
    u32 t=cycles();
    while (!(TS&BIT(8)) && cycles()-t<CPU_MHZ*5000u) {}
    u32 r=TS;
    TS=ctrl; GATE=gate;
    u32 raw=r&255;
    if (!(r&BIT(8))) { line("no_READY",r); halt(); }
#elif defined(C3)
#define TS REG(0x60040058)
    REG(0x600c0010)|=BIT(28);
    REG(0x600c0018)&=~BIT(28);
    REG(0x600c001c)&=~BIT(10);
    REG(0x60040054)|=BIT(20);
    REG(0x6004005c)|=BIT(15);
    TS=(TS&~(255u<<14))|(16u<<14)|BIT(22);
    REG(0x600c0014)|=BIT(10);
    delay_us(2000);
    u32 raw=TS&255;
    TS&=~BIT(22);
#else
    /* Classic raw SENS, conservative raw interlock. */
    #define CTRL REG(0x3ff4884c)
    u32 old=CTRL;
    CTRL=(old|BIT(25)|BIT(24))&~BIT(26);
    delay_us(500); CTRL|=BIT(26); delay_us(500);
    u32 raw=(REG(0x3ff48844)>>22)&255;
    CTRL=old;
#endif
    if (raw<TEMP_LOW || raw>TEMP_HIGH) { line("TEMP_STOP",raw);
#ifdef LX6
        send_log(); /* drain buffered UART diagnostics */
#endif
        halt();
    }
    return raw;
}
int safe_temp(void) { return temperature()!=0; }
