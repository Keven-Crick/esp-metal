/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. RTC_CNTL, SYSTEM/DPORT, SPI1, TIMG: chip TRMs. */
#include "ebm.h"
#if defined(C3)
#define RTC_WDT 0x60008090
#define PER 0x600c0008
#define SYS 0x600c0058
#elif defined(S3)
#define RTC_WDT 0x60008098
#define PER 0x600c0010
#define SYS 0x600c0060
#else
#define RTC_WDT 0x3ff4808c
#define PER 0x3ff0003c
#define SYS 0x3ff48070
#endif
#ifdef LX6
#define TG 0x3ff5f000
#define SPI 0x3ff42000
#define DATA 0x80
#define RESET 0x3ff48034
#define GATES 0x3ff000c0
#else
#define TG 0x6001f000
#define SPI 0x60002000
#define DATA 0x58
#define RESET 0x60008038
#define GATES (PER+8)
#endif
u32 cycles(void) {
    u32 t;
#ifdef C3
    __asm__ volatile("csrr %0,0x7e2":"=r"(t)::"memory");
#else
    __asm__ volatile("memw; rsr.ccount %0":"=a"(t)::"memory");
#endif
    return t;
}
void delay_us(u32 us) {
    u32 t=cycles();
    while (cycles()-t < us*CPU_MHZ) {}
}
void halt(void) {
#ifndef LX6
    last_log();
#endif
#ifdef C3
    for (;;) __asm__ volatile("wfi");
#else
    for (;;) __asm__ volatile("waiti 15");
#endif
}
static u32 watchdogs(void) {
    u32 bad=0, bits=BIT(13)|BIT(15);
    REG(GATES)|=bits;
#ifdef LX6
    REG(GATES+4)&=~bits;
#else
    REG(GATES+8)&=~bits;
#endif
    for (u32 p=TG;p<=TG+0x1000;p+=0x1000) {
        REG(p+0x64)=0x50d83aa1;
        u32 c=REG(p+0x48)&~(BIT(31)|BIT(14));
#ifdef C3
        c|=BIT(22);
#endif
        REG(p+0x48)=c;
        REG(p+0x64)=0;
        bad|=REG(p+0x48)&(BIT(31)|BIT(14));
    }
    REG(RTC_WDT+24)=0x50d83aa1;
#ifdef LX6
    bits=BIT(31)|BIT(10);
#else
    bits=BIT(31)|BIT(12);
#endif
    REG(RTC_WDT)&=~bits;
    REG(RTC_WDT+24)=0;
    bad|=REG(RTC_WDT)&bits;
#ifndef LX6
    REG(RTC_WDT+32)=0x8f1d312a;
    REG(RTC_WDT+28)=(REG(RTC_WDT+28)&~(BIT(31)|BIT(29)|BIT(28)))|BIT(30);
    REG(RTC_WDT+32)=0;
    bad|=(~REG(RTC_WDT+28))&BIT(30);
#endif
    return bad;
}
/* No memory-mapped flash access here. Restore SPI1 routing before XIP. */
static u32 capacity;
u32 flash_bytes(void) { return capacity; }
static u32 jedec(void) {
#if defined(LX6) && !HF
    /* WROOM default SD pads, direct SPI function 1, input enabled. */
    for (u32 p=0x3ff49054;p<=0x3ff49068;p+=4) REG(p)=0x1b00;
#endif
#if !HF && !defined(LX6)
    /* Direct IO_MUX, flash Q/D/WP/HOLD/CS0/CLK only. */
    u32 base=
#ifdef C3
        12;
#else
        27;
#endif
    for (u32 i=base;i<base+6;i++) {
        line("pad",REG(0x60009004+4*i));
        REG(0x60009004+4*i)=0xb00;
    }
#endif
    u32 misc=REG(SPI+0x34), w=REG(SPI+DATA), t=cycles();
    REG(SPI+0x34)=(misc&~1u)|2u;
#ifndef LX6
    u32 ctrl=REG(SPI+8),clk=REG(SPI+0x14),user=REG(SPI+0x18),cmd=REG(SPI+0x20),len=REG(SPI+0x28);
    REG(SPI+8)=BIT(21)|BIT(18)|BIT(19);
    REG(SPI+0x14)=0x00070307;
    REG(SPI+0x18)=BIT(31)|BIT(28);
    REG(SPI+0x20)=0x7000009f;
    REG(SPI+0x28)=23;
    const u32 start=BIT(18);
#else
    const u32 start=BIT(28);
#endif
    REG(SPI+DATA)=0;
    REG(SPI)=start; /* FLASH_RDID, opcode 9F */
    while (REG(SPI)&start) if (cycles()-t>CPU_MHZ*10000u) halt();
    u32 id=REG(SPI+DATA)&0xffffffu;
#ifndef LX6
    REG(SPI+8)=ctrl; REG(SPI+0x14)=clk; REG(SPI+0x18)=user;
    REG(SPI+0x20)=cmd; REG(SPI+0x28)=len;
#endif
    REG(SPI+DATA)=w;
    REG(SPI+0x34)=misc;
    u32 exp=id>>16;
    if ((id&255)!=0 && (id&255)!=255 && exp>=19 && exp<=28) capacity=1u<<exp;
    return id;
}
static void clock_setup(void) {
    /* ROM has started BBPLL for MSPI. Select CPU source and post-divider. */
#ifdef LX6
    REG(0x3ff66000)&=~1023u;
#if CPU_MHZ==40
    REG(SYS)&=~(3u<<27);
#else
    REG(0x3ff4807c)|=7u<<11;
    delay_us(50);
    REG(PER)=(REG(PER)&~3u)|1;
    REG(SYS)=(REG(SYS)&~(3u<<27))|BIT(27);
#endif
#else
#if CPU_MHZ==40
    REG(SYS)&=~0xfffu;
#else
    REG(PER)=(REG(PER)&~7u)|BIT(2)|(CPU_MHZ==160?1:2);
    REG(SYS)=(REG(SYS)&~0xfffu)|BIT(10);
#endif
#endif
}
void boot(void) {
#ifdef C3
    __asm__ volatile("csrwi 0x7e0,1; csrwi 0x7e1,1" ::: "memory");
#endif
    u32 bad=watchdogs();
    u32 prior=REG(SYS);
#ifdef LX6
    /* Wait for ROM download reply or flash banner to drain before switching clocks. */
    while (REG(0x3ff4001c)&0x00ff0000u) {}
    delay_us(100);
#endif
#ifndef LX6
    u32 volts=core_voltage();
#endif
    clock_setup();
    serial_init();
    save_log();
    line("mode_flash",HF); line("reset",REG(RESET)&63);
    line("wdt_bad",bad); line("sys_in",prior); line("sys",REG(SYS)); line("cpu",REG(PER));
#ifndef LX6
    line("vcore",volts);
#endif
    #ifdef LX6
    line("uart_div",REG(0x3ff40014));
#endif
    line("jedec_le",jedec());
    line("bytes",capacity);
#if HF
    line("ts_raw",temperature());
    int ok=xip_test(); line("xip",ok);
    if (!ok) { send_log(); halt(); }
#endif
    if (bad) { send_log(); halt(); }
    main();
    flush(); halt();
}
