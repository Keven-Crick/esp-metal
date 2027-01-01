/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm.h"
#ifdef C3
#define USB 0x60043000
#elif defined(S3)
#define USB 0x60038000
#endif
#ifdef USB
#define CONF REG(USB+4)
#define SOF (REG(USB+0x24)&2047)
static u32 used;
static u32 waited; /* for can_print(): when a packet last waited for the PC, or 0 before the first */
#endif
/* Defer diagnostic output, not boot, until an instrument reader attaches. */
static u8 logbuf[3072];
static u32 pos, saving;
#ifndef LX6
/* For halt(): from then on the log waits until somebody reads it. */
static u32 stopped;
void last_log(void) { stopped=1; send_log(); }
#else
#define stopped 0
#endif
void serial_init(void) {
#ifdef LX6
    REG(0x3ff40014)=CPU_MHZ==40?((4u<<20)|347):((7u<<20)|694);
    REG(0x3ff40020)=BIT(27)|0x1c; /* APB clock, 8N1 */
#else
    /* Keep the ROM-selected native PHY, pulls and clocks. */
    used=0;
#endif
}
void save_log(void) { saving=1; }
void send_log(void) {
    saving=0;
    for (u32 i=0;i<pos;i++) put(logbuf[i]);
    pos=0; flush();
}
void put(u8 b) {
    if (saving) { if (pos<sizeof logbuf) logbuf[pos++]=b; return; }
    u32 start=cycles();
#ifdef USB
    while (!(CONF&2)) if (!stopped && cycles()-start>CPU_MHZ*200000u) return;
    REG(USB)=b;
    if (++used==60) flush();
#else
    while (((REG(0x3ff4001c)>>16)&255)>=96) if (cycles()-start>CPU_MHZ*200000u) return;
    REG(0x3ff40000)=b;
#endif
}
void flush(void) {
#ifdef USB
    if (used) { CONF=1; used=0; }
#endif
}
void command(u8 expected) {
#ifdef USB
    if (expected=='G') { /* the log still waits, so say why nothing else comes */
        static const char ask[]="Send G to start\n";
        u32 kept=saving;
        saving=0; text(ask); flush(); saving=kept;
        while (!(CONF&4) || (u8)REG(USB)!='G') {}
        return;
    }
    u32 start=cycles();
    while (!(CONF&4)) if (cycles()-start>CPU_MHZ*10000000u) halt();
    if ((u8)REG(USB)!=expected) halt();
#else
    (void)expected;
#endif
}
int try_get(u8 *b) {
#ifdef USB
    if (!(CONF&4)) return 0;
    *b=REG(USB);
#else
    /* Three errors from Espressif's list for this chip. An interrupt can make the count one too low, and then a byte would wait until the next one
     * comes (UART-3.17). So this goes by the places where the chip writes and reads next, and the count only tells 128 bytes from none. An
     * interrupt during the read of a byte can stop the whole chip (CPU-3.21). And after it, the place takes a moment to move on (CPU-3.16). */
    const u32 places=REG(0x3ff40060);
    u32 before;
    if (!(((places>>13)^(places>>2))&127) && !(REG(0x3ff4001c)&255)) return 0;
    __asm__ volatile ("rsil %0, 15" : "=a"(before) :: "memory");
    *b=REG(0x3ff40000);
    __asm__ volatile ("memw\n\tnop; nop; nop; nop; nop; nop\n\twsr.ps %0\n\trsync" :: "a"(before) : "memory");
#endif
    return 1;
}
/* The port takes one packet even if nobody fetches it, so each call sends only one packet of the start-up text. Before that come an empty
 * line and 0.3 s for the PC: esptool may keep the port for 0.2 s, and Linux sends back all it gets until a terminal has set up the port. */
int can_print(void) {
#ifdef USB
    if (!(CONF&2)) { waited=cycles()|1; return 0; }
    if (!saving) return 1;
    if (!waited) { waited=cycles()|1; REG(USB)='\n'; CONF=1; return 0; }
    if (saving==1 && cycles()-waited<CPU_MHZ*300000u) return 0;
#else
    if ((REG(0x3ff4001c)>>16&255)>=36) return 0;
    if (!saving) return 1;
#endif
    u32 n=0;
    saving=0;
    while (n<pos && n<60) put(logbuf[n++]);
    flush();
    for (u32 i=n;i<pos;i++) logbuf[i-n]=logbuf[i];
    pos-=n;
    saving=pos?2:0; /* 2: the text has begun */
    return 0;
}
u32 sof_cycles(void) {
#ifdef USB
    u32 f=SOF,t=cycles(),first=0;
    for (u32 j=0;j<=16;j++) {
        while (SOF==f) if (cycles()-t>CPU_MHZ*40000u) return 0;
        f=SOF;
        if (j==0) first=cycles();
    }
    return cycles()-first;
#else
    return 0;
#endif
}
void text(const char *s) { while (*s) put(*s++); }
void number(u32 x) {
    char s[10]; int i=0;
    do { s[i++]='0'+x%10; x/=10; } while (x);
    while (i) put(s[--i]);
}
void field(const char *key,u32 x) {
    text(key);
    for (int i=28;i>=0;i-=4) put("0123456789abcdef"[(x>>i)&15]);
}
void newline(void) { put('\n'); flush(); }
void line(const char *key,u32 x) { text(key); field("=",x); newline(); }
