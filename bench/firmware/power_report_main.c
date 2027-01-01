/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Say once a second what last reset the chip and whether it lost power. No radio.
 *
 *   POWER flash=1 reset=01 kept=0 boots=1 up_ms=12000
 *
 * reset  the chip's own cause code. On S3, C3 and C5, 01 is power-on and 15 is a USB reset. On the classic
 *        LX6, 01 also follows the enable pin, which its USB chip toggles.
 * kept   1 if marker words in RTC memory survived. On S3, C3 and C5 they outlive a USB reset and are lost with
 *        the power. On the LX6 the enable pin powers the whole chip down, so they are lost either way.
 * boots  starts counted in that same memory since it was last lost.
 * up_ms  time since this start. Host time minus up_ms is the moment the chip started.
 *
 * If a board comes back silent, that memory still tells the story of its last start, because a USB reset does not
 * wipe it: words 3 to 8 at 0x50001000 are the cause, the uptime in ms, reports sent, reports dropped because the last
 * one was not taken, and the USB port's state and frame counter at the last report.
 *
 * It never waits for the host, so a board can be unplugged at any time. It throws away whatever the host
 * sends: bytes left unread across a USB disconnect can leave the receive queue permanently behind. */
#ifdef C5
#include "ebm_c5.h"
#define RESET_CAUSE (REG(C5_LP_CLKRST_RESET_CAUSE)&0x1fu)
#define USB 0x6000f000u
#else
#include "ebm.h"
#ifdef LX6
#define RESET_CAUSE (REG(0x3ff48034u)&63u)
#else
#define RESET_CAUSE (REG(0x60008038u)&63u)
#endif
#ifdef C3
#define USB 0x60043000u
#elif defined(S3)
#define USB 0x60038000u
#endif
#endif
#define MARK ((volatile u32 *)0x50001000u) /* RTC memory, clear of the words boot code uses */
#define MAGIC 0x5afec0deu
#ifndef PERIOD_MS
#define PERIOD_MS 1000u
#endif

static char out[60]; /* one report always fits one USB packet and the UART FIFO */
static u32 len;

static void add(const char *s) { while (*s && len<sizeof out) out[len++]=*s++; }
static void add_number(u32 x) {
    char s[11]; u32 i=10; s[10]=0;
    do { s[--i]=(char)('0'+x%10u); x/=10u; } while (x);
    add(s+i);
}
static void add_hex2(u32 x) {
    char s[3]={"0123456789abcdef"[(x>>4)&15u],"0123456789abcdef"[x&15u],0};
    add(s);
}

/* Send the report, or drop it if the last one has not been read yet. A packet that was committed while the PC was
 * resetting the bus never leaves, and the port then stays full for good. Committing again frees it. */
static void send(void) {
#ifdef USB
    MARK[7]=REG(USB+4u); MARK[8]=REG(USB+0x24u);
    if (!(REG(USB+4u)&2u)) { REG(USB+4u)=1u; MARK[6]++; return; }
    for (u32 i=0;i<len;i++) REG(USB)=(u8)out[i];
    REG(USB+4u)=1u;
#else
    if ((REG(0x3ff4001cu)>>16)&255u) return;
    for (u32 i=0;i<len;i++) REG(0x3ff40000u)=(u8)out[i];
#endif
    MARK[5]++;
}

static void discard_input(void) {
#ifdef USB
    while (REG(USB+4u)&4u) (void)REG(USB);
#endif
}

int main(void) {
    u32 kept=MARK[0]==MAGIC && MARK[1]==~MARK[2];
    u32 boots=kept?MARK[2]+1u:1u;
    MARK[0]=MAGIC; MARK[1]=~boots; MARK[2]=boots;
    u32 cause=RESET_CAUSE, last=cycles(), ms=0, next=0;
    MARK[3]=cause;
    for (u32 i=4u;i<9u;i++) MARK[i]=0;
    for (;;) {
        while (cycles()-last>=CPU_MHZ*1000u) { last+=CPU_MHZ*1000u; MARK[4]=++ms; }
        discard_input();
        if ((int)(ms-next)<0) continue;
        next=ms+PERIOD_MS;
        len=0;
        add("POWER flash="); add_number(HF);
        add(" reset="); add_hex2(cause);
        add(" kept="); add_number(kept);
        add(" boots="); add_number(boots);
        add(" up_ms="); add_number(ms);
        add("\n");
        send();
    }
}
