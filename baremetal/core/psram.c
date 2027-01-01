/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3R8, CS1 octal RAM. Destructive. See OPI.md. */
#include "ebm.h"

#define S1(x) REG(0x60002000u + (x))
#define S0(x) REG(0x60003000u + (x))
#define DC(x) REG(0x600c4000u + (x))
#define PAD(n) REG(0x60009004u + 4u*(n))
#define INPUT(n) REG(0x60004154u + 4u*(n))
#define PAGE(n) REG(0x600c5000u + 4u*(128u+(n)))
#define RAM_BASE 0x3c800000u
#define RAM_LEN  0x00800000u
#define GO (1u<<18)
#define COUNT(a) (sizeof(a)/sizeof((a)[0]))

static void fence(void)
{
    __asm__ volatile ("memw" ::: "memory");
}

static int fail(u32 stage)
{
    line("opi_fail",stage);
    return 0;
}

/* CS1 only. The caller has already disabled flash selection. Mode register
 * addresses are full-width; the first received octet is in W0[7:0]. */
static int mr(u32 addr, u32 *pair, int write, u32 dummy)
{
    S1(0x04) = addr;
    S1(0x18) = write ? 0xc8000000u : 0xf0000000u;
    S1(0x1c) = (31u<<26) | (write ? 0u : dummy-1u);
    S1(0x20) = (15u<<28) | (write ? 0xc0c0u : 0x4040u);
    S1(0x58) = write ? *pair : 0u;
    fence();
    S1(0) = GO;
    u32 start = cycles();
    while (S1(0) & GO) {
        if (cycles()-start >= 240000u) return 0;
    }
    if (!write) *pair = S1(0x58) & 0xffffu;
    return 1;
}

static int identify(u32 a, u32 b)
{
    /* MR1 vendor AP; MR2 KGD and 64 Mbit (independent of revision). */
    return (a & 0x1f00u)==0x0d00u && (b & 0x87u)==0x83u;
}

/* Preserve non-timing fields and the adjacent register. */
static int timing(u32 addr, u32 before, u32 mask, u32 bits, u32 dummy)
{
    u32 val = (before & ~mask) | bits;
    if (before != val && !mr(addr,&val,1,dummy)) return 0;
    if (!mr(addr,&val,0,dummy)) return 0;
    line("opi_mr_verify",(addr<<16)|val);
    return (val & mask)==bits;
}

static int setup_device(u32 block)
{
    u32 a=0, b=0, x=0, y=0;
    /* Sample using pad DQS. Try DTR edge and whole-clock dummy units;
     * no mode or array writes until two matching ID observations. */
    static const u32 counts[] = {8,4,10,6,12,16,18,20};
    for (u32 i=0; i<COUNT(counts); ++i) {
        u32 d = counts[i];
        if (!mr(0,&a,0,d) || !mr(2,&b,0,d)) return 2;
        line("opi_mr0123",a|(b<<16));
        if (!identify(a,b)) continue;
        if (!mr(0,&x,0,d) || !mr(2,&y,0,d)) return 2;
        if (x!=a || y!=b) return 3;
        line("opi_id_dummy",d);
        if (!safe_temp()) return 4;
        if (!mr(4,&x,0,d) || !mr(8,&y,0,d)) return 2;
        line("opi_mr4589",x|(y<<16));
        /* AP Xccela OPI: exercise power-up timing fields, not POR. */
        if (!timing(0,a,0x3fu,0x09u,d) || !timing(4,x,0xe0u,0x40u,d) ||
            !timing(8,y,7u,5u,d)) return 13;
        delay_us(100);
        if (!mr(0,&a,0,d) || !mr(2,&b,0,d) || !mr(4,&x,0,d) || !mr(8,&y,0,d)) return 2;
        line("default_mr0123",a|(b<<16)); line("default_mr4589",x|(y<<16));
        if (!identify(a,b) || (a&255u)!=9u || (x&0xe0u)!=0x40u || (y&7u)!=5u) return 13;
        /* Fixed read latency 2*5 clocks, write latency 5 clocks;
         * aligned wrap length equal to one DCache line. */
        if (!timing(0,a,0x3cu,0x28u,d)) return 5;
        if (!timing(4,x,0xe0u,0x40u,d)) return 6;
        if (!timing(8,y,7u,block,d)) return 7;
        if (!mr(0,&a,0,d) || !mr(2,&b,0,d) || !mr(4,&x,0,d) || !mr(8,&y,0,d)) return 2;
        line("final_mr0123",a|(b<<16)); line("final_mr4589",x|(y<<16));
        if (!identify(a,b) || (a&255u)!=0x29u || (x&0xe0u)!=0x40u || (y&7u)!=block) return 14;
        return 0;
    }
    return 3;
}

static int connect(u32 block)
{
    /* Save SPI1 user transaction state, not its write-to-start CMD. */
    static const u32 off[] = {4,8,0x14,0x18,0x1c,0x20,0x24,0x28,0x3c,0x58,0xa8,0xe0,0x34};
    u32 save[COUNT(off)];
    if (S1(0) || (S1(0x34)&0x400u) || (S0(0x34)&0x100u)) return 1;
    for (u32 i=0; i<COUNT(off); ++i) save[i]=S1(off[i]);
    S1(0x34)=1u; /* CS0 disabled, CS1 enabled, no keep-active */
    if ((S1(0x34)&3u)!=1u) return 1;
    for (u32 i=27;i<=32;i++) PAD(i)=0xb00;
    PAD(26)=0x900u; /* SPICS1, pull up, drive 2 */
    for (u32 i=0; i<5; ++i) {
        PAD(33+i)=0x4a00u;  /* SPIIO4..7 and DQS: function 4, input on */
        INPUT(7+i)&=~0x80u;
    }
    /* Divide core by 4,6,8,12 respectively to give 20 MHz. */
    static const u32 clocks[]={0x030103u,0x050205u,0x070307u,0x0b050bu};
    u32 clk=clocks[S0(0xec)&3u];
    S0(0x50)=clk;
    S0(0xdc)=0x06000087u; /* setup/hold on, tSHSL >= 4 core ticks */
    S1(0x14)=clk;
    S1(8)=0x002c2270u; /* WP, idle Q/D high, fast, CMD/ADDR/IN/OUT octal */
    S1(0x3c)=2u;
    S1(0xa8)=0;
    S1(0xe0)=0x20000023u; /* DDR, variable dummy, external DQS */
    S1(0x24)=15u;
    S1(0x28)=15u;
    delay_us(200);
    int status=setup_device(block);
    /* Don't reselect CS0 under a stalled transaction. Reset required. */
    if (S1(0)&GO) return 2;
    for (u32 i=0; i<COUNT(off); ++i) S1(off[i])=save[i];
    fence();
    return status;
}

static int sync_done(void)
{
    u32 start=cycles();
    while ((DC(0x28)&15u)!=8u) {
        if (cycles()-start >= 120000000u) return 0;
    }
    return 1;
}

static int sync_ram(u32 cmd, u32 block)
{
    fence();
    DC(0x2c)=RAM_BASE;
    DC(0x30)=RAM_LEN>>(4u+block);
    DC(0x28)=cmd;
    fence();
    return sync_done();
}

static int map_ram(u32 block)
{
    /* Only the external RAM path of SPI0; leave flash framing intact. */
    S0(0xbc)=0;
    S0(0xe4)=0x3021u; /* DDR, external DQS, fixed latency */
    S0(0x44)=15u<<18;
    S0(0x48)=0xf0000000u;
    S0(0x4c)=0xf0008080u;
    /* Four address bytes; DTR dummy edges (RL-1)*2 and (WL-1)*2. */
    S0(0x40)=(7u<<22)|(3u<<20)|(31u<<14)|(17u<<6)|0x39u;
    for (u32 i=0; i<128; ++i) PAGE(i)=0x8000u|i;
    fence();
    for (u32 i=0; i<128; ++i) {
        if ((PAGE(i)&0xffffu)!=(0x8000u|i)) return 8;
    }
    DC(4)&=~1u;
    DC(0)|=1u;
    fence();
    if ((DC(0x28)&7u) && !sync_done()) return 9;
    if (!sync_ram(1,block)) return 9;
    return 0;
}

static inline u32 next_word(u32 x)
{
    x^=x<<13;
    x^=x>>17;
    return x^(x<<5);
}

static int exercise(u32 block)
{
    volatile u32 *const ram=(volatile u32 *)RAM_BASE;
    const u32 seed=(cycles()^0x36a1d905u)|1u;
    line("opi_seed",seed);
    u32 s=seed;
    line("opi_bytes",RAM_LEN);
    for (u32 i=0; i<RAM_LEN/4u; ++i) {
        if (!(i&0xffffu) && !safe_temp()) return fail(10);
        s=next_word(s);
        ram[i]=s;
    }
    /* Commit all dirty lines, THEN discard all cached copies. */
    if (!sync_ram(2,block) || !sync_ram(1,block)) return fail(11);
    line("opi_written",RAM_LEN);
    u32 lut[16];
    for (u32 i=0;i<16;++i) {
        u32 v=i;
        for (u32 k=0;k<4;++k) v=(v>>1)^(0xedb88320u & (0u-(v&1u)));
        lut[i]=v;
    }
    u32 crc=~0u, bad=0;
    s=seed;
    for (u32 i=0; i<RAM_LEN/4u; ++i) {
        if (!(i&0xffffu) && !safe_temp()) return fail(12);
        u32 v=ram[i];
        s=next_word(s);
        if (s!=v && ++bad==1u) {
            line("opi_bad_offset",i*4u);
            line("opi_expected",s);
            line("opi_actual",v);
        }
        crc^=v;
        for (u32 k=0;k<8;++k) crc=(crc>>4)^lut[crc&15u];
    }
    line("opi_crc32",~crc);
    line("opi_bad_words",bad);
    return bad==0u;
}

int psram_test(void)
{
    if (!safe_temp()) return fail(4);
    u32 ctrl=DC(0), block=(ctrl>>3)&3u;
    line("opi_dcache",ctrl);
    if (block==3u || (!block && (ctrl&4u))) return fail(1);
    int status=connect(block);
    if (status) return fail((u32)status);
    status=map_ram(block);
    if (status) return fail((u32)status);
    int ok=exercise(block);
    /* Only internal SRAM from here on. No further array access: a chip
     * reset alone may leave the device in the test's 16-byte mode. */
    fence();
    status=connect(5); /* MR8[2:0] = 5, 32-byte hybrid; includes readback */
    line("opi_handoff_ok",status==0);
    if (status) return fail((u32)status);
    return ok;
}
