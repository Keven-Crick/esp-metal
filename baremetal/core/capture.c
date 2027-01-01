/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm.h"
#define R REG
#define ALIGN __attribute__((aligned(16)))
#define now cycles
#define stop halt
enum { CHUNK=2048, FRAMES=32, SPARE=4, N=CHUNK*FRAMES, REPS=8 };
static u8 samples[N+SPARE*CHUNK] ALIGN;
static u8 prior[CHUNK] ALIGN, ref[CHUNK] ALIGN, out[CHUNK] ALIGN;
static void delay_cycles(u32 n) {
    u32 t=now();
    while (now()-t < n) {}
}
/* S3 TRM: SYSTEM peripheral clocks/resets, IO MUX and GPIO Matrix,
   LED PWM controller, LCD_CAM camera, GDMA receive channel 0. */
#define SYS(off) R(0x600c0000u+(off))
#define LED(off) R(0x60019000u+(off))
#define CAM(off) R(0x60041000u+(off))
#define DMA(off) R(0x6003f000u+(off))
#define IN(sig) R(0x60004154u+4u*(sig))
#define OUT(pin) R(0x60004554u+4u*(pin))
#define PAD(pin) R(0x60009004u+4u*(pin))
enum { LO=0xbc, HI=0xb8 }; /* matrix-enable + constant selector */
typedef struct { volatile u32 status; u32 buffer, next; } Desc;
static Desc desc[FRAMES+SPARE] ALIGN;
static void init(void) {
    SYS(0x18)|=BIT(11); SYS(0x1c)|=BIT(6)|BIT(8);
    SYS(0x20)|=BIT(11); SYS(0x24)|=BIT(6)|BIT(8);
    SYS(0x20)&=~BIT(11); SYS(0x24)&=~(BIT(6)|BIT(8));
    DMA(0x3c8)|=BIT(4);
    /* GPIO17 = camera clock loopback. GPIO18 = LEDC LS0 loopback. */
    PAD(17)=BIT(12)|(3u<<10)|BIT(9);
    PAD(18)=BIT(12)|(2u<<10)|BIT(9);
    OUT(17)=BIT(10)|149; OUT(18)=BIT(10)|73;
    R(0x60004024)=BIT(17)|BIT(18);
    IN(149)=BIT(7)|17; IN(150)=HI; IN(151)=HI; IN(152)=HI;
    IN(133)=BIT(7)|18;
    for (u32 i=1;i<8;i++) IN(133+i)=(i==6)?HI:LO;
    /* XTAL / 10 / 4: PWM 1 MHz at 50%. */
    LED(0xd0)=BIT(31)|3;
    LED(0xa0)=BIT(25)|(2560u<<4)|2;
    LED(4)=0; LED(8)=2u<<4;
    LED(12)=BIT(31)|BIT(30)|BIT(20)|BIT(10);
    LED(0)=BIT(4)|BIT(2);
}
static void quiet(void) {
    LED(0)=BIT(4); /* disable channel, idle low; leave routing unchanged */
    LED(0xa0)|=BIT(25)|BIT(22);
}
static void acquire(u32 active) {
    u32 raw=temperature();
    for (u32 i=0;i<sizeof samples;i++) samples[i]=0x80; /* invalid guard poison */
    for (u32 i=0;i<FRAMES+SPARE;i++) {
        desc[i].buffer=(u32)&samples[i*CHUNK];
        desc[i].next=(i+1==FRAMES+SPARE)?0:(u32)&desc[i+1];
        desc[i].status=BIT(31)|CHUNK;
    }
    __asm__ volatile("memw" ::: "memory");
    DMA(0)=13; DMA(0)=12; DMA(4)=BIT(12)|12; DMA(0x48)=5;
    CAM(8)=0; CAM(4)=BIT(29)|(4u<<9); /* XTAL/4, 10 MHz */
    CAM(8)=CHUNK-1; CAM(12)=0; CAM(4)|=BIT(4);
    delay_cycles(120);
    CAM(8)|=BIT(30); CAM(8)&=~BIT(30);
    CAM(8)|=BIT(31); CAM(8)&=~BIT(31);
    DMA(0x14)=0x3ff;
    DMA(0x20)=((u32)desc&0xfffff)|BIT(22);
    IN(152)=LO; CAM(4)|=BIT(4); CAM(8)|=BIT(29);
    delay_cycles(120);
    u32 t=now(), flags=0;
    IN(152)=HI;
    while (desc[FRAMES-1].status&BIT(31)) {
        flags|=DMA(8);
        if ((flags&0x3dc) || now()-t>4000000) break;
    }
    u32 elapsed=now()-t;
    CAM(8)&=~BIT(29); CAM(4)|=BIT(4); DMA(0x20)|=BIT(21);
    flags|=DMA(8);
    __asm__ volatile("memw" ::: "memory");
    u32 bad=0;
    for (u32 i=0;i<FRAMES;i++)
        if ((desc[i].status&0xd0ffffffu)!=(BIT(30)|(CHUNK<<12)|CHUNK)) bad++;
    field("CAP active=",active); field(" temp=",raw); field(" cycles=",elapsed);
    field(" flags=",flags); field(" bad=",bad); field(" d0=",desc[0].status);
    field(" last=",desc[FRAMES-1].status); field(" cam=",CAM(4));
    field(" led=",LED(0)); field(" duty=",LED(16)); field(" state=",DMA(0x24)); newline();
    if (bad || (flags&~32u)!=3) stop();
    command(6);
}

/* 16 signed byte differences. Valid inputs are 0x40/0x41, no saturation. */
__attribute__((noinline,noclone))
static void pie(const u8 *a,const u8 *b,u8 *d) {
    __asm__ volatile(
        "loop %3, 1f\n"
        "ee.vld.128.ip q0, %0, 16\n"
        "ee.vld.128.ip q1, %1, 16\n"
        "ee.vsubs.s8 q2, q0, q1\n"
        "ee.vst.128.ip q2, %2, 16\n"
        "1:\n" : "+&a"(a),"+&a"(b),"+&a"(d) : "a"(CHUNK/16) : "memory");
}
__attribute__((noinline,noclone))
static void scalar(const u8 *a,const u8 *b,u8 *d) {
    for (u32 i=0;i<CHUNK;i++) d[i]=(u8)(a[i]-b[i]);
}
static void bench(void) {
    u32 s=0,p=0,bad=0,edges=0,guard=0,c=~0u;
    for (u32 k=0;k<N;k+=CHUNK) {
        const u8 *a=samples+k;
        for (u32 i=0;i<CHUNK;i++) {
            prior[i]=samples[k+i ? k+i-1 : 0];
            guard+=(a[i]&254u)!=64;
        }
        u32 t=now();
        for (int j=0;j<REPS;j++) {
            scalar(a,prior,ref);
            __asm__ volatile("" ::: "memory");
        }
        s+=now()-t;
        t=now();
        for (int j=0;j<REPS;j++) pie(a,prior,out);
        p+=now()-t;
        for (u32 i=0;i<CHUNK;i++) { bad+=out[i]!=ref[i]; edges+=out[i]!=0; }
        c=crc(c,out,CHUNK);
    }
    field("BENCH scalar=",s); field(" pie=",p); field(" reps=",REPS);
    field(" bad=",bad); field(" guard=",guard); field(" edges=",edges);
    field(" diffcrc=",~c); field(" temp=",temperature()); newline();
    if (bad || guard || !p || !s) stop();
    command(6);
}
void capture(void) {
    u32 cp, enabled;
    __asm__ volatile("rsr.cpenable %0" : "=a"(cp));
    __asm__ volatile("wsr.cpenable %1; rsync; rsr.cpenable %0" : "=a"(enabled) : "a"(cp|9u) : "memory");
    field("REG sys=",SYS(0x60)); field(" cpu=",SYS(0x10)); field(" cp=",enabled);
    field(" samples=",(u32)samples); field(" descriptors=",(u32)desc); newline(); command(6);
    init();
    for (int i=1;i>=0;i--) {
        acquire(i);
        quiet();
        bench();
        frames(samples,CHUNK,FRAMES);
    }
}
