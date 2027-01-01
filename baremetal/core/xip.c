/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* One 64KiB flash page with separate I and D aliases. */
#include "ebm.h"
#define CODE __attribute__((section(".xcode"),noinline,noclone,used))
__attribute__((section(".xconst"),used)) const u32 nibble[16]={
  0,0x1db71064,0x3b6e20c8,0x26d930ac,0x76dc4190,0x6b6b51f4,0x4db26158,0x5005713c,
  0xedb88320,0xf00f9344,0xd6d6a3e8,0xcb61b38c,0x9b64c2b0,0x86d3d2d4,0xa00ae278,0xbdbdf21c};

#ifdef S3
#define WORDS 128
#else
#define WORDS 64
#endif
/* All unrolled work is live: each generated word feeds the next word
 * and all values enter the CRC. Cross many I-cache lines per iteration. */
CODE static u32 generate_block(u32 x,u32 *p) {
#pragma GCC unroll 128
    for (u32 i=0;i<WORDS;i++) {
        x^=x<<13; x^=x>>17; x^=x<<5;
        p[i]=x;
    }
    return x;
}
CODE static u32 fold_block(u32 v,const u32 *p,const volatile u32 *lut) {
#ifdef S3
#pragma GCC unroll 16
#else
#pragma GCC unroll 8
#endif
    for (u32 i=0;i<WORDS;i++) {
        v^=p[i];
#pragma GCC unroll 8
        for (u32 j=0;j<8;j++) v=(v>>4)^lut[v&15u];
    }
    return v;
}
CODE u32 digest(u32 x,const volatile u32 *lut) {
    u32 buf[WORDS],v=~0u;
    for (u32 i=0;i<4096/WORDS;i++) {
        x=generate_block(x,buf);
        v=fold_block(v,buf,lut);
    }
    return ~v;
}
/* Force indirect far call: Xtensa CALL0 displacement cannot span these windows. */
u32 xip_run(u32 seed) {
    u32 (*volatile entry)(u32,const volatile u32 *)=digest;
    return entry(seed,nibble);
}
#ifdef S3
#include "snapshot.h"
#define EXT(x) REG(0x600c4000u+(x))
#endif
/* SRAM-only boot, before CPU1 release. Leave permissions, cache geometry,
 * D-cache routing and I-bus counter filter at measured reset values. */
int icache_xip_init(void) {
#ifdef S3
    if (EXT(0x60)!=0 || EXT(0x64)!=3 || EXT(0x68)!=5 || EXT(0x88)!=2) return 0;
    REG(0x600c5000)=0;
    /* Measured on S3 rev 0.2 only: reserve SRAM0 for cache. Do not
     * alter CPU, D-cache or trace fields, or any permission lock. */
    if (REG(0x600c1014)!=0x7f7 || REG(0x600c1004)!=0x2f) return 0;
    REG(0x600c1014)&=~3u;
    REG(0x600c1004)=(REG(0x600c1004)&~15u)|1u;
    line("usage",REG(0x600c1014)); line("route",REG(0x600c1004));
    if (REG(0x600c1014)!=0x7f4 || REG(0x600c1004)!=0x21) return 0;
    EXT(0x64)&=~3u;
    EXT(0x60)|=1u;
    __asm__ volatile("memw; isync" ::: "memory");
    EXT(0x8c)=0x42000000u;
    EXT(0x90)=4096; /* one 64KiB page at 16 bytes/line */
    EXT(0x88)=1;
    u32 start=cycles();
    while ((EXT(0x88)&3)!=2) if (cycles()-start>=CPU_MHZ*10000u) return 0;
    __asm__ volatile("memw; isync" ::: "memory");
    line("ic_ctrl",EXT(0x60)); line("ic_shut",EXT(0x64));
    line("ic_done",EXT(0x88)); line("slot0",REG(0x600c5000));
    if (!(EXT(0x60)&1) || (EXT(0x64)&3) || REG(0x600c5000)) return 0;
#elif defined(LX6)
    /* Only PRO_CPU fetches mapped code. VAddr1[13] and VAddr0[0]. */
    #define PRO REG(0x3ff00040)
    #define MASK REG(0x3ff00044)
    #define PAGE(i) REG(0x3ff10000+4*(i))
    line("pro_in",PRO); line("mask_in",MASK);
    PRO&=~(BIT(3)|BIT(4));
    PAGE(64+13)=0; PAGE(0)=0;
    PRO|=BIT(4);
    u32 start=cycles();
    while (!(PRO&BIT(5))) if (cycles()-start>10000*CPU_MHZ) return 0;
    PRO&=~BIT(4);
    MASK&=~(BIT(0)|BIT(2)|BIT(4));
    PRO|=BIT(3);
    __asm__ volatile("memw; isync" ::: "memory");
    line("pro_out",PRO); line("mask_out",MASK);
    line("page_i",PAGE(77)); line("page_d",PAGE(0));
    if (!(PRO&8) || (MASK&21) || PAGE(77) || PAGE(0)) return 0;
#else
    REG(0x600c5000)=0;
    REG(0x600c4004)&=~3u;
    REG(0x600c4000)|=1;
    __asm__ volatile("fence iorw,iorw; fence.i" ::: "memory");
#endif
    return 1;
}
int xip_test(void) {
#ifdef S3
    snapshot();
#endif
    if (!icache_xip_init()) return 0;
    line("entry_x",(u32)digest);
#ifdef LX6
    send_log();
#endif
    u32 crc=xip_run(0x51a7c0deu);
    u32 mut=xip_run(0x51a7c0dfu);
    line("cpu0_crc",crc); line("mut_crc",mut);
#ifdef S3
    line("i_access",EXT(0xcc)); line("i_miss",EXT(0xc8));
#endif
    return crc==0x5e8794aeu && mut!=0x5e8794aeu && mut==0x56c694feu;
}
