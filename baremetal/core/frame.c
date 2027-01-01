/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm.h"
static u8 packet[28+2048];
static void le(u8 *p,u32 x) {
    for (int i=0;i<4;i++) { *p++=x; x>>=8; }
}
u32 crc(u32 c,const u8 *b,u32 n) {
    while (n--) {
        c^=*b++;
        for (int j=0;j<8;j++) c=(c>>1) ^ ((0u-(c&1)) & 0x82f63b78u);
    }
    return c;
}
void frames(const u8 *samples,u32 chunk,u32 count) {
    if (chunk>2048 || chunk%2) halt();
    for (u32 seq=0;seq<=count;seq++) {
    for (u32 i=0;i<sizeof packet;i++) packet[i]=0;
    packet[0]='E'; packet[1]='B'; packet[2]='M'; packet[3]='1'; packet[4]=1;
    le(packet+8,seq);
    u8 *b=packet+28;
    u32 len=chunk;
    if (seq==count) {
        packet[5]=1; len=25;
        le(b,(chunk*count)/2); le(b+8,count); b[24]=1;
    } else {
        le(packet+16,chunk/2);
        for (u32 i=0;i<chunk;i++) b[i]=samples[seq*chunk+i];
    }
    le(packet+20,len);
    le(packet+24,~crc(crc(~0u,packet,24),b,len));
    for (u32 i=0;i<28+len;i++) put(packet[i]);
    flush(); command(6);
}
}
