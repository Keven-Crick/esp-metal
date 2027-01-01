// SPDX-License-Identifier: MIT
// Keven Crick. RP2350 Hazard3, Pico 2 W, PIO0 SM0. No runtime or SDK.
#include <stdint.h>

// One word carries eight GP2..5 nibbles. The first goes out first.
static void fill(uint32_t *frame, uint64_t state) {
    for (unsigned i = 0; i < 66; ++i) {
        uint32_t symbols = 0;
        for (unsigned j = 0; j < 8; ++j) {
            unsigned k = 8*i+j;
            unsigned d;
            if (k < 16) d = (0xd391u >> (15-k)) & 1;
            else {
                state ^= state >> 12;
                state ^= state << 25;
                state ^= state >> 27;
                d = (unsigned)((state * UINT64_C(2685821657736338717)) >> 63);
            }
            unsigned nibble = (d ? 1u : 2u) | (k == 0 ? 4u : 0u) | (k < 16 ? 8u : 0u);
            symbols |= nibble << (4*j);
        }
        frame[i] = symbols;
    }
}

#ifndef HOST_VECTOR
#define REG(base, off) (*(volatile uint32_t *)((uintptr_t)(base) + (off)))
#define PIO(off) REG(0x50200000u,off)
#define CLK(off) REG(0x40010000u,off)
#define OSC(off) REG(0x40048000u,off)
#define RST(off) REG(0x40020000u,off)
extern const volatile uint64_t seed;

// The linker puts the image definition in the first flash page and enters here.
__attribute__((section(".entry"),noreturn)) void start(void) {
    uint32_t frame[66];
    fill(frame, seed);
    // 12 MHz crystal, no PLL. Set integer divisors to one after source changes.
    OSC(0x0c) = 64;
    OSC(0x00) = 0xfabaa0;
    while (!(OSC(4) & 0x80000000u)) {}
    CLK(0x30) = 2;
    while (!(CLK(0x38) & 4)) {}
    CLK(0x34) = 1u << 16;
    CLK(0x3c) = 0;
    while (!(CLK(0x44) & 1)) {}
    CLK(0x40) = 1u << 16;

    const uint32_t units = 0x800 | 0x200 | 0x40; // PIO0, PADS_BANK0, IO_BANK0
    RST(0x2000) = units;
    RST(0x3000) = units;
    while ((RST(8) & units) != units) {}
    PIO(0) = 0;
    PIO(0x48) = 0x6004; // OUT PINS,4  side 0
    PIO(0x4c) = 0xb042; // MOV Y,Y     side 1
    PIO(0xc8) = 60u << 16; // 200 k instructions/s
    PIO(0xcc) = 1u << 12; // wrap 1 to 0
    PIO(0xd0) = (1u<<30) | (1u<<19) | (1u<<17); // TX join, right, autopull at 32
    PIO(0xdc) = (5u<<26) | (2u<<5);
    PIO(0xd8) = 0xe000; // SET PINS,0
    PIO(0xd8) = 0xe09f; // SET PINDIRS,31
    PIO(0xdc) = (1u<<29) | (4u<<20) | (6u<<10) | 2u;
    PIO(0xd8) = 0; // JMP 0
    PIO(0) = 0x110; // restart SM0 and divider
    for (unsigned pin = 2; pin <= 6; ++pin) {
        REG(0x40028000u,4+pin*8) = 6;    // PIO0
        REG(0x40038000u,4+pin*4) = 0x12; // de-isolate, 4 mA, slow slew, no pulls
    }
    unsigned n = 0;
    for (; n < 8; ++n) PIO(0x10) = frame[n];
    PIO(0) = 1;
    for (;;) {
        while (PIO(4) & (1u<<16)) {}
        PIO(0x10) = frame[n];
        if (++n == 66) n = 0;
    }
}
#else
// Native vector export for a bench check without a connected board.
#include <stdio.h>
int main(void) {
    uint64_t s;
    uint32_t frame[66];
    if (fread(&s,8,1,stdin)!=1 || !s) return 1;
    fill(frame,s);
    return fwrite(frame,4,66,stdout)==66 ? 0 : 1;
}
#endif
