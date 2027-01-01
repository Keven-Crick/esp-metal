/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Zero-ROM-call ESP32-C6 L1 Cache + MSPI0 MMU Flash XIP verification.
 * Maps physical flash page 0 (0x00000..0x0FFFF) into unified I/D XIP window 0x42000000..0x4200FFFF.
 *
 * Public anchors:
 *   - SPI_MEM_MMU_ITEM_CONTENT_REG(0) (0x6000237C): SOC_MMU_VALID = BIT(9) (ext_mem_defs.h:43)
 *   - SPI_MEM_MMU_ITEM_INDEX_REG(0)   (0x60002380)
 *   - SPI_MEM_MMU_POWER_CTRL_REG(0)   (0x60002384): PAGE_SIZE[4:3]=0 (64 KiB), FORCE_PU=BIT(2)
 *   - EXTMEM_L1_CACHE_CTRL_REG        (0x600C8004): SHUT_IBUS=BIT(0), SHUT_DBUS=BIT(1)
 *   - EXTMEM_L1_CACHE_SYNC_CTRL_REG   (0x600C8098): INVALIDATE_ENA=BIT(0), SYNC_DONE=BIT(4)
 *   - EXTMEM_L1_CACHE_SYNC_MAP_REG    (0x600C809C)
 *   - EXTMEM_L1_CACHE_SYNC_ADDR_REG   (0x600C80A0)
 *   - EXTMEM_L1_CACHE_SYNC_SIZE_REG   (0x600C80A4) */
#include "ebm_c6.h"

#define XCODE __attribute__((section(".xcode"), noinline, noclone, used))

__attribute__((section(".xconst"), used)) const u32 c6_xip_nibble[16] = {
    0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
    0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
    0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
    0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu
};

XCODE static u32 generate_block(u32 x, u32 *p)
{
    for (u32 i = 0u; i < 64u; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        p[i] = x;
    }
    return x;
}

XCODE static u32 fold_block(u32 v, const u32 *p, const volatile u32 *lut)
{
    for (u32 i = 0u; i < 64u; ++i) {
        v ^= p[i];
        for (u32 j = 0u; j < 8u; ++j) v = (v >> 4) ^ lut[v & 15u];
    }
    return v;
}

XCODE u32 c6_xip_digest(u32 x, const volatile u32 *lut)
{
    u32 buf[64], v = ~0u;
    for (u32 i = 0u; i < 64u; ++i) {
        x = generate_block(x, buf);
        v = fold_block(v, buf, lut);
    }
    return ~v;
}

u32 xip_run(u32 seed)
{
    u32 (*volatile entry)(u32, const volatile u32 *) = c6_xip_digest;
    return entry(seed, c6_xip_nibble);
}

int xip_test(void)
{
    /* Ensure 64 KiB MMU page size ([4:3]=0) and MMU RAM powered up (BIT2). */
    REG(C6_MMU_POWER_CTRL) = (REG(C6_MMU_POWER_CTRL) & ~(3u << 3)) | C6_BIT(2);
    /* Map MMU entry 0 (0x42000000..0x4200FFFF) -> physical flash page 0 (0x00000..0x0FFFF). */
    REG(C6_MMU_ITEM_INDEX)   = 0u;
    REG(C6_MMU_ITEM_CONTENT) = C6_MMU_VALID_BIT | 0u; /* BIT(9) | page 0 */
    c6_fence();

    /* Enable unified L1 Cache IBUS0 & DBUS0 (clear SHUT_IBUS=BIT0, SHUT_DBUS=BIT1). */
    REG(C6_CACHE_CTRL) &= ~(C6_BIT(0) | C6_BIT(1));
    c6_fence();

    /* Hardware L1 Cache invalidate across 64 KiB page at 0x42000000 (zero ROM calls). */
    REG(C6_CACHE_SYNC_MAP)  = 0x3Fu;
    REG(C6_CACHE_SYNC_ADDR) = 0x42000000u;
    REG(C6_CACHE_SYNC_SIZE) = 0x10000u;
    REG(C6_CACHE_SYNC_CTRL) = C6_BIT(0); /* EXTMEM_L1_CACHE_INVALIDATE_ENA */
    u32 t0 = cycles();
    while (!(REG(C6_CACHE_SYNC_CTRL) & C6_BIT(4))) { /* EXTMEM_L1_CACHE_SYNC_DONE */
        if ((u32)(cycles() - t0) >= (u32)CPU_MHZ * 10000u) return 0;
    }
    __asm__ volatile("fence iorw, iorw; fence.i" ::: "memory");

    line("entry_x", (u32)(uptr)c6_xip_digest);
    u32 crc = xip_run(0x51a7c0deu);
    u32 mut = xip_run(0x51a7c0dfu);
    line("cpu0_crc", crc);
    line("mut_crc", mut);
    return (crc == 0x5e8794aeu && mut != 0x5e8794aeu && mut == 0x56c694feu);
}
