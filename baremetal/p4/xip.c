/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Zero-ROM-call ESP32-P4 L1/L2 Cache + SPIMEM0 MMU Flash XIP verification.
 * Maps physical flash page 0 (0x00000..0x0FFFF) into Flash XIP window 0x40000000..0x4000FFFF.
 *
 * Public ESP-IDF anchors (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - SPI_MEM_C_MMU_ITEM_CONTENT_REG (0x5008C37C): SOC_MMU_FLASH_VALID = BIT(12) (ext_mem_defs.h:57)
 *   - SPI_MEM_C_MMU_ITEM_INDEX_REG   (0x5008C380)
 *   - SPI_MEM_C_MMU_POWER_CTRL_REG   (0x5008C384): PAGE_SIZE[4:3]=0 (64 KiB), FORCE_PU=BIT(2)
 *   - CACHE_L1_ICACHE_CTRL_REG       (0x3FF10000): SHUT_IBUS0=BIT(0)
 *   - CACHE_L1_DCACHE_CTRL_REG       (0x3FF10004): SHUT_DBUS0=BIT(0)
 *   - CACHE_SYNC_CTRL_REG            (0x3FF10098): INVALIDATE_ENA=BIT(0), SYNC_DONE=BIT(4)
 *   - CACHE_SYNC_MAP_REG             (0x3FF1009C): [5:0] L1-I0..3, L1-D, L2-Cache
 *   - CACHE_SYNC_ADDR_REG            (0x3FF100A0)
 *   - CACHE_SYNC_SIZE_REG            (0x3FF100A4) */
#include "ebm_p4.h"

#define XCODE __attribute__((section(".xcode"), noinline, noclone, used))

__attribute__((section(".xconst"), used)) const u32 p4_xip_nibble[16] = {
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

XCODE u32 p4_xip_digest(u32 x, const volatile u32 *lut)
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
    u32 (*volatile entry)(u32, const volatile u32 *) = p4_xip_digest;
    return entry(seed, p4_xip_nibble);
}

int xip_test(void)
{
    /* Ensure 64 KiB MMU page size ([4:3]=0) and MMU RAM powered up (BIT2). */
    REG(P4_MMU_POWER_CTRL) = (REG(P4_MMU_POWER_CTRL) & ~(3u << 3)) | P4_BIT(2);
    /* Map Flash MMU entry 0 (0x40000000..0x4000FFFF) -> physical flash page 0 (0x00000..0x0FFFF). */
    REG(P4_MMU_ITEM_INDEX)   = 0u;
    REG(P4_MMU_ITEM_CONTENT) = P4_MMU_FLASH_VALID_BIT | 0u; /* BIT(12) | page 0 */
    p4_fence();

    /* Enable Core 0 L1 ICache and L1 DCache (clear SHUT_IBUS0=BIT0, SHUT_DBUS0=BIT0). */
    REG(P4_CACHE_L1_ICACHE_CTRL) &= ~P4_BIT(0);
    REG(P4_CACHE_L1_DCACHE_CTRL) &= ~P4_BIT(0);
    p4_fence();

    /* Hardware L1 + L2 Cache invalidate across 64 KiB Flash page at 0x40000000 (zero ROM calls). */
    if (!p4_cache_sync(0x3Fu, 0x40000000u, 0x10000u, P4_BIT(0))) return 0;
    __asm__ volatile("fence iorw, iorw; fence.i" ::: "memory");

    line("entry_x", (u32)(uptr)p4_xip_digest);
    u32 crc = xip_run(0x51a7c0deu);
    u32 mut = xip_run(0x51a7c0dfu);
    line("cpu0_crc", crc);
    line("mut_crc", mut);
    return (crc == 0x5e8794aeu && mut != 0x5e8794aeu && mut == 0x56c694feu);
}
