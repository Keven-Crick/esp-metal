/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2022-2026 Espressif Systems (Shanghai) CO LTD */
/* SPDX-FileCopyrightText: 2026 Keven Crick */
/* ESP32-C5 boot: switches the watchdogs off, takes the CPU from the 48 MHz crystal to 240 MHz, reads the flash chip's ID
 * and checks that code runs from mapped flash. No ROM calls.
 *
 * Written for this project from the ESP32-C5 technical reference manual and ESP-IDF v5.5.6. Some steps follow that
 * project's C source, so this file is only under its licence. From its components folder:
 *   hal/esp32c5/include/hal/mwdt_ll.h, lpwdt_ll.h    watchdogs
 *   bootloader_support/src/esp32c5/bootloader_esp32c5.c, hal/esp32c5/include/hal/axi_icm_ll.h    bus reset
 *   hal/esp32c5/include/hal/clk_tree_ll.h            clock source and dividers
 *   hal/esp32c5/include/hal/cache_ll.h, mmu_ll.h     mapped flash
 *   esp_hw_support/port/esp32c5/rtc_time.c           measuring a clock against the crystal */
#include "ebm_c5.h"

static u32 g_jedec;
static u32 g_flash_bytes;

u32 cycles(void)
{
    u32 t;
    __asm__ volatile("csrr %0, mcycle" : "=r"(t) :: "memory");
    return t;
}

void delay_us(u32 us)
{
    u32 t = cycles();
    u32 wait = us * (u32)CPU_MHZ;
    while ((u32)(cycles() - t) < wait) {}
}

/* Keeps discarding USB input. If bytes are unread when the link drops, the port stays two packets behind
 * afterwards: the board looks deaf to its host, and only a watchdog reset or a power cycle helps. */
void halt(void)
{
    last_log();
    for (;;) if (REG(C5_USJ_EP1_CONF) & 4u) (void)REG(C5_USJ_EP1);
}

u32 c5_chip_rev(void)
{
    /* EFUSE_BLOCK1 word 2 at EFUSE_BASE + 0x44 + 8 = 0x600B484C */
    u32 w2 = REG(C5_EFUSE_BASE + 0x4Cu);
    u32 minor = w2 & 0x0Fu;
    u32 major = (w2 >> 4) & 0x03u;
    return (major << 8) | minor;
}

static u32 disarm_watchdogs(void)
{
    u32 bad = 0u;

    /* Enable TIMG0 & TIMG1 APB clocks, release reset. */
    REG(C5_PCR_TG0_CONF) = (REG(C5_PCR_TG0_CONF) | EBM_BIT(0)) & ~EBM_BIT(1);
    REG(C5_PCR_TG1_CONF) = (REG(C5_PCR_TG1_CONF) | EBM_BIT(0)) & ~EBM_BIT(1);
    ebm_fence();

    /* Disarm MWDT0 & MWDT1 (WDT_EN=BIT31, FLASHBOOT_MOD_EN=BIT14, CONF_UPDATE_EN=BIT22). */
    const u32 tgs[2] = { C5_TIMG0_BASE, C5_TIMG1_BASE };
    for (u32 i = 0u; i < 2u; ++i) {
        u32 p = tgs[i];
        REG(p + 0x64u) = C5_WDT_WKEY;
        u32 c = (REG(p + 0x48u) & ~(EBM_BIT(31) | EBM_BIT(14))) | EBM_BIT(22);
        REG(p + 0x48u) = c;
        REG(p + 0x64u) = 0u;
        ebm_fence();
        bad |= REG(p + 0x48u) & (EBM_BIT(31) | EBM_BIT(14));
    }

    /* Disarm LP_WDT (RWDT: WDT_EN=BIT31, FLASHBOOT_MOD_EN=BIT12). */
    REG(C5_LP_WDT_WPROTECT) = C5_WDT_WKEY;
    REG(C5_LP_WDT_CONFIG0) &= ~(EBM_BIT(31) | EBM_BIT(12));
    REG(C5_LP_WDT_WPROTECT) = 0u;
    ebm_fence();
    bad |= REG(C5_LP_WDT_CONFIG0) & (EBM_BIT(31) | EBM_BIT(12));

    /* Disarm Super Watchdog (SWD: DISABLE=BIT30, AUTO_FEED_EN=BIT18). */
    REG(C5_LP_WDT_SWD_WPROTECT) = C5_WDT_WKEY;
    REG(C5_LP_WDT_SWD_CONFIG) = (REG(C5_LP_WDT_SWD_CONFIG) & ~EBM_BIT(31)) | EBM_BIT(30) | EBM_BIT(18);
    REG(C5_LP_WDT_SWD_WPROTECT) = 0u;
    ebm_fence();
    bad |= (~REG(C5_LP_WDT_SWD_CONFIG)) & EBM_BIT(30);

    return bad;
}

/* 0: 48 MHz from the crystal, 3: 240 MHz from the PLL. */
static void clock_source(u32 source)
{
    REG(C5_PCR_SYSCLK_CONF) = (REG(C5_PCR_SYSCLK_CONF) & ~(3u << 16)) | (source << 16);
    ebm_fence();
    REG(C5_PCR_BUS_CLK_UPDATE) = 1u;
    const u32 t0 = cycles();
    while (REG(C5_PCR_BUS_CLK_UPDATE) & 1u) {
        if ((u32)(cycles() - t0) > (u32)XTAL_MHZ * 5000u) break;
    }
}

static void clock_setup_240m(void)
{
    /* Set CPU = PLL_F240M / 1 = 240 MHz, AHB = PLL_F240M / 6 = 40 MHz (<= 48 MHz spec),
     * APB = AHB / 1 = 40 MHz. */
    REG(C5_PCR_CPU_FREQ_CONF) = (REG(C5_PCR_CPU_FREQ_CONF) & ~0xFFu) | 0u;
    REG(C5_PCR_AHB_FREQ_CONF) = (REG(C5_PCR_AHB_FREQ_CONF) & ~0xFFu) | 5u;
    REG(C5_PCR_APB_FREQ_CONF) = (REG(C5_PCR_APB_FREQ_CONF) & ~0xFFFFu) | 0u;
    clock_source(3u);
    /* Release any PMU root-clock select lock. */
    REG(C5_PMU_IMM_SLP_SYSCLK) = EBM_BIT(31);
    ebm_fence();
}

u32 c5_timg0_cali(u32 clk_sel, u32 max_cycles)
{
    if (max_cycles == 0u || max_cycles > 0x7FFFu) return 0u;
    /* Enable TIMG0 XTAL reference clock (BIT2=CLK_EN, BIT0=0 no reset) and select source in PCR_CTRL_32K_CONF. */
    REG(C5_PCR_TG_XTAL_CONF) = (REG(C5_PCR_TG_XTAL_CONF) & ~EBM_BIT(0)) | EBM_BIT(2);
    REG(C5_PCR_BASE + 0x130u) = (REG(C5_PCR_BASE + 0x130u) & ~7u) | (clk_sel & 7u);
    ebm_fence();

    /* Clear cycling, set max_cycles, and keep TIMEOUT_RST_CNT=3 with generous timeout. */
    u32 base = (max_cycles & 0x7FFFu) << 16;
    REG(C5_TIMG0_BASE + 0x68u) = base;
    REG(C5_TIMG0_BASE + 0x80u) = (0x00100000u << 7) | (3u << 3);
    ebm_fence();
    delay_us(50u);

    REG(C5_TIMG0_BASE + 0x68u) = base | EBM_BIT(31);
    ebm_fence();

    u32 t0 = cycles();
    while (!(REG(C5_TIMG0_BASE + 0x68u) & EBM_BIT(15))) {
        if ((u32)(cycles() - t0) >= 50000u * (u32)CPU_MHZ) {
            REG(C5_TIMG0_BASE + 0x68u) = base;
            return 0u;
        }
    }
    u32 val = (REG(C5_TIMG0_BASE + 0x6Cu) >> 7) & 0x01FFFFFFu;
    REG(C5_TIMG0_BASE + 0x68u) = base;
    ebm_fence();
    return val;
}

static u32 read_flash_jedec(void)
{
    /* Use SPIMEM1 (0x60003000) CS0 user command 0x9F (24-bit JEDEC ID), preserving all regs. */
    const u32 spi = C5_SPIMEM1_BASE;
    u32 sv_misc = REG(spi + 0x34u);
    u32 sv_ctrl = REG(spi + 0x08u);
    u32 sv_clk  = REG(spi + 0x14u);
    u32 sv_user = REG(spi + 0x18u);
    u32 sv_cmd  = REG(spi + 0x20u);
    u32 sv_len  = REG(spi + 0x28u);
    u32 sv_w0   = REG(spi + 0x58u);

    /* Ensure MSPI flash pads (GPIO16..22 excl. GPIO19=VDD_SPI) are in function 0 if RAM boot. */
#if !HF
    const u32 fpads[6] = { 16u, 17u, 18u, 20u, 21u, 22u };
    for (u32 i = 0u; i < 6u; ++i) {
        /* MCU_SEL=0 (bits 14:12), FUN_DRV=2 (bits 11:10), FUN_IE=1 (bit 9), FUN_PU=1 (bit 8) */
        REG(C5_IO_MUX_PIN(fpads[i])) = (2u << 10) | EBM_BIT(9) | EBM_BIT(8);
    }
    ebm_fence();
#endif

    REG(spi + 0x34u) = (sv_misc & ~EBM_BIT(0)) | EBM_BIT(1); /* CS0 active, CS1 disabled */
    REG(spi + 0x08u) = EBM_BIT(21) | EBM_BIT(18) | EBM_BIT(19);
    REG(spi + 0x14u) = 0x00070307u; /* conservative slow clock */
    REG(spi + 0x18u) = EBM_BIT(31) | EBM_BIT(28); /* USR_COMMAND | USR_MISO */
    REG(spi + 0x20u) = (7u << 28) | 0x9Fu; /* 8-bit opcode 0x9F */
    REG(spi + 0x28u) = 23u; /* 24-bit MISO */
    REG(spi + 0x58u) = 0u;
    ebm_fence();

    REG(spi + 0x00u) = EBM_BIT(18); /* SPI_MEM_USR */
    u32 t0 = cycles();
    while (REG(spi + 0x00u) & EBM_BIT(18)) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 10000u) {
            REG(spi + 0x34u) = sv_misc;
            return 0u;
        }
    }
    u32 id = REG(spi + 0x58u) & 0x00FFFFFFu;

    REG(spi + 0x08u) = sv_ctrl;
    REG(spi + 0x14u) = sv_clk;
    REG(spi + 0x18u) = sv_user;
    REG(spi + 0x20u) = sv_cmd;
    REG(spi + 0x28u) = sv_len;
    REG(spi + 0x58u) = sv_w0;
    REG(spi + 0x34u) = sv_misc;
    ebm_fence();

    u32 exp = (id >> 16) & 0xFFu;
    if ((id & 0xFFu) != 0u && (id & 0xFFu) != 0xFFu && exp >= 19u && exp <= 28u) {
        g_flash_bytes = 1u << exp;
    }
    g_jedec = id;
    return id;
}

u32 flash_jedec_id(void) { return g_jedec; }
u32 flash_bytes(void)    { return g_flash_bytes; }

#if HF
/* ---- Zero-ROM-Call ESP32-C5 L1 Cache + MMU Flash XIP Verification ---- */
#define XCODE __attribute__((section(".xcode"), noinline, noclone, used))
__attribute__((section(".xconst"), used)) const u32 c5_xip_nibble[16] = {
    0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
    0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
    0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
    0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu
};

XCODE static u32 xip_gen(u32 x, u32 *p)
{
    for (u32 i = 0u; i < 64u; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        p[i] = x;
    }
    return x;
}

XCODE static u32 xip_fold(u32 v, const u32 *p, const volatile u32 *lut)
{
    for (u32 i = 0u; i < 64u; ++i) {
        v ^= p[i];
        for (u32 j = 0u; j < 8u; ++j) v = (v >> 4) ^ lut[v & 15u];
    }
    return v;
}

XCODE u32 c5_xip_digest(u32 x, const volatile u32 *lut)
{
    u32 buf[64], v = ~0u;
    for (u32 i = 0u; i < 64u; ++i) {
        x = xip_gen(x, buf);
        v = xip_fold(v, buf, lut);
    }
    return ~v;
}

int c5_xip_test(void)
{
    /* Map MMU entry 0 (0x42000000..0x4200FFFF) -> physical flash page 0 (0x00000..0x0FFFF).
     * SOC_MMU_ACCESS_FLASH = 0, SOC_MMU_VALID = BIT(10). */
    REG(C5_SPIMEM0_BASE + 0x380u) = 0u;
    REG(C5_SPIMEM0_BASE + 0x37Cu) = EBM_BIT(10) | 0u;
    ebm_fence();

    /* Enable unified L1 Cache IBUS0 & DBUS0 (clear SHUT_BUS0=BIT0, SHUT_BUS1=BIT1). */
    REG(C5_CACHE_BASE + 0x04u) &= ~(EBM_BIT(0) | EBM_BIT(1));
    ebm_fence();

    /* Hardware L1 Cache invalidate over 64 KiB page at 0x42000000 (zero ROM calls!). */
    REG(C5_CACHE_BASE + 0x98u) = 0x3Fu;
    REG(C5_CACHE_BASE + 0x9Cu) = 0x42000000u;
    REG(C5_CACHE_BASE + 0xA0u) = 0x10000u;
    REG(C5_CACHE_BASE + 0x94u) = EBM_BIT(0);
    u32 t0 = cycles();
    while (!(REG(C5_CACHE_BASE + 0x94u) & EBM_BIT(4))) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 10000u) return 0;
    }
    __asm__ volatile("fence iorw, iorw; fence.i" ::: "memory");

    u32 (*volatile fn)(u32, const volatile u32 *) = c5_xip_digest;
    line("entry_x", (u32)c5_xip_digest);
    u32 crc = fn(0x51a7c0deu, c5_xip_nibble);
    u32 mut = fn(0x51a7c0dfu, c5_xip_nibble);
    line("cpu0_crc", crc);
    line("mut_crc", mut);
    return (crc == 0x5e8794aeu && mut == 0x56c694feu);
}
#else
int c5_xip_test(void) { return 1; }
#endif

void boot(void)
{
    /* By default a USB or watchdog reset leaves the internal bus alone. If one comes at a bad moment of a flash read, the
     * bus stays stuck. From then on the boot ROM hangs before it can start anything from flash, until a full chip reset. */
    REG(C5_PCR_RESET_BYPASS) &= ~EBM_BIT(1);
    u32 bad = disarm_watchdogs();
    u32 sys_in = REG(C5_PCR_SYSCLK_CONF);
    u32 cpu_in = REG(C5_PCR_CPU_FREQ_CONF);
    u32 ahb_in = REG(C5_PCR_AHB_FREQ_CONF);
    u32 rst    = REG(C5_LP_CLKRST_RESET_CAUSE) & 0x1Fu;

    clock_source(0u); /* after a USB reset the CPU can still be running on the PLL */
    u32 volts  = c5_core_voltage();
    u32 pll    = c5_ana_start_pll();
    if (pll >> 8) clock_setup_240m(); /* otherwise stay on the crystal: USB works there too, so the log can say why */
    serial_init();
    save_log();

    line("mode_flash", (u32)HF);
    line("chip_rev", c5_chip_rev());
    line("reset", rst);
    line("wdt_bad", bad);
    line("pll_status", pll);
    line("vcore", volts);
    line("sys_in", sys_in);
    line("cpu_in", cpu_in);
    line("ahb_in", ahb_in);
    line("sys", REG(C5_PCR_SYSCLK_CONF));
    line("cpu", REG(C5_PCR_CPU_FREQ_CONF));
    line("ahb", REG(C5_PCR_AHB_FREQ_CONF));
    line("xtal_reg_mhz", (REG(C5_PCR_SYSCLK_CONF) >> 24) & 0x7Fu);
    line("jedec_le", read_flash_jedec());
    line("bytes", g_flash_bytes);

#if HF
    line("ts_raw", temperature());
    int xok = c5_xip_test();
    line("xip", (u32)xok);
    if (!xok) halt();
#endif
    if (bad || !(pll >> 8)) halt();

    main();
    halt();
}
