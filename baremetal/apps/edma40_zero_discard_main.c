/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick - Zero-Programmed-Discard 40 MHz x8 Direct-EDMA Capture
 * on ESP32-S3 (TARGET=ram & TARGET=flash XIP) via:
 *   - Regime A: Unquiesced Flash-XIP with an empty cache & live CPU1 SPI0 startup contention fail-closed baseline
 *               + exact discard floor sweep {0, 64, 256, 1024, 2048, 4096, 8192} samples.
 *   - Regime B: Zero-programmed-discard (disc=0) capture inside TARGET=flash XIP apps via IRAM/DRAM-pinned
 *               edma40_capture_zero_discard() (.iram1) + explicit SPI0/EXTMEM quiesce barrier +
 *               CPU1 IRAM park + RSIL 15 + max GDMA RX priority (20/20 sustained = 50 MiB).
 *   - Regime C: Hybrid Internal-SRAM Lead-In -> External OPI-PSRAM GDMA descriptor chain achieving
 *               zero programmed discard (disc=0) EVEN UNDER live SPI0/XIP startup contention at VSYNC=1,
 *               exact SRAM->PSRAM seam verification + fail-closed 1-sample seam-drop control +
 *               lead-in sweep {0, 4, 8, 16, 32 KiB} + honest physical cliff + 20/20 (50 MiB) matrix.
 *   - Mandatory APS6408L MR8[2:0]=5 safe handoff via shared drivers/opi_psram.c before exit.
 *
 * Scope note: Internal LEDC->GPIO matrix loopback verifies internal LCD_CAM+GDMA+SRAM+PSRAM
 * timing and bus arbitration integrity only, NOT external pad timing. Because LEDC stimulus is
 * free-running and zero_discard_audit.c checks byte-0..N guard bits and interior pulse widths after each
 * lane's first observed transition, this verifies zero programmed GDMA discard (disc=0) and
 * clean interior/seam timing rather than VSYNC-phase-anchored absolute first-sample alignment. */

#include "ebm_types.h"
#include "opi_psram.h"
#include "cpu1_rt.h"
#include "zero_discard_audit.h"
#include "zero_discard_xip.h"

#ifndef S3
#error "edma40_zero_discard requires CHIP=s3"
#endif

#define SYS(x)  EBM_REG(0x600c0000u + (x))
#define LED(x)  EBM_REG(0x60019000u + (x))
#define CAM(x)  EBM_REG(0x60041000u + (x))
#define DMA(x)  EBM_REG(0x6003f000u + (x))
#define S0(x)   EBM_REG(0x60003000u + (x))
#define DC(x)   EBM_REG(0x600c4000u + (x))
#define EXT(x)  EBM_REG(0x600c4000u + (x))
#define IN(s)   EBM_REG(0x60004154u + 4u * (s))
#define OUT(p)  EBM_REG(0x60004554u + 4u * (p))
#define PAD(p)  EBM_REG(0x60009004u + 4u * (p))

#define CAP_BASE     (EBM_OPI_BASE + 0x010000u)
#define TAIL_BASE    (EBM_OPI_BASE + 0x430000u)
#define CONTEND_BASE (EBM_OPI_BASE + 0x500000u)

#define LO    0xbcu
#define HI    0xb8u
#define CHUNK 2048u

#define ZERO_DISCARD_MAX_SRAM_F  16u   /* 32 KiB internal SRAM lead-in */
#define ZERO_DISCARD_MAX_PSRAM_F 2052u /* 4 MiB + 8 KiB max PSRAM main */
#define ZERO_DISCARD_SPARE_F     4u
#define ZERO_DISCARD_MAX_DESC    (ZERO_DISCARD_MAX_SRAM_F + ZERO_DISCARD_MAX_PSRAM_F + ZERO_DISCARD_SPARE_F)

#define IRAM1 __attribute__((section(".iram1"), noinline, noclone, used))

typedef struct {
    volatile u32 status;
    u32 buffer;
    u32 next;
} ZeroDiscardDesc;

/* Strictly internal DRAM (0x3FCAxxxx) arena for descriptors and hybrid SRAM lead-in buffer. */
static struct {
    u8 sram_lead[ZERO_DISCARD_MAX_SRAM_F * CHUNK] __attribute__((aligned(64)));
    ZeroDiscardDesc desc[ZERO_DISCARD_MAX_DESC] __attribute__((aligned(16)));
} g_arena __attribute__((aligned(64)));

/* CPU1 IRAM spin-barrier and synchronized SPI0 contention mailbox (strictly DRAM). */
enum {
    C1_CMD_PARK      = 0u,
    C1_CMD_ACTIVE_BG = 1u,
    C1_CMD_ARM_BURST = 2u,
    C1_CMD_EXIT      = 3u,
    C1_CMD_PROBE     = 4u
};

enum {
    C1_ACK_BOOT      = 0u,
    C1_ACK_PARKED    = 1u,
    C1_ACK_BG_ACTIVE = 2u,
    C1_ACK_ARMED     = 3u,
    C1_ACK_DONE      = 4u,
    C1_ACK_PROBED    = 5u
};

enum {
    CONTEND_NONE       = 0u,
    CONTEND_XIP_CPU0   = 1u,
    CONTEND_CPU1_PSRAM = 2u,
    CONTEND_CPU1_XIP   = 3u,
    CONTEND_CPU0_PSRAM = 4u
};

static volatile u32 g_c1_cmd;
static volatile u32 g_c1_ack;
static volatile u32 g_c1_go;
static volatile u32 g_c1_mode;
static volatile u32 g_c1_dur_cyc;
static volatile u32 g_c1_burst_iters;
static volatile u32 g_c1_burst_cyc;
static volatile u32 g_c1_bg_iters;
static volatile u32 g_c1_sink;
static volatile u32 g_c1_probe_val;

static u32 g_sv_flash_clk;

typedef struct {
    u32 burst_b;
    u32 sram_f;
    u32 psram_f;
    u32 quiesce;
    u32 contend_mode;
    u32 contend_us;
} ZeroDiscardCapParams;

typedef struct {
    u32 elapsed_cyc;
    u32 dma_raw;
    u32 extmem_rej;
    u32 bad_desc;
    u32 c1_park_cyc;
    u32 q_polls;
    u32 q_fsm;
    u32 q_cstate;
    u32 ic_miss_delta;
    u32 ic_acc_delta;
    u32 df_miss_delta;
    u32 dp_miss_delta;
    u32 xip_trig_cyc;
    u32 xip_trig_lines;
    u32 c1_iters;
    u32 c1_cyc;
    u32 err_code;
} ZeroDiscardCapResult;

static inline void dec_field(const char *k, u32 v)
{
    text(k);
    number(v);
}

static inline u32 ccount_inline(void)
{
    u32 t;
    __asm__ volatile("memw; rsr.ccount %0" : "=a"(t) :: "memory");
    return t;
}

static inline void delay_us_inline(u32 us)
{
    u32 t0 = ccount_inline();
    u32 lim = us * (u32)CPU_MHZ;
    while ((u32)(ccount_inline() - t0) < lim) {}
}

static inline int dcache_sync_inline(u32 addr, u32 len, u32 cmd)
{
    ebm_memw();
    DC(0x2cu) = addr;
    DC(0x30u) = len >> 5; /* 32-byte DCache blocksize set by ebm_opi_map_80mhz() */
    DC(0x28u) = cmd;
    ebm_memw();
    u32 t0 = ccount_inline();
    while ((DC(0x28u) & 15u) != 8u) {
        if ((u32)(ccount_inline() - t0) >= 120000000u) return 0;
    }
    return 1;
}

#if HF
static void icache_inv_64k_iram(void)
{
    ebm_memw();
    EXT(0x8cu) = 0x42000000u;
    EXT(0x90u) = 4096u; /* 64 KiB / 16 B lines */
    EXT(0x88u) = 1u;
    u32 t0 = ccount_inline();
    while ((EXT(0x88u) & 3u) != 2u) {
        if ((u32)(ccount_inline() - t0) >= 2400000u) break;
    }
    __asm__ volatile("memw; isync" ::: "memory");
}
#endif

/* Persistent CPU1 worker pinned strictly in .iram1 (IRAM 0x4038xxxx).
 * Supports: (1) zero-SPI0 IRAM park with explicit ack, (2) active background SPI0 load
 * before Regime B quiesce, (3) VSYNC-synchronized timed SPI0 contention burst (PSRAM or
 * Flash .xconst + PSRAM) for Regime A / Regime C / Regime D. */
IRAM1 static void zero_discard_cpu1_worker(void)
{
    volatile const u32 *psram_p = (volatile const u32 *)(uptr)CONTEND_BASE;
#if HF
    volatile const u32 *flash_p0 = (volatile const u32 *)(uptr)0x3c000000u;
#endif
    u32 sink = 0x13a1u;

    for (;;) {
        u32 cmd = g_c1_cmd;
        if (cmd == C1_CMD_PARK) {
            if (g_c1_ack != C1_ACK_PARKED) {
                g_c1_ack = C1_ACK_PARKED;
                ebm_memw();
            }
            while (g_c1_cmd == C1_CMD_PARK) {
                __asm__ volatile("nop");
            }
            continue;
        }
        if (cmd == C1_CMD_PROBE) {
            /* Fail-closed verification that CPU1's DCache bus reaches OPI PSRAM via SPI0. */
            g_c1_probe_val = psram_p[0] ^ psram_p[64];
            ebm_memw();
            g_c1_ack = C1_ACK_PROBED;
            ebm_memw();
            while (g_c1_cmd == C1_CMD_PROBE) {
                __asm__ volatile("nop");
            }
            continue;
        }
        if (cmd == C1_CMD_ACTIVE_BG) {
            u32 it = 0u;
            g_c1_ack = C1_ACK_BG_ACTIVE;
            ebm_memw();
            while (g_c1_cmd == C1_CMD_ACTIVE_BG) {
                /* Strided 32-byte PSRAM reads that miss the cache (+ 64 KiB Flash page-0 in HF mode). */
                u32 idx = (it * 8u) & 0x1ffffu;
                sink ^= psram_p[idx];
#if HF
                if ((it & 3u) == 0u) sink ^= flash_p0[(it * 8u) & 0x3fffu];
#endif
                it++;
            }
            g_c1_bg_iters = it;
            g_c1_sink = sink;
            ebm_memw();
            continue;
        }
        if (cmd == C1_CMD_ARM_BURST) {
            u32 dur = g_c1_dur_cyc;
            u32 mode = g_c1_mode;
            g_c1_ack = C1_ACK_ARMED;
            ebm_memw();
            while (!g_c1_go) {
                if (g_c1_cmd != C1_CMD_ARM_BURST) break;
                __asm__ volatile("nop");
            }
            if (g_c1_cmd != C1_CMD_ARM_BURST) continue;

            u32 t0 = ccount_inline();
            u32 it = 0u;
            if (mode == CONTEND_CPU1_XIP) {
#if HF
                while ((u32)(ccount_inline() - t0) < dur) {
                    /* Alternate cache misses on 40 MHz DIO 64 KiB Flash page-0 lines and 80 MHz DDR PSRAM lines. */
                    sink ^= flash_p0[(it * 8u) & 0x3fffu];
                    sink ^= psram_p[(it * 8u) & 0x1ffffu];
                    it++;
                }
#else
                while ((u32)(ccount_inline() - t0) < dur) {
                    sink ^= psram_p[(it * 8u) & 0x1ffffu];
                    it++;
                }
#endif
            } else {
                while ((u32)(ccount_inline() - t0) < dur) {
                    sink ^= psram_p[(it * 8u) & 0x1ffffu];
                    it++;
                }
            }
            g_c1_burst_cyc = ccount_inline() - t0;
            g_c1_burst_iters = it;
            g_c1_sink = sink;
            g_c1_ack = C1_ACK_DONE;
            ebm_memw();
            while (g_c1_cmd == C1_CMD_ARM_BURST) {
                __asm__ volatile("nop");
            }
            continue;
        }
        if (cmd == C1_CMD_EXIT) {
            g_c1_ack = C1_ACK_PARKED;
            ebm_memw();
            return;
        }
    }
}

/* ============================================================================
 * IRAM-PINNED CAPTURE PRIMITIVE: edma40_capture_zero_discard()
 * Every instruction from quiesce through CAM_START=0 lives strictly in .iram1
 * (0x4038xxxx IRAM) and touches ONLY internal DRAM (0x3FCAxxxx) and MMIO regs.
 * ZERO Flash XIP fetches during Regime B capture (verified via nm/objdump AND
 * live EXTMEM hardware counters icm==0, dfm==0, dpm==0).
 * ============================================================================ */
IRAM1 static int edma40_capture_zero_discard(const ZeroDiscardCapParams *p, ZeroDiscardCapResult *r)
{
    u32 sram_f  = p->sram_f;
    u32 psram_f = p->psram_f;
    u32 total_f = sram_f + psram_f;
    u32 chain_f = total_f + ZERO_DISCARD_SPARE_F;
    u32 bk_code = (p->burst_b == 64u) ? 2u : 1u;

    r->elapsed_cyc = 0u; r->dma_raw = 0u; r->extmem_rej = 0u; r->bad_desc = 0u;
    r->c1_park_cyc = 0u; r->q_polls = 0u; r->q_fsm = 0u; r->q_cstate = 0u;
    r->ic_miss_delta = 0u; r->ic_acc_delta = 0u; r->df_miss_delta = 0u; r->dp_miss_delta = 0u;
    r->xip_trig_cyc = 0u; r->xip_trig_lines = 0u; r->c1_iters = 0u; r->c1_cyc = 0u;
    r->err_code = 0u;

    if (sram_f > ZERO_DISCARD_MAX_SRAM_F || psram_f > ZERO_DISCARD_MAX_PSRAM_F || total_f == 0u) {
        r->err_code = 99u;
        return 0;
    }

    /* 1. If quiesce requested (Regime B): park CPU1 in IRAM spin-barrier with explicit ack. */
    if (p->quiesce) {
        u32 tp = ccount_inline();
        g_c1_cmd = C1_CMD_PARK;
        ebm_memw();
        while (g_c1_ack != C1_ACK_PARKED) {
            if ((u32)(ccount_inline() - tp) >= 24000000u) {
                r->err_code = 1u;
                return 0;
            }
        }
        r->c1_park_cyc = ccount_inline() - tp;
    }

    /* 2. Build contiguous GDMA RX descriptor chain strictly in internal DRAM:
     *    desc[0 .. sram_f-1]            -> internal SRAM g_arena.sram_lead (zero SPI0 contention!)
     *    desc[sram_f .. total_f-1]      -> external 80 MHz DDR OPI PSRAM CAP_BASE
     *    desc[total_f .. chain_f-1]     -> spare external OPI PSRAM TAIL_BASE */
    ZeroDiscardDesc *desc = g_arena.desc;
    for (u32 i = 0u; i < chain_f; ++i) {
        u32 addr;
        if (i < sram_f) {
            addr = (u32)(uptr)&g_arena.sram_lead[i * CHUNK];
        } else if (i < total_f) {
            addr = CAP_BASE + (i - sram_f) * CHUNK;
        } else {
            addr = TAIL_BASE + (i - total_f) * CHUNK;
        }
        desc[i].buffer = addr;
        desc[i].next   = (i + 1u == chain_f) ? 0u : (u32)(uptr)&desc[i + 1u];
        desc[i].status = EBM_BIT(31) | CHUNK;
    }
    ebm_memw();

    /* 3. Mask interrupts via RSIL 15 when quiescing (Regime B) or during hot-path arming. */
    u32 old_ps = 0u;
    if (p->quiesce) {
        __asm__ volatile("rsil %0, 15" : "=a"(old_ps) :: "memory");
    }

    /* 4. Explicit SPI0 / EXTMEM quiesce barrier (Regime B):
     *    Drain pending DCache/ICache sync & preload operations, then poll EXTMEM_CACHE_STATE_REG
     *    (DCACHE_STATE==1 && ICACHE_STATE==1) and SPI0 SPI_MEM_FSM_REG (ST==0 IDLE) until
     *    32 consecutive idle observations confirm zero in-flight SPI0 transactions. */
    if (p->quiesce) {
        u32 tq = ccount_inline();
        u32 idle_streak = 0u;
        u32 polls = 0u;
        for (;;) {
            polls++;
            u32 ds_done = ((DC(0x28u) & 15u) == 8u);
            u32 dp_done = ((DC(0x40u) & 2u) != 0u);
#if HF
            u32 is_done = ((EXT(0x88u) & 3u) == 2u);
            u32 ip_done = ((EXT(0x94u) & 2u) != 0u);
#else
            u32 is_done = 1u;
            u32 ip_done = 1u;
#endif
            u32 cstate = EXT(0x130u);
            u32 dc_idle = (((cstate >> 12) & 0xfffu) == 1u);
            u32 ic_idle = ((cstate & 0xfffu) == 1u);
            u32 fsm = S0(0x54u);
            u32 spi_idle = ((fsm & 7u) == 0u);

            if (ds_done && dp_done && is_done && ip_done && dc_idle && ic_idle && spi_idle) {
                idle_streak++;
                if (idle_streak >= 32u) {
                    r->q_polls = polls;
                    r->q_fsm = fsm;
                    r->q_cstate = cstate;
                    break;
                }
            } else {
                idle_streak = 0u;
            }
            if ((u32)(ccount_inline() - tq) >= 24000000u) {
                r->q_polls = polls;
                r->q_fsm = fsm;
                r->q_cstate = cstate;
                r->err_code = 2u;
                __asm__ volatile("wsr.ps %0; rsync" :: "a"(old_ps) : "memory");
                return 0;
            }
        }
    }

    /* 5. Configure GDMA RX CH0 (max priority 5 on DMA_IN_PRI_CH0, clear EXTMEM_REJECT) & LCD_CAM 40 MHz. */
    DMA(0u) = 13u; DMA(0u) = 12u;
    DMA(4u) = EBM_BIT(12) | (bk_code << 13) | 12u;
    DMA(0x44u) = 5u;      /* GDMA_IN_PRI_CH0_REG: max RX priority */
    DMA(0x48u) = 5u;      /* GDMA_IN_PERI_SEL_CH0_REG: LCD_CAM */
    DMA(0x14u) = 0x3ffu;  /* clear RX ints */
    DMA(0x408u) = 1u;     /* clear EXTMEM_REJECT */

    CAM(8u) = 0u;
    CAM(4u) = (3u << 29) | (4u << 9); /* 160 MHz / 4 = 40 MHz PCLK */
    CAM(8u) = CHUNK - 1u;
    CAM(12u) = 0u;
    CAM(4u) |= EBM_BIT(4);

    /* Sequenced pre-arm: hold VSYNC=0, reset CAM & AFIFO, start GDMA link, enable CAM_START, settle 5 us. */
    IN(152u) = LO;
    CAM(8u) |= EBM_BIT(30); CAM(8u) &= ~EBM_BIT(30);
    CAM(8u) |= EBM_BIT(31); CAM(8u) &= ~EBM_BIT(31);
    DMA(0x14u) = 0x3ffu;
    DMA(0x20u) = ((u32)(uptr)desc & 0xfffffu) | EBM_BIT(22);
    CAM(4u) |= EBM_BIT(4);
    CAM(8u) |= EBM_BIT(29);
    delay_us_inline(5u);

    /* Snapshot EXTMEM hardware cache access/miss counters immediately before VSYNC=1. */
    u32 icm0 = EXT(0xc8u);
    u32 ica0 = EXT(0xccu);
    u32 dfm0 = EXT(0xd0u);
    u32 dpm0 = EXT(0xd4u);

    u32 flags = 0u;
    u32 t0 = ccount_inline();

    /* 6. Raise VSYNC=1 (either quiescent from IRAM, synchronized with CPU1 burst, or unquiesced from XIP!). */
    if (p->contend_mode == CONTEND_XIP_CPU0) {
        u32 tcyc = 0u, tlines = 0u;
        (void)zero_discard_xip_call_trigger(&IN(152u), HI, p->contend_us * (u32)CPU_MHZ, &tcyc, &tlines);
        r->xip_trig_cyc = tcyc;
        r->xip_trig_lines = tlines;
    } else if (p->contend_mode == CONTEND_CPU1_PSRAM || p->contend_mode == CONTEND_CPU1_XIP) {
        g_c1_go = 1u;
        ebm_memw();
        IN(152u) = HI;
        ebm_memw();
    } else if (p->contend_mode == CONTEND_CPU0_PSRAM) {
        IN(152u) = HI;
        ebm_memw();
        volatile const u32 *cp = (volatile const u32 *)(uptr)CONTEND_BASE;
        u32 sink = 0u;
        for (u32 k = 0u; k < 160u; ++k) sink ^= cp[(k * 16u) & 0xffffu];
        g_c1_sink = sink;
    } else {
        IN(152u) = HI;
        ebm_memw();
    }

    /* 7. Poll last descriptor strictly in IRAM/DRAM until complete or timeout. */
    u32 timeout_cyc = (total_f * 25u + 250000u) * (u32)CPU_MHZ;
    while (desc[total_f - 1u].status & EBM_BIT(31)) {
        flags |= DMA(8u);
        if ((flags & 0x3dcu) || ((u32)(ccount_inline() - t0) > timeout_cyc)) break;
    }
    u32 elapsed = ccount_inline() - t0;

    /* 8. Stop CAM_START=0 and GDMA link, snapshot hardware counters BEFORE restoring PS or touching XIP! */
    CAM(8u) &= ~EBM_BIT(29);
    CAM(4u) |= EBM_BIT(4);
    DMA(0x20u) |= EBM_BIT(21);
    flags |= DMA(8u);
    ebm_memw();

    r->elapsed_cyc   = elapsed;
    r->dma_raw       = flags;
    r->extmem_rej    = DMA(0x3fcu) & 1u;
    r->ic_miss_delta = EXT(0xc8u) - icm0;
    r->ic_acc_delta  = EXT(0xccu) - ica0;
    r->df_miss_delta = EXT(0xd0u) - dfm0;
    r->dp_miss_delta = EXT(0xd4u) - dpm0;

    if (p->quiesce) {
        __asm__ volatile("wsr.ps %0; rsync" :: "a"(old_ps) : "memory");
    }

    u32 bad_desc = 0u;
    for (u32 i = 0u; i < total_f; ++i) {
        if ((desc[i].status & 0xd0ffffffu) != (EBM_BIT(30) | (CHUNK << 12) | CHUNK)) {
            bad_desc++;
        }
    }
    r->bad_desc = bad_desc;
    return (bad_desc == 0u && r->extmem_rej == 0u);
}

static void edma_stim_init(void)
{
    SYS(0x18u) |= EBM_BIT(11);
    SYS(0x1cu) |= EBM_BIT(6) | EBM_BIT(8);
    SYS(0x20u) |= EBM_BIT(11);
    SYS(0x24u) |= EBM_BIT(6) | EBM_BIT(8);
    SYS(0x20u) &= ~EBM_BIT(11);
    SYS(0x24u) &= ~(EBM_BIT(6) | EBM_BIT(8));
    DMA(0x3c8u) |= EBM_BIT(4);

    static const u32 pins[4] = {18u, 38u, 39u, 40u};
    PAD(17u) = EBM_BIT(12) | (3u << 10) | EBM_BIT(9);
    OUT(17u) = EBM_BIT(10) | 149u;
    EBM_REG(0x60004024u) = EBM_BIT(17);
    IN(149u) = EBM_BIT(7) | 17u;
    IN(150u) = HI; IN(151u) = HI; IN(152u) = HI;

    for (u32 i = 0u; i < 4u; ++i) {
        u32 pin = pins[i];
        PAD(pin) = EBM_BIT(12) | (2u << 10) | EBM_BIT(9);
        OUT(pin) = EBM_BIT(10) | (73u + i);
        if (pin < 32u) EBM_REG(0x60004024u) = EBM_BIT(pin);
        else           EBM_REG(0x60004030u) = EBM_BIT(pin - 32u);
        IN(133u + i) = EBM_BIT(7) | pin;
    }
    IN(133u + 4u) = LO; IN(133u + 5u) = LO;
    IN(133u + 6u) = HI; IN(133u + 7u) = LO;

    static const u32 divs[4] = {2560u, 1280u, 5120u, 10240u};
    LED(0xd0u) = EBM_BIT(31) | 3u;
    for (u32 i = 0u; i < 4u; ++i) {
        u32 toff = 0xa0u + 8u * i, coff = 0x14u * i;
        LED(toff) = EBM_BIT(25) | (divs[i] << 4) | 2u;
        LED(coff + 4u) = 0u;
        LED(coff + 8u) = 2u << 4;
        LED(coff + 12u) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(20) | EBM_BIT(10);
        LED(coff + 0u) = EBM_BIT(4) | EBM_BIT(2) | i;
    }
    delay_us(200u);
}

static void put_le32(u8 *p, u32 x)
{
    p[0] = (u8)x; p[1] = (u8)(x >> 8); p[2] = (u8)(x >> 16); p[3] = (u8)(x >> 24);
}

/* Stream stitched seg0[0..len0-1] immediately followed by seg1[0..len1-1] as canonical EBM1. */
static void zero_discard_stream_ebm1_stitched(const char *tag,
                                              const u8 *seg0, u32 len0,
                                              const u8 *seg1, u32 len1)
{
    static u8 pkt[28 + 2048];
    u32 total = len0 + len1;
    if (!total || (total & 1u)) halt();
    u32 nframes = (total + 2047u) / 2048u;
    text("EBM1_STREAM ");
    number(nframes);
    text(" ");
    text(tag);
    newline();

    u32 total_comps = 0u;
    u32 off = 0u;
    for (u32 seq = 0u; seq <= nframes; ++seq) {
        for (u32 i = 0u; i < 28u; ++i) pkt[i] = 0u;
        pkt[0] = 'E'; pkt[1] = 'B'; pkt[2] = 'M'; pkt[3] = '1'; pkt[4] = 1u;
        put_le32(pkt + 8, seq);
        u8 *pay = pkt + 28;
        u32 len;
        if (seq == nframes) {
            pkt[5] = 1u;
            len = 25u;
            for (u32 i = 0u; i < 25u; ++i) pay[i] = 0u;
            put_le32(pay + 0, total_comps);
            put_le32(pay + 8, nframes);
            pay[24] = 1u;
        } else {
            u32 rem = total - off;
            len = (rem > 2048u) ? 2048u : rem;
            put_le32(pkt + 16, len / 2u);
            for (u32 i = 0u; i < len; ++i) {
                u32 idx = off + i;
                pay[i] = (idx < len0) ? seg0[idx] : seg1[idx - len0];
            }
            off += len;
            total_comps += len / 2u;
        }
        put_le32(pkt + 20, len);
        put_le32(pkt + 24, ~crc(crc(~0u, pkt, 24u), pay, len));
        for (u32 i = 0u; i < 28u + len; ++i) put(pkt[i]);
        flush();
        command(6u);
    }
}

static void park_cpu1_strict(void)
{
    g_c1_go = 0u;
    g_c1_cmd = C1_CMD_PARK;
    ebm_memw();
    u32 t0 = cycles();
    while (g_c1_ack != C1_ACK_PARKED) {
        if ((u32)(cycles() - t0) >= 24000000u) halt();
    }
}

static int zero_discard_run_cell(const ZeroDiscardCellCfg *cfg)
{
    if (!safe_temp()) halt();
    park_cpu1_strict();

    u32 sram_bytes  = cfg->sram_f * CHUNK;
    u32 psram_bytes = cfg->psram_f * CHUNK;

    /* Pre-fill poison (0x80 => D7=1,D6=0 invalid guard!) so any un-written byte fails closed. */
    if (sram_bytes) {
        volatile u32 *sp = (volatile u32 *)(uptr)g_arena.sram_lead;
        for (u32 i = 0u; i < sram_bytes / 4u; ++i) sp[i] = 0x80808080u;
    }
    if (psram_bytes) {
        volatile u32 *wp = (volatile u32 *)(uptr)CAP_BASE;
        for (u32 i = 0u; i < psram_bytes / 4u; ++i) wp[i] = 0x80808080u;
        if (!dcache_sync_inline(CAP_BASE, psram_bytes, EBM_DCACHE_WRITEBACK) ||
            !dcache_sync_inline(CAP_BASE, psram_bytes, EBM_DCACHE_INVALIDATE)) halt();
    }
    if (!dcache_sync_inline(TAIL_BASE, ZERO_DISCARD_SPARE_F * CHUNK, EBM_DCACHE_INVALIDATE)) halt();

    /* Empty the caches for contention regimes while CPU1 is safely parked in IRAM. */
    if (cfg->contend_mode == CONTEND_CPU1_PSRAM || cfg->contend_mode == CONTEND_CPU1_XIP ||
        cfg->contend_mode == CONTEND_CPU0_PSRAM || cfg->bg_cpu1_pre) {
        if (!dcache_sync_inline(CONTEND_BASE, 524288u, EBM_DCACHE_INVALIDATE)) halt();
    }
    if (cfg->contend_mode == CONTEND_XIP_CPU0 || cfg->contend_mode == CONTEND_CPU1_XIP ||
        cfg->bg_cpu1_pre) {
#if HF
        if (!dcache_sync_inline(0x3c000000u, 0x10000u, EBM_DCACHE_INVALIDATE)) halt();
        if (cfg->contend_mode == CONTEND_XIP_CPU0) {
            icache_inv_64k_iram();
        }
#endif
    }

    /* Configure CPU1 state before entering capture primitive. */
    u32 bg_pre_it = 0u;
    if (cfg->bg_cpu1_pre) {
        /* Prove Regime B quiesce barrier genuinely parks an active SPI0-hammering CPU1! */
        g_c1_bg_iters = 0u;
        g_c1_cmd = C1_CMD_ACTIVE_BG;
        ebm_memw();
        u32 t0 = cycles();
        while (g_c1_ack != C1_ACK_BG_ACTIVE) {
            if ((u32)(cycles() - t0) >= 24000000u) halt();
        }
        delay_us(50u); /* Let CPU1 actively hit SPI0 for ~50 us before quiesce parks it. */
    } else if (cfg->contend_mode == CONTEND_CPU1_PSRAM || cfg->contend_mode == CONTEND_CPU1_XIP) {
        g_c1_go = 0u;
        g_c1_burst_iters = 0u;
        g_c1_burst_cyc = 0u;
        g_c1_mode = cfg->contend_mode;
        g_c1_dur_cyc = cfg->contend_us * (u32)CPU_MHZ;
        g_c1_cmd = C1_CMD_ARM_BURST;
        ebm_memw();
        u32 t0 = cycles();
        while (g_c1_ack != C1_ACK_ARMED) {
            if ((u32)(cycles() - t0) >= 24000000u) halt();
        }
    }

    ZeroDiscardCapParams cp;
    cp.burst_b      = cfg->burst_b;
    cp.sram_f       = cfg->sram_f;
    cp.psram_f      = cfg->psram_f;
    cp.quiesce      = cfg->quiesce;
    cp.contend_mode = cfg->contend_mode;
    cp.contend_us   = cfg->contend_us;

    ZeroDiscardCapResult cr;
    int cap_hw_ok = edma40_capture_zero_discard(&cp, &cr);

    /* Ensure CPU1 finishes burst and returns to IRAM park before DCache audit. */
    if (cfg->contend_mode == CONTEND_CPU1_PSRAM || cfg->contend_mode == CONTEND_CPU1_XIP) {
        u32 t0 = cycles();
        while (g_c1_ack != C1_ACK_DONE) {
            if ((u32)(cycles() - t0) >= 24000000u) break;
        }
        cr.c1_iters = g_c1_burst_iters;
        cr.c1_cyc   = g_c1_burst_cyc;
    }
    if (cfg->bg_cpu1_pre) {
        bg_pre_it = g_c1_bg_iters;
    }
    park_cpu1_strict();

    if (psram_bytes) {
        if (!dcache_sync_inline(CAP_BASE, psram_bytes, EBM_DCACHE_INVALIDATE)) halt();
    }

    const u8 *seg0 = sram_bytes ? g_arena.sram_lead : NULL;
    const u8 *seg1 = psram_bytes ? (const u8 *)(uptr)CAP_BASE : NULL;

    /* If discard_b > 0, audit BOTH discarded prefix [0..discard_b) AND main [discard_b..total). */
    ZeroDiscardAudit pre_a, main_a;
    u32 pre_bad = 0u;
    if (cfg->discard_b > 0u) {
        if (sram_bytes == 0u) {
            zero_discard_audit_stitched(NULL, 0u, seg1, cfg->discard_b, 0u, &pre_a);
            pre_bad = zero_discard_audit_tot_bad(&pre_a);
        }
    }
    zero_discard_audit_stitched(seg0, sram_bytes, seg1, psram_bytes, cfg->discard_b, &main_a);
    u32 tot_bad = zero_discard_audit_tot_bad(&main_a);

    int ok;
    if (cfg->expect_err == 0) {
        ok = cap_hw_ok && (main_a.guard_bad == 0u) && (tot_bad == 0u) &&
             (main_a.seam_bad == 0u) &&
             (sram_bytes && psram_bytes ? (main_a.seam_edges >= 4u) : 1);
#if HF
        if (cfg->quiesce) {
            ok = ok && (cr.ic_miss_delta == 0u) && (cr.ic_acc_delta == 0u) &&
                 (cr.df_miss_delta == 0u) && (cr.dp_miss_delta == 0u);
        }
#endif
    } else if (cfg->expect_err == 1) {
        /* Fail-closed negative control: MUST observe malformed widths (> 0) with valid descriptors/guards. */
        ok = cap_hw_ok && (main_a.guard_bad == 0u) && (tot_bad > 0u);
    } else if (cfg->expect_err == 2) {
        /* Honest physical cliff: SRAM lead-in MUST stay 100% clean while PSRAM tail shows > 0 errors. */
        ok = cap_hw_ok && (main_a.guard_bad == 0u) && (main_a.lead_bad == 0u) &&
             ((main_a.tail_bad + main_a.seam_bad) > 0u);
    } else {
        /* Observational sweep cell: require valid hardware/descriptors/guards, log exact error count. */
        ok = cap_hw_ok && (main_a.guard_bad == 0u);
    }

    text("CELL tag="); text(cfg->tag);
    dec_field(" tr=", cfg->trial);
    dec_field(" B=", cfg->burst_b);
    dec_field(" sram=", sram_bytes);
    dec_field(" psram=", psram_bytes);
    dec_field(" disc=", cfg->discard_b);
    dec_field(" q=", cfg->quiesce);
    dec_field(" cm=", cfg->contend_mode);
    dec_field(" cus=", cfg->contend_us);
    dec_field(" cyc=", cr.elapsed_cyc);
    field(" raw=", cr.dma_raw);
    dec_field(" rej=", cr.extmem_rej);
    dec_field(" bdesc=", cr.bad_desc);
    dec_field(" grd=", main_a.guard_bad);
    dec_field(" pre_err=", pre_bad);
    dec_field(" err=", tot_bad);
    dec_field(" lbad=", main_a.lead_bad);
    dec_field(" sbad=", main_a.seam_bad);
    dec_field(" sedg=", main_a.seam_edges);
    dec_field(" tbad=", main_a.tail_bad);
    dec_field(" sw0=", main_a.seam_w[0]);
    dec_field(" sw1=", main_a.seam_w[1]);
    dec_field(" sw2=", main_a.seam_w[2]);
    dec_field(" sw3=", main_a.seam_w[3]);
    dec_field(" w0min=", main_a.min_w[0]);
    dec_field(" w0max=", main_a.max_w[0]);
    dec_field(" w1min=", main_a.min_w[1]);
    dec_field(" w1max=", main_a.max_w[1]);
    dec_field(" short=", main_a.hist_short);
    dec_field(" long=", main_a.hist_long);
    if (tot_bad) {
        dec_field(" first=", main_a.first_bad);
        dec_field(" last=", main_a.last_bad);
    }
    dec_field(" icm=", cr.ic_miss_delta);
    dec_field(" ica=", cr.ic_acc_delta);
    dec_field(" dfm=", cr.df_miss_delta);
    dec_field(" dpm=", cr.dp_miss_delta);
    if (cfg->quiesce) {
        dec_field(" qp=", cr.q_polls);
        field(" qfsm=", cr.q_fsm);
        field(" qcs=", cr.q_cstate);
        dec_field(" pcyc=", cr.c1_park_cyc);
        if (cfg->bg_cpu1_pre) dec_field(" bgit=", bg_pre_it);
    }
    if (cfg->contend_mode == CONTEND_XIP_CPU0) {
        dec_field(" xcyc=", cr.xip_trig_cyc);
        dec_field(" xln=", cr.xip_trig_lines);
    } else if (cfg->contend_mode == CONTEND_CPU1_PSRAM || cfg->contend_mode == CONTEND_CPU1_XIP) {
        dec_field(" c1it=", cr.c1_iters);
        dec_field(" c1cyc=", cr.c1_cyc);
    }
    dec_field(" ok=", (u32)ok);
    dec_field(" temp=", temperature());
    newline();

    /* Fail-closed 1-sample seam-drop negative control on real captured SRAM+PSRAM buffers! */
    if (cfg->run_seam_neg && sram_bytes >= 2048u && psram_bytes >= 2048u) {
        ZeroDiscardAudit neg;
        u32 sub_psram = (psram_bytes > 65536u) ? 65536u : psram_bytes;
        zero_discard_audit_stitched(seg0, sram_bytes - 1u, seg1, sub_psram, 0u, &neg);
        int neg_ok = (neg.seam_bad == 4u) && (neg.seam_w[0] == 19u) && (neg.seam_w[1] == 9u) &&
                     (neg.seam_w[2] == 39u) && (neg.seam_w[3] == 79u);
        ok &= neg_ok;
        text("SEAM_NEG tag="); text(cfg->tag);
        dec_field(" sbad=", neg.seam_bad);
        dec_field(" sw0=", neg.seam_w[0]);
        dec_field(" sw1=", neg.seam_w[1]);
        dec_field(" sw2=", neg.seam_w[2]);
        dec_field(" sw3=", neg.seam_w[3]);
        dec_field(" ok=", (u32)neg_ok);
        newline();
    }

    /* Stream targeted raw capture (with exact SRAM->PSRAM seam if hybrid) as canonical EBM1. */
    if (cfg->stream_tag) {
        if (sram_bytes > 0u) {
            u32 tail_stream = (sram_bytes <= 16384u) ? (32768u - sram_bytes) : 16384u;
            if (tail_stream > psram_bytes) tail_stream = psram_bytes;
            zero_discard_stream_ebm1_stitched(cfg->stream_tag, seg0, sram_bytes, seg1, tail_stream);
        } else {
            u32 s_len = (psram_bytes > 32768u) ? 32768u : psram_bytes;
            zero_discard_stream_ebm1_stitched(cfg->stream_tag, NULL, 0u, seg1, s_len);
        }
    }

    return ok;
}

static void who(void)
{
    text("WHO1 {\"schema_version\":1,\"chip\":\"esp32s3\",\"rev\":\"0.2\",\"flash_bytes\":");
    number(flash_bytes());
    text(",\"psram_bytes\":8388608,\"capabilities\":{\"silicon_verified\":[\"dma_loopback\"],\"experimental\":[]},\"rx_only_bridge_compatible\":false,\"max_dma_mhz\":40,\"usb_mode\":\"Serial-JTAG\",\"firmware_id\":\"ebm-edma40-zdisc-");
    text(HF ? "flash" : "ram");
    text("\",\"sdk_version\":\"none\"}");
    newline();
}

static ZeroDiscardCellCfg make_cfg(const char *tag, u32 trial, u32 burst_b,
                                   u32 sram_f, u32 psram_f, u32 discard_b,
                                   u32 quiesce, u32 contend_mode, u32 contend_us,
                                   u32 bg_cpu1_pre, int expect_err,
                                   const char *stream_tag, int run_seam_neg)
{
    ZeroDiscardCellCfg c;
    c.tag = tag; c.trial = trial; c.burst_b = burst_b;
    c.sram_f = sram_f; c.psram_f = psram_f; c.discard_b = discard_b;
    c.quiesce = quiesce; c.contend_mode = contend_mode; c.contend_us = contend_us;
    c.bg_cpu1_pre = bg_cpu1_pre; c.expect_err = expect_err;
    c.stream_tag = stream_tag; c.run_seam_neg = run_seam_neg;
    return c;
}

int main(void)
{
    line("tsens", temperature());
    line("READY", 1u);
    int iq = irq_test();
    line("irq_ok", (u32)iq);
    int mc = multicore_test();
    line("mc_ok", (u32)mc);
    if (!mc) { send_log(); halt(); }

    command('G');
    send_log();
    who();
    line("sof16", sof_cycles());

    /* Report exact IRAM/DRAM/XIP placement addresses on live silicon. */
    line("iram_cap_addr",  (u32)(uptr)edma40_capture_zero_discard);
    line("iram_c1_addr",   (u32)(uptr)zero_discard_cpu1_worker);
    line("dram_desc_addr", (u32)(uptr)g_arena.desc);
    line("dram_lead_addr", (u32)(uptr)g_arena.sram_lead);
    line("xip_orch_addr",  zero_discard_xip_orch_addr());
    line("xip_trig_addr",  zero_discard_xip_trig_addr());
    line("xip_const_addr", zero_discard_xip_const_addr());

    int all_ok = iq & mc;

    u32 init_mr4589 = 0u;
    int opi_ok = ebm_opi_map_80mhz(&init_mr4589);
    line("opi_init_mr4589", init_mr4589);
    line("opi_map_ok", (u32)opi_ok);
    if (!opi_ok) {
        (void)ebm_opi_safe_handoff(NULL, NULL);
        line("edma40_all_ok", 0u);
        line("DONE", temperature());
        return 0;
    }

    /* Enable BOTH CPU0 and CPU1 DCache buses (EXTMEM_DCACHE_CTRL1_REG bits 1:0 = 0).
     * In ROM load-ram mode, bit 1 (EXTMEM_DCACHE_SHUT_CORE1_BUS) resets to 1, while
     * ebm_opi_map_80mhz() only clears bit 0; ebm_opi_safe_handoff() restores g_sv_dc4. */
    line("dcache_ctrl1_in", DC(4u));
    DC(4u) &= ~3u;
    ebm_memw();
    line("dcache_ctrl1_set", DC(4u));

    /* Populate 512 KiB CONTEND_BASE in OPI PSRAM with a non-zero sentinel pattern so
     * CPU1's live SPI0/DCache reads are fail-closed verified against real external RAM. */
    {
        volatile u32 *cp = (volatile u32 *)(uptr)CONTEND_BASE;
        for (u32 i = 0u; i < 524288u / 4u; ++i) cp[i] = 0x5a5a0000u ^ i;
        if (!dcache_sync_inline(CONTEND_BASE, 524288u, EBM_DCACHE_WRITEBACK) ||
            !dcache_sync_inline(CONTEND_BASE, 524288u, EBM_DCACHE_INVALIDATE)) halt();
    }

    /* Set Flash SPI0 clock to exact 40 MHz DIO (160 MHz MSPI_CORE_CLK / 4 = 0x00030103)
     * while OPI PSRAM runs at 80 MHz DDR, and invalidate Flash DCache/ICache tags after
     * ebm_opi_map_80mhz() switched DCache blocksize from 16 B to 32 B. */
    g_sv_flash_clk = S0(0x14u);
    line("flash_clk_in", g_sv_flash_clk);
#if HF
    S0(0x14u) = 0x00030103u;
    ebm_memw();
    line("flash_clk_set", S0(0x14u));
    (void)dcache_sync_inline(0x3c000000u, 0x10000u, EBM_DCACHE_INVALIDATE);
    icache_inv_64k_iram();
    u32 post_xip_crc = xip_run(0x51a7c0deu);
    u32 xconst_got = zero_discard_xip_call_const_checksum();
    u32 xconst_ref = zero_discard_xip_const_checksum_ref();
    line("xip_post_opi_crc", post_xip_crc);
    line("xip_const_crc", xconst_got);
    line("xip_const_ref", xconst_ref);
    int xip_coh_ok = (post_xip_crc == 0x5e8794aeu) && (xconst_got == xconst_ref);
    line("xip_opi_coh_ok", (u32)xip_coh_ok);
    all_ok &= xip_coh_ok;
#endif

    /* Start persistent IRAM-pinned CPU1 worker, verify explicit IRAM park ack, AND
     * prove CPU1 genuinely reads live OPI PSRAM sentinel words across SPI0/DCache! */
    g_c1_cmd = C1_CMD_PARK;
    g_c1_ack = C1_ACK_BOOT;
    g_c1_go  = 0u;
    g_c1_probe_val = 0u;
    ebm_memw();
    int c1_ok = ebm_cpu1_start(zero_discard_cpu1_worker);
    if (c1_ok) {
        park_cpu1_strict();
        g_c1_cmd = C1_CMD_PROBE;
        ebm_memw();
        u32 tp = cycles();
        while (g_c1_ack != C1_ACK_PROBED) {
            if ((u32)(cycles() - tp) >= 24000000u) { c1_ok = 0; break; }
        }
        park_cpu1_strict();
    }
    u32 exp_probe = (0x5a5a0000u ^ 0u) ^ (0x5a5a0000u ^ 64u); /* == 64 */
    int c1_psram_ok = c1_ok && (g_c1_probe_val == exp_probe);
    line("cpu1_psram_probe", g_c1_probe_val);
    line("cpu1_rt_ok", (u32)c1_psram_ok);
    all_ok &= c1_psram_ok;

    edma_stim_init();

    /* ========================================================================
     * REGIME A + D: Unquiesced Flash-XIP With an Empty Cache & Live CPU1 SPI0 Contention
     *               Fail-Closed Negative Control + Exact Discard Floor Sweep
     * ======================================================================== */
    int reg_a_ok = 1;
#if HF
    /* A1: Genuine unquiesced Flash-XIP trigger with an empty cache (0x42008xxx + 0x3c00axxx), discard=0! */
    {
        ZeroDiscardCellCfg c = make_cfg("A1_UNQ_XIP_B32", 0u, 32u, 0u, 512u, 0u,
                                        0u, CONTEND_XIP_CPU0, 150u, 0u, 1, "A_XIP_FAIL_B32", 0);
        reg_a_ok &= zero_discard_run_cell(&c);
        ZeroDiscardCellCfg c64 = make_cfg("A1_UNQ_XIP_B64", 0u, 64u, 0u, 512u, 0u,
                                          0u, CONTEND_XIP_CPU0, 150u, 0u, -1, NULL, 0);
        reg_a_ok &= zero_discard_run_cell(&c64);
    }
#endif
    /* A2: Live CPU1 150 us SPI0 startup burst at VSYNC=1, PSRAM-only discard=0. */
    {
        u32 cm = HF ? CONTEND_CPU1_XIP : CONTEND_CPU1_PSRAM;
        ZeroDiscardCellCfg c32 = make_cfg("A2_CPU1_SPI0_B32", 0u, 32u, 0u, 512u, 0u,
                                          0u, cm, 150u, 0u, 1, "A_FAIL_B32", 0);
        reg_a_ok &= zero_discard_run_cell(&c32);
        ZeroDiscardCellCfg c64 = make_cfg("A2_CPU1_SPI0_B64", 0u, 64u, 0u, 512u, 0u,
                                          0u, cm, 150u, 0u, -1, NULL, 0);
        reg_a_ok &= zero_discard_run_cell(&c64);
        /* Direct comparison with the earlier baseline (CPU0 50 us PSRAM burst). */
        ZeroDiscardCellCfg c0 = make_cfg("A3_CPU0_PSRAM_B32", 0u, 32u, 0u, 512u, 0u,
                                    0u, CONTEND_CPU0_PSRAM, 50u, 0u, 1, NULL, 0);
        reg_a_ok &= zero_discard_run_cell(&c0);
    }

    /* Regime D Discard Floor Sweep: {0, 64, 256, 1024, 2048, 4096, 8192} samples under
     * identical live 150 us CPU1 SPI0 startup burst (each point is an independent live capture!). */
    static const u32 disc_vals[7] = {0u, 64u, 256u, 1024u, 2048u, 4096u, 8192u};
    {
        u32 cm = HF ? CONTEND_CPU1_XIP : CONTEND_CPU1_PSRAM;
        for (u32 i = 0u; i < 7u; ++i) {
            u32 d = disc_vals[i];
            u32 extra_f = (d + CHUNK - 1u) / CHUNK;
            int exp_e = (d == 0u) ? 1 : ((d == 8192u) ? 0 : -1);
            ZeroDiscardCellCfg cd = make_cfg("D_DISC_SWEEP_B32", i, 32u, 0u, 512u + extra_f, d,
                                             0u, cm, 150u, 0u, exp_e, NULL, 0);
            reg_a_ok &= zero_discard_run_cell(&cd);
        }
    }
    line("regime_ad_ok", (u32)reg_a_ok);
    all_ok &= reg_a_ok;

    /* ========================================================================
     * REGIME B: Zero-Programmed-Discard (disc=0) Capture Inside TARGET=flash XIP Apps
     *           Outer orchestrator executes in Flash XIP (0x42008xxx),
     *           calling IRAM-pinned edma40_capture_zero_discard() (.iram1)
     *           with explicit SPI0/EXTMEM quiesce + CPU1 park + RSIL 15.
     *           20/20 sustained trials = 50 MiB (5x 1M + 5x 4M for B32 & B64).
     * ======================================================================== */
    static ZeroDiscardCellCfg b_cfgs[20];
    u32 bi = 0u;
    for (u32 tr = 0u; tr < 5u; ++tr) {
        b_cfgs[bi++] = make_cfg("B_QUIESCE_B32_1M", tr, 32u, 0u, 512u, 0u,
                                1u, CONTEND_NONE, 0u, (tr == 0u) ? 1u : 0u, 0,
                                (tr == 0u) ? "B_QUIESCE_S0_B32" : NULL, 0);
    }
    for (u32 tr = 0u; tr < 5u; ++tr) {
        b_cfgs[bi++] = make_cfg("B_QUIESCE_B32_4M", tr, 32u, 0u, 2048u, 0u,
                                1u, CONTEND_NONE, 0u, 0u, 0, NULL, 0);
    }
    for (u32 tr = 0u; tr < 5u; ++tr) {
        b_cfgs[bi++] = make_cfg("B_QUIESCE_B64_1M", tr, 64u, 0u, 512u, 0u,
                                1u, CONTEND_NONE, 0u, (tr == 0u) ? 1u : 0u, 0, NULL, 0);
    }
    for (u32 tr = 0u; tr < 5u; ++tr) {
        b_cfgs[bi++] = make_cfg("B_QUIESCE_B64_4M", tr, 64u, 0u, 2048u, 0u,
                                1u, CONTEND_NONE, 0u, 0u, 0, NULL, 0);
    }
    ZeroDiscardXipOps xops;
#if HF
    xops.xip_run_fn  = xip_run;
#else
    xops.xip_run_fn  = NULL;
#endif
    xops.run_cell_fn = zero_discard_run_cell;
    u32 b_xip_crc = 0u, b_const_xor = 0u;
    int reg_b_ok = zero_discard_xip_call_orch_b(&xops, b_cfgs, 20u, &b_xip_crc, &b_const_xor);
    line("regime_b_xip_crc", b_xip_crc);
    line("regime_b_const_xor", b_const_xor);
#if HF
    reg_b_ok &= (b_xip_crc == 0x5e8794aeu);
#endif
    line("regime_b_ok", (u32)reg_b_ok);
    all_ok &= reg_b_ok;

    /* ========================================================================
     * REGIME C: Hybrid Internal-SRAM Lead-In -> OPI-PSRAM GDMA
     *           Descriptor Chain (0 Discarded Samples EVEN UNDER LIVE SPI0/XIP
     *           STARTUP CONTENTION AT VSYNC=1!)
     * ======================================================================== */
    int reg_c_ok = 1;
    u32 cm_live = HF ? CONTEND_CPU1_XIP : CONTEND_CPU1_PSRAM;

    /* C1: Quiescent hybrid seam verification across K={4,8,16} (8/16/32 KiB) for B32 & B64. */
    static const u32 k_clean[3] = {4u, 8u, 16u};
    for (u32 i = 0u; i < 3u; ++i) {
        ZeroDiscardCellCfg c32 = make_cfg("C1_CLEAN_HYB_B32", i, 32u, k_clean[i], 512u, 0u,
                                          1u, CONTEND_NONE, 0u, 0u, 0, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&c32);
        ZeroDiscardCellCfg c64 = make_cfg("C1_CLEAN_HYB_B64", i, 64u, k_clean[i], 512u, 0u,
                                          1u, CONTEND_NONE, 0u, 0u, 0, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&c64);
    }

    /* C2: Lead-in sweep {0, 4, 8, 16, 32 KiB} under live 150 us CPU1 SPI0 startup burst! */
    static const u32 k_sweep[5] = {0u, 2u, 4u, 8u, 16u};
    for (u32 i = 0u; i < 5u; ++i) {
        u32 kf = k_sweep[i];
        int exp_e = (kf == 0u) ? 1 : ((kf == 2u) ? 2 : 0);
        ZeroDiscardCellCfg cs = make_cfg("C2_SWEEP_150US_B32", i, 32u, kf, 512u, 0u,
                                         0u, cm_live, 150u, 0u, exp_e, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&cs);
    }

#if HF
    /* C3: Live unquiesced Flash-XIP trigger with an empty cache (identical to A1!) cured to 0-discard by 32 KiB SRAM lead-in! */
    {
        ZeroDiscardCellCfg cx32 = make_cfg("C3_XIP_HYB32K_B32", 0u, 32u, 16u, 512u, 0u,
                                           0u, CONTEND_XIP_CPU0, 150u, 0u, 0, "C_XIP_HYBRID_32K_B32", 1);
        reg_c_ok &= zero_discard_run_cell(&cx32);
        ZeroDiscardCellCfg cx64 = make_cfg("C3_XIP_HYB32K_B64", 0u, 64u, 16u, 512u, 0u,
                                           0u, CONTEND_XIP_CPU0, 150u, 0u, 0, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&cx64);
    }
#endif

    /* C4: Honest Physical Cliff - contention persisting past SRAM lead-in into PSRAM tail! */
    {
        /* 550 us burst vs 8 KiB (204.8 us -> cliff!), 16 KiB (409.6 us -> cliff!), 32 KiB (819.2 us -> 0 err!) */
        ZeroDiscardCellCfg cl8 = make_cfg("C4_CLIFF_8K_550US", 0u, 32u, 4u, 512u, 0u,
                                          0u, cm_live, 550u, 0u, 2, "C_CLIFF_8K_550US", 0);
        reg_c_ok &= zero_discard_run_cell(&cl8);
        ZeroDiscardCellCfg cl16 = make_cfg("C4_CLIFF_16K_550US", 0u, 32u, 8u, 512u, 0u,
                                           0u, cm_live, 550u, 0u, 2, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&cl16);
        ZeroDiscardCellCfg ok32 = make_cfg("C4_PASS_32K_550US", 0u, 32u, 16u, 512u, 0u,
                                           0u, cm_live, 550u, 0u, 0, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&ok32);
        /* 1000 us burst vs 32 KiB (819.2 us -> honest cliff even at max 32 KiB lead-in!) */
        ZeroDiscardCellCfg cl32 = make_cfg("C4_CLIFF_32K_1000US", 0u, 32u, 16u, 512u, 0u,
                                           0u, cm_live, 1000u, 0u, 2, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&cl32);
    }

    /* C5: Sustained 20/20 (50 MiB) Hybrid 0-Discard Matrix (16 KiB SRAM -> 1 MiB/4 MiB PSRAM)
     *     WITH LIVE 150 us CPU1 SPI0 STARTUP CONTENTION FIRING ON EVERY SINGLE TRIAL!! */
    for (u32 tr = 0u; tr < 5u; ++tr) {
        ZeroDiscardCellCfg c = make_cfg("C5_HYB16K_B32_1M", tr, 32u, 8u, 512u, 0u,
                                        0u, cm_live, 150u, 0u, 0,
                                        (tr == 0u) ? "C_HYBRID_16K_B32" : NULL,
                                        (tr == 0u) ? 1 : 0);
        reg_c_ok &= zero_discard_run_cell(&c);
    }
    for (u32 tr = 0u; tr < 5u; ++tr) {
        ZeroDiscardCellCfg c = make_cfg("C5_HYB16K_B32_4M", tr, 32u, 8u, 2048u, 0u,
                                        0u, cm_live, 150u, 0u, 0, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&c);
    }
    for (u32 tr = 0u; tr < 5u; ++tr) {
        ZeroDiscardCellCfg c = make_cfg("C5_HYB16K_B64_1M", tr, 64u, 8u, 512u, 0u,
                                        0u, cm_live, 150u, 0u, 0,
                                        (tr == 0u) ? "C_HYBRID_16K_B64" : NULL,
                                        (tr == 0u) ? 1 : 0);
        reg_c_ok &= zero_discard_run_cell(&c);
    }
    for (u32 tr = 0u; tr < 5u; ++tr) {
        ZeroDiscardCellCfg c = make_cfg("C5_HYB16K_B64_4M", tr, 64u, 8u, 2048u, 0u,
                                        0u, cm_live, 150u, 0u, 0, NULL, 0);
        reg_c_ok &= zero_discard_run_cell(&c);
    }

    line("regime_c_ok", (u32)reg_c_ok);
    all_ok &= reg_c_ok;

    /* Cleanly stop CPU1, execute mandatory MR8[2:0]=5 handoff (restoring MSPI core clk),
     * then restore SPI0 Flash clock divider so Flash is never overclocked to 80 MHz. */
    park_cpu1_strict();
    ebm_cpu1_stop();
#if HF
    (void)dcache_sync_inline(0x3c000000u, 0x10000u, EBM_DCACHE_INVALIDATE);
#endif

    u32 final_0123 = 0u, final_4589 = 0u;
    int handoff_ok = ebm_opi_safe_handoff(&final_0123, &final_4589);
#if HF
    S0(0x14u) = g_sv_flash_clk;
    ebm_memw();
#endif
    all_ok &= handoff_ok;

    line("edma40_all_ok", (u32)all_ok);
    line("DONE", temperature());
    return 0;
}
