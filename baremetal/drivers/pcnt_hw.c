/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Hardware PCNT Unit 0 Quadrature, Watchpoint Threshold IRQ, and Glitch Filter Driver
 * for ESP32-S3 (0x60017000) and Classic ESP32 LX6 (0x3FF57000).
 * Uses internal GPIO-matrix loopback only (zero external jumper wires, protected pins untouched). */
#include "pcnt_hw.h"
#include "smp_ipc.h"
#include "gpio_hal.h"

#if !defined(EBM_HOST) && (defined(S3) || defined(LX6))
#include "ebm.h"
#endif

/* Exact 4x Gray-code quadrature state transition model (+1 forward, -1 reverse, 0 invalid/idle). */
i32 ebm_pcnt_quad4x_model_step(u8 prev_ab, u8 next_ab)
{
    static const i8 lut[16] = {
         0, -1, +1,  0,
        +1,  0,  0, -1,
        -1,  0,  0, +1,
         0, +1, -1,  0
    };
    return (i32)lut[((prev_ab & 3u) << 2) | (next_ab & 3u)];
}

#if !defined(EBM_HOST) && (defined(S3) || defined(LX6))

#if defined(S3)
#define PCNT_BASE         0x60017000u
#define PCNT_SYS_CLK0     0x600c0018u
#define PCNT_SYS_RST0     0x600c0020u
#define PCNT_INTR_MAP     0x600c20a4u
#define PCNT_U0_CNT_OFF   0x30u
#define PCNT_INT_RAW_OFF  0x40u
#define PCNT_INT_ST_OFF   0x44u
#define PCNT_INT_ENA_OFF  0x48u
#define PCNT_INT_CLR_OFF  0x4cu
#define PCNT_U0_STAT_OFF  0x50u
#define PCNT_CTRL_OFF     0x60u
#define PCNT_SIG_CH0_IN0  33u
#define PCNT_SIG_CH1_IN0  34u
#define PCNT_CTRL_CH0_IN0 35u
#define PCNT_CTRL_CH1_IN0 36u
#else /* LX6 */
#define PCNT_BASE         0x3ff57000u
#define PCNT_SYS_CLK0     0x3ff000c0u
#define PCNT_SYS_RST0     0x3ff000c4u
#define PCNT_INTR_MAP     0x3ff001c4u
#define PCNT_U0_CNT_OFF   0x60u
#define PCNT_INT_RAW_OFF  0x80u
#define PCNT_INT_ST_OFF   0x84u
#define PCNT_INT_ENA_OFF  0x88u
#define PCNT_INT_CLR_OFF  0x8cu
#define PCNT_U0_STAT_OFF  0x90u
#define PCNT_CTRL_OFF     0xb0u
#define PCNT_SIG_CH0_IN0  39u
#define PCNT_SIG_CH1_IN0  40u
#define PCNT_CTRL_CH0_IN0 41u
#define PCNT_CTRL_CH1_IN0 42u
#endif

#define PCNT_REG(off)     EBM_REG(PCNT_BASE + (off))
#define PCNT_U0_CONF0     PCNT_REG(0x00u)
#define PCNT_U0_CONF1     PCNT_REG(0x04u)
#define PCNT_U0_CONF2     PCNT_REG(0x08u)
#define PCNT_U0_CNT       PCNT_REG(PCNT_U0_CNT_OFF)
#define PCNT_INT_RAW      PCNT_REG(PCNT_INT_RAW_OFF)
#define PCNT_INT_ENA      PCNT_REG(PCNT_INT_ENA_OFF)
#define PCNT_INT_CLR      PCNT_REG(PCNT_INT_CLR_OFF)
#define PCNT_U0_STAT      PCNT_REG(PCNT_U0_STAT_OFF)
#define PCNT_CTRL         PCNT_REG(PCNT_CTRL_OFF)

extern const unsigned char ebm_vectors[];

static inline i32 pcnt_u0_read_i32(void)
{
    return (i32)(i16)(u16)(PCNT_U0_CNT & 0xffffu);
}

static void pcnt_u0_clear_and_run(void)
{
    PCNT_CTRL = EBM_BIT(16) | EBM_BIT(1) | EBM_BIT(0); /* CLK_EN | PAUSE | RST */
    ebm_memw();
    delay_us(2u);
    PCNT_CTRL = EBM_BIT(16); /* CLK_EN, unpaused, reset released */
    ebm_memw();
    delay_us(2u);
}

static void drive_quad_edges(u32 pin_a, u32 pin_b, u32 *state_idx, int forward, u32 edges)
{
    /* Forward Gray cycle: (A,B) = (0,0) -> (1,0) -> (1,1) -> (0,1) -> (0,0) */
    static const u8 seq_a[4] = { 0u, 1u, 1u, 0u };
    static const u8 seq_b[4] = { 0u, 0u, 1u, 1u };
    u32 idx = *state_idx & 3u;
    for (u32 e = 0u; e < edges; ++e) {
        idx = forward ? ((idx + 1u) & 3u) : ((idx + 3u) & 3u);
        ebm_gpio_write(pin_a, seq_a[idx]);
        ebm_gpio_write(pin_b, seq_b[idx]);
        ebm_memw();
        delay_us(2u); /* well above APB sample sync & filter */
    }
    *state_idx = idx;
}

/* Build 4x quadrature U0_CONF0:
 *   Ch0 (SIG=A, CTRL=B): POS=INC(1), NEG=DEC(2), HCTRL=INV(1), LCTRL=KEEP(0)
 *   Ch1 (SIG=B, CTRL=A): POS=INC(1), NEG=DEC(2), HCTRL=KEEP(0), LCTRL=INV(1) */
static u32 pcnt_quad4x_conf0(u32 filter_en, u32 filter_thres, u32 thres0_en)
{
    u32 v = (filter_thres & 0x3ffu);
    if (filter_en) v |= EBM_BIT(10);
    if (thres0_en) v |= EBM_BIT(14);
    v |= (2u << 16) | (1u << 18) | (1u << 20) | (0u << 22); /* Ch0 */
    v |= (2u << 24) | (1u << 26) | (0u << 28) | (1u << 30); /* Ch1 */
    return v;
}

/* Short sub-threshold pulse (~200-350 ns, strictly < 5.0 us @ 80 MHz APB,
 * yet >= 16 APB cycles so PCNT reliably sees it when FILTER_EN = 0!). */
static void inject_short_pulse(u32 pin_a)
{
    u32 t0 = cycles();
    ebm_gpio_write(pin_a, 1);
    ebm_memw();
    /* Hold HIGH for ~0.5 us (120 cyc @ 240 MHz S3, 80 cyc @ 160 MHz LX6):
     * = 40 APB ticks @ 80 MHz -> reliably > 2-cycle CDC sync when unfiltered,
     * and 10x below FILTER_THRES = 400 APB ticks (5.0 us) when filtered! */
    u32 hold = (u32)CPU_MHZ / 2u;
    while ((u32)(cycles() - t0) < hold) {}
    ebm_gpio_write(pin_a, 0);
    ebm_memw();
    delay_us(15u);
}

int ebm_pcnt_run_suite(u32 pin_a, u32 pin_b, ebm_pcnt_suite_t *out)
{
    if (!out || pin_a == pin_b || pin_a > EBM_GPIO_MAX || pin_b > EBM_GPIO_MAX) return 0;
    u8 *p = (u8 *)out;
    for (u32 i = 0u; i < sizeof(*out); ++i) p[i] = 0u;

    /* Save GPIO pad, output mux, and enable states cleanly before touching pins. */
    u32 iomux_a = ebm_iomux_reg_addr(pin_a);
    u32 iomux_b = ebm_iomux_reg_addr(pin_b);
    if (!iomux_a || !iomux_b) return 0;
    u32 sv_pad_a = EBM_REG(iomux_a);
    u32 sv_pad_b = EBM_REG(iomux_b);
    u32 sv_out_a = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_a);
    u32 sv_out_b = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_b);

    /* Configure internal GPIO-matrix loopback: drive pin_a/pin_b with FUN_IE=1. */
    ebm_gpio_simple_out(pin_a, 0);
    ebm_gpio_simple_out(pin_b, 0);
    ebm_gpio_route_in(PCNT_SIG_CH0_IN0,  pin_a);
    ebm_gpio_route_in(PCNT_CTRL_CH0_IN0, pin_b);
    ebm_gpio_route_in(PCNT_SIG_CH1_IN0,  pin_b);
    ebm_gpio_route_in(PCNT_CTRL_CH1_IN0, pin_a);
    ebm_memw();
    delay_us(10u);

    /* Power on & reset hardware PCNT peripheral. */
    EBM_REG(PCNT_SYS_CLK0) |= EBM_BIT(10);
    EBM_REG(PCNT_SYS_RST0) |= EBM_BIT(10);
    ebm_memw();
    EBM_REG(PCNT_SYS_RST0) &= ~EBM_BIT(10);
    ebm_memw();

    PCNT_INT_ENA = 0u;
    PCNT_INT_CLR = 0xffu;
    PCNT_U0_CONF1 = 0u;
    /* Set wide high/low limits (+1000 / -1000) so +/-400 quadrature never wraps. */
    PCNT_U0_CONF2 = ((u32)(u16)((i16)(-1000)) << 16) | (u32)(u16)(1000);
    PCNT_U0_CONF0 = pcnt_quad4x_conf0(0u, 0u, 0u);
    pcnt_u0_clear_and_run();

    /* ==================== 1. 4x Quadrature Decoding ==================== */
    u32 qstate = 0u;
    drive_quad_edges(pin_a, pin_b, &qstate, 1, 400u);
    out->quad_fwd_cnt = pcnt_u0_read_i32();

    drive_quad_edges(pin_a, pin_b, &qstate, 0, 400u);
    out->quad_rev_zero_cnt = pcnt_u0_read_i32();

    drive_quad_edges(pin_a, pin_b, &qstate, 0, 400u);
    out->quad_rev_neg_cnt = pcnt_u0_read_i32();

    drive_quad_edges(pin_a, pin_b, &qstate, 1, 400u);
    out->quad_flip_back_cnt = pcnt_u0_read_i32();

    out->quad_ok = (out->quad_fwd_cnt == 400 &&
                    out->quad_rev_zero_cnt == 0 &&
                    out->quad_rev_neg_cnt == -400 &&
                    out->quad_flip_back_cnt == 0) ? 1 : 0;

    /* ==================== 2. Hardware Watchpoint Threshold IRQ (THRES0 = +100) ==================== */
    u32 old_ps;
    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(old_ps) : "a"(0u) : "memory");
    PCNT_INT_ENA = 0u;
    PCNT_INT_CLR = 0xffu;
    PCNT_U0_CONF1 = 100u; /* THRES0 = +100 */
    PCNT_U0_CONF0 = pcnt_quad4x_conf0(0u, 0u, 1u /* THRES0_EN */);
    pcnt_u0_clear_and_run();
    PCNT_INT_CLR = 0xffu;
    ebm_memw();

    /* Route PCNT_INTR -> PRO_CPU Level-1 interrupt 12, install ASM Level-1 vector table. */
    g_pcnt_irq_fires = 0u;
    g_pcnt_irq_cnt_snap = 0u;
    g_pcnt_irq_status_snap = 0u;
    ebm_memw();
    EBM_REG(PCNT_INTR_MAP) = 12u;
    PCNT_INT_ENA = EBM_BIT(0);
    ebm_memw();
    __asm__ volatile ("wsr %0, vecbase\n\twsr %1, intenable\n\tmemw\n\twsr %2, ps\n\trsync"
                      :: "a"(ebm_smp_pro_vectors), "a"(EBM_BIT(12)), "a"(0u) : "memory");

    /* Negative control: drive 99 edges (< +100) -> hardware ISR must NOT fire yet! */
    drive_quad_edges(pin_a, pin_b, &qstate, 1, 99u);
    delay_us(20u);
    out->thres_neg_fires = g_pcnt_irq_fires;

    /* Positive test: drive remaining 51 edges (99 -> 150, crossing exact THRES0=+100) with ZERO polling! */
    drive_quad_edges(pin_a, pin_b, &qstate, 1, 51u);
    delay_us(20u);

    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(old_ps) : "a"(0u) : "memory");
    PCNT_INT_ENA = 0u;
    PCNT_INT_CLR = 0xffu;
    EBM_REG(PCNT_INTR_MAP) = 16u;
    __asm__ volatile ("wsr %0, vecbase\n\trsync" :: "a"(ebm_vectors) : "memory");
    ebm_memw();

    out->thres_irq_fires = g_pcnt_irq_fires;
    out->thres_irq_cnt_snap = (i32)(i16)(u16)(g_pcnt_irq_cnt_snap & 0xffffu);
    out->thres_irq_status_lat = g_pcnt_irq_status_snap;
    out->thres_final_cnt = pcnt_u0_read_i32();
    out->thres_ok = (out->thres_neg_fires == 0u &&
                     out->thres_irq_fires == 1u &&
                     out->thres_irq_cnt_snap == 100 &&
                     (out->thres_irq_status_lat & EBM_BIT(3)) != 0u &&
                     out->thres_final_cnt == 150) ? 1 : 0;

    /* ==================== 3. Hardware Glitch Filter (FILTER_THRES = 400 APB = 5.0 us) ==================== */
    /* Single-channel rising-edge counter on Ch0 (SIG=pin_a, CTRL=const low, Ch1 disabled). */
    ebm_gpio_write(pin_a, 0);
    ebm_gpio_write(pin_b, 0);
    ebm_gpio_route_in_const(PCNT_CTRL_CH0_IN0, 0);
    ebm_gpio_route_in_const(PCNT_SIG_CH1_IN0,  0);
    ebm_gpio_route_in_const(PCNT_CTRL_CH1_IN0, 0);
    ebm_memw();
    delay_us(10u);

    const u32 f_thres = 400u; /* 400 APB cycles @ 80 MHz = 5.0 us */
    out->filter_thres_apb = f_thres;

    /* 3A. Filter ENABLED (5.0 us): inject 100 short ~0.5 us glitches -> MUST count 0! */
    PCNT_U0_CONF0 = f_thres | EBM_BIT(10) | (1u << 18); /* FILTER_EN=1, CH0_POS=INC */
    pcnt_u0_clear_and_run();
    for (u32 i = 0u; i < 100u; ++i) inject_short_pulse(pin_a);
    out->glitch_filtered_cnt = pcnt_u0_read_i32();

    /* 3B. Positive control (Filter DISABLED): same 100 short ~0.5 us pulses -> MUST count 100! */
    PCNT_U0_CONF0 = (1u << 18); /* FILTER_EN=0, CH0_POS=INC */
    pcnt_u0_clear_and_run();
    for (u32 i = 0u; i < 100u; ++i) inject_short_pulse(pin_a);
    out->glitch_unfiltered_cnt = pcnt_u0_read_i32();

    /* 3C. Filter ENABLED (5.0 us): inject 100 valid 12 us pulses (> 5.0 us) -> MUST count 100! */
    PCNT_U0_CONF0 = f_thres | EBM_BIT(10) | (1u << 18);
    pcnt_u0_clear_and_run();
    for (u32 i = 0u; i < 100u; ++i) {
        ebm_gpio_write(pin_a, 1);
        ebm_memw();
        delay_us(12u);
        ebm_gpio_write(pin_a, 0);
        ebm_memw();
        delay_us(12u);
    }
    out->valid_filtered_cnt = pcnt_u0_read_i32();

    out->glitch_ok = (out->glitch_filtered_cnt == 0 &&
                      out->glitch_unfiltered_cnt == 100 &&
                      out->valid_filtered_cnt == 100) ? 1 : 0;

    /* Clean hardware restore: park PCNT and restore both GPIO pads cleanly. */
    PCNT_CTRL = EBM_BIT(1) | EBM_BIT(0);
    EBM_REG(PCNT_SYS_RST0) |= EBM_BIT(10);
    EBM_REG(PCNT_SYS_CLK0) &= ~EBM_BIT(10);
    ebm_gpio_out_enable(pin_a, 0);
    ebm_gpio_out_enable(pin_b, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_a) = sv_out_a;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_b) = sv_out_b;
    EBM_REG(iomux_a) = sv_pad_a;
    EBM_REG(iomux_b) = sv_pad_b;
    ebm_memw();

    out->ok = (out->quad_ok && out->thres_ok && out->glitch_ok) ? 1 : 0;
    return out->ok;
}

#else

int ebm_pcnt_run_suite(u32 pin_a, u32 pin_b, ebm_pcnt_suite_t *out)
{
    (void)pin_a; (void)pin_b;
    if (out) out->ok = 0;
    return 0;
}

#endif
