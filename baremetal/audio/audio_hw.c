/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level hardware audio drivers:
 *   - S3/C3 1-pin Sigma-Delta Modulation (GPIO_SIGMADELTA at 0x60004F00)
 *   - S3 (0x6000F000) / C3 (0x6002D000) I2S0 + GDMA TX master
 *   - Classic ESP32 LX6 Built-in 8-bit DAC (GPIO25/26) + TG0/T0 sample-rate IRQ */
#include "ebm_audio.h"
#include "gpio_hal.h"

int ebm_i2s_calc_clkm(u32 src_hz, u32 sample_rate_hz, ebm_i2s_clk_plan_t *out)
{
    if (!out || src_hz < 1000000u || sample_rate_hz < 4000u || sample_rate_hz > 96000u) {
        return 0;
    }
    /* Standard 16-bit stereo Philips I2S: BCK = 32 * fs, MCLK = 256 * fs (bck_div = 8). */
    u32 bck_div = 8u;
    u32 mclk_target = sample_rate_hz * 256u;
    u32 clkm_div = (src_hz + (mclk_target / 2u)) / mclk_target;
    if (clkm_div < 2u) clkm_div = 2u;
    if (clkm_div > 255u) clkm_div = 255u;

    out->clkm_div_num = clkm_div;
    out->bck_div_num = bck_div;
    out->actual_hz = src_hz / (clkm_div * 256u);
    return 1;
}

/* ==================== S3 & C3 SIGMA-DELTA + I2S0+GDMA ==================== */
#if (defined(S3) || defined(C3)) && !defined(EBM_HOST)

#define SDM_BASE  0x60004f00u
#define SDM(off)  EBM_REG(SDM_BASE + (off))
#define GDMA_BASE 0x6003f000u
#define GDMA(off) EBM_REG(GDMA_BASE + (off))

#if defined(S3)
#define SDM_MAX_CH     8u
#define SDM_SIG0       93u
#define I2S0_BASE      0x6000f000u
#define SYS_CLK0       0x600c0018u
#define SYS_CLK1       0x600c001cu
#define SYS_RST0       0x600c0020u
#define SYS_RST1       0x600c0024u
#define SYS_I2S0_BIT   EBM_BIT(4)
#define SIG_I2S_BCK    22u
#define SIG_I2S_MCLK   23u
#define SIG_I2S_WS     24u
#define SIG_I2S_DOUT   25u
/* Use GDMA TX channel 1 on S3 so SPI2 display (CH0) and I2S0 audio (CH1) can coexist. */
#define GDMA_MISC_OFF  0x3c8u
#define GDMA_CLK_BIT   EBM_BIT(4)
#define GDMA_OC0_OFF   0x120u
#define GDMA_OC1_OFF   0x124u
#define GDMA_OIR_OFF   0x128u
#define GDMA_OIC_OFF   0x134u
#define GDMA_OLK_OFF   0x140u
#define GDMA_ODA_OFF   0x148u     /* OUT_EOF_DES_ADDR: the descriptor that was finished last */
#define GDMA_OPS_OFF   0x168u
#define GDMA_EOF_BIT   EBM_BIT(3) /* OUT_TOTAL_EOF */
#define GDMA_DESC_EOF  EBM_BIT(1) /* OUT_EOF: a descriptor is finished */
#define GDMA_ERR_BITS  EBM_BIT(2) /* OUT_DSCR_ERR */
#else /* C3 */
#define SDM_MAX_CH     4u
#define SDM_SIG0       55u
#define I2S0_BASE      0x6002d000u
#define SYS_CLK0       0x600c0010u
#define SYS_CLK1       0x600c0014u
#define SYS_RST0       0x600c0018u
#define SYS_RST1       0x600c001cu
#define SYS_I2S0_BIT   EBM_BIT(21)
#define SIG_I2S_MCLK   12u
#define SIG_I2S_BCK    13u
#define SIG_I2S_WS     14u
#define SIG_I2S_DOUT   15u
/* GDMA TX channel 1 on C3 (channel stride 0xC0: CH0 OUT @ 0xD0 -> CH1 OUT @ 0x190). */
#define GDMA_MISC_OFF  0x044u
#define GDMA_CLK_BIT   EBM_BIT(3)
#define GDMA_OC0_OFF   0x190u
#define GDMA_OC1_OFF   0x194u
#define GDMA_OIR_OFF   0x010u
#define GDMA_OIC_OFF   0x01cu
#define GDMA_OLK_OFF   0x1a0u
#define GDMA_ODA_OFF   0x1a8u     /* OUT_EOF_DES_ADDR: the descriptor that was finished last */
#define GDMA_OPS_OFF   0x1c0u
#define GDMA_EOF_BIT   EBM_BIT(8) /* OUT_TOTAL_EOF */
#define GDMA_DESC_EOF  EBM_BIT(4) /* OUT_EOF: a descriptor is finished */
#define GDMA_ERR_BITS  EBM_BIT(6) /* OUT_DSCR_ERR */
#endif

#define I2S0(off) EBM_REG(I2S0_BASE + (off))

int ebm_sdm_init(u32 gpio_pin, u32 channel, u8 prescale)
{
    if (gpio_pin > EBM_GPIO_MAX || channel >= SDM_MAX_CH) return 0;
    SDM(0x20u) |= EBM_BIT(31); /* GPIO_SD_CLK_EN */
    SDM(0x24u) |= EBM_BIT(30); /* GPIO_FUNCTION_CLK_EN */
    SDM(4u * channel) = ((u32)prescale << 8) | 0u;

    ebm_gpio_pad_cfg(gpio_pin, 0, 0, 2u);
    ebm_gpio_set_open_drain(gpio_pin, 0);
    ebm_gpio_route_out(gpio_pin, SDM_SIG0 + channel, 1);
    ebm_gpio_out_enable(gpio_pin, 1);
    ebm_memw();
    return 1;
}

void ebm_sdm_write_i8(u32 channel, i8 duty)
{
    if (channel >= SDM_MAX_CH) return;
    u32 cur = SDM(4u * channel) & 0x0000ff00u; /* preserve prescale */
    SDM(4u * channel) = cur | ((u32)(u8)duty);
}

void ebm_sdm_stop(u32 channel)
{
    if (channel >= SDM_MAX_CH) return;
    u32 cur = SDM(4u * channel) & 0x0000ff00u;
    SDM(4u * channel) = cur;
}

int ebm_i2s_tx_init(const ebm_i2s_cfg_t *cfg)
{
    if (!cfg) return 0;
    ebm_i2s_clk_plan_t plan;
    if (!ebm_i2s_calc_clkm(160000000u, cfg->sample_rate_hz, &plan)) return 0;

    /* Enable I2S0 and GDMA clocks and reset I2S0. GDMA is only taken out of reset: a reset would stop every
     * channel, the display's included. Channel 1 is reset by itself below. */
    EBM_REG(SYS_CLK0) |= SYS_I2S0_BIT;
    EBM_REG(SYS_CLK1) |= EBM_BIT(6);
    EBM_REG(SYS_RST0) |= SYS_I2S0_BIT;
    ebm_memw();
    EBM_REG(SYS_RST0) &= ~SYS_I2S0_BIT;
    EBM_REG(SYS_RST1) &= ~EBM_BIT(6);
    ebm_memw();

    /* Route BCK, WS, DOUT, optional MCLK via GPIO matrix. */
    ebm_gpio_pad_cfg(cfg->pin_bck, 0, 0, 2u);
    ebm_gpio_route_out(cfg->pin_bck, SIG_I2S_BCK, 1);
    ebm_gpio_out_enable(cfg->pin_bck, 1);

    ebm_gpio_pad_cfg(cfg->pin_ws, 0, 0, 2u);
    ebm_gpio_route_out(cfg->pin_ws, SIG_I2S_WS, 1);
    ebm_gpio_out_enable(cfg->pin_ws, 1);

    ebm_gpio_pad_cfg(cfg->pin_dout, 0, 0, 2u);
    ebm_gpio_route_out(cfg->pin_dout, SIG_I2S_DOUT, 1);
    ebm_gpio_out_enable(cfg->pin_dout, 1);

    if (cfg->pin_mclk >= 0 && (u32)cfg->pin_mclk <= EBM_GPIO_MAX) {
        ebm_gpio_pad_cfg((u32)cfg->pin_mclk, 0, 0, 2u);
        ebm_gpio_route_out((u32)cfg->pin_mclk, SIG_I2S_MCLK, 1);
        ebm_gpio_out_enable((u32)cfg->pin_mclk, 1);
    }

    /* Reset TX FSM and FIFO. */
    I2S0(0x24u) = EBM_BIT(0) | EBM_BIT(1);
    ebm_memw();
    I2S0(0x24u) = 0u;

    /* Select 160 MHz PLL clock (CLK_SEL=2) + integer divider. */
    I2S0(0x3cu) = 0u; /* fractional divider disabled */
    I2S0(0x34u) = EBM_BIT(29) | (2u << 27) | EBM_BIT(26) | (plan.clkm_div_num & 0xffu);

    /* Standard Philips 16-bit stereo TDM master mode (WS width = 16 BCK = 15 + 1). */
    I2S0(0x2cu) = EBM_BIT(30) | EBM_BIT(29) | (15u << 24) | (15u << 18) | (15u << 13) |
                  ((plan.bck_div_num - 1u) << 7) | 15u;
    I2S0(0x54u) = (1u << 16) | 3u; /* 2 total slots (tot=1), enable chan 0 & 1 */
    I2S0(0x5cu) = 0u;
    I2S0(0x24u) = EBM_BIT(19) | EBM_BIT(12) | EBM_BIT(8); /* TDM_EN | PCM_BYPASS | TX_UPDATE */

    /* Configure GDMA TX channel 1 -> I2S0 (PERI_SEL = 3 on S3 and C3). */
    GDMA(GDMA_MISC_OFF) |= GDMA_CLK_BIT;
    GDMA(GDMA_OC0_OFF) = EBM_BIT(0);
    ebm_memw();
    GDMA(GDMA_OC0_OFF) = EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(3);
    GDMA(GDMA_OC1_OFF) = 0u;
    GDMA(GDMA_OPS_OFF) = 3u; /* 3 = I2S0 */
    GDMA(GDMA_OIC_OFF) = 0xffffffffu;
    ebm_memw();
    return 1;
}

/* Play from this descriptor on. */
static inline __attribute__((always_inline)) void i2s_tx_play(const ebm_gdma_tx_desc_t *descs)
{
    ebm_memw();

    I2S0(0x24u) &= ~EBM_BIT(2); /* stop before arming */
    I2S0(0x24u) |= EBM_BIT(1);  /* TX_FIFO_RESET */
    I2S0(0x24u) &= ~EBM_BIT(1);

    GDMA(GDMA_OLK_OFF) = EBM_BIT(20);
    GDMA(GDMA_OC0_OFF) = EBM_BIT(0);
    ebm_memw();
    GDMA(GDMA_OC0_OFF) = EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(3);
    GDMA(GDMA_OPS_OFF) = 3u;
    GDMA(GDMA_OIC_OFF) = 0xffffffffu;
    GDMA(GDMA_OLK_OFF) = (((u32)(uptr)descs) & 0xfffffu) | EBM_BIT(21);
    ebm_memw();

    I2S0(0x24u) |= EBM_BIT(8) | EBM_BIT(2); /* TX_UPDATE | TX_START */
    ebm_memw();
}

int ebm_i2s_tx_submit_dma(const i16 *stereo_frames, u32 byte_len,
                          ebm_gdma_tx_desc_t *descs, u32 max_descs, int loop_ring)
{
    if (!stereo_frames || byte_len == 0u || !descs || max_descs == 0u) return 0;
    u32 n_desc = ebm_spi_build_tx_descs(descs, max_descs,
                                        (u32)(uptr)descs, (u32)(uptr)stereo_frames, byte_len);
    if (n_desc == 0u) return 0;
    if (loop_ring) {
        descs[n_desc - 1u].next = (u32)(uptr)&descs[0];
    }
    i2s_tx_play(descs);
    return 1;
}

int ebm_i2s_ring_start(ebm_i2s_ring_t *r, i16 *stereo_frames, u32 block_bytes)
{
    if (!ebm_i2s_ring_link(r, stereo_frames, block_bytes)) return 0;
    i2s_tx_play(r->desc);
    return 1;
}

i16 *ebm_i2s_ring_next(ebm_i2s_ring_t *r)
{
    /* Until the first block is over, the address is still the one of the transfer before. */
    if (!(GDMA(GDMA_OIR_OFF) & GDMA_DESC_EOF)) return NULL;
    return ebm_i2s_ring_take(r, GDMA(GDMA_ODA_OFF));
}

int ebm_i2s_tx_wait_eof(u32 timeout_us, u32 *out_dma_raw)
{
    u32 t0 = cycles();
    u32 limit = timeout_us * (u32)CPU_MHZ;
    for (;;) {
        u32 raw = GDMA(GDMA_OIR_OFF);
        if (raw & GDMA_ERR_BITS) {
            if (out_dma_raw) *out_dma_raw = raw;
            return 0;
        }
        if (raw & GDMA_EOF_BIT) {
            if (out_dma_raw) *out_dma_raw = raw;
            return 1;
        }
        if ((u32)(cycles() - t0) >= limit) {
            if (out_dma_raw) *out_dma_raw = raw;
            return 0;
        }
    }
}

void ebm_i2s_tx_stop(void)
{
    I2S0(0x24u) &= ~EBM_BIT(2);
    GDMA(GDMA_OLK_OFF) = EBM_BIT(20);
    ebm_memw();
}

#else

int ebm_sdm_init(u32 gpio_pin, u32 channel, u8 prescale)
{ (void)gpio_pin; (void)channel; (void)prescale; return 0; }
void ebm_sdm_write_i8(u32 channel, i8 duty) { (void)channel; (void)duty; }
void ebm_sdm_stop(u32 channel) { (void)channel; }
int ebm_i2s_tx_init(const ebm_i2s_cfg_t *cfg) { (void)cfg; return 0; }
int ebm_i2s_tx_submit_dma(const i16 *stereo_frames, u32 byte_len,
                          ebm_gdma_tx_desc_t *descs, u32 max_descs, int loop_ring)
{ (void)stereo_frames; (void)byte_len; (void)descs; (void)max_descs; (void)loop_ring; return 0; }
int ebm_i2s_ring_start(ebm_i2s_ring_t *r, i16 *stereo_frames, u32 block_bytes)
{ (void)r; (void)stereo_frames; (void)block_bytes; return 0; }
i16 *ebm_i2s_ring_next(ebm_i2s_ring_t *r) { (void)r; return NULL; }
int ebm_i2s_tx_wait_eof(u32 timeout_us, u32 *out_dma_raw)
{ (void)timeout_us; if (out_dma_raw) *out_dma_raw = 0u; return 0; }
void ebm_i2s_tx_stop(void) {}

#endif

/* ==================== CLASSIC ESP32 (LX6) 8-BIT DAC + TG0 IRQ ==================== */
#if defined(LX6) && !defined(EBM_HOST)

#define RTC_PAD_DAC1   0x3ff48484u /* GPIO25 */
#define RTC_PAD_DAC2   0x3ff48488u /* GPIO26 */
#define SENS_DAC_CTRL1 0x3ff48898u
#define SENS_DAC_CTRL2 0x3ff4889cu
#define LX6_TG0        0x3ff5f000u
#define LX6_T0_MAP     0x3ff0013cu
#define LX6_MOD_CLK    0x3ff000c0u
#define LX6_MOD_RST    0x3ff000c4u

extern const unsigned char ebm_vectors[];
extern const unsigned char ebm_dac_vectors[];
volatile ebm_spsc_u8_t *ebm_dac_active_ring;
volatile u32 ebm_dac_isr_count;
volatile u8 *ebm_dac_trace_buf;
volatile u32 ebm_dac_trace_len;
volatile u32 ebm_dac_trace_cap;
static volatile u32 g_dac_last_underruns;

int ebm_dac_lx6_init(u32 channel_mask)
{
    if ((channel_mask & 3u) == 0u) return 0;
    /* Disable cosine wave generator so software DAC values drive the pads directly. */
    EBM_REG(SENS_DAC_CTRL1) &= ~EBM_BIT(16);
    if (channel_mask & 1u) {
        EBM_REG(SENS_DAC_CTRL2) &= ~EBM_BIT(24); /* SENS_DAC_CW_EN1 = 0 */
        /* MUX_SEL=1, XPD_DAC=1, DAC_XPD_FORCE=1, mid-scale 128, pulls/IE off. */
        EBM_REG(RTC_PAD_DAC1) = (128u << 19) | EBM_BIT(18) | EBM_BIT(17) | EBM_BIT(10);
    }
    if (channel_mask & 2u) {
        EBM_REG(SENS_DAC_CTRL2) &= ~EBM_BIT(25); /* SENS_DAC_CW_EN2 = 0 */
        EBM_REG(RTC_PAD_DAC2) = (128u << 19) | EBM_BIT(18) | EBM_BIT(17) | EBM_BIT(10);
    }
    ebm_memw();
    return 1;
}

void ebm_dac_lx6_write(u32 channel, u8 val)
{
    u32 reg = (channel == 1u) ? RTC_PAD_DAC2 : RTC_PAD_DAC1;
    EBM_REG(reg) = ((u32)val << 19) | EBM_BIT(18) | EBM_BIT(17) | EBM_BIT(10);
}

void ebm_dac_lx6_trace_arm(u8 *buf, u32 cap)
{
    ebm_dac_trace_buf = buf;
    ebm_dac_trace_cap = buf ? cap : 0u;
    ebm_dac_trace_len = 0u;
    ebm_memw();
}

u32 ebm_dac_lx6_trace_len(void)
{
    return ebm_dac_trace_len;
}

int ebm_dac_lx6_irq_start(u32 sample_rate_hz, ebm_spsc_u8_t *ring)
{
    if (!ring || sample_rate_hz < 1000u || sample_rate_hz > 40000u) return 0;
    /* Use APB / 5 = 16 MHz timer clock (8 MHz at 40 MHz XTAL) for exact 8/16 kHz periods. */
    u32 timer_clk = (CPU_MHZ == 40) ? 8000000u : 16000000u;
    u32 period_ticks = timer_clk / sample_rate_hz;
    if (period_ticks < 200u) period_ticks = 200u;

    u32 old;
    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(old) : "a"(0u) : "memory");

    ebm_dac_active_ring = ring;
    ebm_dac_isr_count = 0u;
    g_dac_last_underruns = 0u;
    ebm_memw();

    EBM_REG(LX6_MOD_CLK) |= EBM_BIT(13);
    EBM_REG(LX6_MOD_RST) &= ~EBM_BIT(13);

    u32 mode = EBM_BIT(30) | EBM_BIT(29) | (5u << 13) | EBM_BIT(11);
    EBM_REG(LX6_TG0) = mode;
    EBM_REG(LX6_TG0 + 0x98u) &= ~1u;
    EBM_REG(LX6_TG0 + 0x18u) = 0u;
    EBM_REG(LX6_TG0 + 0x1cu) = 0u;
    EBM_REG(LX6_TG0 + 0x20u) = 1u;
    /* With a divider of 5, this timer starts over one step late. From 7 on it is exact, so irq_start() needs no correction. */
    EBM_REG(LX6_TG0 + 0x10u) = period_ticks - 1u;
    EBM_REG(LX6_TG0 + 0x14u) = 0u;
    EBM_REG(LX6_TG0 + 0xa4u) = 1u;

    EBM_REG(LX6_T0_MAP) = 19u; /* level-2 interrupt */
    __asm__ volatile ("wsr %0, vecbase\n\twsr %1, intenable\n\trsync"
                      :: "a"(ebm_dac_vectors), "a"(EBM_BIT(19)) : "memory");
    EBM_REG(LX6_TG0 + 0x98u) |= 1u;
    __asm__ volatile ("memw\n\twsr %0, ps\n\trsync" :: "a"(0u) : "memory");
    EBM_REG(LX6_TG0) = mode | EBM_BIT(31) | EBM_BIT(10); /* RUN | ALARM */
    return 1;
}

void ebm_dac_lx6_irq_stop(void)
{
    u32 old;
    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(old) : "a"(0u) : "memory");
    EBM_REG(LX6_TG0) &= ~(EBM_BIT(31) | EBM_BIT(10));
    EBM_REG(LX6_TG0 + 0x98u) &= ~1u;
    EBM_REG(LX6_TG0 + 0xa4u) = 1u;
    g_dac_last_underruns = ebm_dac_active_ring ? ebm_dac_active_ring->underruns : 0u;
    ebm_dac_active_ring = NULL;
    __asm__ volatile ("wsr %0, vecbase\n\trsync" :: "a"(ebm_vectors) : "memory");
    ebm_memw();
}

u32 ebm_dac_lx6_isr_samples(void)
{
    return ebm_dac_isr_count;
}

u32 ebm_dac_lx6_isr_underruns(void)
{
    return ebm_dac_active_ring ? ebm_dac_active_ring->underruns : g_dac_last_underruns;
}

#else

int ebm_dac_lx6_init(u32 channel_mask) { (void)channel_mask; return 0; }
void ebm_dac_lx6_write(u32 channel, u8 val) { (void)channel; (void)val; }
void ebm_dac_lx6_trace_arm(u8 *buf, u32 cap) { (void)buf; (void)cap; }
u32 ebm_dac_lx6_trace_len(void) { return 0u; }
int ebm_dac_lx6_irq_start(u32 sample_rate_hz, ebm_spsc_u8_t *ring)
{ (void)sample_rate_hz; (void)ring; return 0; }
void ebm_dac_lx6_irq_stop(void) {}
u32 ebm_dac_lx6_isr_samples(void) { return 0u; }
u32 ebm_dac_lx6_isr_underruns(void) { return 0u; }

#endif

/* ==================== I2S RING, WITHOUT THE HARDWARE ==================== */
/* New code belongs down here: it moves what comes after it, and that can change the hash of a verified image. */

int ebm_i2s_ring_link(ebm_i2s_ring_t *r, i16 *stereo_frames, u32 block_bytes)
{
    if (!r || !stereo_frames || (block_bytes & 3u) != 0u) return 0;
    for (u32 i = 0u; i < EBM_I2S_BLOCKS; ++i) {
        if (!ebm_spi_build_tx_descs(&r->desc[i], 1u, 0u, (u32)(uptr)stereo_frames + i * block_bytes, block_bytes)) return 0;
        r->desc[i].next = (u32)(uptr)&r->desc[(i + 1u) % EBM_I2S_BLOCKS];
    }
    r->frames = stereo_frames;
    r->block_bytes = block_bytes;
    r->last = EBM_I2S_BLOCKS - 1u;
    return 1;
}

i16 *ebm_i2s_ring_take(ebm_i2s_ring_t *r, u32 played)
{
    if (played == (u32)(uptr)&r->desc[r->last]) return NULL;
    r->last = (r->last + 1u) % EBM_I2S_BLOCKS;
    return r->frames + r->last * (r->block_bytes / 2u);
}
