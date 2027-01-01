/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level GPSPI2 (0x60024000) + GDMA (0x6003F000) TX display driver for S3 and C3.
 * Pure register-level math compiles on host too for ASan+UBSan verification. */
#include "spi_display.h"
#include "gpio_hal.h"

__attribute__((optimize("Os")))
u32 ebm_spi_clock_reg_calc(u32 src_hz, u32 target_hz, u32 *actual_hz)
{
    if (src_hz == 0u || target_hz == 0u) {
        if (actual_hz) *actual_hz = 0u;
        return 0u;
    }
    if (target_hz >= src_hz) {
        if (actual_hz) *actual_hz = src_hz;
        return EBM_BIT(31); /* SPI_CLK_EQU_SYSCLK */
    }
    u32 div = (src_hz + target_hz - 1u) / target_hz;
    if (div < 2u) div = 2u;

    /* Split div into (pre + 1) * (cnt_n + 1), pre in [0..15], cnt_n in [1..63]. */
    u32 pre = 0u;
    u32 cnt = div;
    while (cnt > 64u && pre < 15u) {
        pre++;
        cnt = (div + pre) / (pre + 1u);
    }
    if (cnt < 2u) cnt = 2u;
    if (cnt > 64u) cnt = 64u;

    u32 cnt_n = cnt - 1u;
    u32 cnt_h = (cnt / 2u) - 1u;
    u32 cnt_l = cnt_n;
    if (actual_hz) *actual_hz = src_hz / ((pre + 1u) * cnt);
    return ((pre & 0xfu) << 18) | ((cnt_n & 0x3fu) << 12) |
           ((cnt_h & 0x3fu) << 6) | (cnt_l & 0x3fu);
}

__attribute__((optimize("Os")))
u32 ebm_spi_build_tx_descs(ebm_gdma_tx_desc_t *descs, u32 max_descs,
                           u32 desc_bus_base, u32 data_bus_addr, u32 byte_len)
{
    if (!descs || max_descs == 0u || byte_len == 0u) return 0u;
    u32 count = 0u;
    u32 rem = byte_len;
    u32 addr = data_bus_addr;

    while (rem > 0u) {
        if (count >= max_descs) return 0u;
        u32 chunk = (rem > EBM_SPI_DESC_MAX_BYTES) ? EBM_SPI_DESC_MAX_BYTES : rem;
        int last = (chunk == rem);
        /* GDMA descriptor word 0: bit31=OWN, bit30=SUC_EOF, [23:12]=length, [11:0]=size */
        u32 ctrl = EBM_BIT(31) | (chunk << 12) | chunk;
        if (last) ctrl |= EBM_BIT(30);
        descs[count].ctrl = ctrl;
        descs[count].buf = addr;
        descs[count].next = last ? 0u : (desc_bus_base + (count + 1u) * 12u);
        addr += chunk;
        rem -= chunk;
        count++;
    }
    return count;
}

#if (defined(S3) || defined(C3)) && !defined(EBM_HOST)

#define SPI2_BASE 0x60024000u
#define SPI2(off) EBM_REG(SPI2_BASE + (off))
#define GDMA_BASE 0x6003f000u
#define GDMA(off) EBM_REG(GDMA_BASE + (off))

#if defined(S3)
#define SYS_CLK0      0x600c0018u
#define SYS_CLK1      0x600c001cu
#define SYS_RST0      0x600c0020u
#define SYS_RST1      0x600c0024u
#define GDMA_MISC_OFF 0x3c8u
#define GDMA_CLK_BIT  EBM_BIT(4)
#define GDMA_OC0_OFF  0x060u
#define GDMA_OC1_OFF  0x064u
#define GDMA_OIR_OFF  0x068u
#define GDMA_OIC_OFF  0x074u
#define GDMA_OLK_OFF  0x080u
#define GDMA_OPS_OFF  0x0a8u
#define GDMA_EOF_BIT  EBM_BIT(3)
#define GDMA_ERR_BITS (EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(2))
#define SIG_FSPICLK   101u
#define SIG_FSPIQ     102u
#define SIG_FSPID     103u
#define SIG_FSPIHD    104u
#define SIG_FSPIWP    105u
#define SIG_FSPICS0   110u
#else /* C3 */
#define SYS_CLK0      0x600c0010u
#define SYS_CLK1      0x600c0014u
#define SYS_RST0      0x600c0018u
#define SYS_RST1      0x600c001cu
#define GDMA_MISC_OFF 0x044u
#define GDMA_CLK_BIT  EBM_BIT(3)
#define GDMA_OC0_OFF  0x0d0u
#define GDMA_OC1_OFF  0x0d4u
#define GDMA_OIR_OFF  0x000u
#define GDMA_OIC_OFF  0x00cu
#define GDMA_OLK_OFF  0x0e0u
#define GDMA_OPS_OFF  0x100u
#define GDMA_EOF_BIT  EBM_BIT(8)
#define GDMA_ERR_BITS (EBM_BIT(12) | EBM_BIT(11) | EBM_BIT(9))
#define SIG_FSPICLK   63u
#define SIG_FSPIQ     64u
#define SIG_FSPID     65u
#define SIG_FSPIHD    66u
#define SIG_FSPIWP    67u
#define SIG_FSPICS0   68u
#endif

static volatile u32 g_spi_dma_last_raw;
static volatile u32 g_spi_dma_err_cnt;

__attribute__((optimize("Os")))
static int spi2_wait_idle(u32 timeout_us)
{
    u32 t0 = cycles();
    u32 limit = timeout_us * (u32)CPU_MHZ;
    while (SPI2(0x00u) & EBM_BIT(24)) {
        if ((u32)(cycles() - t0) >= limit) return 0;
    }
    return 1;
}

__attribute__((optimize("Os")))
static void spi2_update_and_start(void)
{
    SPI2(0x00u) = EBM_BIT(23); /* SPI_UPDATE */
    u32 t0 = cycles();
    while ((SPI2(0x00u) & EBM_BIT(23)) && (u32)(cycles() - t0) < 1000u * (u32)CPU_MHZ) {}
    SPI2(0x00u) = EBM_BIT(24); /* SPI_USR */
}

__attribute__((optimize("Os")))
int ebm_spi_disp_set_clock(u32 target_hz, u32 *actual_hz)
{
    if (!spi2_wait_idle(20000u)) return 0;
    /* PLL clock fix: SPI_MST_CLK_SEL=BIT(2) selects PLL_CLK_80M (80 MHz); 0 selects XTAL (40 MHz)! */
    SPI2(0xe8u) = ((CPU_MHZ == 40) ? 0u : EBM_BIT(2)) | EBM_BIT(1) | EBM_BIT(0);
    u32 apb_hz = (CPU_MHZ == 40) ? 40000000u : 80000000u;
    SPI2(0x0cu) = ebm_spi_clock_reg_calc(apb_hz, target_hz, actual_hz);
    SPI2(0x00u) = EBM_BIT(23); /* SPI_UPDATE */
    u32 t0 = cycles();
    while ((SPI2(0x00u) & EBM_BIT(23)) && (u32)(cycles() - t0) < 1000u * (u32)CPU_MHZ) {}
    ebm_memw();
    return 1;
}

__attribute__((optimize("Os")))
int ebm_spi_disp_init(const ebm_spi_disp_cfg_t *cfg)
{
    if (!cfg) return 0;

    g_spi_dma_last_raw = 0u;
    g_spi_dma_err_cnt = 0u;

    /* Enable SPI2 (bit 6) + SPI2_DMA (bit 22) in PERIP_CLK_EN0 and GDMA (bit 6) in PERIP_CLK_EN1. */
    EBM_REG(SYS_CLK0) |= EBM_BIT(6) | EBM_BIT(22);
    EBM_REG(SYS_CLK1) |= EBM_BIT(6);
    /* GDMA is only taken out of reset: a reset would stop every channel, the audio's included. Channel 0 is
     * reset by itself below. */
    EBM_REG(SYS_RST0) |= EBM_BIT(6) | EBM_BIT(22);
    ebm_memw();
    EBM_REG(SYS_RST0) &= ~(EBM_BIT(6) | EBM_BIT(22));
    EBM_REG(SYS_RST1) &= ~EBM_BIT(6);
    ebm_memw();

    /* Configure GPIO matrix pins (drive strength 3 for fast QSPI edges). */
    ebm_gpio_pad_cfg(cfg->pin_sck, 0, 0, 3u);
    ebm_gpio_route_out(cfg->pin_sck, SIG_FSPICLK, 1);
    ebm_gpio_out_enable(cfg->pin_sck, 1);

    ebm_gpio_pad_cfg(cfg->pin_cs, 0, 1, 3u);
    ebm_gpio_route_out(cfg->pin_cs, SIG_FSPICS0, 1);
    ebm_gpio_out_enable(cfg->pin_cs, 1);

    ebm_gpio_pad_cfg(cfg->pin_d0, 1, 0, 3u);
    ebm_gpio_route_out(cfg->pin_d0, SIG_FSPID, 1);
    ebm_gpio_route_in(SIG_FSPID, cfg->pin_d0);
    ebm_gpio_out_enable(cfg->pin_d0, 1);

    if (cfg->bus == EBM_DISP_BUS_QSPI) {
        ebm_gpio_pad_cfg(cfg->pin_d1, 1, 0, 3u);
        ebm_gpio_route_out(cfg->pin_d1, SIG_FSPIQ, 1);
        ebm_gpio_route_in(SIG_FSPIQ, cfg->pin_d1);
        ebm_gpio_out_enable(cfg->pin_d1, 1);

        ebm_gpio_pad_cfg(cfg->pin_d2, 1, 0, 3u);
        ebm_gpio_route_out(cfg->pin_d2, SIG_FSPIWP, 1);
        ebm_gpio_route_in(SIG_FSPIWP, cfg->pin_d2);
        ebm_gpio_out_enable(cfg->pin_d2, 1);

        ebm_gpio_pad_cfg(cfg->pin_d3, 1, 0, 3u);
        ebm_gpio_route_out(cfg->pin_d3, SIG_FSPIHD, 1);
        ebm_gpio_route_in(SIG_FSPIHD, cfg->pin_d3);
        ebm_gpio_out_enable(cfg->pin_d3, 1);
    }

    if (cfg->pin_dc >= 0) {
        ebm_gpio_simple_out((u32)cfg->pin_dc, 1);
    }
    if (cfg->pin_rst >= 0) {
        ebm_gpio_simple_out((u32)cfg->pin_rst, 1);
        ebm_gpio_write((u32)cfg->pin_rst, 0);
        delay_us(15000);
        ebm_gpio_write((u32)cfg->pin_rst, 1);
        delay_us(120000);
    }

    SPI2(0x08u) = 0x003c0000u; /* MSB first (WR/RD_BIT_ORDER=0), WP/HOLD/D/Q idle high */
    SPI2(0x20u) = 0x3eu;       /* CS0 active only (disable CS1..5), CPOL=0 */
    (void)ebm_spi_disp_set_clock(cfg->clock_hz, NULL);
    SPI2(0x30u) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(29); /* reset DMA/TX/RX AFIFOs */
    SPI2(0x38u) = 0xffffffffu;

    /* Initialize GDMA TX channel 0 for SPI2 (PERI_SEL = 0 on both S3 and C3). */
    GDMA(GDMA_MISC_OFF) |= GDMA_CLK_BIT;
    GDMA(GDMA_OC0_OFF) = EBM_BIT(0);   /* OUT_RST */
    ebm_memw();
    GDMA(GDMA_OC0_OFF) = EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(3); /* burst + EOF_MODE */
    GDMA(GDMA_OC1_OFF) = 0u;
    GDMA(GDMA_OPS_OFF) = 0u;           /* 0 = SPI2 */
    GDMA(GDMA_OIC_OFF) = 0xffffffffu;
    ebm_memw();
    return 1;
}

__attribute__((optimize("Os")))
static int spi2_write_fifo_chunk(const u8 *data, u32 len)
{
    if (len == 0u || len > 64u) return 0;
    u32 words = (len + 3u) >> 2;
    for (u32 w = 0u; w < words; ++w) {
        u32 v = 0u;
        for (u32 b = 0u; b < 4u; ++b) {
            u32 idx = (w << 2) + b;
            if (idx < len) v |= ((u32)data[idx]) << (8u * b);
        }
        SPI2(0x98u + 4u * w) = v;
    }
    return 1;
}

__attribute__((optimize("Os")))
int ebm_spi_disp_cmd1(const ebm_spi_disp_cfg_t *cfg, u8 cmd, const u8 *params, u32 len)
{
    if (!cfg) return 0;
    SPI2(0x30u) = EBM_BIT(30); /* BUF_AFIFO_RST, DMA_TX_ENA=0 */
    SPI2(0x08u) = 0x003c0000u;
    SPI2(0x10u) = EBM_BIT(27); /* USR_MOSI only */
    SPI2(0x14u) = 0u;
    SPI2(0x18u) = 0u;

    if (cfg->pin_dc >= 0) ebm_gpio_write((u32)cfg->pin_dc, 0);
    SPI2(0x1cu) = 7u;
    SPI2(0x98u) = (u32)cmd;
    spi2_update_and_start();
    if (!spi2_wait_idle(20000u)) return 0;

    if (params && len > 0u) {
        if (cfg->pin_dc >= 0) ebm_gpio_write((u32)cfg->pin_dc, 1);
        u32 off = 0u;
        while (off < len) {
            u32 chunk = (len - off > 64u) ? 64u : (len - off);
            spi2_write_fifo_chunk(params + off, chunk);
            SPI2(0x1cu) = (chunk * 8u) - 1u;
            spi2_update_and_start();
            if (!spi2_wait_idle(20000u)) return 0;
            off += chunk;
        }
    }
    return 1;
}

__attribute__((optimize("Os")))
int ebm_spi_disp_cmd_qspi(const ebm_spi_disp_cfg_t *cfg, u8 cmd, const u8 *params, u32 len)
{
    if (!cfg || len > 64u) return 0;
    SPI2(0x30u) = EBM_BIT(30); /* BUF_AFIFO_RST, DMA_TX_ENA=0 */
    SPI2(0x08u) = 0x003c0000u; /* 1-wire command/address/params, WP/HOLD/D/Q idle high */
    u32 user = EBM_BIT(31) | EBM_BIT(30); /* USR_COMMAND | USR_ADDR */
    if (params && len > 0u) {
        user |= EBM_BIT(27); /* USR_MOSI */
        spi2_write_fifo_chunk(params, len);
        SPI2(0x1cu) = (len * 8u) - 1u;
    } else {
        SPI2(0x1cu) = 0u;
    }
    SPI2(0x10u) = user;
    SPI2(0x14u) = (23u << 27);               /* 24-bit address phase */
    SPI2(0x18u) = (7u << 28) | 0x02u;        /* 8-bit QSPI write-cmd opcode 0x02 */
    SPI2(0x04u) = ebm_qspi_cmd_addr(cmd);    /* (cmd << 8) */
    spi2_update_and_start();
    return spi2_wait_idle(20000u);
}

__attribute__((optimize("Os")))
int ebm_spi_disp_start_dma(const ebm_spi_disp_cfg_t *cfg, const u8 *bytes, u32 byte_len,
                           u8 qspi_ramwr_cmd, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{
    if (!cfg || !bytes || byte_len == 0u || !descs || max_descs == 0u) return 0;
    u32 n_desc = ebm_spi_build_tx_descs(descs, max_descs,
                                        (u32)(uptr)descs, (u32)(uptr)bytes, byte_len);
    if (n_desc == 0u) return 0;
    ebm_memw();

    GDMA(GDMA_OLK_OFF) = EBM_BIT(20); /* STOP */
    GDMA(GDMA_OC0_OFF) = EBM_BIT(0);  /* RST */
    ebm_memw();
    GDMA(GDMA_OC0_OFF) = EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(3);
    GDMA(GDMA_OC1_OFF) = 0u;
    GDMA(GDMA_OPS_OFF) = 0u;          /* SPI2 */
    GDMA(GDMA_OIC_OFF) = 0xffffffffu;

    SPI2(0x30u) = EBM_BIT(31) | EBM_BIT(30); /* DMA_AFIFO_RST | BUF_AFIFO_RST */
    ebm_memw();
    SPI2(0x30u) = EBM_BIT(28);               /* SPI_DMA_TX_ENA */
    SPI2(0x38u) = 0xffffffffu;
    ebm_memw();
    GDMA(GDMA_OLK_OFF) = (((u32)(uptr)descs) & 0xfffffu) | EBM_BIT(21); /* OUTLINK_START */
    ebm_memw();

    SPI2(0x08u) = 0x003c0000u;
    SPI2(0x1cu) = (byte_len * 8u) - 1u;

    if (cfg->bus == EBM_DISP_BUS_QSPI) {
        SPI2(0x10u) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(27) | EBM_BIT(13); /* FWRITE_QUAD */
        SPI2(0x14u) = (23u << 27);
        SPI2(0x18u) = (7u << 28) | 0x32u;
        SPI2(0x04u) = ebm_qspi_cmd_addr(qspi_ramwr_cmd);
    } else {
        if (cfg->pin_dc >= 0) ebm_gpio_write((u32)cfg->pin_dc, 1);
        SPI2(0x10u) = EBM_BIT(27);
        SPI2(0x14u) = 0u;
        SPI2(0x18u) = 0u;
    }

    spi2_update_and_start();
    return 1;
}

__attribute__((optimize("Os")))
int ebm_spi_disp_wait_dma(void)
{
    if (!spi2_wait_idle(100000u)) {
        g_spi_dma_last_raw = GDMA(GDMA_OIR_OFF);
        g_spi_dma_err_cnt++;
        GDMA(GDMA_OLK_OFF) = EBM_BIT(20);
        return 0;
    }
    u32 t0 = cycles();
    u32 raw = 0u;
    int eof_ok = 0;
    for (;;) {
        raw = GDMA(GDMA_OIR_OFF);
        if (raw & GDMA_ERR_BITS) {
            g_spi_dma_last_raw = raw;
            g_spi_dma_err_cnt++;
            GDMA(GDMA_OIC_OFF) = 0xffffffffu;
            return 0;
        }
        if (raw & GDMA_EOF_BIT) {
            eof_ok = 1;
            break;
        }
        if ((u32)(cycles() - t0) >= 20000u * (u32)CPU_MHZ) {
            break;
        }
    }
    g_spi_dma_last_raw = raw;
    GDMA(GDMA_OIC_OFF) = 0xffffffffu;
    if (!eof_ok) {
        g_spi_dma_err_cnt++;
        return 0;
    }
    return 1;
}

__attribute__((optimize("Os")))
int ebm_spi_disp_push_dma(const ebm_spi_disp_cfg_t *cfg, const u8 *bytes, u32 byte_len,
                          u8 qspi_ramwr_cmd, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{
    if (!ebm_spi_disp_start_dma(cfg, bytes, byte_len, qspi_ramwr_cmd, descs, max_descs)) return 0;
    return ebm_spi_disp_wait_dma();
}

u32 ebm_spi_disp_last_dma_raw(void) { return g_spi_dma_last_raw; }
u32 ebm_spi_disp_dma_errors(void)   { return g_spi_dma_err_cnt; }
u32 ebm_spi_disp_clk_gate_reg(void) { return SPI2(0xe8u); }
u32 ebm_spi_disp_clock_reg(void)    { return SPI2(0x0cu); }

#else

int ebm_spi_disp_init(const ebm_spi_disp_cfg_t *cfg) { (void)cfg; return 0; }
int ebm_spi_disp_set_clock(u32 target_hz, u32 *actual_hz) { (void)target_hz; if (actual_hz) *actual_hz = 0u; return 0; }
int ebm_spi_disp_cmd1(const ebm_spi_disp_cfg_t *cfg, u8 cmd, const u8 *params, u32 len)
{ (void)cfg; (void)cmd; (void)params; (void)len; return 0; }
int ebm_spi_disp_cmd_qspi(const ebm_spi_disp_cfg_t *cfg, u8 cmd, const u8 *params, u32 len)
{ (void)cfg; (void)cmd; (void)params; (void)len; return 0; }
int ebm_spi_disp_start_dma(const ebm_spi_disp_cfg_t *cfg, const u8 *bytes, u32 byte_len,
                           u8 qspi_ramwr_cmd, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{ (void)cfg; (void)bytes; (void)byte_len; (void)qspi_ramwr_cmd; (void)descs; (void)max_descs; return 0; }
int ebm_spi_disp_wait_dma(void) { return 0; }
int ebm_spi_disp_push_dma(const ebm_spi_disp_cfg_t *cfg, const u8 *bytes, u32 byte_len,
                          u8 qspi_ramwr_cmd, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{ (void)cfg; (void)bytes; (void)byte_len; (void)qspi_ramwr_cmd; (void)descs; (void)max_descs; return 0; }
u32 ebm_spi_disp_last_dma_raw(void) { return 0u; }
u32 ebm_spi_disp_dma_errors(void)   { return 0u; }
u32 ebm_spi_disp_clk_gate_reg(void) { return 0u; }
u32 ebm_spi_disp_clock_reg(void)    { return 0u; }

#endif
