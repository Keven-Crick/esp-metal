/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level full-duplex GPSPI2+GDMA (10/20/40 MHz) and UART1 (115200/921600/2000000 baud)
 * internal GPIO-matrix loopback drivers for ESP32-S3 and ESP32-C3 (0 external wires). */
#include "spi_uart_loop.h"
#include "crypto_hw.h"
#include "ebm_telemetry.h"
#include "gpio_hal.h"

u32 ebm_loop_spi_clk_reg(u32 apb_hz, u32 target_hz, u32 *actual_hz)
{
    if (apb_hz == 0u || target_hz == 0u) {
        if (actual_hz) *actual_hz = 0u;
        return 0u;
    }
    if (target_hz >= apb_hz) {
        if (actual_hz) *actual_hz = apb_hz;
        return EBM_BIT(31);
    }
    u32 div = (apb_hz + target_hz - 1u) / target_hz;
    if (div < 2u) div = 2u;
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
    if (actual_hz) *actual_hz = apb_hz / ((pre + 1u) * cnt);
    return ((pre & 0xfu) << 18) | ((cnt_n & 0x3fu) << 12) |
           ((cnt_h & 0x3fu) << 6) | (cnt_l & 0x3fu);
}

void ebm_loop_uart_baud_div(u32 sclk_hz, u32 baud, u32 *div_int, u32 *div_frag)
{
    if (baud == 0u) {
        if (div_int) *div_int = 0u;
        if (div_frag) *div_frag = 0u;
        return;
    }
    /* sclk_hz <= 80 MHz -> (sclk_hz << 4) <= 1.28e9 < 2^31 (fits in u32, zero 64-bit div). */
    u32 div16 = ((sclk_hz << 4) + (baud >> 1)) / baud;
    if (div_int) *div_int = (div16 >> 4) & 0xfffu;
    if (div_frag) *div_frag = div16 & 0xfu;
}

u32 ebm_loop_build_tx_descs(ebm_loop_gdma_desc_t *descs, u32 max_descs,
                            u32 desc_bus_base, u32 data_bus_addr, u32 byte_len)
{
    if (!descs || max_descs == 0u || byte_len == 0u) return 0u;
    u32 count = 0u, rem = byte_len, addr = data_bus_addr;
    while (rem > 0u) {
        if (count >= max_descs) return 0u;
        u32 chunk = (rem > 2048u) ? 2048u : rem;
        int last = (chunk == rem);
        descs[count].ctrl = EBM_BIT(31) | (last ? EBM_BIT(30) : 0u) | (chunk << 12) | chunk;
        descs[count].buf  = addr;
        descs[count].next = last ? 0u : (desc_bus_base + (count + 1u) * 12u);
        addr += chunk;
        rem  -= chunk;
        count++;
    }
    return count;
}

u32 ebm_loop_build_rx_descs(ebm_loop_gdma_desc_t *descs, u32 max_descs,
                            u32 desc_bus_base, u32 data_bus_addr, u32 byte_len)
{
    if (!descs || max_descs == 0u || byte_len == 0u) return 0u;
    u32 count = 0u, rem = byte_len, addr = data_bus_addr;
    while (rem > 0u) {
        if (count >= max_descs) return 0u;
        u32 chunk = (rem > 2048u) ? 2048u : rem;
        int last = (chunk == rem);
        /* RX descriptor: OWN=1, SUC_EOF=0, length=0 (written by HW), size=chunk */
        descs[count].ctrl = EBM_BIT(31) | chunk;
        descs[count].buf  = addr;
        descs[count].next = last ? 0u : (desc_bus_base + (count + 1u) * 12u);
        addr += chunk;
        rem  -= chunk;
        count++;
    }
    return count;
}

#if !defined(EBM_HOST) && (defined(S3) || defined(C3))

#define SPI2_BASE 0x60024000u
#define SPI2(off) EBM_REG(SPI2_BASE + (off))
#define GDMA_BASE 0x6003f000u
#define GDMA(off) EBM_REG(GDMA_BASE + (off))
#define UART1_BASE 0x60010000u
#define UART1(off) EBM_REG(UART1_BASE + (off))

#if defined(S3)
#define LP_SYS_CLK0    0x600c0018u
#define LP_SYS_CLK1    0x600c001cu
#define LP_SYS_RST0    0x600c0020u
#define LP_SYS_RST1    0x600c0024u
#define LP_GDMA_MISC   0x3c8u
#define LP_GDMA_CLKEN  EBM_BIT(4)
#define LP_IN_CONF0    0x000u
#define LP_IN_CONF1    0x004u
#define LP_IN_RAW      0x008u
#define LP_IN_CLR      0x014u
#define LP_IN_LINK     0x020u
#define LP_IN_PERI     0x048u
#define LP_OUT_CONF0   0x060u
#define LP_OUT_CONF1   0x064u
#define LP_OUT_RAW     0x068u
#define LP_OUT_CLR     0x074u
#define LP_OUT_LINK    0x080u
#define LP_OUT_PERI    0x0a8u
#define LP_OUT_EOF     EBM_BIT(3)
#define LP_IN_EOF      EBM_BIT(1)
#define LP_SIG_FCLK    101u
#define LP_SIG_FQ      102u
#define LP_SIG_FD      103u
#define LP_SIG_FCS0    110u
#define LP_SIG_U1TX    15u
#define LP_SIG_U1RX    15u
#else /* C3 */
#define LP_SYS_CLK0    0x600c0010u
#define LP_SYS_CLK1    0x600c0014u
#define LP_SYS_RST0    0x600c0018u
#define LP_SYS_RST1    0x600c001cu
#define LP_GDMA_MISC   0x044u
#define LP_GDMA_CLKEN  EBM_BIT(3)
#define LP_IN_CONF0    0x070u
#define LP_IN_CONF1    0x074u
#define LP_IN_RAW      0x000u
#define LP_IN_CLR      0x00cu
#define LP_IN_LINK     0x080u
#define LP_IN_PERI     0x0a0u
#define LP_OUT_CONF0   0x0d0u
#define LP_OUT_CONF1   0x0d4u
#define LP_OUT_RAW     0x000u
#define LP_OUT_CLR     0x00cu
#define LP_OUT_LINK    0x0e0u
#define LP_OUT_PERI    0x100u
#define LP_OUT_EOF     EBM_BIT(8)
#define LP_IN_EOF      EBM_BIT(1)
#define LP_SIG_FCLK    63u
#define LP_SIG_FQ      64u
#define LP_SIG_FD      65u
#define LP_SIG_FCS0    68u
#define LP_SIG_U1TX    9u
#define LP_SIG_U1RX    9u
#endif

static ebm_loop_gdma_desc_t g_tx_descs[4] __attribute__((aligned(16)));
static ebm_loop_gdma_desc_t g_rx_descs[4] __attribute__((aligned(16)));

static inline u32 rd_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

__attribute__((noinline))
static int spi2_fd_chunk(const u8 *tx_buf, u8 *rx_buf, u32 len,
                         u32 *cyc_out, u32 *bad_descs, u32 *diag_out)
{
    u32 n_tx = ebm_loop_build_tx_descs(g_tx_descs, 4u, (u32)(uptr)g_tx_descs, (u32)(uptr)tx_buf, len);
    u32 n_rx = ebm_loop_build_rx_descs(g_rx_descs, 4u, (u32)(uptr)g_rx_descs, (u32)(uptr)rx_buf, len);
    if (n_tx == 0u || n_rx == 0u) return 0;

    for (u32 i = 0u; i < len; ++i) rx_buf[i] = 0xa5u;
    ebm_memw();

    /* Exact TRM / full-duplex GDMA+SPI2 sequence:
     * 1) Stop & reset GDMA RX CH0, reset SPI2 RX AFIFO, enable DMA_RX_ENA, start INLINK. */
    GDMA(LP_IN_LINK)  = EBM_BIT(21); /* INLINK_STOP */
    GDMA(LP_OUT_LINK) = EBM_BIT(20); /* OUTLINK_STOP */
    GDMA(LP_IN_CONF0) = EBM_BIT(0);
    ebm_memw();
    GDMA(LP_IN_CONF0) = EBM_BIT(3) | EBM_BIT(2); /* IN_DATA_BURST | INDSCR_BURST */
    GDMA(LP_IN_CONF1) = 0u;
    GDMA(LP_IN_PERI)  = 0u; /* SPI2 */
    GDMA(LP_IN_CLR)   = 0xffffffffu;

    SPI2(0x30u) = EBM_BIT(29); /* SPI_RX_AFIFO_RST */
    ebm_memw();
    SPI2(0x30u) = EBM_BIT(27); /* SPI_DMA_RX_ENA */
    SPI2(0x38u) = 0xffffffffu;
    ebm_memw();
    GDMA(LP_IN_LINK) = (((u32)(uptr)g_rx_descs) & 0xfffffu) | EBM_BIT(22); /* INLINK_START */
    ebm_memw();

    /* 2) Reset GDMA TX CH0, reset SPI2 TX/DMA AFIFOs, enable DMA_TX_ENA, start OUTLINK. */
    GDMA(LP_OUT_CONF0) = EBM_BIT(0);
    ebm_memw();
    GDMA(LP_OUT_CONF0) = EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(3); /* OUT burst + EOF_MODE */
    GDMA(LP_OUT_CONF1) = 0u;
    GDMA(LP_OUT_PERI)  = 0u; /* SPI2 */
    GDMA(LP_OUT_CLR)   = 0xffffffffu;

    SPI2(0x30u) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(27); /* DMA_AFIFO_RST | BUF_AFIFO_RST */
    ebm_memw();
    SPI2(0x30u) = EBM_BIT(28) | EBM_BIT(27); /* SPI_DMA_TX_ENA | SPI_DMA_RX_ENA */
    SPI2(0x38u) = 0xffffffffu;
    ebm_memw();
    GDMA(LP_OUT_LINK) = (((u32)(uptr)g_tx_descs) & 0xfffffu) | EBM_BIT(21); /* OUTLINK_START */
    ebm_memw();

    /* 3) Enable full-duplex MOSI+MISO, set MS_DLEN, apply SPI_UPDATE, then launch SPI_USR! */
    SPI2(0x10u) = EBM_BIT(28) | EBM_BIT(27) | EBM_BIT(0); /* USR_MISO | USR_MOSI | DOUTDIN */
    SPI2(0x1cu) = (len * 8u) - 1u; /* SPI_MS_DLEN */
    SPI2(0x00u) = EBM_BIT(23);     /* SPI_UPDATE */
    u32 t0 = cycles();
    while ((SPI2(0x00u) & EBM_BIT(23)) && (u32)(cycles() - t0) < 1000u * (u32)CPU_MHZ) {}

    u32 ts = cycles();
    SPI2(0x00u) = EBM_BIT(24); /* SPI_USR */
    u32 to_cyc = 50000u * (u32)CPU_MHZ;
    while (SPI2(0x00u) & EBM_BIT(24)) {
        if ((u32)(cycles() - ts) >= to_cyc) {
            if (diag_out) *diag_out = 0x10000000u | (GDMA(LP_IN_RAW) & 0xfffu) | ((GDMA(LP_OUT_RAW) & 0xfffu) << 12);
            return 0;
        }
    }
    while (!(GDMA(LP_IN_RAW) & LP_IN_EOF)) {
        if ((u32)(cycles() - ts) >= to_cyc) {
            if (diag_out) *diag_out = 0x20000000u | (GDMA(LP_IN_RAW) & 0xfffu) | ((GDMA(LP_OUT_RAW) & 0xfffu) << 12);
            return 0;
        }
    }
    while (!(GDMA(LP_OUT_RAW) & LP_OUT_EOF)) {
        if ((u32)(cycles() - ts) >= to_cyc) {
            if (diag_out) *diag_out = 0x30000000u | (GDMA(LP_IN_RAW) & 0xfffu) | ((GDMA(LP_OUT_RAW) & 0xfffu) << 12);
            return 0;
        }
    }
    u32 dt = cycles() - ts;
    ebm_memw();

    if (cyc_out) *cyc_out += dt;
    for (u32 i = 0u; i < n_rx; ++i) {
        u32 st = g_rx_descs[i].ctrl;
        u32 exp_sz = st & 0xfffu;
        u32 got_ln = (st >> 12) & 0xfffu;
        if ((st & EBM_BIT(31)) || got_ln != exp_sz) {
            if (bad_descs) (*bad_descs)++;
        }
    }
    return 1;
}

__attribute__((noinline))
static int spi2_run_rate(u32 target_hz, u32 din1_mode, u32 din1_num,
                         u32 n_chunks, u8 *tx_4k, u8 *rx_4k, ebm_spi_loop_res_t *r)
{
    u32 apb_hz = (CPU_MHZ == 40) ? 40000000u : 80000000u;
    u32 actual = 0u;
    SPI2(0x0cu) = ebm_loop_spi_clk_reg(apb_hz, target_hz, &actual);
    /* Configure MISO (DIN1 = FSPIQ) timing delay mode/num */
    SPI2(0x24u) = (din1_mode & 3u) << 2;
    SPI2(0x28u) = (din1_num  & 3u) << 2;
    SPI2(0x2cu) = 0u;
    ebm_memw();

    r->target_hz = target_hz;
    r->actual_hz = actual;
    r->din1_mode = din1_mode;
    r->din1_num  = din1_num;
    r->total_bytes = n_chunks * 4096u;
    r->mism_bytes = 0u;
    r->bad_descs = 0u;
    r->xfer_cyc = 0u;
    r->first_tx_w = 0u;
    r->first_rx_w = 0u;
    r->ok = 0;

    u32 tx_crc = 0xffffffffu, rx_crc = 0xffffffffu;
    u32 state = 0x11b05912u ^ target_hz;
    int xfer_ok = 1;

    for (u32 c = 0u; c < n_chunks; ++c) {
        u32 diag = 0u;
        state = ebm_crypto_fill_prbs(tx_4k, 4096u, state);
        if (!spi2_fd_chunk(tx_4k, rx_4k, 4096u, &r->xfer_cyc, &r->bad_descs, &diag)) {
            r->first_tx_w = rd_le32(tx_4k);
            r->first_rx_w = diag;
            xfer_ok = 0;
            break;
        }
        if (c == 0u) {
            r->first_tx_w = rd_le32(tx_4k);
            r->first_rx_w = rd_le32(rx_4k);
        }
        tx_crc = ebm_crc32c_update(tx_crc, tx_4k, 4096u);
        rx_crc = ebm_crc32c_update(rx_crc, rx_4k, 4096u);
        for (u32 i = 0u; i < 4096u; ++i) {
            if (tx_4k[i] != rx_4k[i]) r->mism_bytes++;
        }
    }
    r->tx_crc = ~tx_crc;
    r->rx_crc = ~rx_crc;
    r->ok = (xfer_ok && r->bad_descs == 0u && r->mism_bytes == 0u && r->rx_crc == r->tx_crc) ? 1 : 0;
    return r->ok;
}

int ebm_spi_loop_run_suite(u32 pin_sck, u32 pin_cs, u32 pin_loop,
                           u8 *tx_4k, u8 *rx_4k, ebm_spi_loop_suite_t *res)
{
    if (!tx_4k || !rx_4k || !res) return 0;

    /* Save pad & GPIO matrix state cleanly */
    u32 pa_sck  = ebm_iomux_reg_addr(pin_sck);
    u32 pa_cs   = ebm_iomux_reg_addr(pin_cs);
    u32 pa_loop = ebm_iomux_reg_addr(pin_loop);
    u32 sv_p_sck = EBM_REG(pa_sck), sv_p_cs = EBM_REG(pa_cs), sv_p_lp = EBM_REG(pa_loop);
    u32 sv_o_sck = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_sck);
    u32 sv_o_cs  = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_cs);
    u32 sv_o_lp  = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_loop);
    u32 sv_i_q   = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * LP_SIG_FQ);

    /* Enable & reset GPSPI2 + GDMA */
    EBM_REG(LP_SYS_CLK0) |= EBM_BIT(6) | EBM_BIT(22); /* SPI2 + SPI2_DMA */
    EBM_REG(LP_SYS_CLK1) |= EBM_BIT(6);               /* GDMA */
    EBM_REG(LP_SYS_RST0) |= EBM_BIT(6) | EBM_BIT(22);
    EBM_REG(LP_SYS_RST1) |= EBM_BIT(6);
    ebm_memw();
    EBM_REG(LP_SYS_RST0) &= ~(EBM_BIT(6) | EBM_BIT(22));
    EBM_REG(LP_SYS_RST1) &= ~EBM_BIT(6);
    ebm_memw();

    GDMA(LP_GDMA_MISC) |= LP_GDMA_CLKEN;
    /* SPI_MST_CLK_SEL=1 (BIT 2) selects PLL_CLK_80M (80 MHz); 0 selects XTAL (40 MHz)! */
    SPI2(0xe8u) = ((CPU_MHZ == 40) ? 0u : EBM_BIT(2)) | EBM_BIT(1) | EBM_BIT(0);
    SPI2(0x08u) = 0x003c0000u;                      /* MSB first, 1-wire */
    SPI2(0x10u) = EBM_BIT(28) | EBM_BIT(27) | EBM_BIT(0); /* USR_MISO | USR_MOSI | DOUTDIN */
    SPI2(0x14u) = 0u;
    SPI2(0x18u) = 0u;
    SPI2(0x20u) = 0x3eu;                            /* CS0 active, CPOL=0 */
    SPI2(0x38u) = 0xffffffffu;

    /* Route SCK, CS0, and MOSI->GPIO->MISO loopback (0 external wires, max drive=3) */
    ebm_gpio_pad_cfg(pin_sck, 0, 0, 3u);
    ebm_gpio_route_out(pin_sck, LP_SIG_FCLK, 1);
    ebm_gpio_out_enable(pin_sck, 1);

    ebm_gpio_pad_cfg(pin_cs, 0, 1, 3u);
    ebm_gpio_route_out(pin_cs, LP_SIG_FCS0, 1);
    ebm_gpio_out_enable(pin_cs, 1);

    ebm_gpio_pad_cfg(pin_loop, 1, 0, 3u);
    ebm_gpio_set_open_drain(pin_loop, 0);
    ebm_gpio_route_out(pin_loop, LP_SIG_FD, 1);
    ebm_gpio_out_enable(pin_loop, 1);
    ebm_gpio_route_in(LP_SIG_FQ, pin_loop);
    ebm_memw();
    delay_us(50u);

    /* 10 MHz, 20 MHz, and 40 MHz full-duplex 64 KiB (16 x 4 KiB) loopback */
    int ok10 = spi2_run_rate(10000000u, 0u, 0u, 16u, tx_4k, rx_4k, &res->r10m);
    int ok20 = spi2_run_rate(20000000u, 0u, 0u, 16u, tx_4k, rx_4k, &res->r20m);
    int ok40 = spi2_run_rate(40000000u, 0u, 0u, 16u, tx_4k, rx_4k, &res->r40m);

    /* Fail-closed disconnected MISO negative control: route FSPIQ input to constant 0 */
    ebm_gpio_route_in_const(LP_SIG_FQ, 0);
    ebm_memw();
    delay_us(20u);
    ebm_spi_loop_res_t neg;
    (void)spi2_run_rate(40000000u, 0u, 0u, 1u, tx_4k, rx_4k, &neg);
    int all_zero = 1;
    for (u32 i = 0u; i < 4096u; ++i) {
        if (rx_4k[i] != 0x00u) { all_zero = 0; break; }
    }
    res->neg_mism = neg.mism_bytes;
    res->neg_rx_crc = neg.rx_crc;
    res->neg_tx_crc = neg.tx_crc;
    res->neg_first_rx_w = neg.first_rx_w;
    res->neg_caught = (all_zero && neg.rx_crc != neg.tx_crc && neg.mism_bytes > 3000u) ? 1 : 0;

    /* Restore GPIO pads & routing cleanly */
    ebm_gpio_out_enable(pin_sck, 0);
    ebm_gpio_out_enable(pin_cs, 0);
    ebm_gpio_out_enable(pin_loop, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_sck)  = sv_o_sck;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_cs)   = sv_o_cs;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_loop) = sv_o_lp;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * LP_SIG_FQ) = sv_i_q;
    EBM_REG(pa_sck)  = sv_p_sck;
    EBM_REG(pa_cs)   = sv_p_cs;
    EBM_REG(pa_loop) = sv_p_lp;
    ebm_memw();

    res->all_ok = (ok10 && ok20 && ok40 && res->neg_caught) ? 1 : 0;
    return res->all_ok;
}

/* ==================== UART1 Full-Duplex Hardware FIFO Loopback ==================== */

__attribute__((noinline))
static void uart1_hw_setup(u32 baud, u32 *div_i, u32 *div_f)
{
    EBM_REG(LP_SYS_CLK0) |= EBM_BIT(5) | EBM_BIT(24); /* UART1_CLK_EN | UART_MEM_CLK_EN */
    EBM_REG(LP_SYS_RST0) |= EBM_BIT(5);
    ebm_memw();
    EBM_REG(LP_SYS_RST0) &= ~EBM_BIT(5);
    ebm_memw();

    /* APB 80 MHz core clock: RX_SCLK_EN | TX_SCLK_EN | SCLK_EN | SCLK_SEL=1 (APB) | DIV_NUM=0 */
    UART1(0x78u) = EBM_BIT(25) | EBM_BIT(24) | EBM_BIT(22) | (1u << 20);
    u32 apb_hz = (CPU_MHZ == 40) ? 40000000u : 80000000u;
    u32 di = 0u, df = 0u;
    ebm_loop_uart_baud_div(apb_hz, baud, &di, &df);
    if (div_i) *div_i = di;
    if (div_f) *div_f = df;

    UART1(0x14u) = (df << 20) | (di & 0xfffu);        /* UART_CLKDIV_REG */
    /* 8N1 + UART_MEM_CLK_EN (BIT 28 - critical on ESP32-C3!), LOOPBACK=0, reset FIFOs */
    u32 conf0 = EBM_BIT(28) | (1u << 4) | (3u << 2);  /* MEM_CLK_EN | STOP_BIT=1 | 8-bit */
    UART1(0x20u) = conf0 | EBM_BIT(18) | EBM_BIT(17); /* TXFIFO_RST | RXFIFO_RST */
    ebm_memw();
    UART1(0x20u) = conf0;
    UART1(0x24u) = 0u;
    UART1(0x10u) = 0xffffffffu;                       /* INT_CLR */
    /* Trigger UART_REG_UPDATE synchronization */
    UART1(0x80u) |= EBM_BIT(31);
    u32 t0 = cycles();
    while ((UART1(0x80u) & EBM_BIT(31)) && (u32)(cycles() - t0) < 1000u * (u32)CPU_MHZ) {}
    ebm_memw();
}

__attribute__((noinline))
static int uart1_run_baud(u32 baud, u32 n_bytes, u8 *tx_buf, u8 *rx_buf,
                          u32 timeout_ms, ebm_uart_loop_res_t *r)
{
    r->baud = baud;
    r->total_bytes = n_bytes;
    r->rx_bytes = 0u;
    r->mism_bytes = 0u;
    r->err_flags = 0u;
    r->xfer_cyc = 0u;
    r->ok = 0;

    uart1_hw_setup(baud, &r->div_int, &r->div_frag);
    delay_us(200u); /* let RX line settle idle HIGH */
    UART1(0x10u) = 0xffffffffu;

    (void)ebm_crypto_fill_prbs(tx_buf, n_bytes, 0x11b0ba0du ^ baud);
    for (u32 i = 0u; i < n_bytes; ++i) rx_buf[i] = 0x5au;

    u32 tx_i = 0u, rx_i = 0u;
    u32 errs = 0u;
    u32 t0 = cycles();
    u32 to_cyc = timeout_ms * 1000u * (u32)CPU_MHZ;

    while (rx_i < n_bytes) {
        u32 st = UART1(0x1cu);
        u32 rxc = st & 0x3ffu;
        u32 txc = (st >> 16) & 0x3ffu;
        while (rxc > 0u && rx_i < n_bytes) {
            rx_buf[rx_i++] = (u8)(UART1(0x00u) & 0xffu);
            rxc--;
        }
        while (tx_i < n_bytes && txc < 96u) {
            UART1(0x00u) = (u32)tx_buf[tx_i++];
            txc++;
        }
        errs |= UART1(0x04u) & (EBM_BIT(2) | EBM_BIT(3) | EBM_BIT(4)); /* PARITY | FRM | OVF */
        if ((u32)(cycles() - t0) >= to_cyc) break;
    }
    r->xfer_cyc = cycles() - t0;
    errs |= UART1(0x04u) & (EBM_BIT(2) | EBM_BIT(3) | EBM_BIT(4));

    r->rx_bytes = rx_i;
    r->err_flags = errs;
    r->tx_crc = ~ebm_crc32c_update(0xffffffffu, tx_buf, n_bytes);
    r->rx_crc = ~ebm_crc32c_update(0xffffffffu, rx_buf, rx_i);
    for (u32 i = 0u; i < n_bytes; ++i) {
        if (i >= rx_i || tx_buf[i] != rx_buf[i]) r->mism_bytes++;
    }
    r->ok = (rx_i == n_bytes && errs == 0u && r->mism_bytes == 0u && r->rx_crc == r->tx_crc) ? 1 : 0;
    return r->ok;
}

int ebm_uart_loop_run_suite(u32 pin_loop, u8 *tx_4k, u8 *rx_4k, ebm_uart_loop_suite_t *res)
{
    if (!tx_4k || !rx_4k || !res) return 0;

    u32 pad_addr = ebm_iomux_reg_addr(pin_loop);
    u32 sv_pad = EBM_REG(pad_addr);
    u32 sv_out = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_loop);
    u32 sv_in  = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * LP_SIG_U1RX);

    /* Route UART1 TXD -> GPIO pad (pull-up idle HIGH + input enabled) -> UART1 RXD */
    ebm_gpio_pad_cfg(pin_loop, 1, 1, 2u);
    ebm_gpio_set_open_drain(pin_loop, 0);
    ebm_gpio_route_out(pin_loop, LP_SIG_U1TX, 1);
    ebm_gpio_out_enable(pin_loop, 1);
    ebm_gpio_route_in(LP_SIG_U1RX, pin_loop);
    ebm_memw();

    int ok1 = uart1_run_baud(115200u,  4096u, tx_4k, rx_4k, 900u, &res->b115k);
    int ok2 = uart1_run_baud(921600u,  4096u, tx_4k, rx_4k, 200u, &res->b921k);
    int ok3 = uart1_run_baud(2000000u, 4096u, tx_4k, rx_4k, 100u, &res->b2m);

    /* Fail-closed disconnected RX negative control: tie U1RXD input to constant HIGH (idle) */
    ebm_gpio_route_in_const(LP_SIG_U1RX, 1);
    ebm_memw();
    uart1_hw_setup(2000000u, NULL, NULL);
    delay_us(200u);
    for (u32 i = 0u; i < 256u; ++i) {
        while (((UART1(0x1cu) >> 16) & 0x3ffu) >= 96u) {}
        UART1(0x00u) = (u32)(i & 0xffu);
    }
    delay_us(5000u);
    res->neg_rx_bytes = UART1(0x1cu) & 0x3ffu;
    res->neg_caught = (res->neg_rx_bytes == 0u) ? 1 : 0;

    /* Restore GPIO cleanly */
    ebm_gpio_out_enable(pin_loop, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_loop)    = sv_out;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * LP_SIG_U1RX) = sv_in;
    EBM_REG(pad_addr) = sv_pad;
    ebm_memw();

    res->all_ok = (ok1 && ok2 && ok3 && res->neg_caught) ? 1 : 0;
    return res->all_ok;
}

#else

int ebm_spi_loop_run_suite(u32 pin_sck, u32 pin_cs, u32 pin_loop,
                           u8 *tx_4k, u8 *rx_4k, ebm_spi_loop_suite_t *res)
{
    (void)pin_sck; (void)pin_cs; (void)pin_loop; (void)tx_4k; (void)rx_4k;
    if (res) res->all_ok = 0;
    return 0;
}

int ebm_uart_loop_run_suite(u32 pin_loop, u8 *tx_4k, u8 *rx_4k, ebm_uart_loop_suite_t *res)
{
    (void)pin_loop; (void)tx_4k; (void)rx_4k;
    if (res) res->all_ok = 0;
    return 0;
}

#endif
