/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK (< 8 KB) bare-metal ESP32-S3 GPSPI2+GDMA SX1262 receive-only driver.
 * Zero Arduino, zero RadioLib, zero ESP-IDF, zero ROM calls, zero libgcc, zero RF TX. */
#include "sx1262_rx.h"
#include "gpio_hal.h"

int ebm_sx1262_opcode_allowed(u8 op)
{
    return EBM_SX1262_OP_IS_ALLOWED(op) ? 1 : 0;
}

int ebm_sx1262_reg_write_allowed(u16 addr, u32 len)
{
    if (len == 0u || len > 8u) return 0;
    u32 end = (u32)addr + len - 1u;
    if (addr == EBM_SX1262_REG_RX_GAIN && len == 1u) return 1;
    if (addr >= 0x0740u && end <= 0x0741u) return 1;
    if (addr >= 0x06C0u && end <= 0x06C7u) return 1;
    return 0;
}

u32 ebm_sx1262_freq_to_reg(u32 freq_hz)
{
    /* Pure-32-bit exact rounding of freq_hz * 2^25 / 32,000,000 = freq_hz * 16384 / 15625. */
    u32 q = freq_hz / 15625u;
    u32 r = freq_hz % 15625u;
    return (q << 14) + (((r << 14) + 7812u) / 15625u);
}

void ebm_sx1262_img_cal_band(u32 freq_mhz, u8 *f1, u8 *f2)
{
    u8 a, b;
    if (freq_mhz >= 430u && freq_mhz <= 440u) {
        a = 0x6Bu; b = 0x6Fu;
    } else if (freq_mhz >= 470u && freq_mhz <= 510u) {
        a = 0x75u; b = 0x81u;
    } else if (freq_mhz >= 779u && freq_mhz <= 787u) {
        a = 0xC1u; b = 0xC5u;
    } else if (freq_mhz >= 863u && freq_mhz <= 870u) {
        a = 0xD7u; b = 0xDBu;
    } else if (freq_mhz >= 902u && freq_mhz <= 928u) {
        a = 0xE1u; b = 0xE9u;
    } else {
        /* 4 MHz/LSB odd-aligned pair: SX1262 silicon raises IMG_CALIB_ERR on low-band even codes. */
        u32 step = (freq_mhz / 4u) | 1u;
        if (step < 11u) step = 11u;
        if (step > 253u) step = 253u;
        a = (u8)step;
        b = (u8)(step + 2u);
    }
    if (f1) *f1 = a;
    if (f2) *f2 = b;
}

u32 ebm_sx1262_spi_clk_reg(u32 apb_hz, u32 target_hz, u32 *actual_hz)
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
    u32 pre = 0u, cnt = div;
    while (cnt > 64u && pre < 15u) {
        pre++;
        cnt = (div + pre) / (pre + 1u);
    }
    if (cnt < 2u) cnt = 2u;
    if (cnt > 64u) cnt = 64u;
    u32 cnt_n = cnt - 1u;
    u32 cnt_h = (cnt / 2u) - 1u;
    if (actual_hz) *actual_hz = apb_hz / ((pre + 1u) * cnt);
    return ((pre & 0xfu) << 18) | ((cnt_n & 0x3fu) << 12) |
           ((cnt_h & 0x3fu) << 6) | (cnt_n & 0x3fu);
}

void ebm_sx1262_default_heltec_v43_pins(ebm_sx1262_pins_t *p)
{
    if (!p) return;
    p->nss         = EBM_HELTEC_V43_LORA_NSS;
    p->sck         = EBM_HELTEC_V43_LORA_SCK;
    p->mosi        = EBM_HELTEC_V43_LORA_MOSI;
    p->miso        = EBM_HELTEC_V43_LORA_MISO;
    p->rst         = EBM_HELTEC_V43_LORA_RST;
    p->busy        = EBM_HELTEC_V43_LORA_BUSY;
    p->dio1        = EBM_HELTEC_V43_LORA_DIO1;
    p->vfem_ctrl   = EBM_HELTEC_V43_VFEM_CTRL;
    p->fem_csd     = EBM_HELTEC_V43_PA_CSD;
    p->fem_ctx     = EBM_HELTEC_V43_PA_CTX;
    p->fem_v42_cps = EBM_HELTEC_V42_PA_CPS;
    p->vext_ctrl   = EBM_HELTEC_V43_VEXT_CTRL;
}

#if !defined(EBM_HOST) && defined(S3)

#define SPI2_BASE     0x60024000u
#define SPI2(off)     EBM_REG(SPI2_BASE + (off))
#define GDMA_BASE     0x6003f000u
#define GDMA(off)     EBM_REG(GDMA_BASE + (off))
#define S3_SYS_CLK0   0x600c0018u
#define S3_SYS_CLK1   0x600c001cu
#define S3_SYS_RST0   0x600c0020u
#define S3_SYS_RST1   0x600c0024u
#define S3_GDMA_MISC  0x3c8u
#define S3_IN_CONF0   0x000u
#define S3_IN_CONF1   0x004u
#define S3_IN_RAW     0x008u
#define S3_IN_CLR     0x014u
#define S3_IN_LINK    0x020u
#define S3_IN_PERI    0x048u
#define S3_OUT_CONF0  0x060u
#define S3_OUT_CONF1  0x064u
#define S3_OUT_RAW    0x068u
#define S3_OUT_CLR    0x074u
#define S3_OUT_LINK   0x080u
#define S3_OUT_PERI   0x0a8u
#define S3_SIG_FCLK   101u
#define S3_SIG_FQ     102u
#define S3_SIG_FD     103u

typedef struct {
    u32 ctrl;
    u32 buf;
    u32 next;
} sx_gdma_desc_t;

static sx_gdma_desc_t g_sx_tx_desc __attribute__((aligned(16)));
static sx_gdma_desc_t g_sx_rx_desc __attribute__((aligned(16)));
static u8 g_sx_dma_tx[272] __attribute__((aligned(16)));
static u8 g_sx_dma_rx[272] __attribute__((aligned(16)));

/* The stock firmware locks amplifier pins at their level, and a USB reset keeps the lock. A pin is released only
 * once it is set up, so unlocking cannot switch anything on. */
__attribute__((noinline))
static void sx_pin_unlock(u32 pin)
{
    if (pin <= 21u) EBM_REG(0x600080d8u) &= ~EBM_BIT(pin); /* RTC_CNTL_PAD_HOLD: bit n is GPIO n */
    else if (pin <= 48u) EBM_REG(0x600080dcu) &= ~EBM_BIT(pin - 21u); /* RTC_CNTL_DIG_PAD_HOLD: bit 1 is GPIO22 */
}

__attribute__((noinline))
static void sx_pin_out(u32 pin, int lvl)
{
    ebm_gpio_simple_out(pin, lvl);
    sx_pin_unlock(pin);
}

__attribute__((noinline))
static void sx_pin_in(u32 pin)
{
    ebm_gpio_out_enable(pin, 0);
    ebm_gpio_pad_cfg(pin, 1, 0, 2u);
    sx_pin_unlock(pin);
}

__attribute__((noinline))
static void sx_pin_sig_out(u32 pin, u32 sig)
{
    ebm_gpio_pad_cfg(pin, 0, 0, 2u);
    ebm_gpio_route_out(pin, sig, 1);
    ebm_gpio_out_enable(pin, 1);
    sx_pin_unlock(pin);
}

__attribute__((noinline))
static int sx_wait_busy(const ebm_sx1262_t *dev, u32 timeout_us)
{
    u32 t0 = cycles();
    u32 lim = timeout_us * (u32)CPU_MHZ;
    while (ebm_gpio_read(dev->pins.busy)) {
        if ((u32)(cycles() - t0) >= lim) return EBM_SX1262_ERR_BUSY_TO;
    }
    return EBM_SX1262_OK;
}

__attribute__((noinline))
static void sx_enforce_zero_tx_pins(const ebm_sx1262_t *dev)
{
    /* Hard defense-in-depth: KCT8103L PA_CTX (GPIO5) and V4.2 GC1109 PA_CPS (GPIO46) LOW. */
    ebm_gpio_write(dev->pins.fem_ctx, 0);
    ebm_gpio_write(dev->pins.fem_v42_cps, 0);
}

__attribute__((noinline))
static int sx_hw_spi_dma(ebm_sx1262_t *dev, const u8 *tx, u8 *rx, u32 len)
{
    sx_enforce_zero_tx_pins(dev);
    int rc = sx_wait_busy(dev, 50000u);
    if (rc != EBM_SX1262_OK) return rc;

    for (u32 i = 0u; i < len; ++i) {
        g_sx_dma_tx[i] = tx[i];
        g_sx_dma_rx[i] = 0xa5u;
    }
    u32 rx_sz = (len + 3u) & ~3u;
    if (rx_sz < 4u) rx_sz = 4u;

    g_sx_tx_desc.ctrl = EBM_BIT(31) | EBM_BIT(30) | (len << 12) | rx_sz;
    g_sx_tx_desc.buf  = (u32)(uptr)g_sx_dma_tx;
    g_sx_tx_desc.next = 0u;

    g_sx_rx_desc.ctrl = EBM_BIT(31) | rx_sz;
    g_sx_rx_desc.buf  = (u32)(uptr)g_sx_dma_rx;
    g_sx_rx_desc.next = 0u;
    ebm_memw();

    GDMA(S3_IN_LINK)  = EBM_BIT(21);
    GDMA(S3_OUT_LINK) = EBM_BIT(20);
    GDMA(S3_IN_CONF0) = EBM_BIT(0);
    ebm_memw();
    GDMA(S3_IN_CONF0) = 0u;
    GDMA(S3_IN_CONF1) = 0u;
    GDMA(S3_IN_PERI)  = 0u;
    GDMA(S3_IN_CLR)   = 0xffffffffu;

    SPI2(0x30u) = EBM_BIT(29);
    ebm_memw();
    SPI2(0x30u) = EBM_BIT(27);
    SPI2(0x38u) = 0xffffffffu;
    ebm_memw();
    GDMA(S3_IN_LINK) = (((u32)(uptr)&g_sx_rx_desc) & 0xfffffu) | EBM_BIT(22);
    ebm_memw();

    GDMA(S3_OUT_CONF0) = EBM_BIT(0);
    ebm_memw();
    GDMA(S3_OUT_CONF0) = EBM_BIT(3);
    GDMA(S3_OUT_CONF1) = 0u;
    GDMA(S3_OUT_PERI)  = 0u;
    GDMA(S3_OUT_CLR)   = 0xffffffffu;

    SPI2(0x30u) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(27);
    ebm_memw();
    SPI2(0x30u) = EBM_BIT(28) | EBM_BIT(27);
    SPI2(0x38u) = 0xffffffffu;
    ebm_memw();
    GDMA(S3_OUT_LINK) = (((u32)(uptr)&g_sx_tx_desc) & 0xfffffu) | EBM_BIT(21);
    ebm_memw();

    ebm_gpio_write(dev->pins.nss, 0);
    delay_us(1u);

    SPI2(0x10u) = EBM_BIT(28) | EBM_BIT(27) | EBM_BIT(0);
    SPI2(0x1cu) = (len * 8u) - 1u;
    SPI2(0x00u) = EBM_BIT(23);
    u32 t0 = cycles();
    while ((SPI2(0x00u) & EBM_BIT(23)) && (u32)(cycles() - t0) < 1000u * (u32)CPU_MHZ) {}

    u32 ts = cycles(), to_cyc = 20000u * (u32)CPU_MHZ;
    SPI2(0x00u) = EBM_BIT(24);
    int ok = 1;
    while (SPI2(0x00u) & EBM_BIT(24)) {
        if ((u32)(cycles() - ts) >= to_cyc) { ok = 0; break; }
    }
    while (ok && !(GDMA(S3_IN_RAW) & EBM_BIT(1))) {
        if ((u32)(cycles() - ts) >= to_cyc) { ok = 0; break; }
    }
    while (ok && !(GDMA(S3_OUT_RAW) & EBM_BIT(3))) {
        if ((u32)(cycles() - ts) >= to_cyc) { ok = 0; break; }
    }
    delay_us(1u);
    ebm_gpio_write(dev->pins.nss, 1);
    ebm_memw();

    if (!ok) return EBM_SX1262_ERR_DMA_TO;
    if (rx) {
        for (u32 i = 0u; i < len; ++i) rx[i] = g_sx_dma_rx[i];
    }
    delay_us(2u);
    return sx_wait_busy(dev, 50000u);
}

int ebm_sx1262_init_bus(ebm_sx1262_t *dev, const ebm_sx1262_pins_t *pins, u32 spi_hz)
{
    if (!dev || !pins || spi_hz == 0u || spi_hz > 16000000u) return EBM_SX1262_ERR_ARG;
    const u8 *ps = (const u8 *)pins;
    u8 *pd = (u8 *)&dev->pins;
    for (u32 i = 0u; i < (u32)sizeof(dev->pins); ++i) pd[i] = ps[i];
    dev->spi_actual_hz = 0u;
    dev->spi_xfers = 0u;
    dev->dma_bytes = 0u;
    dev->tx_blocked_count = 0u;
    dev->tx_touched = 0u;
    dev->fem_csd_vfem0 = 0u;
    dev->fem_csd_vfem1 = 0u;
    dev->fem_is_v43 = 0u;
    dev->fem_lna_active = 0u;

    /* 1. Force FEM TX/PA pins LOW permanently (V4.3 PA_CTX=GPIO5, V4.2 PA_CPS=GPIO46). */
    sx_pin_out(pins->fem_ctx, 0);
    sx_pin_out(pins->fem_v42_cps, 0);

    /* 2. Auto-detect Heltec V4.3 KCT8103L via R33 (10K pull-up GPIO2 -> Vfem). */
    sx_pin_in(pins->fem_csd);
    sx_pin_out(pins->vfem_ctrl, 0);
    delay_us(5000u);
    dev->fem_csd_vfem0 = (u8)ebm_gpio_read(pins->fem_csd);
    ebm_gpio_write(pins->vfem_ctrl, 1);
    delay_us(5000u);
    dev->fem_csd_vfem1 = (u8)ebm_gpio_read(pins->fem_csd);
    dev->fem_is_v43 = (dev->fem_csd_vfem0 == 0u && dev->fem_csd_vfem1 == 1u) ? 1u : 0u;

    sx_pin_out(pins->fem_csd, 1);
    dev->fem_lna_active = 1u;

    /* 3. Enable & reset GPSPI2 + GDMA */
    EBM_REG(S3_SYS_CLK0) |= EBM_BIT(6) | EBM_BIT(22);
    EBM_REG(S3_SYS_CLK1) |= EBM_BIT(6);
    EBM_REG(S3_SYS_RST0) |= EBM_BIT(6) | EBM_BIT(22);
    EBM_REG(S3_SYS_RST1) |= EBM_BIT(6);
    ebm_memw();
    EBM_REG(S3_SYS_RST0) &= ~(EBM_BIT(6) | EBM_BIT(22));
    EBM_REG(S3_SYS_RST1) &= ~EBM_BIT(6);
    ebm_memw();

    GDMA(S3_GDMA_MISC) |= EBM_BIT(4);
    u32 apb_hz = (CPU_MHZ == 40) ? 40000000u : 80000000u;
    SPI2(0xe8u) = ((CPU_MHZ == 40) ? 0u : EBM_BIT(2)) | EBM_BIT(1) | EBM_BIT(0);
    SPI2(0x0cu) = ebm_sx1262_spi_clk_reg(apb_hz, spi_hz, &dev->spi_actual_hz);
    SPI2(0x08u) = 0x003c0000u;
    SPI2(0x10u) = EBM_BIT(28) | EBM_BIT(27) | EBM_BIT(0);
    SPI2(0x14u) = 0u;
    SPI2(0x18u) = 0u;
    SPI2(0x20u) = 0x3fu;
    SPI2(0x24u) = 0u;
    SPI2(0x28u) = 0u;
    SPI2(0x2cu) = 0u;
    SPI2(0x38u) = 0xffffffffu;

    /* 4. Route SX1262 SPI & control GPIOs */
    sx_pin_out(pins->nss, 1);
    sx_pin_out(pins->rst, 1);
    sx_pin_sig_out(pins->sck, S3_SIG_FCLK);
    sx_pin_sig_out(pins->mosi, S3_SIG_FD);
    sx_pin_in(pins->miso);
    ebm_gpio_route_in(S3_SIG_FQ, pins->miso);
    sx_pin_in(pins->busy);
    sx_pin_in(pins->dio1);
    ebm_memw();
    delay_us(200u);
    return EBM_SX1262_OK;
}

void ebm_sx1262_set_fem_rx(ebm_sx1262_t *dev, int lna_on)
{
    if (!dev) return;
    sx_enforce_zero_tx_pins(dev);
    if (lna_on) {
        ebm_gpio_write(dev->pins.vfem_ctrl, 1);
        delay_us(1500u);
        ebm_gpio_write(dev->pins.fem_csd, 1);
        delay_us(500u);
        dev->fem_lna_active = 1u;
    } else {
        ebm_gpio_write(dev->pins.fem_csd, 0);
        ebm_gpio_write(dev->pins.vfem_ctrl, 0);
        delay_us(1500u);
        dev->fem_lna_active = 0u;
    }
}

int ebm_sx1262_hw_reset(ebm_sx1262_t *dev)
{
    if (!dev) return EBM_SX1262_ERR_ARG;
    sx_enforce_zero_tx_pins(dev);
    ebm_gpio_write(dev->pins.nss, 1);
    ebm_gpio_write(dev->pins.rst, 0);
    delay_us(2000u);
    ebm_gpio_write(dev->pins.rst, 1);
    delay_us(5000u);
    return sx_wait_busy(dev, 50000u);
}

static void sx_delay_us(u32 us) { delay_us(us); }
static u32  sx_now_cyc(void)    { return cycles(); }
static u32  sx_ms_to_cyc(u32 ms){ return ms * 1000u * (u32)CPU_MHZ; }
static int  sx_read_dio1(const ebm_sx1262_t *dev) { return ebm_gpio_read(dev->pins.dio1); }

#else /* EBM_HOST */

int ebm_sx1262_init_bus(ebm_sx1262_t *dev, const ebm_sx1262_pins_t *pins, u32 spi_hz)
{
    if (!dev || !pins || spi_hz == 0u || spi_hz > 16000000u) return EBM_SX1262_ERR_ARG;
    const u8 *ps = (const u8 *)pins;
    u8 *pd = (u8 *)&dev->pins;
    for (u32 i = 0u; i < (u32)sizeof(dev->pins); ++i) pd[i] = ps[i];
    (void)ebm_sx1262_spi_clk_reg(80000000u, spi_hz, &dev->spi_actual_hz);
    dev->spi_xfers = 0u;
    dev->dma_bytes = 0u;
    dev->tx_blocked_count = 0u;
    dev->tx_touched = 0u;
    dev->fem_csd_vfem0 = 0u;
    dev->fem_csd_vfem1 = 1u;
    dev->fem_is_v43 = 1u;
    dev->fem_lna_active = 1u;
    return EBM_SX1262_OK;
}

void ebm_sx1262_set_fem_rx(ebm_sx1262_t *dev, int lna_on)
{
    if (dev) dev->fem_lna_active = lna_on ? 1u : 0u;
}

int ebm_sx1262_hw_reset(ebm_sx1262_t *dev)
{
    return dev ? EBM_SX1262_OK : EBM_SX1262_ERR_ARG;
}

__attribute__((noinline))
static int sx_hw_spi_dma(ebm_sx1262_t *dev, const u8 *tx, u8 *rx, u32 len)
{
    if (!dev->mock_xfer) return EBM_SX1262_ERR_ARG;
    return dev->mock_xfer(dev->mock_ctx, tx, rx, len);
}

static u32 g_host_us;
static void sx_delay_us(u32 us) { g_host_us += us; }
static u32  sx_now_cyc(void)    { g_host_us += 500u; return g_host_us; }
static u32  sx_ms_to_cyc(u32 ms){ return ms * 1000u; }
static int  sx_read_dio1(const ebm_sx1262_t *dev) { (void)dev; return 0; }

#endif

/* ==================== SINGLE ZERO-TX ALLOWLIST SPI+DMA GATE ==================== */

__attribute__((noinline))
int ebm_sx1262_xfer(ebm_sx1262_t *dev, const u8 *tx, u8 *rx, u32 len)
{
    if (!dev || !tx || len == 0u || len > EBM_SX1262_MAX_XFER) {
        return EBM_SX1262_ERR_ARG;
    }
    u8 op = tx[0];
    if (!ebm_sx1262_opcode_allowed(op)) {
        dev->tx_blocked_count++;
        return EBM_SX1262_ERR_TX_FORBIDDEN;
    }
    if (op == EBM_SX1262_OP_WRITE_REG) {
        if (len < 4u) return EBM_SX1262_ERR_ARG;
        u16 addr = (u16)(((u32)tx[1] << 8) | (u32)tx[2]);
        if (!ebm_sx1262_reg_write_allowed(addr, len - 3u)) {
            dev->tx_blocked_count++;
            return EBM_SX1262_ERR_TX_FORBIDDEN;
        }
    }
    int rc = sx_hw_spi_dma(dev, tx, rx, len);
    if (rc == EBM_SX1262_OK) {
        dev->spi_xfers++;
        dev->dma_bytes += len;
    }
    return rc;
}

__attribute__((noinline))
static int sx_cmd1(ebm_sx1262_t *dev, u8 op, u8 p0)
{
    u8 tx[2] = { op, p0 };
    return ebm_sx1262_xfer(dev, tx, NULL, 2u);
}

__attribute__((noinline))
static int sx_cmd2(ebm_sx1262_t *dev, u8 op, u8 p0, u8 p1)
{
    u8 tx[3] = { op, p0, p1 };
    return ebm_sx1262_xfer(dev, tx, NULL, 3u);
}

/* ==================== SX1262 RX-ONLY PROTOCOL PRIMITIVES ==================== */

int ebm_sx1262_get_status(ebm_sx1262_t *dev, u8 *status)
{
    u8 tx[2] = { EBM_SX1262_OP_GET_STATUS, 0u }, rx[2] = { 0u, 0u };
    int rc = ebm_sx1262_xfer(dev, tx, rx, 2u);
    if (rc == EBM_SX1262_OK && status) *status = rx[1];
    return rc;
}

int ebm_sx1262_read_reg(ebm_sx1262_t *dev, u16 addr, u8 *buf, u32 len)
{
    if (!buf || len == 0u || len > 256u) return EBM_SX1262_ERR_ARG;
    u8 tx[260], rx[260];
    tx[0] = EBM_SX1262_OP_READ_REG;
    tx[1] = (u8)(addr >> 8);
    tx[2] = (u8)(addr & 0xffu);
    tx[3] = 0u;
    for (u32 i = 0u; i < len; ++i) tx[4u + i] = 0u;
    int rc = ebm_sx1262_xfer(dev, tx, rx, 4u + len);
    if (rc == EBM_SX1262_OK) {
        for (u32 i = 0u; i < len; ++i) buf[i] = rx[4u + i];
    }
    return rc;
}

int ebm_sx1262_write_reg(ebm_sx1262_t *dev, u16 addr, const u8 *buf, u32 len)
{
    if (!buf || len == 0u || len > 8u) return EBM_SX1262_ERR_ARG;
    u8 tx[12];
    tx[0] = EBM_SX1262_OP_WRITE_REG;
    tx[1] = (u8)(addr >> 8);
    tx[2] = (u8)(addr & 0xffu);
    for (u32 i = 0u; i < len; ++i) tx[3u + i] = buf[i];
    return ebm_sx1262_xfer(dev, tx, NULL, 3u + len);
}

int ebm_sx1262_get_dev_errors(ebm_sx1262_t *dev, u16 *errs)
{
    u8 tx[4] = { EBM_SX1262_OP_GET_DEV_ERR, 0u, 0u, 0u }, rx[4] = { 0u, 0u, 0u, 0u };
    int rc = ebm_sx1262_xfer(dev, tx, rx, 4u);
    if (rc == EBM_SX1262_OK && errs) *errs = (u16)(((u32)rx[2] << 8) | (u32)rx[3]);
    return rc;
}

int ebm_sx1262_clear_dev_errors(ebm_sx1262_t *dev)
{
    return sx_cmd2(dev, EBM_SX1262_OP_CLEAR_DEV_ERR, 0u, 0u);
}

int ebm_sx1262_set_standby(ebm_sx1262_t *dev, u8 xosc)
{
    return sx_cmd1(dev, EBM_SX1262_OP_SET_STANDBY, xosc ? 1u : 0u);
}

int ebm_sx1262_configure_tcxo_rx(ebm_sx1262_t *dev, u8 tcxo_v_code, u32 tcxo_ticks)
{
    int rc = ebm_sx1262_set_standby(dev, 0u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = ebm_sx1262_clear_dev_errors(dev);
    if (rc != EBM_SX1262_OK) return rc;

    u8 tcxo[5] = {
        EBM_SX1262_OP_SET_DIO3_TCXO, (u8)(tcxo_v_code & 7u),
        (u8)((tcxo_ticks >> 16) & 0xffu), (u8)((tcxo_ticks >> 8) & 0xffu), (u8)(tcxo_ticks & 0xffu)
    };
    rc = ebm_sx1262_xfer(dev, tcxo, NULL, 5u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd1(dev, EBM_SX1262_OP_SET_DIO2_RF_SW, 0x01u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd1(dev, EBM_SX1262_OP_SET_REGULATOR, 0x01u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd1(dev, EBM_SX1262_OP_CALIBRATE, 0x7Fu);
    if (rc != EBM_SX1262_OK) return rc;
    rc = ebm_sx1262_clear_dev_errors(dev);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd2(dev, EBM_SX1262_OP_SET_BUF_BASE, 0x00u, 0x00u);
    if (rc != EBM_SX1262_OK) return rc;
    u8 gain = 0x96u;
    return ebm_sx1262_write_reg(dev, EBM_SX1262_REG_RX_GAIN, &gain, 1u);
}

int ebm_sx1262_calibrate_image(ebm_sx1262_t *dev, u8 f1, u8 f2)
{
    return sx_cmd2(dev, EBM_SX1262_OP_CALIBRATE_IMAGE, f1, f2);
}

int ebm_sx1262_set_rf_freq(ebm_sx1262_t *dev, u32 freq_hz)
{
    u32 r = ebm_sx1262_freq_to_reg(freq_hz);
    u8 tx[5] = {
        EBM_SX1262_OP_SET_RF_FREQ,
        (u8)((r >> 24) & 0xffu), (u8)((r >> 16) & 0xffu),
        (u8)((r >> 8) & 0xffu),  (u8)(r & 0xffu)
    };
    return ebm_sx1262_xfer(dev, tx, NULL, 5u);
}

int ebm_sx1262_set_rx(ebm_sx1262_t *dev, u32 timeout_24)
{
    u8 tx[4] = {
        EBM_SX1262_OP_SET_RX,
        (u8)((timeout_24 >> 16) & 0xffu), (u8)((timeout_24 >> 8) & 0xffu),
        (u8)(timeout_24 & 0xffu)
    };
    return ebm_sx1262_xfer(dev, tx, NULL, 4u);
}

int ebm_sx1262_get_rssi_inst(ebm_sx1262_t *dev, u8 *rssi_raw)
{
    u8 tx[3] = { EBM_SX1262_OP_GET_RSSI_INST, 0u, 0u }, rx[3] = { 0u, 0u, 0u };
    int rc = ebm_sx1262_xfer(dev, tx, rx, 3u);
    if (rc == EBM_SX1262_OK && rssi_raw) *rssi_raw = rx[2];
    return rc;
}

int ebm_sx1262_set_gfsk_rx(ebm_sx1262_t *dev, u8 rx_bw_code)
{
    int rc = ebm_sx1262_set_standby(dev, 0u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd1(dev, EBM_SX1262_OP_SET_PKT_TYPE, 0x00u);
    if (rc != EBM_SX1262_OK) return rc;

    u8 mp[9] = {
        EBM_SX1262_OP_SET_MOD_PARAMS, 0x03u, 0x41u, 0x55u,
        0x09u, rx_bw_code, 0x00u, 0x14u, 0x7Bu
    };
    rc = ebm_sx1262_xfer(dev, mp, NULL, 9u);
    if (rc != EBM_SX1262_OK) return rc;

    u8 pp[10] = {
        EBM_SX1262_OP_SET_PKT_PARAMS, 0x00u, 0x20u, 0x05u,
        0x10u, 0x00u, 0x01u, 0x40u, 0x01u, 0x00u
    };
    return ebm_sx1262_xfer(dev, pp, NULL, 10u);
}

int ebm_sx1262_set_lora_rx(ebm_sx1262_t *dev, u8 sf, u8 bw_code, u8 cr_code, u16 sync_word)
{
    int rc = ebm_sx1262_set_standby(dev, 0u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd1(dev, EBM_SX1262_OP_SET_PKT_TYPE, 0x01u);
    if (rc != EBM_SX1262_OK) return rc;

    u8 ldro = ((sf >= 11u && bw_code == 0x04u) || (sf >= 12u && bw_code == 0x05u)) ? 1u : 0u;
    u8 mp[5] = { EBM_SX1262_OP_SET_MOD_PARAMS, sf, bw_code, cr_code, ldro };
    rc = ebm_sx1262_xfer(dev, mp, NULL, 5u);
    if (rc != EBM_SX1262_OK) return rc;

    u8 pp[7] = { EBM_SX1262_OP_SET_PKT_PARAMS, 0x00u, 0x08u, 0x00u, 0xFFu, 0x01u, 0x00u };
    rc = ebm_sx1262_xfer(dev, pp, NULL, 7u);
    if (rc != EBM_SX1262_OK) return rc;

    u8 sw[2] = { (u8)(sync_word >> 8), (u8)(sync_word & 0xffu) };
    rc = ebm_sx1262_write_reg(dev, EBM_SX1262_REG_LORA_SYNC_MSB, sw, 2u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd1(dev, EBM_SX1262_OP_SET_LORA_SYMB_TO, 0x00u);
    if (rc != EBM_SX1262_OK) return rc;

    u16 mask = (u16)(EBM_SX1262_IRQ_RX_DONE | EBM_SX1262_IRQ_PREAMBLE |
                     EBM_SX1262_IRQ_HEADER_VALID | EBM_SX1262_IRQ_HEADER_ERR |
                     EBM_SX1262_IRQ_CRC_ERR);
    u8 irq[9] = {
        EBM_SX1262_OP_SET_DIO_IRQ,
        (u8)(mask >> 8), (u8)(mask & 0xffu),
        (u8)(mask >> 8), (u8)(mask & 0xffu),
        0u, 0u, 0u, 0u
    };
    return ebm_sx1262_xfer(dev, irq, NULL, 9u);
}

int ebm_sx1262_probe_freq(ebm_sx1262_t *dev, u32 freq_khz, int do_imgcal, u32 n_rssi,
                          u32 settle_us, ebm_sx1262_freq_pt_t *out)
{
    if (!dev || !out || freq_khz == 0u || n_rssi == 0u) return EBM_SX1262_ERR_ARG;
    out->freq_khz = freq_khz;
    out->img_err = 0u;
    out->rx_err = 0u;
    out->status = 0u;
    out->rssi_min_raw = 0xffu;
    out->rssi_max_raw = 0u;
    out->rssi_avg_raw = 0xffu;

    int rc = ebm_sx1262_set_standby(dev, 0u);
    if (rc != EBM_SX1262_OK) return rc;

    if (do_imgcal) {
        u8 f1 = 0u, f2 = 0u;
        ebm_sx1262_img_cal_band(freq_khz / 1000u, &f1, &f2);
        rc = ebm_sx1262_clear_dev_errors(dev);
        if (rc != EBM_SX1262_OK) return rc;
        rc = ebm_sx1262_calibrate_image(dev, f1, f2);
        if (rc != EBM_SX1262_OK) return rc;
        rc = ebm_sx1262_get_dev_errors(dev, &out->img_err);
        if (rc != EBM_SX1262_OK) return rc;
    }

    rc = ebm_sx1262_clear_dev_errors(dev);
    if (rc != EBM_SX1262_OK) return rc;
    rc = ebm_sx1262_set_rf_freq(dev, freq_khz * 1000u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = ebm_sx1262_set_rx(dev, 0xFFFFFFu);
    if (rc != EBM_SX1262_OK) return rc;

    sx_delay_us(settle_us);

    rc = ebm_sx1262_get_status(dev, &out->status);
    if (rc != EBM_SX1262_OK) return rc;
    rc = ebm_sx1262_get_dev_errors(dev, &out->rx_err);
    if (rc != EBM_SX1262_OK) return rc;

    u32 sum = 0u;
    for (u32 i = 0u; i < n_rssi; ++i) {
        u8 r = 0xffu;
        rc = ebm_sx1262_get_rssi_inst(dev, &r);
        if (rc != EBM_SX1262_OK) return rc;
        if (r < out->rssi_min_raw) out->rssi_min_raw = r;
        if (r > out->rssi_max_raw) out->rssi_max_raw = r;
        sum += (u32)r;
        if (i + 1u < n_rssi) sx_delay_us(80u);
    }
    out->rssi_avg_raw = (u8)((sum + (n_rssi >> 1)) / n_rssi);
    return EBM_SX1262_OK;
}

int ebm_sx1262_lora_monitor(ebm_sx1262_t *dev, u32 freq_khz, u8 sf, u8 bw_code,
                            u16 sync_word, u32 dwell_ms, ebm_sx1262_lora_mon_t *out,
                            u8 *pkt_buf, u32 pkt_cap)
{
    if (!dev || !out) return EBM_SX1262_ERR_ARG;
    u8 *zp = (u8 *)out;
    for (u32 i = 0u; i < (u32)sizeof(*out); ++i) zp[i] = 0u;
    out->sf = sf;
    out->bw_code = bw_code;
    out->rx_gain = 0x96u;
    out->freq_khz = freq_khz;
    out->dwell_ms = dwell_ms;
    out->rssi_min_raw = 0xffu;
    out->rssi_avg_raw = 0xffu;
    out->last_pkt_rssi_raw = 0xffu;

    int rc = ebm_sx1262_set_lora_rx(dev, sf, bw_code, 0x01u, sync_word);
    if (rc != EBM_SX1262_OK) return rc;

    u8 rst_st[7] = { EBM_SX1262_OP_RESET_STATS, 0u, 0u, 0u, 0u, 0u, 0u };
    rc = ebm_sx1262_xfer(dev, rst_st, NULL, 7u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = sx_cmd2(dev, EBM_SX1262_OP_CLEAR_IRQ, 0xffu, 0xffu);
    if (rc != EBM_SX1262_OK) return rc;

    u8 f1 = 0u, f2 = 0u;
    ebm_sx1262_img_cal_band(freq_khz / 1000u, &f1, &f2);
    rc = ebm_sx1262_calibrate_image(dev, f1, f2);
    if (rc != EBM_SX1262_OK) return rc;
    rc = ebm_sx1262_set_rf_freq(dev, freq_khz * 1000u);
    if (rc != EBM_SX1262_OK) return rc;
    u8 gain = 0x96u;
    rc = ebm_sx1262_write_reg(dev, EBM_SX1262_REG_RX_GAIN, &gain, 1u);
    if (rc != EBM_SX1262_OK) return rc;
    rc = ebm_sx1262_set_rx(dev, 0xFFFFFFu);
    if (rc != EBM_SX1262_OK) return rc;

    /* Counts whole milliseconds: the 32-bit cycle counter wraps after 17.9 s at 240 MHz. */
    const u32 ms = sx_ms_to_cyc(1u);
    u32 t0 = sx_now_cyc(), elapsed_ms = 0u;
    u32 r_sum = 0u, r_cnt = 0u;
    for (;;) {
        u32 d = (u32)(sx_now_cyc() - t0) / ms;
        t0 += d * ms;
        elapsed_ms += d;
        if (elapsed_ms >= dwell_ms) break;
        if (sx_read_dio1(dev)) out->dio1_seen = 1u;

        u8 gi_tx[4] = { EBM_SX1262_OP_GET_IRQ, 0u, 0u, 0u }, gi_rx[4] = { 0u, 0u, 0u, 0u };
        rc = ebm_sx1262_xfer(dev, gi_tx, gi_rx, 4u);
        if (rc != EBM_SX1262_OK) return rc;
        u16 flg = (u16)(((u32)gi_rx[2] << 8) | (u32)gi_rx[3]);
        if (flg) {
            if (flg & EBM_SX1262_IRQ_PREAMBLE)     out->preambles++;
            if (flg & EBM_SX1262_IRQ_HEADER_VALID) out->headers++;
            if (flg & EBM_SX1262_IRQ_HEADER_ERR)   out->header_err++;
            if (flg & EBM_SX1262_IRQ_CRC_ERR)      out->crc_err++;
            if (flg & EBM_SX1262_IRQ_RX_DONE) {
                out->rx_done++;
                u8 bs_tx[4] = { EBM_SX1262_OP_GET_RX_BUF_STATUS, 0u, 0u, 0u }, bs_rx[4] = { 0u, 0u, 0u, 0u };
                if (ebm_sx1262_xfer(dev, bs_tx, bs_rx, 4u) == EBM_SX1262_OK) {
                    out->last_pkt_len = bs_rx[2];
                    u32 n = bs_rx[2];
                    if (pkt_buf && pkt_cap > 0u && n > 0u) {
                        if (n > pkt_cap) n = pkt_cap;
                        if (n > 255u) n = 255u;
                        u8 rb_tx[260], rb_rx[260];
                        rb_tx[0] = EBM_SX1262_OP_READ_BUF;
                        rb_tx[1] = bs_rx[3];
                        rb_tx[2] = 0u;
                        for (u32 i = 0u; i < n; ++i) rb_tx[3u + i] = 0u;
                        if (ebm_sx1262_xfer(dev, rb_tx, rb_rx, 3u + n) == EBM_SX1262_OK) {
                            for (u32 i = 0u; i < n; ++i) pkt_buf[i] = rb_rx[3u + i];
                        }
                    }
                }
                u8 ps_tx[5] = { EBM_SX1262_OP_GET_PKT_STATUS, 0u, 0u, 0u, 0u }, ps_rx[5] = { 0u, 0u, 0u, 0u, 0u };
                if (ebm_sx1262_xfer(dev, ps_tx, ps_rx, 5u) == EBM_SX1262_OK) {
                    out->last_pkt_rssi_raw = ps_rx[2];
                    out->last_pkt_snr_q2 = (i8)ps_rx[3];
                }
            }
            (void)sx_cmd2(dev, EBM_SX1262_OP_CLEAR_IRQ, (u8)(flg >> 8), (u8)(flg & 0xffu));
        }

        u8 r = 0xffu;
        if (ebm_sx1262_get_rssi_inst(dev, &r) == EBM_SX1262_OK) {
            if (r < out->rssi_min_raw) out->rssi_min_raw = r;
            if (r > out->rssi_max_raw) out->rssi_max_raw = r;
            r_sum += (u32)r;
            r_cnt++;
        }
        sx_delay_us(2000u);
    }
    if (r_cnt > 0u) out->rssi_avg_raw = (u8)((r_sum + (r_cnt >> 1)) / r_cnt);

    u8 gs_tx[8] = { EBM_SX1262_OP_GET_STATS, 0u, 0u, 0u, 0u, 0u, 0u, 0u }, gs_rx[8] = { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u };
    if (ebm_sx1262_xfer(dev, gs_tx, gs_rx, 8u) == EBM_SX1262_OK) {
        out->stat_rx_ok   = (u16)(((u32)gs_rx[2] << 8) | (u32)gs_rx[3]);
        out->stat_crc_err = (u16)(((u32)gs_rx[4] << 8) | (u32)gs_rx[5]);
        out->stat_hdr_err = (u16)(((u32)gs_rx[6] << 8) | (u32)gs_rx[7]);
    }
    return ebm_sx1262_set_standby(dev, 0u);
}
