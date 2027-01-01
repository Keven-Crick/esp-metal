/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level I2C0 master driver for ESP32-S3 (0x60013000), ESP32-C3 (0x60013000),
 * and classic ESP32 LX6 (0x3FF53000). Fail-closed bounded timeouts on every bus wait. */
#include "i2c_master.h"
#include "gpio_hal.h"

int ebm_i2c_calc_timing(u32 src_hz, u32 bus_hz, ebm_i2c_timing_t *out)
{
    if (!out || src_hz < 1000000u || bus_hz < 10000u || bus_hz > 400000u) return 0;
    u32 half = src_hz / (2u * bus_hz);
    if (half < 20u || half > 511u) return 0;

    u32 wait_high = (half >= 40u) ? 10u : 4u;
    out->scl_low = half;
    out->scl_high = half - wait_high;
    out->scl_wait_high = wait_high;
    out->sda_hold = half / 4u;
    out->sda_sample = half / 2u;
    out->start_hold = half / 2u;
    out->rstart_setup = half / 2u;
    out->stop_hold = half / 2u;
    out->stop_setup = half / 2u;
    return 1;
}

u32 ebm_i2c_encode_cmd(int s3_c3_opcodes, ebm_i2c_op_t op,
                       int ack_val, int ack_exp, int ack_chk, u8 byte_num)
{
    static const u32 s3_map[5]  = { 6u, 1u, 3u, 2u, 4u };
    static const u32 lx6_map[5] = { 0u, 1u, 2u, 3u, 4u };
    u32 idx = ((u32)op <= 4u) ? (u32)op : 4u;
    u32 hw_op = s3_c3_opcodes ? s3_map[idx] : lx6_map[idx];
    u32 word = (hw_op << 11) | (u32)byte_num;
    if (ack_val) word |= EBM_BIT(10);
    if (ack_exp) word |= EBM_BIT(9);
    if (ack_chk) word |= EBM_BIT(8);
    return word;
}

#if !defined(EBM_HOST)

#if defined(LX6)
#define I2C0_BASE    0x3ff53000u
#define I2C_CLK_REG  0x3ff000c0u
#define I2C_RST_REG  0x3ff000c4u
#define I2C_SIG_SCL  29u
#define I2C_SIG_SDA  30u
#define I2C_IS_S3C3  0
#else
#define I2C0_BASE    0x60013000u
#define I2C_IS_S3C3  1
#if defined(S3)
#define I2C_CLK_REG  0x600c0018u
#define I2C_RST_REG  0x600c0020u
#define I2C_SIG_SCL  89u
#define I2C_SIG_SDA  90u
#else /* C3 */
#define I2C_CLK_REG  0x600c0010u
#define I2C_RST_REG  0x600c0018u
#define I2C_SIG_SCL  53u
#define I2C_SIG_SDA  54u
#endif
#endif

#define I2C0(off) EBM_REG(I2C0_BASE + (off))

/* Shared register offsets across S3, C3, and classic LX6 TRMs. */
#define REG_SCL_LOW       0x00u
#define REG_CTR           0x04u
#define REG_SR            0x08u
#define REG_TO            0x0cu
#define REG_FIFO_CONF     0x18u
#define REG_DATA          0x1cu
#define REG_INT_RAW       0x20u
#define REG_INT_CLR       0x24u
#define REG_SDA_HOLD      0x30u
#define REG_SDA_SAMPLE    0x34u
#define REG_SCL_HIGH      0x38u
#define REG_START_HOLD    0x40u
#define REG_RSTART_SETUP  0x44u
#define REG_STOP_HOLD     0x48u
#define REG_STOP_SETUP    0x4cu
#define REG_FILTER_CFG    0x50u
#define REG_CLK_CONF      0x54u /* S3/C3 CLK_CONF; LX6 SDA_FILTER_CFG */
#define REG_COMD0         0x58u

#define INT_END_DETECT    EBM_BIT(3)
#define INT_ARB_LOST      EBM_BIT(5)
#define INT_TRANS_DONE    EBM_BIT(7)
#define INT_TIME_OUT      EBM_BIT(8)
#define INT_NACK          EBM_BIT(10)
#if I2C_IS_S3C3
#define INT_SCL_ST_TO     (EBM_BIT(13) | EBM_BIT(14))
#else
#define INT_SCL_ST_TO     0u
#endif

static u32 g_i2c_sda;
static u32 g_i2c_scl;
static u32 g_i2c_hz;
static int g_i2c_ready;

static void i2c_update_cfg(void)
{
#if I2C_IS_S3C3
    I2C0(REG_CTR) |= EBM_BIT(11); /* I2C_CONF_UPGATE */
#endif
    ebm_memw();
}

static void i2c_reset_fifos(void)
{
    u32 fc = I2C0(REG_FIFO_CONF) & ~EBM_BIT(10); /* FIFO mode (NONFIFO_EN = 0) */
    I2C0(REG_FIFO_CONF) = fc | EBM_BIT(12) | EBM_BIT(13);
    ebm_memw();
    I2C0(REG_FIFO_CONF) = fc & ~(EBM_BIT(12) | EBM_BIT(13));
    ebm_memw();
}

int ebm_i2c_bus_recover(u32 pin_sda, u32 pin_scl)
{
    if (pin_sda > EBM_GPIO_MAX || pin_scl > EBM_GPIO_MAX || pin_sda == pin_scl) return 0;

    /* Put both pins in open-drain GPIO mode with pull-up + input enabled. */
    ebm_gpio_pad_cfg(pin_sda, 1, 1, 2u);
    ebm_gpio_pad_cfg(pin_scl, 1, 1, 2u);
    ebm_gpio_set_open_drain(pin_sda, 1);
    ebm_gpio_set_open_drain(pin_scl, 1);
    ebm_gpio_write(pin_sda, 1);
    ebm_gpio_write(pin_scl, 1);
    ebm_gpio_route_out(pin_sda, EBM_GPIO_SIMPLE, 1);
    ebm_gpio_route_out(pin_scl, EBM_GPIO_SIMPLE, 1);
    ebm_gpio_out_enable(pin_sda, 1);
    ebm_gpio_out_enable(pin_scl, 1);
    delay_us(10);

    /* Clock up to 9 SCL pulses while SDA is held low by a stuck slave. */
    for (u32 i = 0u; i < 9u; ++i) {
        if (ebm_gpio_read(pin_sda) && ebm_gpio_read(pin_scl)) break;
        ebm_gpio_write(pin_scl, 0);
        delay_us(5);
        ebm_gpio_write(pin_scl, 1);
        delay_us(5);
    }

    /* Emit clean STOP: SDA low -> SCL high -> SDA high. */
    ebm_gpio_write(pin_sda, 0);
    delay_us(5);
    ebm_gpio_write(pin_scl, 1);
    delay_us(5);
    ebm_gpio_write(pin_sda, 1);
    delay_us(10);

    return ebm_gpio_read(pin_sda) && ebm_gpio_read(pin_scl);
}

static ebm_i2c_err_t i2c_hw_configure(u32 pin_sda, u32 pin_scl, u32 bus_hz)
{
    u32 src_hz;
#if I2C_IS_S3C3
    src_hz = 40000000u; /* XTAL 40 MHz */
#else
    src_hz = (CPU_MHZ == 40) ? 40000000u : 80000000u; /* APB */
#endif
    ebm_i2c_timing_t tm;
    if (!ebm_i2c_calc_timing(src_hz, bus_hz, &tm)) return EBM_I2C_ERR_ARG;

    /* Reset and gate I2C0 peripheral clock (bit 7). */
    EBM_REG(I2C_CLK_REG) |= EBM_BIT(7);
    EBM_REG(I2C_RST_REG) |= EBM_BIT(7);
    ebm_memw();
    EBM_REG(I2C_RST_REG) &= ~EBM_BIT(7);
    ebm_memw();

    /* Configure open-drain bidirectional routing for SDA and SCL. */
    ebm_gpio_pad_cfg(pin_sda, 1, 1, 2u);
    ebm_gpio_pad_cfg(pin_scl, 1, 1, 2u);
    ebm_gpio_set_open_drain(pin_sda, 1);
    ebm_gpio_set_open_drain(pin_scl, 1);
    ebm_gpio_write(pin_sda, 1);
    ebm_gpio_write(pin_scl, 1);
    ebm_gpio_out_enable(pin_sda, 1);
    ebm_gpio_out_enable(pin_scl, 1);
    ebm_gpio_route_out(pin_sda, I2C_SIG_SDA, 1);
    ebm_gpio_route_out(pin_scl, I2C_SIG_SCL, 1);
    ebm_gpio_route_in(I2C_SIG_SDA, pin_sda);
    ebm_gpio_route_in(I2C_SIG_SCL, pin_scl);

    /* Master mode, open-drain outputs forced, MSB first. */
    I2C0(REG_CTR) = EBM_BIT(4) | EBM_BIT(1) | EBM_BIT(0);
#if I2C_IS_S3C3
    I2C0(REG_CLK_CONF) = EBM_BIT(21); /* SCLK_ACTIVE=1, SCLK_SEL=0 (XTAL), div=0 */
    I2C0(REG_SCL_LOW) = tm.scl_low;
    I2C0(REG_SCL_HIGH) = (tm.scl_wait_high << 9) | tm.scl_high;
    I2C0(REG_FILTER_CFG) = EBM_BIT(9) | EBM_BIT(8) | (7u << 4) | 7u; /* SDA/SCL 7-cycle filter */
    I2C0(REG_TO) = EBM_BIT(5) | 16u; /* TIME_OUT_EN | 2^16 XTAL cycles (~1.6 ms) */
#else
    I2C0(REG_SCL_LOW) = tm.scl_low;
    I2C0(REG_SCL_HIGH) = tm.scl_high;
    I2C0(REG_FILTER_CFG) = EBM_BIT(3) | 7u; /* SCL filter */
    I2C0(REG_CLK_CONF) = EBM_BIT(3) | 7u;   /* SDA filter */
    I2C0(REG_TO) = 0x10000u; /* ~0.8 ms at 80 MHz */
#endif
    I2C0(REG_SDA_HOLD) = tm.sda_hold;
    I2C0(REG_SDA_SAMPLE) = tm.sda_sample;
    I2C0(REG_START_HOLD) = tm.start_hold;
    I2C0(REG_RSTART_SETUP) = tm.rstart_setup;
    I2C0(REG_STOP_HOLD) = tm.stop_hold;
    I2C0(REG_STOP_SETUP) = tm.stop_setup;

    i2c_reset_fifos();
    I2C0(REG_INT_CLR) = 0xffffffffu;
    i2c_update_cfg();
    return EBM_I2C_OK;
}

ebm_i2c_err_t ebm_i2c_init(u32 pin_sda, u32 pin_scl, u32 bus_hz)
{
    if (pin_sda > EBM_GPIO_MAX || pin_scl > EBM_GPIO_MAX || pin_sda == pin_scl) {
        return EBM_I2C_ERR_ARG;
    }
    g_i2c_sda = pin_sda;
    g_i2c_scl = pin_scl;
    g_i2c_hz = bus_hz;
    (void)ebm_i2c_bus_recover(pin_sda, pin_scl);
    ebm_i2c_err_t err = i2c_hw_configure(pin_sda, pin_scl, bus_hz);
    g_i2c_ready = (err == EBM_I2C_OK);
    return err;
}

static void i2c_wait_bus_idle(u32 max_us)
{
    u32 t0 = cycles();
    u32 limit = max_us * (u32)CPU_MHZ;
    while ((I2C0(REG_SR) & EBM_BIT(4)) && (u32)(cycles() - t0) < limit) {}
}

static ebm_i2c_err_t i2c_prepare_txn(void)
{
    if (I2C0(REG_SR) & EBM_BIT(4)) {
        i2c_wait_bus_idle(500u);
        if (I2C0(REG_SR) & EBM_BIT(4)) {
            i2c_hw_configure(g_i2c_sda, g_i2c_scl, g_i2c_hz);
            if (I2C0(REG_SR) & EBM_BIT(4)) return EBM_I2C_ERR_BUSY;
        }
    }
    i2c_reset_fifos();
    I2C0(REG_INT_CLR) = 0xffffffffu;
    ebm_memw();
    return EBM_I2C_OK;
}

static ebm_i2c_err_t i2c_exec_and_wait(u32 timeout_us)
{
    I2C0(REG_INT_CLR) = 0xffffffffu;
    i2c_update_cfg();
    I2C0(REG_CTR) |= EBM_BIT(5); /* I2C_TRANS_START */

    u32 t0 = cycles();
    u32 limit = timeout_us * (u32)CPU_MHZ;
    for (;;) {
        u32 raw = I2C0(REG_INT_RAW);
        if (raw & INT_NACK) {
            /* Let any in-flight hardware STOP settle, then hard-reset I2C0 FSM so
             * trailing TRANS_COMPLETE interrupts never leak into the next transaction. */
            i2c_wait_bus_idle(300u);
            i2c_hw_configure(g_i2c_sda, g_i2c_scl, g_i2c_hz);
            I2C0(REG_INT_CLR) = 0xffffffffu;
            return EBM_I2C_ERR_NACK;
        }
        if (raw & INT_ARB_LOST) {
            I2C0(REG_INT_CLR) = 0xffffffffu;
            i2c_hw_configure(g_i2c_sda, g_i2c_scl, g_i2c_hz);
            return EBM_I2C_ERR_ARB;
        }
        if (raw & (INT_TIME_OUT | INT_SCL_ST_TO)) {
            I2C0(REG_INT_CLR) = 0xffffffffu;
            i2c_hw_configure(g_i2c_sda, g_i2c_scl, g_i2c_hz);
            return EBM_I2C_ERR_TIMEOUT;
        }
        if (raw & (INT_TRANS_DONE | INT_END_DETECT)) {
            i2c_wait_bus_idle(300u);
            I2C0(REG_INT_CLR) = 0xffffffffu;
            return EBM_I2C_OK;
        }
        if ((u32)(cycles() - t0) >= limit) {
            /* Fail closed: reset controller to clear any wedged FSM. */
            i2c_hw_configure(g_i2c_sda, g_i2c_scl, g_i2c_hz);
            return EBM_I2C_ERR_TIMEOUT;
        }
    }
}

ebm_i2c_err_t ebm_i2c_probe(u8 addr7)
{
    if (!g_i2c_ready || addr7 < 0x08u || addr7 > 0x77u) return EBM_I2C_ERR_ARG;
    ebm_i2c_err_t prep = i2c_prepare_txn();
    if (prep != EBM_I2C_OK) return prep;
    I2C0(REG_DATA) = (u32)(addr7 << 1);
    I2C0(REG_COMD0 + 0u) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_RSTART, 0, 0, 0, 0u);
    I2C0(REG_COMD0 + 4u) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_WRITE,  0, 0, 1, 1u);
    I2C0(REG_COMD0 + 8u) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_STOP,   0, 0, 0, 0u);
    return i2c_exec_and_wait(3000u);
}

ebm_i2c_err_t ebm_i2c_write(u8 addr7, const u8 *tx, u32 tx_len)
{
    /* Bounded single-FIFO transaction (1 addr + up to 31 payload bytes). */
    if (!g_i2c_ready || addr7 > 0x7fu || tx_len > 31u || (tx_len > 0u && !tx)) {
        return EBM_I2C_ERR_ARG;
    }
    ebm_i2c_err_t prep = i2c_prepare_txn();
    if (prep != EBM_I2C_OK) return prep;
    I2C0(REG_DATA) = (u32)(addr7 << 1);
    for (u32 i = 0u; i < tx_len; ++i) {
        I2C0(REG_DATA) = (u32)tx[i];
    }
    I2C0(REG_COMD0 + 0u) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_RSTART, 0, 0, 0, 0u);
    I2C0(REG_COMD0 + 4u) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_WRITE,  0, 0, 1, (u8)(1u + tx_len));
    I2C0(REG_COMD0 + 8u) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_STOP,   0, 0, 0, 0u);
    return i2c_exec_and_wait(10000u);
}

ebm_i2c_err_t ebm_i2c_read(u8 addr7, u8 *rx, u32 rx_len)
{
    if (!g_i2c_ready || addr7 > 0x7fu || !rx || rx_len == 0u || rx_len > 31u) {
        return EBM_I2C_ERR_ARG;
    }
    ebm_i2c_err_t prep = i2c_prepare_txn();
    if (prep != EBM_I2C_OK) return prep;
    I2C0(REG_DATA) = (u32)((addr7 << 1) | 1u);
    u32 idx = 0u;
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_RSTART, 0, 0, 0, 0u);
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_WRITE,  0, 0, 1, 1u);
    if (rx_len > 1u) {
        I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_READ, 0, 0, 0, (u8)(rx_len - 1u));
    }
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_READ,   1, 0, 0, 1u); /* NACK last */
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_STOP,   0, 0, 0, 0u);

    ebm_i2c_err_t err = i2c_exec_and_wait(10000u);
    if (err != EBM_I2C_OK) return err;
    for (u32 i = 0u; i < rx_len; ++i) {
        rx[i] = (u8)(I2C0(REG_DATA) & 0xffu);
    }
    return EBM_I2C_OK;
}

ebm_i2c_err_t ebm_i2c_write_read(u8 addr7, const u8 *tx, u32 tx_len, u8 *rx, u32 rx_len)
{
    if (!g_i2c_ready || addr7 > 0x7fu || !tx || tx_len == 0u || tx_len > 30u ||
        !rx || rx_len == 0u || rx_len > 31u) {
        return EBM_I2C_ERR_ARG;
    }
    ebm_i2c_err_t prep = i2c_prepare_txn();
    if (prep != EBM_I2C_OK) return prep;
    I2C0(REG_DATA) = (u32)(addr7 << 1);
    for (u32 i = 0u; i < tx_len; ++i) {
        I2C0(REG_DATA) = (u32)tx[i];
    }
    I2C0(REG_DATA) = (u32)((addr7 << 1) | 1u);

    u32 idx = 0u;
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_RSTART, 0, 0, 0, 0u);
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_WRITE,  0, 0, 1, (u8)(1u + tx_len));
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_RSTART, 0, 0, 0, 0u);
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_WRITE,  0, 0, 1, 1u);
    if (rx_len > 1u) {
        I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_READ, 0, 0, 0, (u8)(rx_len - 1u));
    }
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_READ,   1, 0, 0, 1u);
    I2C0(REG_COMD0 + 4u * idx++) = ebm_i2c_encode_cmd(I2C_IS_S3C3, EBM_I2C_OP_STOP,   0, 0, 0, 0u);

    ebm_i2c_err_t err = i2c_exec_and_wait(10000u);
    if (err != EBM_I2C_OK) return err;
    for (u32 i = 0u; i < rx_len; ++i) {
        rx[i] = (u8)(I2C0(REG_DATA) & 0xffu);
    }
    return EBM_I2C_OK;
}

u32 ebm_i2c_scan(u32 found_bitmap[4])
{
    u32 count = 0u;
    for (u32 i = 0u; i < 4u; ++i) found_bitmap[i] = 0u;
    if (!g_i2c_ready) return 0u;
    for (u8 a = 0x08u; a <= 0x77u; ++a) {
        if (ebm_i2c_probe(a) == EBM_I2C_OK) {
            found_bitmap[a >> 5] |= EBM_BIT(a & 31u);
            count++;
        }
    }
    return count;
}

#else

int ebm_i2c_bus_recover(u32 pin_sda, u32 pin_scl) { (void)pin_sda; (void)pin_scl; return 0; }
ebm_i2c_err_t ebm_i2c_init(u32 pin_sda, u32 pin_scl, u32 bus_hz)
{ (void)pin_sda; (void)pin_scl; (void)bus_hz; return EBM_I2C_ERR_ARG; }
ebm_i2c_err_t ebm_i2c_probe(u8 addr7) { (void)addr7; return EBM_I2C_ERR_ARG; }
ebm_i2c_err_t ebm_i2c_write(u8 addr7, const u8 *tx, u32 tx_len)
{ (void)addr7; (void)tx; (void)tx_len; return EBM_I2C_ERR_ARG; }
ebm_i2c_err_t ebm_i2c_read(u8 addr7, u8 *rx, u32 rx_len)
{ (void)addr7; (void)rx; (void)rx_len; return EBM_I2C_ERR_ARG; }
ebm_i2c_err_t ebm_i2c_write_read(u8 addr7, const u8 *tx, u32 tx_len, u8 *rx, u32 rx_len)
{ (void)addr7; (void)tx; (void)tx_len; (void)rx; (void)rx_len; return EBM_I2C_ERR_ARG; }
u32 ebm_i2c_scan(u32 found_bitmap[4])
{ for (u32 i = 0u; i < 4u; ++i) found_bitmap[i] = 0u; return 0u; }

#endif
