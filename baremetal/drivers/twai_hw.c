/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level TWAI (CAN 2.0B, 0x6002B000) controller driver for ESP32-S3 and ESP32-C3.
 * Uses hardware SELF_TEST_MODE (MOD.STM=1) + SELF_RX_REQ (CMD.SRR=1) over internal
 * GPIO-matrix loopback (0 external transceiver). */
#include "twai_hw.h"
#include "gpio_hal.h"

void ebm_twai_format_buf(const ebm_twai_frame_t *f, u8 buf[13])
{
    for (u32 i = 0u; i < 13u; ++i) buf[i] = 0u;
    u8 dlc = (f->dlc > 8u) ? 8u : f->dlc;
    buf[0] = (u8)((f->is_ext ? 0x80u : 0x00u) | (f->is_rtr ? 0x40u : 0x00u) | (dlc & 0x0fu));
    if (f->is_ext) {
        u32 id = f->id & 0x1fffffffu;
        buf[1] = (u8)((id >> 21) & 0xffu);
        buf[2] = (u8)((id >> 13) & 0xffu);
        buf[3] = (u8)((id >> 5)  & 0xffu);
        buf[4] = (u8)((id & 0x1fu) << 3);
        for (u32 i = 0u; i < dlc; ++i) buf[5u + i] = f->data[i];
    } else {
        u32 id = f->id & 0x7ffu;
        buf[1] = (u8)((id >> 3) & 0xffu);
        buf[2] = (u8)((id & 0x07u) << 5);
        for (u32 i = 0u; i < dlc; ++i) buf[3u + i] = f->data[i];
    }
}

void ebm_twai_parse_buf(const u8 buf[13], ebm_twai_frame_t *f)
{
    f->dlc = (u8)(buf[0] & 0x0fu);
    if (f->dlc > 8u) f->dlc = 8u;
    f->is_rtr = (u8)((buf[0] >> 6) & 1u);
    f->is_ext = (u8)((buf[0] >> 7) & 1u);
    for (u32 i = 0u; i < 8u; ++i) f->data[i] = 0u;
    if (f->is_ext) {
        f->id = (((u32)buf[1] << 21) | ((u32)buf[2] << 13) |
                 ((u32)buf[3] << 5)  | ((u32)buf[4] >> 3)) & 0x1fffffffu;
        for (u32 i = 0u; i < f->dlc; ++i) f->data[i] = buf[5u + i];
    } else {
        f->id = (((u32)buf[1] << 3) | ((u32)buf[2] >> 5)) & 0x7ffu;
        for (u32 i = 0u; i < f->dlc; ++i) f->data[i] = buf[3u + i];
    }
}

int ebm_twai_single_filter_match_std(u32 id, u8 rtr, const u8 acr[4], const u8 amr[4])
{
    u8 b0 = (u8)((id >> 3) & 0xffu);
    u8 b1 = (u8)(((id & 0x07u) << 5) | ((rtr & 1u) << 4));
    if (((b0 ^ acr[0]) & (u8)(~amr[0])) != 0u) return 0;
    if (((b1 ^ acr[1]) & (u8)(~amr[1]) & 0xf0u) != 0u) return 0;
    return 1;
}

static inline u32 pack_be32(const u8 *p)
{
    return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | (u32)p[3];
}

#if !defined(EBM_HOST) && (defined(S3) || defined(C3))

#define TWAI_BASE        0x6002b000u
#define TWAI_REG(off)    EBM_REG(TWAI_BASE + (off))

#if defined(S3)
#define TWAI_SYS_CLK0    0x600c0018u
#define TWAI_SYS_RST0    0x600c0020u
#define TWAI_SIG_TX      116u
#define TWAI_SIG_RX      116u
#else /* C3 */
#define TWAI_SYS_CLK0    0x600c0010u
#define TWAI_SYS_RST0    0x600c0018u
#define TWAI_SIG_TX      74u
#define TWAI_SIG_RX      74u
#endif

/* TWAI register offsets (identical on ESP32-S3 and ESP32-C3) */
#define TW_MODE          TWAI_REG(0x00u)
#define TW_CMD           TWAI_REG(0x04u)
#define TW_STATUS        TWAI_REG(0x08u)
#define TW_INT_RAW       TWAI_REG(0x0cu)
#define TW_INT_ENA       TWAI_REG(0x10u)
#define TW_BTR0          TWAI_REG(0x18u)
#define TW_BTR1          TWAI_REG(0x1cu)
#define TW_EWL           TWAI_REG(0x34u)
#define TW_RX_ERR        TWAI_REG(0x38u)
#define TW_TX_ERR        TWAI_REG(0x3cu)
#define TW_BUF(i)        TWAI_REG(0x40u + 4u * (i))
#define TW_RX_CNT        TWAI_REG(0x74u)
#define TW_CDR           TWAI_REG(0x7cu)

static void twai_hw_config(u32 kbps, const u8 acr[4], const u8 amr[4])
{
    /* Hard-reset TWAI peripheral cleanly */
    EBM_REG(TWAI_SYS_CLK0) |= EBM_BIT(19);
    EBM_REG(TWAI_SYS_RST0) |= EBM_BIT(19);
    ebm_memw();
    EBM_REG(TWAI_SYS_RST0) &= ~EBM_BIT(19);
    ebm_memw();

    /* Enter Reset Mode (RM=1) + Single Acceptance Filter Mode (AFM=1) */
    TW_MODE = EBM_BIT(0) | EBM_BIT(3);
    ebm_memw();

    /* Disable CLKOUT (CO=1) and all IRQ enables (we poll status cleanly) */
    TW_CDR = EBM_BIT(8);
    TW_INT_ENA = 0u;
    (void)TW_INT_RAW;

    /* APB_CLK = 80 MHz:
     *   500 kbps: brp=8 (BRP_reg=3), TSEG1=15 (reg=14), TSEG2=4 (reg=3), SJW=3 (reg=2) -> 80M/(8*20)=500k
     *   1 Mbps  : brp=4 (BRP_reg=1), TSEG1=15 (reg=14), TSEG2=4 (reg=3), SJW=3 (reg=2) -> 80M/(4*20)=1M */
    u32 brp_reg = (kbps >= 1000u) ? 1u : 3u;
    TW_BTR0 = (2u << 14) | brp_reg;
    TW_BTR1 = (3u << 4) | 14u; /* SAM=0, TSEG2=4, TSEG1=15 (80% sample point) */

    TW_EWL = 96u;
    TW_RX_ERR = 0u;
    TW_TX_ERR = 0u;

    for (u32 i = 0u; i < 4u; ++i) {
        TW_BUF(i)      = acr[i];
        TW_BUF(4u + i) = amr[i];
    }

    /* Exit Reset Mode directly into SELF_TEST_MODE (STM=1) + Single Filter (AFM=1) */
    TW_MODE = EBM_BIT(2) | EBM_BIT(3);
    ebm_memw();
    delay_us(200u);
}

static int twai_self_xfer(const ebm_twai_frame_t *tx, int expect_rx,
                          ebm_twai_frame_t *rx, u32 *out_rx_cnt)
{
    u8 tbuf[13], rbuf[13];
    ebm_twai_format_buf(tx, tbuf);

    /* Wait for TX buffer free (TBS=BIT(2)) */
    u32 t0 = cycles();
    while (!(TW_STATUS & EBM_BIT(2))) {
        if ((u32)(cycles() - t0) > 20000u * (u32)CPU_MHZ) return 0;
    }

    for (u32 i = 0u; i < 13u; ++i) TW_BUF(i) = tbuf[i];
    ebm_memw();

    /* Trigger Self Reception Request (CMD.SRR = BIT(4)) */
    TW_CMD = EBM_BIT(4);
    ebm_memw();

    /* Wait for Transmission Complete (TCS=BIT(3)) and TX idle */
    t0 = cycles();
    while ((TW_STATUS & (EBM_BIT(3) | EBM_BIT(2))) != (EBM_BIT(3) | EBM_BIT(2))) {
        if ((u32)(cycles() - t0) > 50000u * (u32)CPU_MHZ) return 0;
    }

    /* Give RX FIFO 200 us to latch (frame already completed on bus) */
    delay_us(200u);
    u32 cnt = TW_RX_CNT & 0x7fu;
    if (out_rx_cnt) *out_rx_cnt = cnt;

    if (!expect_rx) {
        return (cnt == 0u && !(TW_STATUS & EBM_BIT(0))) ? 1 : 0;
    }
    if (cnt == 0u || !(TW_STATUS & EBM_BIT(0))) return 0;

    for (u32 i = 0u; i < 13u; ++i) rbuf[i] = (u8)(TW_BUF(i) & 0xffu);
    TW_CMD = EBM_BIT(2); /* Release Receive Buffer (RRB) */
    ebm_memw();
    if (rx) ebm_twai_parse_buf(rbuf, rx);
    return 1;
}

static int twai_run_rate(u32 kbps, ebm_twai_rate_res_t *r)
{
    r->kbps = kbps;
    r->std_ok = 0; r->std_rx_id = 0u; r->std_rx_dlc = 0u; r->std_rx_w0 = 0u; r->std_rx_w1 = 0u;
    r->ext_ok = 0; r->ext_rx_id = 0u; r->ext_rx_dlc = 0u; r->ext_rx_w0 = 0u; r->ext_rx_w1 = 0u;
    r->tx_err_cnt = 255u; r->rx_err_cnt = 255u;
    r->filt_rej_ok = 0; r->filt_rej_cnt = 99u;
    r->filt_pass_ok = 0; r->filt_pass_id = 0u;
    r->all_ok = 0;

    static const u8 acr_all[4] = { 0x00u, 0x00u, 0x00u, 0x00u };
    static const u8 amr_all[4] = { 0xffu, 0xffu, 0xffu, 0xffu };
    twai_hw_config(kbps, acr_all, amr_all);

    /* 1. Standard 11-bit CAN 2.0B frame: ID=0x321, DLC=8, 11 22 33 44 55 66 77 88 */
    ebm_twai_frame_t f_std = {
        0x321u, 8u, 0u, 0u, { 0x11u,0x22u,0x33u,0x44u,0x55u,0x66u,0x77u,0x88u }
    };
    ebm_twai_frame_t rx;
    u32 rxc = 0u;
    if (twai_self_xfer(&f_std, 1, &rx, &rxc)) {
        r->std_rx_id = rx.id;
        r->std_rx_dlc = rx.dlc;
        r->std_rx_w0 = pack_be32(rx.data);
        r->std_rx_w1 = pack_be32(rx.data + 4u);
        int match = (rx.is_ext == 0u && rx.is_rtr == 0u && rx.id == 0x321u && rx.dlc == 8u &&
                     r->std_rx_w0 == 0x11223344u && r->std_rx_w1 == 0x55667788u);
        r->std_ok = match ? 1 : 0;
    }

    /* 2. Extended 29-bit CAN 2.0B frame: ID=0x18DAF110, DLC=8, DE AD BE EF CA FE BA BE */
    ebm_twai_frame_t f_ext = {
        0x18daf110u, 8u, 1u, 0u, { 0xdeu,0xadu,0xbeu,0xefu,0xcau,0xfeu,0xbau,0xbeu }
    };
    if (twai_self_xfer(&f_ext, 1, &rx, &rxc)) {
        r->ext_rx_id = rx.id;
        r->ext_rx_dlc = rx.dlc;
        r->ext_rx_w0 = pack_be32(rx.data);
        r->ext_rx_w1 = pack_be32(rx.data + 4u);
        int match = (rx.is_ext == 1u && rx.is_rtr == 0u && rx.id == 0x18daf110u && rx.dlc == 8u &&
                     r->ext_rx_w0 == 0xdeadbeefu && r->ext_rx_w1 == 0xcafebabeu);
        r->ext_ok = match ? 1 : 0;
    }

    r->tx_err_cnt = TW_TX_ERR & 0xffu;
    r->rx_err_cnt = TW_RX_ERR & 0xffu;

    /* 3. Fail-closed Hardware Acceptance-Filter Negative Control:
     *    Accept ONLY Std ID 0x321 (RTR=0), transmit 0x322 -> RX_MSG_CNT MUST stay 0,
     *    then transmit 0x321 under the exact same filter -> MUST pass cleanly! */
    static const u8 acr_321[4] = { 0x64u, 0x20u, 0x00u, 0x00u }; /* 0x321 >> 3 = 0x64, (1<<5)=0x20 */
    static const u8 amr_321[4] = { 0x00u, 0x0fu, 0xffu, 0xffu }; /* match all 11 ID bits + RTR */
    twai_hw_config(kbps, acr_321, amr_321);

    ebm_twai_frame_t f_rej = {
        0x322u, 8u, 0u, 0u, { 0xaau,0x55u,0xaau,0x55u,0x12u,0x34u,0x56u,0x78u }
    };
    u32 rej_cnt = 99u;
    r->filt_rej_ok  = twai_self_xfer(&f_rej, 0, NULL, &rej_cnt);
    r->filt_rej_cnt = rej_cnt;

    if (twai_self_xfer(&f_std, 1, &rx, &rxc)) {
        r->filt_pass_id = rx.id;
        r->filt_pass_ok = (rx.is_ext == 0u && rx.id == 0x321u && rx.dlc == 8u &&
                           pack_be32(rx.data) == 0x11223344u &&
                           pack_be32(rx.data + 4u) == 0x55667788u) ? 1 : 0;
    }

    r->tx_err_cnt |= (TW_TX_ERR & 0xffu);
    r->rx_err_cnt |= (TW_RX_ERR & 0xffu);

    r->all_ok = (r->std_ok && r->ext_ok && r->tx_err_cnt == 0u && r->rx_err_cnt == 0u &&
                 r->filt_rej_ok && r->filt_rej_cnt == 0u && r->filt_pass_ok) ? 1 : 0;
    return r->all_ok;
}

int ebm_twai_run_suite(u32 pin, ebm_twai_suite_t *res)
{
    if (!res || pin > EBM_GPIO_MAX) return 0;

    u32 pad_addr = ebm_iomux_reg_addr(pin);
    u32 sv_pad = EBM_REG(pad_addr);
    u32 sv_out = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin);
    u32 sv_in  = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * TWAI_SIG_RX);

    /* Route TWAI TX -> GPIO pad (recessive pull-up + input enabled) -> TWAI RX internally. */
    ebm_gpio_pad_cfg(pin, 1, 1, 2u);
    ebm_gpio_set_open_drain(pin, 0);
    ebm_gpio_route_out(pin, TWAI_SIG_TX, 1);
    ebm_gpio_out_enable(pin, 1);
    ebm_gpio_route_in(TWAI_SIG_RX, pin);
    ebm_memw();
    delay_us(200u);

    int ok500 = twai_run_rate(500u, &res->r500k);
    int ok1m  = twai_run_rate(1000u, &res->r1m);

    /* Put TWAI back in Reset Mode and restore GPIO cleanly. */
    TW_MODE = EBM_BIT(0);
    ebm_gpio_out_enable(pin, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin) = sv_out;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * TWAI_SIG_RX) = sv_in;
    EBM_REG(pad_addr) = sv_pad;
    ebm_memw();

    res->all_ok = (ok500 && ok1m) ? 1 : 0;
    return res->all_ok;
}

#else

int ebm_twai_run_suite(u32 pin, ebm_twai_suite_t *res)
{
    (void)pin;
    if (res) res->all_ok = 0;
    return 0;
}

#endif
