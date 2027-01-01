/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level RMT (0x60016000) TX+RX pulse/protocol engine for ESP32-S3 and ESP32-C3. */
#include "rmt_hw.h"
#include "gpio_hal.h"

u32 ebm_rmt_nec_encode(u32 payload, u32 *out_syms, u32 max_syms)
{
    if (!out_syms || max_syms < 34u) return 0u;
    /* Lead pulse: 9000 us mark + 4500 us space (at 1 MHz = 1 us/tick). */
    out_syms[0] = ebm_rmt_sym(9000u, 1u, 4500u, 0u);
    /* 32 data bits MSB-first: 560 us mark + (1690 us space for '1' | 560 us space for '0'). */
    for (u32 i = 0u; i < 32u; ++i) {
        u32 bit = (payload >> (31u - i)) & 1u;
        out_syms[1u + i] = ebm_rmt_sym(560u, 1u, bit ? 1690u : 560u, 0u);
    }
    /* Trailing 560 us stop mark followed by idle low (duration1 = 0). */
    out_syms[33] = ebm_rmt_sym(560u, 1u, 0u, 0u);
    return 34u;
}

int ebm_rmt_nec_decode(const u32 *rx_syms, u32 n_rx, ebm_nec_result_t *res)
{
    if (!rx_syms || !res || n_rx < 34u) return 0;
    res->payload = 0u;
    res->lead_h = ebm_rmt_dur0(rx_syms[0]);
    res->lead_l = ebm_rmt_dur1(rx_syms[0]);
    res->b0_l_min = 0xffffu; res->b0_l_max = 0u;
    res->b1_l_min = 0xffffu; res->b1_l_max = 0u;
    res->mark_min = 0xffffu; res->mark_max = 0u;
    res->rx_syms = n_rx;
    res->checksum_ok = 0;

    if (ebm_rmt_lvl0(rx_syms[0]) != 1u || ebm_rmt_lvl1(rx_syms[0]) != 0u) return 0;
    if (res->lead_h < 8500u || res->lead_h > 9500u) return 0;
    if (res->lead_l < 4000u || res->lead_l > 5000u) return 0;

    u32 val = 0u;
    for (u32 i = 0u; i < 32u; ++i) {
        u32 w = rx_syms[1u + i];
        u32 d0 = ebm_rmt_dur0(w);
        u32 d1 = ebm_rmt_dur1(w);
        if (ebm_rmt_lvl0(w) != 1u || ebm_rmt_lvl1(w) != 0u) return 0;
        if (d0 < 400u || d0 > 720u) return 0;
        if (d0 < res->mark_min) res->mark_min = d0;
        if (d0 > res->mark_max) res->mark_max = d0;

        val <<= 1;
        if (d1 >= 380u && d1 <= 760u) {
            if (d1 < res->b0_l_min) res->b0_l_min = d1;
            if (d1 > res->b0_l_max) res->b0_l_max = d1;
        } else if (d1 >= 1450u && d1 <= 1950u) {
            val |= 1u;
            if (d1 < res->b1_l_min) res->b1_l_min = d1;
            if (d1 > res->b1_l_max) res->b1_l_max = d1;
        } else {
            return 0;
        }
    }

    /* Validate trailing stop mark. */
    u32 stop_d0 = ebm_rmt_dur0(rx_syms[33]);
    if (ebm_rmt_lvl0(rx_syms[33]) != 1u || stop_d0 < 400u || stop_d0 > 720u) return 0;

    res->payload = val;
    u32 b3 = (val >> 24) & 0xffu;
    u32 b2 = (val >> 16) & 0xffu;
    u32 b1 = (val >> 8)  & 0xffu;
    u32 b0 = val & 0xffu;
    res->checksum_ok = (((b3 ^ b2) == 0xffu) && ((b1 ^ b0) == 0xffu)) ? 1 : 0;
    return res->checksum_ok;
}

u32 ebm_rmt_ws2812_encode(u32 rgb24, u32 t0h, u32 t0l, u32 t1h, u32 t1l,
                          u32 *out_syms, u32 max_syms)
{
    if (!out_syms || max_syms < 24u) return 0u;
    for (u32 i = 0u; i < 24u; ++i) {
        u32 bit = (rgb24 >> (23u - i)) & 1u;
        out_syms[i] = bit ? ebm_rmt_sym(t1h, 1u, t1l, 0u)
                          : ebm_rmt_sym(t0h, 1u, t0l, 0u);
    }
    return 24u;
}

int ebm_rmt_ws2812_decode(const u32 *rx_syms, u32 n_rx, u32 high_thr,
                          ebm_ws2812_result_t *res)
{
    if (!rx_syms || !res || n_rx != 24u || high_thr == 0u) return 0;
    res->rgb24 = 0u;
    res->t0h_min = 0xffffu; res->t0h_max = 0u;
    res->t0l_min = 0xffffu; res->t0l_max = 0u;
    res->t1h_min = 0xffffu; res->t1h_max = 0u;
    res->t1l_min = 0xffffu; res->t1l_max = 0u;
    res->rx_syms = n_rx;

    u32 val = 0u;
    for (u32 i = 0u; i < 24u; ++i) {
        u32 w = rx_syms[i];
        u32 d0 = ebm_rmt_dur0(w);
        u32 d1 = ebm_rmt_dur1(w);
        if (ebm_rmt_lvl0(w) != 1u || d0 == 0u) return 0;
        if (i < 23u && (ebm_rmt_lvl1(w) != 0u || d1 == 0u)) return 0;
        val <<= 1;
        if (d0 >= high_thr) {
            val |= 1u;
            if (d0 < res->t1h_min) res->t1h_min = d0;
            if (d0 > res->t1h_max) res->t1h_max = d0;
            if (i < 23u) {
                if (d1 < res->t1l_min) res->t1l_min = d1;
                if (d1 > res->t1l_max) res->t1l_max = d1;
            }
        } else {
            if (d0 < res->t0h_min) res->t0h_min = d0;
            if (d0 > res->t0h_max) res->t0h_max = d0;
            if (i < 23u) {
                if (d1 < res->t0l_min) res->t0l_min = d1;
                if (d1 > res->t0l_max) res->t0l_max = d1;
            }
        }
    }
    res->rgb24 = val;
    return 1;
}

#if !defined(EBM_HOST) && (defined(S3) || defined(C3))

#define RMT_BASE          0x60016000u
#define RMT_REG(off)      EBM_REG(RMT_BASE + (off))

#if defined(S3)
#define RMT_SYS_CLK_EN0   0x600c0018u
#define RMT_SYS_RST_EN0   0x600c0020u
#define RMT_SIG_OUT0      81u
#define RMT_SIG_IN0       81u
#define RMT_TX_CONF0      RMT_REG(0x20u)
#define RMT_RX_CONF0      RMT_REG(0x30u)
#define RMT_RX_CONF1      RMT_REG(0x34u)
#define RMT_TX_STATUS     RMT_REG(0x50u)
#define RMT_RX_STATUS     RMT_REG(0x60u)
#define RMT_INT_RAW       RMT_REG(0x70u)
#define RMT_INT_CLR       RMT_REG(0x7cu)
#define RMT_SYS_CONF      RMT_REG(0xc0u)
#define RMT_TX_END_BIT    EBM_BIT(0)
#define RMT_TX_ERR_BIT    EBM_BIT(4)
#define RMT_RX_END_BIT    EBM_BIT(16)
#define RMT_RX_ERR_BIT    EBM_BIT(20)
#define RMT_RX_MSIZE_SH   24u
#define RMT_RX_WADDR_MSK  0x3ffu
#define RMT_RX_BASE_WORD  192u
#define RMT_TX_RAM(i)     EBM_REG(0x60016800u + 4u * (i))
#define RMT_RX_RAM(i)     EBM_REG(0x60016800u + 4u * (192u + (i)))
#else /* C3 */
#define RMT_SYS_CLK_EN0   0x600c0010u
#define RMT_SYS_RST_EN0   0x600c0018u
#define RMT_SIG_OUT0      51u
#define RMT_SIG_IN0       51u
#define RMT_TX_CONF0      RMT_REG(0x10u)
#define RMT_RX_CONF0      RMT_REG(0x18u)
#define RMT_RX_CONF1      RMT_REG(0x1cu)
#define RMT_TX_STATUS     RMT_REG(0x28u)
#define RMT_RX_STATUS     RMT_REG(0x30u)
#define RMT_INT_RAW       RMT_REG(0x38u)
#define RMT_INT_CLR       RMT_REG(0x44u)
#define RMT_SYS_CONF      RMT_REG(0x68u)
#define RMT_TX_END_BIT    EBM_BIT(0)
#define RMT_TX_ERR_BIT    EBM_BIT(4)
#define RMT_RX_END_BIT    EBM_BIT(2)
#define RMT_RX_ERR_BIT    EBM_BIT(6)
#define RMT_RX_MSIZE_SH   23u
#define RMT_RX_WADDR_MSK  0x1ffu
#define RMT_RX_BASE_WORD  96u
#define RMT_TX_RAM(i)     EBM_REG(0x60016400u + 4u * (i))
#define RMT_RX_RAM(i)     EBM_REG(0x60016400u + 4u * (96u + (i)))
#endif

int ebm_rmt_loopback_xfer(u32 pin, u32 div_cnt, u32 idle_thres,
                          const u32 *tx_syms, u32 n_tx,
                          u32 *rx_syms, u32 max_rx, u32 *out_rx_cnt,
                          u32 *out_int_raw, int mute_tx, u32 mute_wait_us)
{
    if (out_rx_cnt) *out_rx_cnt = 0u;
    if (out_int_raw) *out_int_raw = 0u;
    if (pin > EBM_GPIO_MAX || div_cnt == 0u || div_cnt > 255u || idle_thres == 0u || idle_thres > 0x7fffu) {
        return 0;
    }
    if (!mute_tx && (!tx_syms || n_tx == 0u || n_tx > 47u)) return 0;

    /* Save pad & GPIO routing state before loopback. */
    u32 pad_addr = ebm_iomux_reg_addr(pin);
    u32 sv_pad = EBM_REG(pad_addr);
    u32 sv_out = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin);
    u32 sv_in  = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * RMT_SIG_IN0);

    /* Enable & hard-reset RMT peripheral cleanly so every transfer starts from known state. */
    EBM_REG(RMT_SYS_CLK_EN0) |= EBM_BIT(9);
    EBM_REG(RMT_SYS_RST_EN0) |= EBM_BIT(9);
    ebm_memw();
    EBM_REG(RMT_SYS_RST_EN0) &= ~EBM_BIT(9);
    ebm_memw();

    /* Configure RMT global clock: APB 80 MHz (SCLK_SEL=1), div=1, direct RAM access (APB_FIFO_MASK=1). */
    RMT_SYS_CONF = EBM_BIT(31) | EBM_BIT(26) | (1u << 24) | EBM_BIT(3) | EBM_BIT(1) | EBM_BIT(0);
    ebm_memw();

    /* Configure TX CH0 idle LOW before connecting pin so GPIO never glitches on arm. */
    u32 tx_base = (1u << 16) | ((div_cnt & 0xffu) << 8) | EBM_BIT(6); /* MEM_SIZE=1, IDLE_OUT_EN=1, LV=0 */
    RMT_TX_CONF0 = tx_base | EBM_BIT(7) | EBM_BIT(1) | EBM_BIT(2) | EBM_BIT(23) | EBM_BIT(24);
    ebm_memw();
    RMT_TX_CONF0 = tx_base | EBM_BIT(24);
    ebm_memw();

    /* Route RMT TX CH0 -> GPIO pad (output+input enabled) -> RMT RX CH0 internally. */
    ebm_gpio_pad_cfg(pin, 1, 0, 2u);
    ebm_gpio_set_open_drain(pin, 0);
    ebm_gpio_route_out(pin, RMT_SIG_OUT0, 1);
    ebm_gpio_out_enable(pin, 1);
    ebm_gpio_route_in(RMT_SIG_IN0, pin);
    ebm_memw();
    delay_us(20u);

    /* Load TX RAM symbols + zero end-marker (or zero all when muted). */
    for (u32 i = 0u; i < 48u; ++i) {
        if (!mute_tx && i < n_tx) RMT_TX_RAM(i) = tx_syms[i];
        else RMT_TX_RAM(i) = 0u;
    }

    /* Clear RX RAM under SW ownership, then hand ownership to RMT RX hardware. */
    RMT_RX_CONF1 = EBM_BIT(15);
    ebm_memw();
    for (u32 i = 0u; i < 48u; ++i) RMT_RX_RAM(i) = 0u;
    ebm_memw();

    RMT_RX_CONF0 = (div_cnt & 0xffu) | ((idle_thres & 0x7fffu) << 8) | (1u << RMT_RX_MSIZE_SH);
    RMT_RX_CONF1 = EBM_BIT(3) | EBM_BIT(1) | EBM_BIT(2) | EBM_BIT(14) | EBM_BIT(15);
    ebm_memw();
    RMT_INT_CLR = 0xffffffffu;
    ebm_memw();

    /* Arm RX channel (MEM_OWNER=1, RX_EN=1, CONF_UPDATE=1). */
    RMT_RX_CONF1 = EBM_BIT(3) | EBM_BIT(0) | EBM_BIT(15);
    ebm_memw();
    delay_us(30u);

    int ok = 0;
    u32 raw = 0u;
    if (mute_tx) {
        delay_us(mute_wait_us);
        raw = RMT_INT_RAW;
        /* Stop RX */
        RMT_RX_CONF1 = EBM_BIT(3) | EBM_BIT(15);
        ebm_memw();
        u32 waddr = RMT_RX_STATUS & RMT_RX_WADDR_MSK;
        u32 cnt = (waddr >= RMT_RX_BASE_WORD) ? (waddr - RMT_RX_BASE_WORD) : 0u;
        if (out_rx_cnt) *out_rx_cnt = cnt;
        if (out_int_raw) *out_int_raw = raw;
        ok = (cnt == 0u && (raw & (RMT_RX_END_BIT | RMT_RX_ERR_BIT)) == 0u) ? 1 : 0;
    } else {
        /* Reset TX read pointer cleanly right before launching TX_START. */
        RMT_TX_CONF0 = tx_base | EBM_BIT(1) | EBM_BIT(23) | EBM_BIT(24);
        ebm_memw();
        RMT_TX_CONF0 = tx_base | EBM_BIT(0) | EBM_BIT(24);
        ebm_memw();

        u32 t0 = cycles();
        u32 to_cyc = 200000u * (u32)CPU_MHZ; /* 200 ms hard ceiling */
        u32 want = RMT_TX_END_BIT | RMT_RX_END_BIT;
        u32 err_m = RMT_TX_ERR_BIT | RMT_RX_ERR_BIT;
        while (1) {
            raw = RMT_INT_RAW;
            if ((raw & err_m) != 0u) break;
            if ((raw & want) == want) {
                ok = 1;
                break;
            }
            if ((u32)(cycles() - t0) > to_cyc) break;
        }

        /* Stop RX and inspect write pointer before transferring ownership back to SW. */
        RMT_RX_CONF1 = EBM_BIT(3) | EBM_BIT(15);
        ebm_memw();
        u32 waddr = RMT_RX_STATUS & RMT_RX_WADDR_MSK;
        u32 cnt = (waddr >= RMT_RX_BASE_WORD) ? (waddr - RMT_RX_BASE_WORD) : 0u;
        if (cnt > 48u) cnt = 48u;

        /* Return RX RAM ownership to SW and copy symbols out. */
        RMT_RX_CONF1 = EBM_BIT(15);
        ebm_memw();
        u32 copy_n = (cnt < max_rx) ? cnt : max_rx;
        if (rx_syms) {
            for (u32 i = 0u; i < copy_n; ++i) rx_syms[i] = RMT_RX_RAM(i);
        }
        if (out_rx_cnt) *out_rx_cnt = cnt;
        if (out_int_raw) *out_int_raw = raw;
    }

    /* Restore GPIO pad & routing cleanly. */
    ebm_gpio_out_enable(pin, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin) = sv_out;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * RMT_SIG_IN0) = sv_in;
    EBM_REG(pad_addr) = sv_pad;
    ebm_memw();
    return ok;
}

#else

int ebm_rmt_loopback_xfer(u32 pin, u32 div_cnt, u32 idle_thres,
                          const u32 *tx_syms, u32 n_tx,
                          u32 *rx_syms, u32 max_rx, u32 *out_rx_cnt,
                          u32 *out_int_raw, int mute_tx, u32 mute_wait_us)
{
    (void)pin; (void)div_cnt; (void)idle_thres;
    (void)mute_wait_us;
    if (out_int_raw) *out_int_raw = 0u;
    if (mute_tx) {
        if (out_rx_cnt) *out_rx_cnt = 0u;
        return 1;
    }
    if (!tx_syms || !rx_syms || n_tx == 0u || n_tx > max_rx) return 0;
    for (u32 i = 0u; i < n_tx; ++i) rx_syms[i] = tx_syms[i];
    if (out_rx_cnt) *out_rx_cnt = n_tx;
    return 1;
}

#endif
