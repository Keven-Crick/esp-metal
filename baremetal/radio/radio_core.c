/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Opening, tuning and closing the radio of ESP32-S3 and ESP32-C6, behind ebm_radio.h. It has no registers: those are in the backends of the chips.
 *
 * Two rules hold everywhere. Every switch of the transmitter is read back before the PLL moves, before the receiver goes on and again afterwards. And whatever goes
 * wrong, the radio ends up without power. */
#include "radio_internal.h"

int radio_dead(ebm_radio_t *r, int why)
{
    radio_power_off(r);
    r->state = RADIO_DEAD;
    return why;
}

int radio_tx_check(ebm_radio_t *r)
{
    const u32 bad = radio_tx_failed();
    ++r->tx_checks;
    if (!bad) return EBM_RADIO_OK;
    ++r->tx_failures;
    r->tx_failed |= bad;
    return radio_dead(r, EBM_RADIO_INTERLOCK);
}

int ebm_radio_tx_interlock_ok(const ebm_radio_t *r)
{
    return r && !r->tx_failures && (r->state == RADIO_OPEN || r->state == RADIO_TUNED || r->state == RADIO_STREAMING) && !radio_tx_failed();
}

int ebm_radio_open(ebm_radio_t *r)
{
    if (!r || (r->state != RADIO_CLOSED && r->state != RADIO_DEAD)) return EBM_RADIO_BUSY;
    if (!radio_memory()) return EBM_RADIO_MEMORY;
    radio_power_off(r); /* a USB reset keeps what the firmware before had switched on */
    int result = radio_antenna(r, r->antenna);
    if (result != EBM_RADIO_OK) return result;
    r->tx_checks = r->tx_failures = r->tx_failed = 0u;
    r->pll_word = r->priv[RADIO_DIVIDER] = r->priv[RADIO_AGAIN] = 0u;
    for (u32 k = 0u; k < 4u; ++k) r->dc[k] = 0x100u;
    radio_timer_on();
    r->opened = radio_now();
    radio_sensor(1);
    result = radio_temperature(r, 1);
    if (result != EBM_RADIO_OK) return radio_dead(r, result);
    result = radio_power_on(r);
    if (result != EBM_RADIO_OK) return radio_dead(r, result);
    r->state = RADIO_OPEN;
    return radio_tx_check(r);
}

int ebm_radio_tune(ebm_radio_t *r, u64 freq_hz, ebm_radio_tune_info_t *info)
{
    radio_plan_t p;
    if (!r || (r->state != RADIO_OPEN && r->state != RADIO_TUNED)) return EBM_RADIO_BUSY;
    if (!radio_plan(&radio_synth, freq_hz, r->lo_offset_hz, r->product, &p)) return EBM_RADIO_RANGE;
    int result = radio_temperature(r, 1);
    if (result != EBM_RADIO_OK) return radio_dead(r, result);

    r->state = RADIO_OPEN;
    int ok = radio_receiver(r, 0);
    if ((result = radio_tx_check(r)) != EBM_RADIO_OK) return result;
    const u32 divider = p.flags & EBM_RADIO_LO_DIV_5_6 ? 1u : 0u, settle = divider | r->priv[RADIO_DIVIDER] ? 3000u : 300u;
    ok = ok && radio_set_pll(r, p.word);
    delay_us(20u);
    const int held = ok && radio_comparator() == 0; /* now, because on the ESP32-C6 the comparator is of no use with the divider on */
    if ((result = radio_tx_check(r)) != EBM_RADIO_OK) return result;
    ok = ok && radio_receiver(r, 1) && radio_set_divider(divider);
    r->priv[RADIO_DIVIDER] = divider;
    delay_us(settle);
    const int nulled = ok ? radio_null_dc(r) : EBM_RADIO_BUS;
    if ((result = radio_tx_check(r)) != EBM_RADIO_OK) return result;
    if (nulled != EBM_RADIO_OK) return radio_dead(r, nulled);

    /* The comparator alone proves little. But a code that also lies on the curve of the oscillator can't come about by accident. */
    const u32 code = r->priv[RADIO_CODE], low = r->priv[RADIO_CODE_LOW], high = r->priv[RADIO_CODE_HIGH];
    const u32 expected = radio_expected_code(&radio_synth, radio_div(p.pll_hz, 1000u));
    const int edge = (p.flags & EBM_RADIO_EDGE) != 0u;
    const int locked = held && !edge && high > low && high - low < 24u && code + 30u >= expected && code <= expected + 30u;
    r->pll_word = p.word;
    r->if_hz = p.if_hz;
    r->flags = p.flags | EBM_RADIO_TX_OFF;
    r->state = RADIO_TUNED;
    if (info) {
        info->rf_hz = freq_hz;
        info->lo_hz = p.lo_hz;
        info->pll_hz = p.pll_hz;
        info->main_hz = p.main_hz;
        info->if_hz = p.if_hz;
        info->word = p.word;
        info->product = p.product;
        info->flags = r->flags;
        info->locked = locked;
        info->code = code;
        info->code_low = low;
        info->code_high = high;
        info->code_expected = expected;
        info->tier = p.tier;
        info->tier_elsewhere = p.tier_elsewhere;
        info->tx_checks = r->tx_checks;
        info->tx_failures = r->tx_failures;
        info->temp_c_x100 = radio_temp_now(r);
        info->dc_i_x16 = r->dc_left[0];
        info->dc_q_x16 = r->dc_left[1];
    }
    return locked || edge ? EBM_RADIO_OK : EBM_RADIO_NO_LOCK;
}

int ebm_radio_set_gain(ebm_radio_t *r, u32 index)
{
    u32 coarse, rf;
    if (!r || (r->state != RADIO_OPEN && r->state != RADIO_TUNED)) return EBM_RADIO_BUSY;
    if (index > RADIO_GAIN_MAX) return EBM_RADIO_RANGE;
    r->gain = index;
    if (r->state != RADIO_TUNED) return EBM_RADIO_OK;
    radio_gain_words(index ? index : RADIO_GAIN_START, &coarse, &rf);
    const int result = radio_pbus(1u, 2u, rf) && radio_pbus(0u, 1u, GAIN_BASE | coarse) ? radio_null_dc(r) : EBM_RADIO_BUS;
    return result == EBM_RADIO_OK ? result : radio_dead(r, result);
}

int ebm_radio_set_antenna(ebm_radio_t *r, u32 ant)
{
    if (!r || r->state == RADIO_STREAMING) return EBM_RADIO_BUSY;
    if (r->board == EBM_RADIO_BOARD_UNKNOWN) return EBM_RADIO_UNSUPPORTED;
    const int result = radio_antenna(r, ant);
    if (result == EBM_RADIO_OK) r->antenna = ant;
    return result;
}

int ebm_radio_close(ebm_radio_t *r)
{
    if (!r) return EBM_RADIO_BUSY;
    if (r->state != RADIO_CLOSED && r->state != RADIO_DEAD) (void)radio_tx_check(r);
    radio_power_off(r);
    radio_sensor(0);
    r->state = RADIO_CLOSED;
    return r->tx_failures ? EBM_RADIO_INTERLOCK : EBM_RADIO_OK;
}
