/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Freestanding JSON-RPC line parser, safe-pin allowlist, LEDC math, stats, and base64.
 * Compiles with -nostdlib -nostdinc (no libc, no libgcc) and host C99 (-DEBM_HOST). */
#include "mcp_rpc_core.h"
#include "ebm_telemetry.h"

#define BLOCK 512u /* samples per EBM1 frame */

__attribute__((noinline))
static int streq_n(const char *a, u32 alen, const char *b)
{
    u32 i = 0u;
    while (i < alen && b[i] != '\0') {
        if (a[i] != b[i]) return 0;
        i++;
    }
    return (i == alen && b[i] == '\0');
}

static void skip_ws(const char *s, u32 len, u32 *pos)
{
    while (*pos < len) {
        char c = s[*pos];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') (*pos)++;
        else break;
    }
}

__attribute__((noinline))
static int parse_jstr(const char *s, u32 len, u32 *pos, const char **out_ptr, u32 *out_len)
{
    if (*pos >= len || s[*pos] != '"') return 0;
    (*pos)++;
    u32 start = *pos;
    while (*pos < len) {
        u8 ch = (u8)s[*pos];
        if (ch == '"') {
            *out_ptr = s + start;
            *out_len = *pos - start;
            (*pos)++;
            return 1;
        }
        if (ch < 0x20u || ch == '\\') return 0;
        (*pos)++;
    }
    return 0;
}

__attribute__((noinline))
static int parse_ju32(const char *s, u32 len, u32 *pos, u32 *out)
{
    if (*pos >= len) return 0;
    char c = s[*pos];
    if (c < '0' || c > '9') return 0;
    if (c == '0' && (*pos + 1u) < len && s[*pos + 1u] >= '0' && s[*pos + 1u] <= '9') {
        return 0;
    }
    u32 v = 0u;
    while (*pos < len) {
        c = s[*pos];
        if (c < '0' || c > '9') break;
        u32 d = (u32)(c - '0');
        if (v > (0xffffffffu - d) / 10u) return 0;
        v = v * 10u + d;
        (*pos)++;
    }
    if (*pos < len && (s[*pos] == '.' || s[*pos] == 'e' || s[*pos] == 'E')) return 0;
    *out = v;
    return 1;
}

__attribute__((noinline))
static int match_list(const char *s, u32 slen, const char *const *tbl, u32 n)
{
    for (u32 i = 0u; i < n; ++i) {
        if (streq_n(s, slen, tbl[i])) return (int)i;
    }
    return -1;
}

int ebm_rpc_parse_line(const char *line, u32 len, ebm_rpc_req_t *req)
{
    static const char *const op_names[8] = {
        "ping", "whoami", "temp", "gpio", "pwm", "adc", "i2c_scan", "scope"
    };
    static const char *const mode_names[4] = { "in", "out", "pullup", "pulldown" };
    static const char *const pull_names[4] = { "none", "down", "up", "mid" };
    static const char *const u32_keys[11] = {
        "id", "pin", "val", "freq_hz", "duty_pct", "ch", "n", "sda", "scl", "hz", "rate_hz"
    };

    if (!line || !req || len == 0u || len > EBM_RPC_MAX_LINE) return -1;

    u8 *raw = (u8 *)req;
    for (u32 i = 0u; i < (u32)sizeof(*req); ++i) raw[i] = 0u;

    u32 *const u32_has[11] = {
        &req->has_id, &req->has_pin, &req->has_val, &req->has_freq, &req->has_duty,
        &req->has_ch, &req->has_n, &req->has_sda, &req->has_scl, &req->has_hz, &req->has_rate
    };
    u32 *const u32_val[11] = {
        &req->id, &req->pin, &req->val, &req->freq_hz, &req->duty_pct,
        &req->ch, &req->n, &req->sda, &req->scl, &req->hz, &req->rate_hz
    };

    u32 pos = 0u;
    skip_ws(line, len, &pos);
    if (pos >= len || line[pos] != '{') return -1;
    pos++;
    skip_ws(line, len, &pos);
    if (pos < len && line[pos] == '}') {
        pos++;
        skip_ws(line, len, &pos);
        return (pos == len) ? -2 : -1;
    }

    int unknown_op = 0;
    int bad_val = 0;
    for (u32 field_cnt = 0u; field_cnt < 16u; ++field_cnt) {
        skip_ws(line, len, &pos);
        const char *k = NULL;
        u32 klen = 0u;
        if (!parse_jstr(line, len, &pos, &k, &klen)) return -1;
        skip_ws(line, len, &pos);
        if (pos >= len || line[pos] != ':') return -1;
        pos++;
        skip_ws(line, len, &pos);

        int uidx = match_list(k, klen, u32_keys, 11u);
        if (uidx >= 0) {
            if (*u32_has[uidx] || !parse_ju32(line, len, &pos, u32_val[uidx])) return -1;
            *u32_has[uidx] = 1u;
        } else if (streq_n(k, klen, "op")) {
            const char *sv = NULL;
            u32 slen = 0u;
            if (req->op != EBM_OP_NONE || unknown_op) return -1;
            if (!parse_jstr(line, len, &pos, &sv, &slen)) return -1;
            int oi = match_list(sv, slen, op_names, 8u);
            if (oi >= 0) req->op = (ebm_rpc_op_t)(oi + 1);
            else unknown_op = 1;
        } else if (streq_n(k, klen, "mode")) {
            const char *sv = NULL;
            u32 slen = 0u;
            if (req->has_mode || !parse_jstr(line, len, &pos, &sv, &slen)) return -1;
            req->has_mode = 1u;
            int mi = match_list(sv, slen, mode_names, 4u);
            if (mi >= 0) req->mode = (u32)mi;
            else bad_val = 1;
        } else if (streq_n(k, klen, "pull")) {
            const char *sv = NULL;
            u32 slen = 0u;
            if (req->has_pull || !parse_jstr(line, len, &pos, &sv, &slen)) return -1;
            req->has_pull = 1u;
            int pi = match_list(sv, slen, pull_names, 4u);
            if (pi >= 0) req->pull = (u32)pi;
            else bad_val = 1;
        } else if (streq_n(k, klen, "stim")) {
            if (req->has_stim) return -1;
            if (pos + 4u <= len && streq_n(line + pos, 4u, "true")) {
                pos += 4u; req->stim = 1u;
            } else if (pos + 5u <= len && streq_n(line + pos, 5u, "false")) {
                pos += 5u; req->stim = 0u;
            } else if (!parse_ju32(line, len, &pos, &req->stim)) {
                return -1;
            }
            req->has_stim = 1u;
        } else {
            return -1;
        }

        skip_ws(line, len, &pos);
        if (pos >= len) return -1;
        if (line[pos] == ',') { pos++; continue; }
        if (line[pos] == '}') {
            pos++;
            skip_ws(line, len, &pos);
            if (pos != len) return -1;
            if (unknown_op || req->op == EBM_OP_NONE) return -2;
            if (bad_val) return -3;
            return 0;
        }
        return -1;
    }
    return -1;
}

int ebm_mcp_pin_allowed(u32 chip_id, u32 pin, int want_output)
{
    if (chip_id == EBM_CHIP_S3) {
        if (pin > 48u) return 0;
        if (pin == 0u || pin == 3u || pin == 19u || pin == 20u ||
            (pin >= 26u && pin <= 37u) || pin == 45u || pin == 46u) {
            return 0;
        }
        return 1;
    }
    if (chip_id == EBM_CHIP_C3) {
        if (pin > 21u) return 0;
        if (pin == 2u || pin == 8u || pin == 9u || (pin >= 11u && pin <= 19u)) {
            return 0;
        }
        return 1;
    }
    if (chip_id == EBM_CHIP_ESP32) {
        if (pin > 39u) return 0;
        if (pin <= 3u || pin == 5u || (pin >= 6u && pin <= 12u) || pin == 15u ||
            pin == 20u || pin == 24u || (pin >= 28u && pin <= 31u)) {
            return 0;
        }
        if (want_output && pin >= 34u) return 0;
        return 1;
    }
    return 0;
}

int ebm_mcp_adc_channel_pin(u32 chip_id, u32 ch)
{
    u32 pin = 0xffffffffu;
    if (chip_id == EBM_CHIP_S3) {
        if (ch > 9u) return -1;
        pin = ch + 1u;
    } else if (chip_id == EBM_CHIP_C3) {
        if (ch > 4u) return -1;
        pin = ch;
    } else if (chip_id == EBM_CHIP_ESP32) {
        static const u8 lx6_pins[8] = { 36u, 37u, 38u, 39u, 32u, 33u, 34u, 35u };
        if (ch > 7u || ch == 1u || ch == 2u) return -1;
        pin = lx6_pins[ch];
    } else {
        return -1;
    }
    return ebm_mcp_pin_allowed(chip_id, pin, 0) ? (int)pin : -1;
}

u32 ebm_udiv64_32(u64 num, u32 den)
{
    if (den == 0u) return 0u;
    u32 hi = (u32)(num >> 32);
    u32 lo = (u32)num;
    u32 r_hi = 0u, r_lo = 0u;
    u32 q = 0u;
    for (int bit = 63; bit >= 0; --bit) {
        u32 top = hi >> 31;
        hi = (hi << 1) | (lo >> 31);
        lo <<= 1;
        r_hi = (r_hi << 1) | (r_lo >> 31);
        r_lo = (r_lo << 1) | top;
        if (bit < 32) q <<= 1;
        if (r_hi != 0u || r_lo >= den) {
            if (r_lo < den) r_hi--;
            r_lo -= den;
            if (bit < 32) q |= 1u;
            else return 0xffffffffu;
        }
    }
    return q;
}

int ebm_mcp_calc_pwm(u32 src_hz, u32 freq_hz, u32 duty_pct, ebm_pwm_plan_t *out)
{
    if (!out || src_hz < 1000000u || duty_pct > 100u) return 0;
    if (freq_hz == 0u) {
        out->res_bits = 0u;
        out->div_q8 = 0u;
        out->duty_counts = 0u;
        out->actual_hz = 0u;
        return 1;
    }
    if (freq_hz < 100u || freq_hz > 10000000u) return 0;

    for (u32 res = 12u; res >= 1u; --res) {
        u32 den = freq_hz << res;
        if (den == 0u || (den >> res) != freq_hz) continue;
        u32 div_q8 = ebm_udiv64_32(((u64)src_hz) << 8, den);
        if (div_q8 >= 256u && div_q8 <= 262143u) {
            u32 period = 1u << res;
            u32 duty = (duty_pct * period + 50u) / 100u;
            if (duty > period) duty = period;
            out->res_bits = res;
            out->div_q8 = div_q8;
            out->duty_counts = duty;
            out->actual_hz = ebm_udiv64_32(((u64)src_hz) << 8, div_q8 * period);
            return 1;
        }
    }
    return 0;
}

int ebm_mcp_compute_stats(const u16 *samples, u32 n, ebm_rpc_stats_t *out)
{
    if (!samples || !out || n == 0u || n > EBM_SCOPE_MAX) return 0;
    u32 mn = 4096u, mx = 0u, sum = 0u;
    for (u32 i = 0u; i < n; ++i) {
        u32 v = (u32)(samples[i] & 0x0fffu);
        if (v < mn) mn = v;
        if (v > mx) mx = v;
        sum += v;
    }
    u32 mean_x16 = (sum * 16u + (n >> 1)) / n;
    u64 sum_sq_x256 = 0u;
    for (u32 i = 0u; i < n; ++i) {
        u32 v16 = (u32)(samples[i] & 0x0fffu) * 16u;
        u32 d = (v16 >= mean_x16) ? (v16 - mean_x16) : (mean_x16 - v16);
        sum_sq_x256 += (u64)d * (u64)d;
    }
    out->min_v = mn;
    out->max_v = mx;
    out->mean_x16 = mean_x16;
    out->var_x16 = ebm_udiv64_32(sum_sq_x256, 16u * n);
    return 1;
}

const char ebm_scope_fields[] = "valid\0bad_ch\0bad_desc\0dma_err\0cyc\0timer_hz\0timer_div\0";

u32 ebm_scope_test_pull(u32 step)
{
    return (step & 1u) && step != 81u ? 1u : 2u;
}

u32 ebm_mcp_ebm1_bytes(u32 n)
{
    return 2u * n + 28u * ((n + BLOCK - 1u) / BLOCK) + 53u;
}

typedef struct {
    void (*put)(u8);
    u32 bits, bytes; /* what has not been sent yet */
} base64_t;

static void base64_send(base64_t *o)
{
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    u32 bits = o->bits << 8u * (3u - o->bytes);
    for (u32 i = 0u; i < 4u; ++i) o->put(i <= o->bytes ? (u8)digits[bits >> (18u - 6u * i) & 63u] : (u8)'=');
    o->bits = o->bytes = 0u;
}

static void base64_take(void *ctx, u8 byte)
{
    base64_t *o = ctx;
    o->bits = o->bits << 8 | byte;
    if (++o->bytes == 3u) base64_send(o);
}

void ebm_mcp_send_ebm1(const u16 *samples, u32 n, void (*put)(u8))
{
    base64_t out = { put, 0u, 0u };
    ebm_stream_out_t st;
    ebm_stream_init(&st, base64_take, &out);
    for (u32 at = 0u; at < n; at += BLOCK) (void)ebm_stream_emit_i16(&st, (const i16 *)samples + at, n - at < BLOCK ? n - at : BLOCK);
    (void)ebm_stream_close(&st, 1);
    if (out.bytes) base64_send(&out);
}
