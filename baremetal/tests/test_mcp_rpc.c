/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host C99 (-O2 and ASan+UBSan) unit tests for zero-SDK interactive MCP RPC core. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mcp_rpc_core.h"
#include "ebm_telemetry.h"

static void check(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        exit(1);
    }
}

static void test_parser(void)
{
    ebm_rpc_req_t r;

    check(ebm_rpc_parse_line("{\"id\":1,\"op\":\"ping\"}", 20u, &r) == 0, "ping parse");
    check(r.id == 1u && r.op == EBM_OP_PING && r.has_id == 1u, "ping fields");

    const char *g = "{\"id\":4,\"op\":\"gpio\",\"pin\":5,\"mode\":\"out\",\"val\":1}";
    check(ebm_rpc_parse_line(g, (u32)strlen(g), &r) == 0, "gpio parse");
    check(r.id == 4u && r.op == EBM_OP_GPIO && r.pin == 5u &&
          r.mode == EBM_GPIO_MODE_OUT && r.val == 1u, "gpio fields");

    const char *p = "{\"id\":5,\"op\":\"pwm\",\"pin\":10,\"freq_hz\":10000,\"duty_pct\":50}";
    check(ebm_rpc_parse_line(p, (u32)strlen(p), &r) == 0, "pwm parse");
    check(r.pin == 10u && r.freq_hz == 10000u && r.duty_pct == 50u, "pwm fields");

    const char *i2c = "{\"id\":7,\"op\":\"i2c_scan\",\"sda\":6,\"scl\":7,\"hz\":400000}";
    check(ebm_rpc_parse_line(i2c, (u32)strlen(i2c), &r) == 0, "i2c parse");
    check(r.sda == 6u && r.scl == 7u && r.hz == 400000u, "i2c fields");

    const char *sc = "{\"id\":8,\"op\":\"scope\",\"ch\":0,\"rate_hz\":50000,\"n\":256,\"stim\":true}";
    check(ebm_rpc_parse_line(sc, (u32)strlen(sc), &r) == 0, "scope parse");
    check(r.ch == 0u && r.rate_hz == 50000u && r.n == 256u && r.stim == 1u, "scope fields");

    /* Fail-closed negative controls */
    const char *bad1 = "not json";
    const char *bad2 = "{\"id\":1,\"op\":\"ping\" trailing}";
    const char *bad3 = "{\"id\":9,\"op\":\"reboot_evil\"}";
    const char *bad4 = "{}";
    const char *bad5 = "{\"id\":1,\"op\":\"gpio\",\"pin\":-1,\"mode\":\"in\"}";
    const char *bad6 = "{\"id\":1,\"op\":\"gpio\",\"pin\":5,\"mode\":\"zap\"}";
    const char *bad7 = "{\"id\":1,\"op\":\"ping\",\"extra\":1}";
    const char *bad8 = "{\"id\":01,\"op\":\"ping\"}";
    const char *bad9 = "{\"id\":1,\"id\":2,\"op\":\"ping\"}";
    check(ebm_rpc_parse_line(bad1, (u32)strlen(bad1), &r) == -1, "reject garbage");
    check(ebm_rpc_parse_line(bad2, (u32)strlen(bad2), &r) == -1, "reject trailing");
    check(ebm_rpc_parse_line(bad3, (u32)strlen(bad3), &r) == -2, "reject unknown op");
    check(r.id == 9u && r.has_id == 1u, "preserve id on unknown op");
    check(ebm_rpc_parse_line(bad4, (u32)strlen(bad4), &r) == -2, "reject empty object");
    check(ebm_rpc_parse_line(bad5, (u32)strlen(bad5), &r) == -1, "reject negative pin");
    check(ebm_rpc_parse_line(bad6, (u32)strlen(bad6), &r) == -3, "reject bad mode");
    check(ebm_rpc_parse_line(bad7, (u32)strlen(bad7), &r) == -1, "reject unknown key");
    check(ebm_rpc_parse_line(bad8, (u32)strlen(bad8), &r) == -1, "reject leading zero");
    check(ebm_rpc_parse_line(bad9, (u32)strlen(bad9), &r) == -1, "reject dup key");
}

static void test_pin_allowlist(void)
{
    /* S3: USB 19/20, Flash/PSRAM 26..37, Strapping 0/3/45/46 blocked; 1,2,4..18,21,43,44 allowed */
    check(!ebm_mcp_pin_allowed(EBM_CHIP_S3, 19u, 1), "S3 block USB D- 19");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_S3, 20u, 1), "S3 block USB D+ 20");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_S3, 0u, 1), "S3 block strap 0");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_S3, 30u, 1), "S3 block flash/psram 30");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_S3, 49u, 1), "S3 block out-of-range 49");
    check(ebm_mcp_pin_allowed(EBM_CHIP_S3, 1u, 1), "S3 allow GPIO1");
    check(ebm_mcp_pin_allowed(EBM_CHIP_S3, 5u, 1), "S3 allow GPIO5");
    check(ebm_mcp_pin_allowed(EBM_CHIP_S3, 21u, 1), "S3 allow GPIO21");

    /* C3: USB 18/19, Flash 11..17, Strapping 2/8/9 blocked; 0,1,3..7,10 allowed */
    check(!ebm_mcp_pin_allowed(EBM_CHIP_C3, 18u, 1), "C3 block USB D- 18");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_C3, 19u, 1), "C3 block USB D+ 19");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_C3, 12u, 1), "C3 block flash 12");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_C3, 9u, 1), "C3 block strap 9");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_C3, 22u, 1), "C3 block out-of-range 22");
    check(ebm_mcp_pin_allowed(EBM_CHIP_C3, 0u, 1), "C3 allow GPIO0");
    check(ebm_mcp_pin_allowed(EBM_CHIP_C3, 6u, 1), "C3 allow GPIO6");
    check(ebm_mcp_pin_allowed(EBM_CHIP_C3, 10u, 1), "C3 allow GPIO10");

    /* LX6: Flash 6..11, UART0 1/3 blocked; input-only 34..39 read-only */
    check(!ebm_mcp_pin_allowed(EBM_CHIP_ESP32, 1u, 1), "LX6 block UART0 TX");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_ESP32, 6u, 1), "LX6 block flash 6");
    check(!ebm_mcp_pin_allowed(EBM_CHIP_ESP32, 34u, 1), "LX6 block out on input-only 34");
    check(ebm_mcp_pin_allowed(EBM_CHIP_ESP32, 34u, 0), "LX6 allow in on 34");
    check(ebm_mcp_pin_allowed(EBM_CHIP_ESP32, 18u, 1), "LX6 allow GPIO18");

    /* ADC channel pin mapping */
    check(ebm_mcp_adc_channel_pin(EBM_CHIP_S3, 0u) == 1, "S3 ADC ch0 -> GPIO1");
    check(ebm_mcp_adc_channel_pin(EBM_CHIP_S3, 2u) == -1, "S3 ADC ch2 (GPIO3 strap) blocked");
    check(ebm_mcp_adc_channel_pin(EBM_CHIP_C3, 0u) == 0, "C3 ADC ch0 -> GPIO0");
    check(ebm_mcp_adc_channel_pin(EBM_CHIP_C3, 2u) == -1, "C3 ADC ch2 (GPIO2 strap) blocked");
    check(ebm_mcp_adc_channel_pin(EBM_CHIP_C3, 5u) == -1, "C3 ADC ch5 out-of-range");
}

static void test_pwm_stats(void)
{
    ebm_pwm_plan_t pl;
    check(ebm_mcp_calc_pwm(40000000u, 10000u, 50u, &pl) == 1, "PWM 10kHz 50%");
    check(pl.res_bits >= 8u && pl.actual_hz >= 9950u && pl.actual_hz <= 10050u, "PWM 10kHz accuracy");
    check(ebm_mcp_calc_pwm(40000000u, 1000u, 25u, &pl) == 1, "PWM 1kHz 25%");
    check(pl.actual_hz >= 995u && pl.actual_hz <= 1005u, "PWM 1kHz accuracy");
    check(ebm_mcp_calc_pwm(40000000u, 1000000u, 50u, &pl) == 1, "PWM 1MHz 50%");
    check(ebm_mcp_calc_pwm(40000000u, 0u, 0u, &pl) == 1 && pl.res_bits == 0u, "PWM stop");
    check(ebm_mcp_calc_pwm(40000000u, 50u, 50u, &pl) == 0, "PWM reject < 100Hz");
    check(ebm_mcp_calc_pwm(40000000u, 20000000u, 50u, &pl) == 0, "PWM reject > 10MHz");
    check(ebm_mcp_calc_pwm(40000000u, 1000u, 101u, &pl) == 0, "PWM reject duty > 100");

    u16 samps[4] = { 100u, 200u, 300u, 400u };
    ebm_rpc_stats_t st;
    check(ebm_mcp_compute_stats(samps, 4u, &st) == 1, "stats ok");
    check(st.min_v == 100u && st.max_v == 400u && st.mean_x16 == 4000u, "stats values");
    /* var of {100,200,300,400} = 12500 -> var_x16 = 200000 */
    check(st.var_x16 == 200000u, "stats var_x16 exact");
}

static u8 plain[8470], sent[11300];
static u32 plain_n, sent_n;

static void take_plain(void *ctx, u8 byte)
{
    (void)ctx;
    check(plain_n < sizeof plain, "stream not longer than announced");
    plain[plain_n++] = byte;
}

static void take_sent(u8 byte)
{
    check(sent_n < sizeof sent, "base64 not longer than announced");
    sent[sent_n++] = byte;
}

static void test_scope(void)
{
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    static const u32 sizes[] = { 1u, 2u, 64u, 512u, 513u, 1024u, 4096u };
    static u16 samples[EBM_SCOPE_MAX];
    for (u32 i = 0u; i < EBM_SCOPE_MAX; ++i) samples[i] = (u16)(i * 2731u % 4096u);
    for (u32 k = 0u; k < sizeof sizes / sizeof *sizes; ++k) {
        /* The same stream without base64, whose format other tests check with the decoder of the PC. */
        u32 n = sizes[k], bits = 0u, pad = 0u, at = 0u;
        ebm_stream_out_t st;
        plain_n = sent_n = 0u;
        ebm_stream_init(&st, take_plain, NULL);
        for (u32 i = 0u; i < n; i += 512u) check(ebm_stream_emit_i16(&st, (const i16 *)samples + i, n - i < 512u ? n - i : 512u), "frame");
        check(ebm_stream_close(&st, 1) && plain_n == ebm_mcp_ebm1_bytes(n), "announced length");
        ebm_mcp_send_ebm1(samples, n, take_sent);
        check(sent_n == (plain_n + 2u) / 3u * 4u, "base64 length");
        for (u32 i = 0u; i < sent_n; ++i) {
            const char *d = strchr(digits, sent[i]);
            check(pad ? sent[i] == '=' : d != NULL || (sent[i] == '=' && i + 2u >= sent_n), "base64 digit");
            pad += sent[i] == '=';
            bits = bits << 6 | (sent[i] == '=' ? 0u : (u32)(d - digits));
            for (u32 j = 0u; i % 4u == 3u && j < 3u - pad; ++j) check((bits >> (16u - 8u * j) & 255u) == plain[at++], "base64 data");
        }
        check(at == plain_n, "base64 is complete");
    }
    check(ebm_mcp_ebm1_bytes(4096u) == 8469u, "length of the longest capture");

    ebm_rpc_stats_t st;
    check(ebm_mcp_compute_stats(samples, EBM_SCOPE_MAX, &st) == 1 && st.min_v == 0u && st.max_v == 4095u, "stats of the longest capture");
    check(ebm_mcp_compute_stats(samples, EBM_SCOPE_MAX + 1u, &st) == 0, "stats reject more");

    for (u32 i = 0u; i < EBM_SCOPE_MAX; ++i) {
        u32 up = i % 50u < 25u || (i >= 2025u && i < 2050u);
        check(ebm_scope_test_pull(i / SCOPE_TEST_STEP) == (up ? 2u : 1u), "test signal: 1 pulse of 75 samples at 2,000, all others 25");
    }
}

int main(void)
{
    test_parser();
    test_pin_allowlist();
    test_pwm_stats();
    test_scope();
    printf("test_mcp_rpc: ALL PASS\n");
    return 0;
}
