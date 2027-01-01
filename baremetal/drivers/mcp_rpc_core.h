/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Freestanding JSON-RPC 2.0/line parser, safe-pin allowlist, PWM divider math,
 * base64 encoder, and integer statistics for zero-SDK interactive ESP32 MCP RPC. */
#ifndef EBM_MCP_RPC_CORE_H
#define EBM_MCP_RPC_CORE_H

#include "ebm_types.h"

#define EBM_CHIP_ESP32  0u
#define EBM_CHIP_C3     5u
#define EBM_CHIP_S3     9u

#define EBM_RPC_MAX_LINE 256u

typedef enum {
    EBM_OP_NONE = 0,
    EBM_OP_PING,
    EBM_OP_WHOAMI,
    EBM_OP_TEMP,
    EBM_OP_GPIO,
    EBM_OP_PWM,
    EBM_OP_ADC,
    EBM_OP_I2C_SCAN,
    EBM_OP_SCOPE
} ebm_rpc_op_t;

typedef enum {
    EBM_GPIO_MODE_IN = 0,
    EBM_GPIO_MODE_OUT = 1,
    EBM_GPIO_MODE_PULLUP = 2,
    EBM_GPIO_MODE_PULLDOWN = 3
} ebm_gpio_mode_t;

typedef struct {
    u32 id;
    ebm_rpc_op_t op;
    u32 has_id;
    u32 has_pin;
    u32 has_mode;
    u32 has_val;
    u32 has_freq;
    u32 has_duty;
    u32 has_ch;
    u32 has_n;
    u32 has_sda;
    u32 has_scl;
    u32 has_hz;
    u32 has_rate;
    u32 has_stim;
    u32 has_pull;
    u32 pin;
    u32 mode;
    u32 val;
    u32 freq_hz;
    u32 duty_pct;
    u32 ch;
    u32 n;
    u32 sda;
    u32 scl;
    u32 hz;
    u32 rate_hz;
    u32 stim;
    u32 pull;
} ebm_rpc_req_t;

typedef struct {
    u32 min_v;
    u32 max_v;
    u32 mean_x16;
    u32 var_x16;
} ebm_rpc_stats_t;

typedef struct {
    u32 res_bits;
    u32 div_q8;
    u32 duty_counts;
    u32 actual_hz;
} ebm_pwm_plan_t;

/* Parse one single-line JSON request object into req.
 * Returns 0 on success, -1 on malformed JSON, -2 on unknown op, -3 on bad value/type. */
int ebm_rpc_parse_line(const char *line, u32 len, ebm_rpc_req_t *req);

/* Strict chip-aware safe-pin allowlist. Blocks SPI flash, OPI PSRAM, USB Serial/JTAG
 * D-/D+, UART0 console (LX6), strapping pins, and unbonded pins fail-closed. */
int ebm_mcp_pin_allowed(u32 chip_id, u32 pin, int want_output);

/* Validate ADC1 channel and return mapped GPIO pin (-1 if invalid or protected). */
int ebm_mcp_adc_channel_pin(u32 chip_id, u32 ch);

/* Compute LEDC timer resolution, Q10.8 divider, and duty counts with pure 32-bit math.
 * freq_hz == 0 requests PWM stop (returns 1 with res_bits=0).
 * Non-zero freq_hz must lie in [100, 10000000], duty_pct in [0, 100]. */
int ebm_mcp_calc_pwm(u32 src_hz, u32 freq_hz, u32 duty_pct, ebm_pwm_plan_t *out);

/* Pure 64-by-32 unsigned integer division (zero libgcc __udivdi3 dependency). */
u32 ebm_udiv64_32(u64 num, u32 den);

/* Compute exact min, max, mean_x16, and var_x16 over n 12-bit samples (1..4096). */
int ebm_mcp_compute_stats(const u16 *samples, u32 n, ebm_rpc_stats_t *out);

#define EBM_SCOPE_MAX 4096u /* samples in one scope capture, a power of two */

/* What a scope capture says about itself, in this order. The first four are about the measurement, and after a failed one
 * they tell why: samples that are right, samples that are missing or from another channel, DMA buffers that are not exactly
 * full, and error bits of the DMA. Whether the data then reaches the PC whole is another matter, for the EBM1 checksums.
 * The real sample rate is timer_hz / timer_div. It can differ from the one that was asked for. */
enum { SCOPE_VALID, SCOPE_BAD_CH, SCOPE_BAD_DESC, SCOPE_DMA_ERR, SCOPE_CYC, SCOPE_TIMER_HZ, SCOPE_TIMER_DIV, SCOPE_FIELDS };
extern const char ebm_scope_fields[]; /* their names, each with a zero at its end */

/* The scope's test signal: weak pulls inside the chip hold the pin up and down in turn, SCOPE_TEST_STEP samples each. The
 * pulse that starts at sample 2,000 is three times as long. The CPU's clock times it, not the ADC's timer. So if the pulses
 * have the right length, the sample rate is right too. Returns the pull for a step: 1 down, 2 up. */
#define SCOPE_TEST_STEP 25u
u32 ebm_scope_test_pull(u32 step);

/* Send n samples through put as one finished, uncompressed EBM1 stream in base64 (RFC 4648), in frames of up to 512 samples.
 * It is made while it is sent, so it needs no buffer. ebm_mcp_ebm1_bytes tells its length before base64. */
u32 ebm_mcp_ebm1_bytes(u32 n);
void ebm_mcp_send_ebm1(const u16 *samples, u32 n, void (*put)(u8));

#endif
