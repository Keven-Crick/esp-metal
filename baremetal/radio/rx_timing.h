/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Strictly RX-only (tx_touched=0) hardware timing & passive beacon/pulse
 * arrival timestamping core for ESP32-C3, ESP32-S3, ESP32-C5, and ESP32-C6.
 *
 * Pure freestanding C99: zero float, zero heap, zero libc, zero libgcc, zero ROM calls,
 * zero RF TX registers. Compiles identically in zero-SDK bare-metal images (APP=rx_timing),
 * host ASan/UBSan test suites (-DEBM_HOST), and the optional ESP-IDF RX-only companion
 * (examples/rx_beacon_timer/).
 *
 * Scope boundary:
 *   - Hardware timing primitives read only documented open peripherals:
 *       SYSTIMER (52-bit, fixed 16 MHz = 62.5 ns/tick across C3/S3/C5/C6),
 *       TIMG0 T0 (54-bit, 40 MHz = 25.0 ns/tick at min divider=2 from 80 MHz),
 *       CPU cycle counter (160 MHz C3/C6; 240 MHz S3/C5),
 *       USB-Serial/JTAG SOF frame index (1 kHz host clock).
 *   - No Wi-Fi MAC/PHY blobs are linked here. Ambient 802.11 beacon inputs come either
 *     from deterministic self-check vectors or from the optional ESP-IDF promiscuous RX
 *     companion (WIFI_MODE_NULL, 0-TX). */
#ifndef EBM_RX_TIMING_H
#define EBM_RX_TIMING_H

#if defined(EBM_HOST)
#include "ebm_types.h"
#elif defined(C5)
#include "ebm_c5.h"
#ifndef EBM_REG
#define EBM_REG(a) (*(volatile u32 *)(a))
#endif
#elif defined(C6)
#include "ebm_c6.h"
#ifndef EBM_REG
#define EBM_REG(a) (*(volatile u32 *)(a))
#endif
#ifndef EBM_BIT
#define EBM_BIT(k) (1u << (k))
#endif
#else
#include "ebm_types.h"
#endif

#define EBM_RX_TIMING_MAGIC      0x54494d31u /* "TIM1" */
#define EBM_TIMING_WIN           64u         /* sliding OLS window (~6.5 s at 100 TU beacons) */
#define EBM_TIMING_LINE_MAX      256u
#define EBM_TIMING_SYSTIMER_HZ   16000000u   /* 62.5 ns/tick on C3/S3/C5(40&48M)/C6 */
#define EBM_TIMING_TIMG0_HZ      40000000u   /* 25.0 ns/tick (80 MHz / min divider 2) */
#define EBM_TIMING_STEP_GUARD_US 50000u      /* >50 ms AP TSF jump triggers clean re-anchor */

/* Parsed IEEE 802.11 Beacon fixed header (first 36 bytes only; zero payload inspection). */
typedef struct {
    u8  bssid[6];
    u8  src_mac[6];
    u16 seq_num;             /* 12-bit sequence number [0..4095] */
    u16 beacon_interval_tu;  /* 1 TU = 1024 us */
    u64 ap_tsf_us;           /* 64-bit AP hardware TSF timestamp (1 us) */
    u8  valid;
    u8  tx_touched;          /* Always 0 */
    u16 pad;
} ebm_beacon_hdr_t;

/* 32-bit rx_ctrl.timestamp (1 us, wraps every 4294.967296 s) -> 64-bit monotonic unwrapper. */
typedef struct {
    u64 high_us;
    u32 last_ts32;
    u8  inited;
    u8  pad[3];
} ebm_ts32_unwrap_t;

/* One passive beacon arrival observation (from promiscuous RX callback or synthetic test). */
typedef struct {
    ebm_beacon_hdr_t hdr;
    u32 mac_ts32_us;         /* rx_ctrl.timestamp (32-bit, 1 us) */
    u64 st52_ticks;          /* Hardware SYSTIMER UNIT0 (52-bit, 16 MHz = 62.5 ns) */
    u8  channel;
    u8  phy_fmt;
    i8  rssi;
    i8  noise_floor;
    u8  tx_touched;          /* Must be 0 */
    u8  pad[3];
} ebm_beacon_obs_t;

/* Sliding-window point for zero-overflow fixed-point OLS regression. */
typedef struct {
    u64 ap_tsf_us;
    u64 mac_us;
    u64 st52_ticks;
} ebm_timing_pt_t;

/* Per-AP passive crystal-offset & jitter tracker (no heap, pure integer). */
typedef struct {
    u32 magic;
    u8  bssid[6];
    u8  channel;
    u8  phy_fmt;
    i8  last_rssi;
    i8  last_noise_floor;
    u16 beacon_interval_tu;
    u16 last_seq;
    u8  tx_touched;          /* Always 0 */
    u8  valid;

    ebm_ts32_unwrap_t unwrap;
    u32 count;               /* Total accepted beacons for this AP */
    u32 win_count;           /* Points currently in sliding window [0..EBM_TIMING_WIN] */
    u32 win_head;            /* Next write slot in ring */
    u32 resets;              /* Count of AP TSF reboots/steps cleanly re-anchored */

    u64 ap_tsf0_us;          /* Current segment anchor AP TSF */
    u64 mac0_us;             /* Current segment anchor unwrapped MAC us */
    u64 st0_ticks;           /* Current segment anchor SYSTIMER 52-bit ticks */
    i64 min_st_minus_16mac;  /* Lower envelope of (st52_ticks - 16*mac_us) for domain lock */

    u64 last_ap_tsf_us;
    u64 last_mac_us;
    u64 last_st52_ticks;

    /* Live estimates updated on every beacon (0 when win_count < 2): */
    i32 ppm_x1000;           /* OLS local-vs-AP crystal offset in milli-ppm (ppb) */
    i32 long_ppm_x1000;      /* Anchor-to-latest long-baseline crystal offset in milli-ppm */
    u32 tsf_resid_mad_us;    /* Mean abs residual around OLS fit (CSMA/CA canceled) */
    u32 tsf_resid_max_us;    /* Max abs residual around OLS fit (us) */
    u32 bi_jitter_mad_us;    /* Mean abs deviation from k * BI * 1024 us (CSMA/CA airtime jitter) */
    u32 bi_jitter_max_us;    /* Max abs beacon-interval contention jitter (us) */
    i32 last_cb_jit_st;      /* Latest callback dispatch delay above min envelope (62.5 ns ticks) */
    u32 max_cb_jit_st;       /* Peak callback dispatch delay above min envelope (62.5 ns ticks) */

    ebm_timing_pt_t win[EBM_TIMING_WIN];
    u32 bi_jit_ring[EBM_TIMING_WIN];
    u32 bi_jit_count;
    u32 bi_jit_head;
} ebm_ap_timing_t;

/* Multi-board Observatory passive alignment pair (two boards hearing the same AP beacon). */
typedef struct {
    u64 ap_tsf_us;           /* Shared AP TSF matching key */
    u64 board_a_st52;        /* Board A locked SYSTIMER ticks (16 MHz = 62.5 ns) at arrival */
    u64 board_b_st52;        /* Board B locked SYSTIMER ticks (16 MHz = 62.5 ns) at arrival */
} ebm_obs_pair_t;

typedef struct {
    i64 offset_st52_at_t0;   /* (board_b - board_a) in 62.5 ns SYSTIMER ticks at pair[0]. Any fixed delay in one board's times stays in it */
    i32 rel_ppm_x1000;       /* (f_b - f_a) / f_a in milli-ppm (ppb) */
    u32 resid_mad_ns;        /* Mean abs cross-board residual (ns): how steady the offset is, not how right */
    u32 resid_max_ns;        /* Max abs cross-board alignment residual (ns) */
    u32 pairs_used;
    u8  valid;
    u8  tx_touched;          /* Always 0 */
    u16 pad;
} ebm_obs_align_t;

/* Multi-domain hardware snapshot and cross-check structures (zero-SDK Level A). */
typedef struct {
    u32 cpu_cycles;
    u32 usb_sof_frame;       /* 11-bit USB SOF frame index (0..2047) */
    u64 st52_ticks;          /* SYSTIMER UNIT0 (16 MHz = 62.5 ns) */
    u64 tg0_54_ticks;        /* TIMG0 T0 (40 MHz = 25.0 ns) */
    u8  st_ok;
    u8  tg0_ok;
    u8  tx_touched;          /* Always 0 */
    u8  pad;
} ebm_hw_time_snap_t;

typedef struct {
    u32 window_ms;
    u32 cpu_cyc_delta;
    u32 st_ticks_delta;
    u32 tg0_ticks_delta;
    u32 cpu_per_st_x100;     /* Expected: 1000 (160 MHz C3/C6) or 1500 (240 MHz S3/C5) */
    u32 tg0_per_st_x100;     /* Expected: 250 (40 MHz / 16 MHz = 2.50x) */
    u8  valid;
    u8  tx_touched;          /* Always 0 */
    u16 pad;
} ebm_domain_cal_t;

typedef struct {
    u32 sof_frames;
    u64 st_ticks_measured;
    u64 st_ticks_nominal;    /* sof_frames * 16000 */
    i32 ppm_x1000;           /* Local XTAL vs USB host offset in milli-ppm */
    u32 min_frame_st;        /* Shortest inter-SOF interval (62.5 ns ticks) */
    u32 max_frame_st;        /* Longest inter-SOF interval (62.5 ns ticks) */
    u8  valid;
    u8  tx_touched;          /* Always 0 */
    u16 pad;
} ebm_sof_cal_t;

#define EBM_RX_TIMING_CHECK_SCENES 5u
#define EBM_RX_TIMING_CHECK_HASH   0xcf9e8a97u

typedef struct {
    u32 passed_mask;         /* Bitmask [0..4] for the 5 deterministic scenes */
    u32 hash;                /* FNV-1a digest of all formatted outputs & metrics */
    i32 scene0_ppm_x1000;    /* Expected ~+25000 (25.000 ppm) */
    u32 scene0_tsf_mad_us;   /* Expected <= 1 us (CSMA/CA canceled) */
    u32 scene0_bi_mad_us;    /* Expected > 200 us (CSMA/CA airtime jitter visible) */
    i32 scene1_ppm_x1000;    /* Expected ~-42500 (-42.500 ppm across 32-bit wrap) */
    u32 scene2_resets;       /* Expected 1 (AP TSF step cleanly re-anchored) */
    i32 scene3_rel_ppm_x1000;/* Expected ~-30000 (Board B -18 ppm vs Board A +12 ppm) */
    u32 scene3_resid_mad_ns; /* Expected < 1000 ns */
    u8  tx_touched;          /* Always 0 */
    u8  pad[3];
} ebm_rx_timing_check_t;

/* Pure freestanding C99 API (host, ESP-IDF companion, and zero-SDK bare-metal). */
int  ebm_parse_wifi_beacon(const u8 *frame, u32 frame_len, ebm_beacon_hdr_t *out);
void ebm_ts32_unwrap_init(ebm_ts32_unwrap_t *u);
u64  ebm_ts32_unwrap_push(ebm_ts32_unwrap_t *u, u32 ts32_us);

void ebm_ap_timing_init(ebm_ap_timing_t *st, const u8 bssid[6]);
int  ebm_ap_timing_push(ebm_ap_timing_t *st, const ebm_beacon_obs_t *obs);

/* Compute SYSTIMER-domain locked arrival time (rejecting positive FreeRTOS callback spikes). */
u64  ebm_ap_timing_locked_st52(const ebm_ap_timing_t *st, u64 unwrapped_mac_us);

/* Align two Observatory boards using matched (ap_tsf_us, st52_a, st52_b) beacon pairs. */
int  ebm_observatory_align_pair(const ebm_obs_pair_t *pairs, u32 count, ebm_obs_align_t *out);

/* Format one deterministic zero-libc TIME1 report line (null-terminated). Returns length. */
u32  ebm_timing_format_line(const ebm_ap_timing_t *st, const char *chip_tag,
                            char out[EBM_TIMING_LINE_MAX]);

/* Deterministic 5-scene self-check (bit-exact across host PC and C3/S3/C5/C6 silicon). */
int  ebm_rx_timing_self_check(ebm_rx_timing_check_t *out);

/* Zero-SDK hardware timing primitives (no-ops returning 0 on EBM_HOST). */
int  ebm_rx_timing_hw_init(void);
int  ebm_rx_timing_read_systimer52(u64 *out_ticks);
int  ebm_rx_timing_read_timg0_54(u64 *out_ticks);
int  ebm_rx_timing_snapshot(ebm_hw_time_snap_t *out);
int  ebm_rx_timing_correlate_domains(u32 window_ms, ebm_domain_cal_t *out);
int  ebm_rx_timing_measure_usb_sof(u32 sof_frames, ebm_sof_cal_t *out);

#endif
