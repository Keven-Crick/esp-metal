/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#ifndef EBM_CAPTURE_H
#define EBM_CAPTURE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void *ctx;
    /* Ordered masked update: (old & ~mask) | (value & mask). */
    bool (*update)(void *, uintptr_t address, uint32_t mask, uint32_t value);
} ebm_cap_reg_ops_t;
typedef struct {
    uint32_t sample, start, standby, reset, sar_clk_div, bck, hz;
} ebm_sar_timing_t;
bool ebm_lx6_solve(uint32_t requested_hz, ebm_sar_timing_t *out);
bool ebm_lx6_program(const ebm_cap_reg_ops_t *, const ebm_sar_timing_t *);
/* ADC1: pattern bytes are (channel << 2) | attenuation. */
bool ebm_s3_adc(const ebm_cap_reg_ops_t *, uint32_t hz, const uint8_t *pattern,
                size_t count, uint32_t eof_samples, uint32_t *actual_hz);

typedef enum { EBM_CAP_S3, EBM_CAP_C6, EBM_CAP_C5, EBM_CAP_H2, EBM_CAP_P4 } ebm_cap_target_t;
typedef struct {
    ebm_cap_target_t target;
    uint32_t source_hz, sample_hz, width_bits, frame_bytes;
    uint32_t sram_bytes_s, psram_bytes_s;
    bool psram;
} ebm_capture_cfg_t;
typedef struct { uint32_t divider, bytes_s, block_bytes, blocks; } ebm_cap_plan_t;
bool ebm_parallel_plan(const ebm_capture_cfg_t *, ebm_cap_plan_t *);
bool ebm_s3_camera(const ebm_cap_reg_ops_t *, const ebm_capture_cfg_t *);

/* Three hardware words, independent of host pointer size. RX only. */
typedef struct { volatile uint32_t ctrl; uint32_t buffer, next; } ebm_desc_t;
bool ebm_dma_chain(ebm_desc_t *, size_t capacity, uint32_t descriptor_bus,
                   uint32_t data_bus, uint32_t block_bytes, uint32_t blocks);
void ebm_dma_rearm(ebm_desc_t *);
typedef struct { uint64_t seq_id; ebm_desc_t *desc; uint32_t samples; } ebm_frame_t;
enum { EBM_FULL=1, EBM_DMA_ERROR=2, EBM_EXHAUSTED=4, EBM_TRANSPORT_ERROR=8 };
typedef struct {
    uint64_t producer_samples, emitted_frames, dropped_frames;
    uint32_t overflow_flags;
    bool finalized_ok;
} ebm_close_receipt_t;
typedef struct {
    ebm_frame_t *slots;
    uint32_t capacity, head, tail, finalized;
    uint64_t seq_id, producer_samples, dropped_frames, emitted_frames;
    uint32_t overflow_flags, transport_flags;
    uint64_t failed_sends;
} ebm_ring_t;
/* SPSC. Capacity is a power of two. Producer owns acquire and finalize. */
bool ebm_ring_init(ebm_ring_t *, ebm_frame_t *, uint32_t capacity);
bool ebm_acquire(ebm_ring_t *, ebm_desc_t *completed, uint32_t samples);
bool ebm_finalize(ebm_ring_t *, uint32_t hardware_flags);
/* Consumer peeks, sends, then commits outcome. Release before recycling. */
bool ebm_peek(ebm_ring_t *, ebm_frame_t *);
bool ebm_release(ebm_ring_t *, bool sent);
bool ebm_ring_close(const ebm_ring_t *, uint32_t polls, ebm_close_receipt_t *);
#ifdef __cplusplus
}
#endif
#endif
