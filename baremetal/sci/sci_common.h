/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Shared zero-SDK scientific instrument arena and EBM1 framing helpers. */
#ifndef SCI_COMMON_H
#define SCI_COMMON_H
#include "ebm_types.h"

typedef struct {
    volatile u32 status;
    u32 buffer;
    u32 next;
} EbmDesc;

#ifdef S3
enum {
    EDMA_DISCARD_F = 4u,
    EDMA_MAX_F     = 2048u,
    EDMA_SPARE_F   = 4u,
    LA_CHUNK       = 2048u,
    LA_FRAMES      = 32u,
    LA_SPARE       = 2u,
    LA_SAMPLES     = LA_CHUNK * LA_FRAMES, /* 65536 */
    LA_RLE_CAP     = 30720u,
    ADC_SAMPS      = 4096u,
    ADC_EOF_SAMPS  = 256u,
    ADC_DESCS      = ADC_SAMPS / ADC_EOF_SAMPS, /* 16 */
    ADC_SPARE      = 2u
};

union SciArena {
    struct {
        EbmDesc desc[EDMA_DISCARD_F + EDMA_MAX_F + EDMA_SPARE_F];
    } edma;
    struct {
        u8 samples[LA_SAMPLES + LA_SPARE * LA_CHUNK];
        u8 rle_buf[LA_RLE_CAP];
        EbmDesc desc[LA_FRAMES + LA_SPARE];
    } la;
    struct {
        u32 dma_words[ADC_SAMPS + ADC_SPARE * ADC_EOF_SAMPS];
        u16 s16[ADC_SAMPS];
        EbmDesc desc[ADC_DESCS + ADC_SPARE];
    } adc;
};
#else
enum {
    ADC_SAMPS      = 4096u,
    ADC_EOF_SAMPS  = 256u,
    ADC_DESCS      = ADC_SAMPS / ADC_EOF_SAMPS, /* 16 */
    ADC_SPARE      = 2u
};

union SciArena {
    struct {
        u32 dma_words[ADC_SAMPS + ADC_SPARE * ADC_EOF_SAMPS];
        u16 s16[ADC_SAMPS];
        EbmDesc desc[ADC_DESCS + ADC_SPARE];
    } adc;
};
#endif

extern union SciArena sci_arena __attribute__((aligned(16)));

static inline void dec_field(const char *k, u32 v)
{
    text(k);
    number(v);
}

static inline void mem_barrier(void)
{
    ebm_memw();
}

/* Stream arbitrary even-length byte buffer as valid EBM1 RAW frames (<= 2048 B/frame). */
void sci_stream_ebm1(const char *tag, const u8 *buf, u32 nbytes);

#ifdef S3
int edma40_run(int full_matrix);
int la_rle_run(void);
#endif
int freq_cnt_run(void);
int sar_scope_run(void);

#endif
