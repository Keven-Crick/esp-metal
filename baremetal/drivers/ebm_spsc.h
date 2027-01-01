/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Lock-free Single-Producer Single-Consumer (SPSC) rings for dual-core audio and game state. */
#ifndef EBM_SPSC_H
#define EBM_SPSC_H

#include "ebm_types.h"

/* Power-of-two capacity SPSC ring for signed 16-bit PCM samples. */
typedef struct {
    volatile u32 head; /* written only by producer (CPU1) */
    volatile u32 tail; /* written only by consumer (CPU0 or ISR) */
    u32 mask;          /* capacity - 1, where capacity is power of 2 */
    i16 *buf;
    volatile u32 produced;
    volatile u32 consumed;
    volatile u32 underruns;
    volatile u32 overruns;
} ebm_spsc_i16_t;

static inline int ebm_spsc_i16_init(ebm_spsc_i16_t *r, i16 *storage, u32 cap)
{
    if (!r || !storage || cap < 2u || (cap & (cap - 1u)) != 0u) return 0;
    r->head = 0u;
    r->tail = 0u;
    r->mask = cap - 1u;
    r->buf = storage;
    r->produced = 0u;
    r->consumed = 0u;
    r->underruns = 0u;
    r->overruns = 0u;
    ebm_memw();
    return 1;
}

static inline u32 ebm_spsc_i16_count(const ebm_spsc_i16_t *r)
{
    return (u32)(r->head - r->tail);
}

static inline u32 ebm_spsc_i16_free(const ebm_spsc_i16_t *r)
{
    return (r->mask + 1u) - ebm_spsc_i16_count(r);
}

static inline int ebm_spsc_i16_push(ebm_spsc_i16_t *r, i16 sample)
{
    u32 h = r->head;
    u32 t = r->tail;
    if ((u32)(h - t) > r->mask) {
        r->overruns++;
        return 0;
    }
    r->buf[h & r->mask] = sample;
    ebm_memw();
    r->head = h + 1u;
    r->produced++;
    return 1;
}

static inline u32 ebm_spsc_i16_push_many(ebm_spsc_i16_t *r, const i16 *src, u32 n)
{
    u32 h = r->head;
    u32 t = r->tail;
    u32 avail = (r->mask + 1u) - (u32)(h - t);
    if (n > avail) {
        r->overruns += (n - avail);
        n = avail;
    }
    for (u32 i = 0u; i < n; ++i) {
        r->buf[(h + i) & r->mask] = src[i];
    }
    ebm_memw();
    r->head = h + n;
    r->produced += n;
    return n;
}

static inline int ebm_spsc_i16_pop(ebm_spsc_i16_t *r, i16 *out)
{
    u32 t = r->tail;
    u32 h = r->head;
    if (h == t) {
        r->underruns++;
        return 0;
    }
    ebm_memw();
    *out = r->buf[t & r->mask];
    ebm_memw();
    r->tail = t + 1u;
    r->consumed++;
    return 1;
}

/* Power-of-two SPSC ring for 8-bit unsigned DAC samples (also readable directly by LX6 ASM ISR).
 * Fixed struct offsets for ASM ISR compatibility:
 *   offset  0: volatile u32 head
 *   offset  4: volatile u32 tail
 *   offset  8: u32 mask
 *   offset 12: u8 *buf
 *   offset 16: volatile u32 underruns
 *   offset 20: volatile u32 consumed
 */
typedef struct {
    volatile u32 head;
    volatile u32 tail;
    u32 mask;
    u8 *buf;
    volatile u32 underruns;
    volatile u32 consumed;
} ebm_spsc_u8_t;

static inline int ebm_spsc_u8_init(ebm_spsc_u8_t *r, u8 *storage, u32 cap)
{
    if (!r || !storage || cap < 2u || (cap & (cap - 1u)) != 0u) return 0;
    r->head = 0u;
    r->tail = 0u;
    r->mask = cap - 1u;
    r->buf = storage;
    r->underruns = 0u;
    r->consumed = 0u;
    ebm_memw();
    return 1;
}

static inline u32 ebm_spsc_u8_free(const ebm_spsc_u8_t *r)
{
    return (r->mask + 1u) - (u32)(r->head - r->tail);
}

static inline int ebm_spsc_u8_push(ebm_spsc_u8_t *r, u8 val)
{
    u32 h = r->head;
    u32 t = r->tail;
    if ((u32)(h - t) > r->mask) return 0;
    r->buf[h & r->mask] = val;
    ebm_memw();
    r->head = h + 1u;
    return 1;
}

static inline int ebm_spsc_u8_pop(ebm_spsc_u8_t *r, u8 *out)
{
    u32 t = r->tail;
    u32 h = r->head;
    if (h == t) {
        r->underruns++;
        return 0;
    }
    ebm_memw();
    *out = r->buf[t & r->mask];
    ebm_memw();
    r->tail = t + 1u;
    r->consumed++;
    return 1;
}

#endif
