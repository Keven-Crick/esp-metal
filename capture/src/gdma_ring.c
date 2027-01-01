/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_capture.h"
#define OWNER (1u<<31)
#define LOAD(p) __atomic_load_n((p),__ATOMIC_ACQUIRE)
#define STORE(p,v) __atomic_store_n((p),(v),__ATOMIC_RELEASE)

/* TRM/host-verified - pending live silicon bench run. Non-burst RX. */
bool ebm_dma_chain(ebm_desc_t *d, size_t cap, uint32_t bus, uint32_t data,
                   uint32_t bytes, uint32_t n)
{
    uint64_t end = bus+(uint64_t)n*12, data_end = data+(uint64_t)n*bytes;
    if (!d || sizeof(*d)!=12 || !bus || !data || !n || n>cap ||
        (((uintptr_t)d|bus|data|bytes)&3) || !bytes || bytes>4092 ||
        end>(1ULL<<32) || data_end>(1ULL<<32) ||
        (bus<data_end && data<end)) return false;
    for (uint32_t i=0; i<n; ++i) {
        d[i].buffer=data+i*bytes;
        d[i].next=i+1==n ? bus : bus+12*(i+1);
        STORE(&d[i].ctrl,OWNER|bytes);
    }
    return true;
}

void ebm_dma_rearm(ebm_desc_t *d)
{
    if (d) STORE(&d->ctrl,OWNER|(d->ctrl&4095));
}

bool ebm_ring_init(ebm_ring_t *r, ebm_frame_t *slots, uint32_t n)
{
    if (!r || !slots || !n || (n&(n-1)) || n>UINT32_MAX/sizeof(*slots)) return false;
    *r=(ebm_ring_t){.slots=slots,.capacity=n};
    return true;
}

bool ebm_acquire(ebm_ring_t *r, ebm_desc_t *d, uint32_t samples)
{
    if (!r || !r->capacity || LOAD(&r->finalized)) return false;
    if (r->seq_id==UINT64_MAX) {
        r->overflow_flags |= EBM_EXHAUSTED;
        return false;
    }
    uint64_t id=r->seq_id++;
    if (UINT64_MAX-r->producer_samples<samples) {
        r->overflow_flags |= EBM_EXHAUSTED;
        ++r->dropped_frames;
        return false;
    }
    r->producer_samples+=samples;
    uint32_t h=LOAD(&r->head), ctrl=d ? LOAD(&d->ctrl) : 0;
    uint32_t len=(ctrl>>12)&4095;
    if (!samples || !len || len>(ctrl&4095) || (ctrl&(OWNER|(1u<<28)))) {
        r->overflow_flags |= EBM_DMA_ERROR;
    } else if (h-LOAD(&r->tail)>=r->capacity) {
        r->overflow_flags |= EBM_FULL;
    } else {
        r->slots[h&(r->capacity-1)]=(ebm_frame_t){id,d,samples};
        STORE(&r->head,h+1);
        return true;
    }
    ++r->dropped_frames;
    return false;
}

bool ebm_peek(ebm_ring_t *r, ebm_frame_t *f)
{
    if (!r || !f || !r->capacity) return false;
    uint32_t t=LOAD(&r->tail);
    if (t==LOAD(&r->head)) return false;
    *f=r->slots[t&(r->capacity-1)];
    return true;
}

bool ebm_release(ebm_ring_t *r, bool sent)
{
    if (!r || !r->capacity) return false;
    uint32_t t=LOAD(&r->tail);
    if (t==LOAD(&r->head)) return false;
    if (sent) ++r->emitted_frames;
    else {
        ++r->failed_sends;
        r->transport_flags |= EBM_TRANSPORT_ERROR;
    }
    STORE(&r->tail,t+1);
    return true;
}

bool ebm_finalize(ebm_ring_t *r, uint32_t flags)
{
    if (!r || !r->capacity || LOAD(&r->finalized)) return false;
    r->overflow_flags |= flags;
    STORE(&r->finalized,1);
    return true;
}

bool ebm_ring_close(const ebm_ring_t *r, uint32_t polls, ebm_close_receipt_t *out)
{
    if (!out) return false;
    *out=(ebm_close_receipt_t){0};
    if (!r || !r->capacity) return false;
    while (polls--) {
        if (!LOAD(&r->finalized)) continue;
        if (LOAD(&r->head)!=LOAD(&r->tail)) return false;
        out->producer_samples=r->producer_samples;
        out->emitted_frames=r->emitted_frames;
        out->dropped_frames=r->dropped_frames+r->failed_sends;
        out->overflow_flags=r->overflow_flags|r->transport_flags;
        out->finalized_ok=!out->overflow_flags && !out->dropped_frames &&
                          out->emitted_frames==r->seq_id;
        return true;
    }
    return false;
}
