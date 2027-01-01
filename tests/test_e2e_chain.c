/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_capture.h"
#include "ebm_usb.h"
#include <assert.h>
#include <stdio.h>

static bool update(void *ctx, uintptr_t a, uint32_t m, uint32_t v)
{
    uint32_t *reg = ctx;
    if (a == 0x3ff66018) reg[0] = v & m;
    if (a == 0x3ff4f0ac) reg[1] = v & m;
    if (a == 0x3ff4f0b0) reg[2] = v & m;
    return true;
}
static void configure(void)
{
    uint32_t reg[3] = {0};
    ebm_cap_reg_ops_t cap = {reg,update};
    ebm_sar_timing_t t;
    assert(ebm_lx6_solve(1230769,&t) && t.bck == 13 && ebm_lx6_program(&cap,&t));
    assert(reg[0] == 0x02080808 && reg[1] == 0x108102 && reg[2] == 0x400340);
}

/* A synthetic I,-Q snapshot, independent of the scalar SAR timing probe. */
enum { N = 1820, BLOCKS = 18 };
int main(int argc, char **argv)
{
    assert(argc == 2);
    bool loss = !strcmp(argv[1],"drop");
    assert(loss || !strcmp(argv[1],"clean"));
    configure();
    ebm_producer wire = {0};
    ebm_ring_t ring;
    ebm_frame_t slot, f;
    ebm_desc_t d[BLOCKS];
    int16_t data[BLOCKS][N];
    uint8_t buf[4*N+EBM_HEADER];
    assert(ebm_dma_chain(d,BLOCKS,4096,8192,2*N,BLOCKS));
    assert(ebm_ring_init(&ring,&slot,1));
    for (unsigned i=0; i<BLOCKS; i++) {
        for (int j=0; j<N; j++) data[i][j] = (int)((i+3*j)%16)-8;
        d[i].ctrl = (2*N << 12) | (2*N); /* completion */
        uint64_t id;
        assert(ebm_begin(&wire,N,&id) && id == i);
        bool admitted = ebm_acquire(&ring,&d[i],N);
        assert(ring.seq_id == id+1);
        if (loss && i == 1) {
            assert(!admitted && ring.overflow_flags == EBM_FULL);
            assert(ebm_commit(&wire,0) && ebm_release(&ring,true));
            continue;
        }
        assert(admitted && ebm_peek(&ring,&f) && f.seq_id == id && f.desc == &d[i]);
        unsigned index = (f.desc->buffer-8192)/(2*N);
        assert(index == i && f.samples == N);
        uint8_t overflow;
        size_t n = ebm_encode(EBM_DELTA_RICE,2,data[index],f.samples,buf+EBM_HEADER,
                              sizeof buf-EBM_HEADER,&overflow);
        assert(n && !overflow);
        size_t len = ebm_frame(&wire,buf,sizeof buf,EBM_DELTA_RICE,EBM_IQ,n);
        assert(len && fwrite(buf,1,len,stdout) == len && ebm_commit(&wire,1));
        /* Delay reclaim of the first sent slot to force one full-ring drop. */
        if (!loss || i) assert(ebm_release(&ring,true));
    }
    ebm_close_receipt_t r;
    assert(ebm_finalize(&ring,0) && ebm_ring_close(&ring,1,&r));
    assert(r.finalized_ok == !loss && r.dropped_frames == loss &&
           r.producer_samples == wire.total_producer_samples &&
           r.emitted_frames == wire.total_emitted_frames && r.dropped_frames == wire.total_dropped_frames);
    assert(ebm_close(&wire,buf,sizeof buf,r.finalized_ok) == 53);
    assert(fwrite(buf,1,53,stdout) == 53 && !fflush(stdout));
    return 0;
}
