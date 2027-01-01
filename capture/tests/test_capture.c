/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_capture.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { printf("failed line %d\n",__LINE__); exit(1); } } while (0)
static unsigned rejected;
#define REJECT(x) do { CHECK(!(x)); ++rejected; } while (0)
static uint32_t fsm,rate,clk,first,timer,cam;
static bool update(void *ctx, uintptr_t a, uint32_t mask, uint32_t v)
{
    uint32_t *p;
    if (ctx) return false;
    switch (a) {
    case 0x3ff66018: p=&fsm; break;
    case 0x3ff4f0ac: p=&clk; break;
    case 0x3ff4f0b0: p=&rate; break;
    case 0x60040018: p=&first; break;
    case 0x60040004: p=&timer; break;
    case 0x60041008: p=&cam; break;
    default: return true;
    }
    *p=(*p&~mask)|(v&mask);
    return true;
}
int main(void)
{
    ebm_cap_reg_ops_t op={NULL,update};
    ebm_sar_timing_t t;
    REJECT(ebm_lx6_solve(2000000,&t));
    REJECT(ebm_lx6_solve(250000,&t));
    CHECK(ebm_lx6_solve(1000000,&t) && t.bck==16);
    CHECK(ebm_lx6_solve(1230769,&t) && t.bck==13);
    REJECT(ebm_lx6_program(NULL,&t));
    CHECK(ebm_lx6_program(&op,&t));
    CHECK(fsm==0x02080808 && clk==0x108102 && rate==0x400340);
    t.bck=0;
    REJECT(ebm_lx6_program(&op,&t));
    t.bck=13; t.reset=1;
    REJECT(ebm_lx6_program(&op,&t));
    uint8_t pat[]={1,39};
    uint32_t hz;
    CHECK(ebm_s3_adc(&op,50000,pat,2,100,&hz));
    CHECK(hz==50000 && first==((1u<<18)|(39u<<12)) && timer==0x1032800);
    REJECT(ebm_s3_adc(&op,50000,pat,2,99,&hz));
    REJECT(ebm_s3_adc(&op,100000,pat,2,100,&hz));
    pat[1]=40;
    REJECT(ebm_s3_adc(&op,50000,pat,2,100,&hz));
    ebm_capture_cfg_t c={EBM_CAP_S3,160000000,40000000,16,8192,80000000,30000000,false};
    ebm_cap_plan_t plan;
    CHECK(ebm_parallel_plan(&c,&plan) && plan.divider==4 && plan.blocks==4);
    CHECK(ebm_s3_camera(&op,&c) && cam==0x1001fff);
    c.psram=true;
    REJECT(ebm_parallel_plan(&c,&plan));
    c.psram=false; c.target=EBM_CAP_C5;
    REJECT(ebm_parallel_plan(&c,&plan));
    c.width_bits=8; c.sample_hz=30000000;
    REJECT(ebm_parallel_plan(&c,&plan));
    c.sample_hz=20000000;
    for (int i=EBM_CAP_C6; i<=EBM_CAP_P4; ++i) {
        c.target=(ebm_cap_target_t)i;
        CHECK(ebm_parallel_plan(&c,&plan) && plan.bytes_s==20000000);
    }
    ebm_desc_t d[2];
    REJECT(ebm_dma_chain(d,2,4096,8193,64,2));
    REJECT(ebm_dma_chain(d,2,4096,8192,0,2));
    REJECT(ebm_dma_chain(d,2,4096,4100,64,2));
    REJECT(ebm_dma_chain(d,2,4096,0xffffffc0,64,2));
    REJECT(ebm_dma_chain(d,2,4096,8192,64,3));
    CHECK(ebm_dma_chain(d,2,4096,8192,64,2));
    CHECK(d[1].next==4096 && d[1].buffer==8256 && d[0].ctrl==0x80000040u);
    ebm_ring_t r;
    ebm_frame_t slot,f;
    ebm_close_receipt_t receipt={.finalized_ok=true};
    REJECT(ebm_ring_init(&r,&slot,0));
    CHECK(ebm_ring_init(&r,&slot,1));
    REJECT(ebm_ring_close(&r,10,&receipt));
    CHECK(!receipt.finalized_ok);
    d[0].ctrl=d[1].ctrl=64|(64<<12);
    CHECK(ebm_acquire(&r,d,32));
    REJECT(ebm_acquire(&r,d+1,32));
    CHECK(r.seq_id==2 && r.dropped_frames==1 && r.overflow_flags==EBM_FULL);
    CHECK(ebm_peek(&r,&f) && f.seq_id==0 && ebm_release(&r,true));
    ebm_dma_rearm(d);
    CHECK(d->ctrl==0x80000040u);
    d->ctrl=64|(64<<12);
    CHECK(ebm_acquire(&r,d,32) && ebm_finalize(&r,0));
    REJECT(ebm_ring_close(&r,1,&receipt));
    CHECK(ebm_peek(&r,&f) && f.seq_id==2 && ebm_release(&r,true));
    REJECT(ebm_acquire(&r,d,32));
    CHECK(ebm_ring_close(&r,1,&receipt) && !receipt.finalized_ok && receipt.producer_samples==96 &&
          receipt.emitted_frames==2 && receipt.dropped_frames==1);
    CHECK(ebm_ring_init(&r,&slot,1) && ebm_acquire(&r,d,32));
    CHECK(ebm_release(&r,false) && ebm_finalize(&r,0) && ebm_ring_close(&r,1,&receipt));
    CHECK(!receipt.finalized_ok && receipt.dropped_frames==1 && !receipt.emitted_frames);
    CHECK(ebm_ring_init(&r,&slot,1) && ebm_acquire(&r,d,32));
    CHECK(ebm_release(&r,true) && ebm_finalize(&r,0) && ebm_ring_close(&r,1,&receipt));
    CHECK(receipt.finalized_ok && receipt.emitted_frames==1);
    printf("capture PASS: %u rejection controls\n",rejected);
    return 0;
}
