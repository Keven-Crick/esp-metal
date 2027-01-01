/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_capture.h"

/* TRM/host-verified - pending live silicon bench run. Integer clocks only. */
bool ebm_parallel_plan(const ebm_capture_cfg_t *c, ebm_cap_plan_t *out)
{
    if (!c || !out || (unsigned)c->target>EBM_CAP_P4 || !c->sample_hz ||
        (c->width_bits!=8 && c->width_bits!=16) || !c->frame_bytes ||
        c->frame_bytes>65536 || c->frame_bytes%4 ||
        (c->target==EBM_CAP_S3 && c->source_hz!=160000000) ||
        ((c->target==EBM_CAP_C5 || c->target==EBM_CAP_H2) && c->width_bits!=8) ||
        (c->psram && c->target!=EBM_CAP_S3 && c->target!=EBM_CAP_P4)) return false;
    uint32_t d = c->source_hz/c->sample_hz;
    uint64_t rate = (uint64_t)c->sample_hz*(c->width_bits/8);
    if (d<2 || d>255 || c->source_hz%c->sample_hz ||
        rate>(c->psram ? c->psram_bytes_s : c->sram_bytes_s)) return false;
    uint32_t align = c->psram ? 64 : 4;
    if (c->frame_bytes%align) return false;
    uint32_t block = 4096-align;
    while (c->frame_bytes%block) block-=align;
    *out = (ebm_cap_plan_t){d,(uint32_t)rate,block,c->frame_bytes/block};
    return true;
}

bool ebm_s3_camera(const ebm_cap_reg_ops_t *op, const ebm_capture_cfg_t *c)
{
    ebm_cap_plan_t plan;
    if (!op || !op->update || !ebm_parallel_plan(c,&plan) || c->target!=EBM_CAP_S3)
        return false;
    uint32_t mode = c->width_bits==16 ? 1u<<24 : 0;
    return op->update(op->ctx,0x60041008,0x100ffff,mode|(c->frame_bytes-1)) &&
           op->update(op->ctx,0x60041004,0x7fffff10,0x60000010|(plan.divider<<9));
}
