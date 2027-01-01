/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_capture.h"

/* Lab silicon-verified parameter set: D0WD-V3, BCK 13. Slower plans
 * retain this FSM rather than extrapolating its analog settling time. */
bool ebm_lx6_solve(uint32_t hz, ebm_sar_timing_t *out)
{
    if (!out || hz < 16000000u/63 || hz > 16000000u/13) return false;
    uint32_t d = 13;
    while (16000000u/d > hz) ++d;
    *out = (ebm_sar_timing_t){2,8,8,8,2,d,16000000u/d};
    return true;
}

bool ebm_lx6_program(const ebm_cap_reg_ops_t *op, const ebm_sar_timing_t *t)
{
    ebm_sar_timing_t valid;
    if (!op || !op->update || !t || !ebm_lx6_solve(t->hz,&valid) ||
        valid.hz != t->hz || valid.bck != t->bck || t->sar_clk_div != 2 ||
        t->sample != 2 || t->start != 8 || t->standby != 8 || t->reset != 8)
        return false;
    return op->update(op->ctx,0x3ff66018,UINT32_MAX,0x02080808) &&
           op->update(op->ctx,0x3ff66010,0x7fc0,0x140) &&
           op->update(op->ctx,0x3ff4f0ac,0x3fffff,0x108102) &&
           op->update(op->ctx,0x3ff4f0b0,0xfc0fc0,(16u<<18)|(t->bck<<6));
}
