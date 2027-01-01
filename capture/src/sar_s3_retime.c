/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_capture.h"

/* TRM/host-verified - pending live silicon bench run. Board supplies
 * 5 MHz digital controller clock; start timer only after DMA is ready. */
bool ebm_s3_adc(const ebm_cap_reg_ops_t *op, uint32_t hz, const uint8_t *p,
                size_t n, uint32_t eof, uint32_t *actual)
{
    const uintptr_t base = 0x60040000;
    uint32_t words[4] = {0};
    if (!op || !op->update || !actual || !p || !n || n>16 || !eof ||
        eof>65535 || eof%n || hz<611 || hz>83333) return false;
    uint32_t ticks = 2500000u/(hz+1)+1;
    if (ticks<30 || ticks>4095) return false;
    for (size_t i=0; i<n; ++i) {
        if (p[i]>=40) return false;
        words[i/4] |= (uint32_t)p[i] << (18-6*(i%4));
    }
    if (!op->update(op->ctx,base+4,0x1fff801,(ticks<<12)|0x800) ||
        !op->update(op->ctx,base,0x87807b,0x800040|((uint32_t)(n-1)<<15)))
        return false;
    for (unsigned i=0; i<4; ++i)
        if (!op->update(op->ctx,base+0x18+4*i,0xffffff,words[i])) return false;
    if (!op->update(op->ctx,base,1u<<23,0) ||
        !op->update(op->ctx,base+0x6c,0x8000ffffu,0x80000000u|eof) ||
        !op->update(op->ctx,base+4,1u<<24,1u<<24)) return false;
    *actual = 2500000u/ticks;
    return true;
}
