/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_whoami.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    const ebm_whoami_t good={1, EBM_S3, "0.2", 16777216, 0, {EBM_DMA_LOOPBACK, EBM_RX},
                             1, 40, "Serial-JTAG", "demo", "1.0"};
    char out[512];
    assert(ebm_whoami_json(&good,out,sizeof out)==EBM_OK);
    puts(out);
    size_t n=strlen(out);
    assert(ebm_whoami_json(&good,out,n+1)==EBM_OK);
    for (size_t i=1; i<=n; ++i) {
        out[i]='!';
        assert(ebm_whoami_json(&good,out,i)==EBM_NO_SPACE && !out[0] && out[i]=='!');
    }
    assert(ebm_whoami_json(NULL,out,sizeof out)==EBM_INVALID);
    assert(ebm_whoami_json(&good,NULL,0)==EBM_INVALID);
#define BAD(change) do { ebm_whoami_t b=good; change; \
    assert(ebm_whoami_json(&b,out,sizeof out)==EBM_INVALID && !out[0]); } while (0)
    BAD(b.schema_version=2);
    BAD(b.chip=(ebm_chip_t)99);
    BAD(b.chip=EBM_C6; b.max_dma_mhz=0);
    BAD(b.rev[0]='1');
    BAD(b.flash_bytes=0);
    BAD(b.capabilities.silicon_verified=EBM_TX);
    BAD(b.capabilities.experimental=8);
    BAD(b.capabilities.experimental|=EBM_DMA_LOOPBACK);
    BAD(b.capabilities.experimental|=EBM_TX);
    BAD(b.rx_only_bridge_compatible=2);
    BAD(b.max_dma_mhz=41);
    BAD(b.usb_mode[0]=0);
    BAD(b.firmware_id[0]='"');
    BAD(memset(b.sdk_version,'x',sizeof b.sdk_version));
    return 0;
}
