/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_whoami.h"
#include <string.h>

static int label(const char *s, size_t n)
{
    for (size_t i=0; i<n; ++i) {
        char c=s[i];
        if (!c) return i!=0;
        if (!(c>='a' && c<='z') && !(c>='A' && c<='Z') &&
            !(c>='0' && c<='9') && !strchr("._+-",c)) return 0;
    }
    return 0;
}

typedef struct { char *p; size_t left; } writer;
static void put(writer *w, const char *s)
{
    while (*s && w->left) {
        *w->p++=*s++;
        --w->left;
    }
}
static void number(writer *w, uint32_t n)
{
    char digits[11]={0};
    char *p=digits+10;
    do { *--p='0'+n%10; n/=10; } while (n);
    put(w,p);
}
static void features(writer *w, unsigned mask)
{
    static const char *const names[]={"\"dma_loopback\"","\"rx\"","\"tx\""};
    const char *sep="";
    put(w,"[");
    for (unsigned i=0; i<3; ++i) if (mask & (1u<<i)) {
        put(w,sep);
        put(w,names[i]);
        sep=",";
    }
    put(w,"]");
}

ebm_status_t ebm_whoami_json(const ebm_whoami_t *b, char *out, size_t capacity)
{
    static const char *const chips[]={"esp32c6","esp32s3","esp32c5","esp32h2","esp32","esp32c3","esp32p4"};
    static const char *const modes[]={"Serial-JTAG","OTG-FS+JTAG","Serial-JTAG","Serial-JTAG","UART","Serial-JTAG","OTG-HS+FS"};
    if (!out || !capacity) return EBM_INVALID;
    *out=0;
    if (!b || b->schema_version!=1 || (unsigned)b->chip>=sizeof chips/sizeof *chips ||
        !b->flash_bytes || !label(b->rev,sizeof b->rev) ||
        !label(b->firmware_id,sizeof b->firmware_id) || !label(b->sdk_version,sizeof b->sdk_version) ||
        (strncmp(b->usb_mode,modes[b->chip],sizeof b->usb_mode) &&
         /* The S3 also has a USB Serial/JTAG port. */
         (b->chip!=EBM_S3 || strncmp(b->usb_mode,"Serial-JTAG",sizeof b->usb_mode)))) return EBM_INVALID;
    uint32_t v=b->capabilities.silicon_verified, e=b->capabilities.experimental;
    unsigned limit=b->chip==EBM_S3 && !strcmp(b->rev,"0.2") ? 40 :
                   b->chip==EBM_LX6 && !strcmp(b->rev,"3.1") ? 20 : 0;
    if (v>EBM_DMA_LOOPBACK || e>7 || (v&e) || (v && !limit) ||
        b->max_dma_mhz>(v ? limit : 0) || b->rx_only_bridge_compatible>1 ||
        (b->rx_only_bridge_compatible && (e&(EBM_RX|EBM_TX))!=EBM_RX)) return EBM_INVALID;
    writer w={out,capacity};
    put(&w,"{\"schema_version\":1,\"chip\":\""); put(&w,chips[b->chip]);
    put(&w,"\",\"rev\":\""); put(&w,b->rev);
    put(&w,"\",\"flash_bytes\":"); number(&w,b->flash_bytes);
    put(&w,",\"psram_bytes\":"); number(&w,b->psram_bytes);
    put(&w,",\"capabilities\":{\"silicon_verified\":"); features(&w,v);
    put(&w,",\"experimental\":"); features(&w,e);
    put(&w,"},\"rx_only_bridge_compatible\":"); put(&w,b->rx_only_bridge_compatible?"true":"false");
    put(&w,",\"max_dma_mhz\":"); number(&w,b->max_dma_mhz);
    put(&w,",\"usb_mode\":\""); put(&w,b->usb_mode);
    put(&w,"\",\"firmware_id\":\""); put(&w,b->firmware_id);
    put(&w,"\",\"sdk_version\":\""); put(&w,b->sdk_version); put(&w,"\"}");
    if (!w.left) { *out=0; return EBM_NO_SPACE; }
    *w.p=0;
    return EBM_OK;
}
