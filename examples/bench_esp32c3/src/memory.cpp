// SPDX-License-Identifier: MIT OR Apache-2.0
extern void telemetry(const char*,...);
#include <Arduino.h>
#include "esp_async_memcpy.h"
#include "esp_cpu.h"
#include "esp_rom_crc.h"
extern bool cool();
namespace {
DMA_ATTR static uint8_t src[32768], dst[32768];
static volatile bool done;
bool IRAM_ATTR finish(async_memcpy_handle_t,async_memcpy_event_t*,void*){done=true;return false;}
uint32_t ticks(){asm volatile("" ::: "memory");return esp_cpu_get_cycle_count();}
}
void m2m(){
 async_memcpy_config_t cfg=ASYNC_MEMCPY_DEFAULT_CONFIG(); cfg.backlog=16;
 async_memcpy_handle_t h=nullptr;
 if(esp_async_memcpy_install_gdma_ahb(&cfg,&h)!=ESP_OK){telemetry("INSTALL_FAIL" "\r\n");return;}
 uint32_t v=0x2232;
 for(auto &b:src){v=v*1664525u+1013904223u;b=v>>24;}
 for(unsigned n:{4096u,16384u,32768u})for(int dma:{0,1}){
  uint32_t best=UINT32_MAX,expected=esp_rom_crc32_le(0,src,n);
  for(int i=0;i<=9;i++){
   if(!cool()){esp_async_memcpy_uninstall(h);return;}
   memset(dst,0,n);done=false;
   uint32_t start=ticks();
   if(dma){
    esp_err_t e=esp_async_memcpy(h,dst,src,n,finish,nullptr);
    if(e){telemetry("M2M_ERR %d\n",e);return;}
    while(!done)if(ticks()-start>16000000){telemetry("M2M_TIMEOUT" "\r\n");return;}
   }else memcpy(dst,src,n);
   uint32_t dt=ticks()-start;
   if(memcmp(dst,src,n)||esp_rom_crc32_le(0,dst,n)!=expected){telemetry("COPY_FAIL" "\r\n");return;}
   if(i && dt<best)best=dt;
  }
  dst[n/2]^=1;
  telemetry("{\"bytes\":%u,\"dma\":%d,\"cycles\":%u,\"crc\":%u,\"flipped\":%u}\n",n,dma,unsigned(best),unsigned(expected),unsigned(esp_rom_crc32_le(0,dst,n)));
 }
 esp_async_memcpy_uninstall(h);
}
