// SPDX-License-Identifier: MIT
#include <Arduino.h>
static uint32_t lut[256];
static uint32_t crc(uint32_t v,const uint8_t *p,int n){while(n--)v=lut[(v^*p++)&255]^(v>>8);return v;}
struct __attribute__((packed)) H{char magic[4];uint8_t v,f,c,r;uint64_t seq;uint32_t n,size,sum;};
void setup(){Serial.begin(115200);
 for(unsigned i=0;i<256;i++){unsigned v=i;for(int j=0;j<8;j++)v=(v>>1)^((v&1)?0x82f63b78:0);lut[i]=v;}
}
static uint64_t seq,total;
void frame(const void *data,uint32_t size,bool last=false){
 H h={{'E','B','M','1'},1,uint8_t(last),0,0,seq++,last?0:size/2,size,0};total+=h.n;
 auto p=(const uint8_t*)data;h.sum=~crc(crc(~0u,(uint8_t*)&h,24),p,size);
 Serial.write((uint8_t*)&h,sizeof h);Serial.write(p,size);
}
void measure(char);
void loop(){
 if(!Serial.available()){delay(1);return;}
 char m=Serial.read();if(m=='?'){Serial.printf("LX6 %u\n",getCpuFrequencyMhz());return;}
 if(m=='C'||m=='S'||m=='P'){
 seq=total=0;measure(m);uint64_t end[]={total,seq,0,1};frame(end,25,true);Serial.flush();}
}
