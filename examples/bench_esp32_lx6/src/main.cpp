// SPDX-License-Identifier: MIT
#include <Arduino.h>
#include "sine.h"
#include "ebm_codec.h"
static uint32_t lut[256];
static uint32_t crc(uint32_t v,const uint8_t *p,int n){while(n--)v=lut[(v^*p++)&255]^(v>>8);return v;}
struct __attribute__((packed)) H{char magic[4];uint8_t v,f,c,r;uint64_t seq;uint32_t n,size,sum;};
static constexpr int N=1024;
static int16_t x[3][N]; static uint8_t b[4096];
static bool sendframe(char mode,uint64_t seq,bool close){
 uint8_t c=mode=='D'&&!close,ov=0;
 H h={{'E','B','M','1'},1,(uint8_t)close,c,0,seq,close?0u:N,25,0};
 auto p=b+sizeof h;
 if(close){uint64_t counts[]={seq*N,seq,0};memcpy(p,counts,24);p[24]=1;}
 else h.size=ebm_encode(c,1,x[seq%3],N,p,sizeof(b)-sizeof h,&ov);
 if(!h.size||ov)return false;
 h.sum=~crc(crc(~0u,(uint8_t*)&h,24),p,h.size);memcpy(b,&h,sizeof h);
 size_t len=h.size+sizeof h;
 return Serial.write(b,len)==len;
}
static void usb(char m){
 uint64_t seq=0;uint32_t t=micros();bool ok=true;
 while(micros()-t<3250000 && ok){ok=sendframe(m,seq++,false);if(!(seq%256))delay(1);}
 ok=ok&&sendframe(m,seq,true);
 Serial.flush();
 uint32_t dt=micros()-t;
 Serial.printf("\nENDUSB %c %u %llu %d\n",m,dt,seq,ok);
}
void setup(){Serial.begin(115200);
 for(unsigned i=0;i<256;i++){unsigned v=i;for(int j=0;j<8;j++)v=(v>>1)^((v&1)?0x82f63b78:0);lut[i]=v;}
 for(int i=0;i<N;i++){x[0][i]=wave[i];x[1][i]=wave[(i*i/128)%1024];x[2][i]=i*4+(i%4);}
}
void measure(char);
void loop(){
 if(!Serial.available()){delay(1);return;}
 char m=Serial.read();
 if(m=='?')Serial.printf("LX6 %u\n",getCpuFrequencyMhz());
 if(m=='F'||m=='L'||m=='M'||m=='H'){Serial.flush();Serial.updateBaudRate(m=='F'?460800:m=='L'?115200:m=='M'?921600:2000000);if(m=='H'){delay(500);Serial.println("LX6 240");for(int i=0;i<3;i++){usb('R');usb('D');}Serial.println("DONE H");}return;}
 if(m=='R'||m=='D')usb(m);
 if(m=='C'||m=='S')measure(m);
 Serial.printf("DONE %c\n",m);Serial.flush();
}
