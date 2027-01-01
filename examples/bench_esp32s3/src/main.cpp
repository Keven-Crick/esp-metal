// SPDX-License-Identifier: MIT
#include <Arduino.h>
#include "soc/usb_serial_jtag_reg.h"
#include "sine.h"
#include "ebm_codec.h"
#include "ebm_usb.h"
void cam(); void sar(); void pie();
static bool halt;
bool cool(){
 float t=temperatureRead();
 if(!(t>0 && t<68)) halt=true;
 if(halt) Serial.println("STOP"); else Serial.printf("{\"temp_C\":%.2f}\n",t);
 Serial.flush();return !halt;
}
static uint32_t lut[256];
static uint32_t crc(uint32_t v,const uint8_t *p,int n){while(n--)v=lut[(v^*p++)&255]^(v>>8);return v;}
static bool room(){
 uint32_t t=micros();while(!(REG_READ(USB_SERIAL_JTAG_EP1_CONF_REG)&USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE)) if(micros()-t>200000)return false;
 return true;
}
static int burst(void*,const uint8_t*p,size_t n){
 if(!room())return 0;
 for(size_t i=0;i<n;i++)REG_WRITE(USB_SERIAL_JTAG_EP1_REG,p[i]);
 REG_WRITE(USB_SERIAL_JTAG_EP1_CONF_REG,USB_SERIAL_JTAG_WR_DONE);return 1;
}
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
 if(mode=='R'||mode=='D')return ebm_jtag_send(burst,nullptr,b,len)==len;
 size_t step=mode=='A'?64:512;
 for(size_t i=0;i<len;i+=step){size_t n=std::min(step,len-i);if(Serial.write(b+i,n)!=n)return false;}
 return true;
}
static void usb(char m){
 bool direct=m=='R'||m=='D'; Serial.flush();delay(3);
 if(direct)REG_CLR_BIT(USB_SERIAL_JTAG_INT_ENA_REG,USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA);
 uint64_t seq=0;uint32_t t=micros();bool ok=true;
 while(micros()-t<5000000 && ok){ok=sendframe(m,seq++,false);if(!(seq%256))delay(1);}
 ok=ok&&sendframe(m,seq,true);
 if(direct){ok=room()&&ok; REG_SET_BIT(USB_SERIAL_JTAG_INT_ENA_REG,USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA);}else Serial.flush();
 uint32_t dt=micros()-t;
 Serial.printf("\nENDUSB %c %u %llu %d\n",m,dt,seq,ok);
}
void setup(){Serial.begin(115200);
 for(unsigned i=0;i<256;i++){unsigned v=i;for(int j=0;j<8;j++)v=(v>>1)^((v&1)?0x82f63b78:0);lut[i]=v;}
 for(int i=0;i<N;i++){x[0][i]=wave[i];x[1][i]=wave[(i*i/128)%1024];x[2][i]=i*4+(i%4);}
}
void loop(){if(!Serial.available()){delay(1);return;}char m=Serial.read();
 if(m=='?'){Serial.printf("EBM3 %u\n",getCpuFrequencyMhz());return;}
 if(!cool())return;
 switch(m){case 'A':case 'B':case 'R':case 'D':usb(m);break;case 'C':cam();break;case 'S':sar();break;case 'P':pie();break;}
 Serial.printf("DONE %c\n",m);Serial.flush();}
