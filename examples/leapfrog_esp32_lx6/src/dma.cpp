// SPDX-License-Identifier: MIT OR Apache-2.0
#include <Arduino.h>
#include "driver/i2s.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_private/periph_ctrl.h"
#include "soc/i2s_struct.h"
#include "soc/rtc_io_reg.h"
#include "soc/lldesc.h"
#include "esp_rom_gpio.h"
#include "ebm_capture.h"
static bool update(void*,uintptr_t a,uint32_t mask,uint32_t val){auto p=(volatile uint32_t*)a;*p=(*p&~mask)|(val&mask);return (*p&mask)==(val&mask);}
static inline uint32_t cc(){uint32_t v;asm volatile("rsr.ccount %0":"=a"(v));return v;}
#include <SPI.h>
#include "driver/pcnt.h"
#include "soc/pcnt_struct.h"
void frame(const void*,uint32_t,bool=false);
static lldesc_t chain[66];
static uint8_t burst[64];
static uint8_t *page[66];

static void pull(bool hi){update(nullptr,RTC_IO_XTAL_32K_PAD_REG,3<<22,hi?1<<22:2<<22);}
static void capture(int bits,int div,int active,int blocks=1){
 auto &r=I2S0;int n=bits?blocks*32768:16384;
 memset(chain,0,sizeof chain);
 for(int i=0;i<n/2048+2;i++){
  auto &d=chain[i];d.owner=1;d.size=2048;d.buf=page[i];memset(page[i],0xa5,2048);
  d.qe.stqe_next=&chain[(i+1)%(n/2048+2)];
 }
 r.int_ena.val=0;r.conf.rx_start=0;r.in_link.stop=1;
 r.lc_conf.in_rst=1;r.lc_conf.in_rst=0;
 r.conf.rx_reset=1;r.conf.rx_reset=0;r.conf.rx_fifo_reset=1;r.conf.rx_fifo_reset=0;
 r.fifo_conf.dscr_en=1;r.rx_eof_num=n/4;r.in_link.val=0;r.in_link.addr=uintptr_t(chain)&0xfffff;
 if(!bits)pull(active==2);
 delayMicroseconds(50);r.int_clr.val=~0u;r.in_link.start=1;
 uint32_t edges=0,t=cc();r.conf.rx_start=1;
 if(bits&&active){delayMicroseconds(40);SPI.writeBytes(burst,64);}
 while(!r.int_raw.in_suc_eof && cc()-t<10000000){
  if(!bits&&active==1&&cc()-t>=(edges+1)*3000)pull(++edges&1);
 }
 uint32_t dt=cc()-t,flags=r.int_raw.val;
 int err=r.int_raw.rx_hung|r.int_raw.rx_wfull<<1|r.int_raw.in_err_eof<<2|r.int_raw.in_dscr_err<<3|r.int_raw.in_dscr_empty<<4;
 r.conf.rx_start=0;r.in_link.stop=1;
 int got=0;for(int i=0;i<n/2048;i++)got+=chain[i].length;
 if(!bits)pull(active==2);
 uint32_t meta[]={uint32_t(bits),uint32_t(div),uint32_t(active),dt,edges,flags,uint32_t(err),uint32_t(got),uint32_t(n),REG_READ(0x3ff66018),REG_READ(0x3ff66010),r.clkm_conf.val,r.sample_rate_conf.val};
 frame(meta,sizeof meta);for(int i=0;i<n/2048;i++)frame(page[i],2048);
}
static void sar(){
 i2s_config_t c={};c.mode=i2s_mode_t(I2S_MODE_MASTER|I2S_MODE_RX|I2S_MODE_ADC_BUILT_IN);c.sample_rate=2000000;c.bits_per_sample=I2S_BITS_PER_SAMPLE_16BIT;c.channel_format=I2S_CHANNEL_FMT_ONLY_LEFT;c.communication_format=I2S_COMM_FORMAT_STAND_I2S;c.dma_buf_count=4;c.dma_buf_len=256;
 if(i2s_driver_install(I2S_NUM_0,&c,0,nullptr)||i2s_set_adc_mode(ADC_UNIT_1,ADC1_CHANNEL_4)||i2s_adc_enable(I2S_NUM_0)){Serial.println("SAR_INIT_FAILED");return;}
 i2s_stop(I2S_NUM_0);
 ebm_sar_timing_t plan;ebm_cap_reg_ops_t op={nullptr,update};
 for(int d:{0,13,12,11,10,9,8}){
  if(d==13 && (!ebm_lx6_solve(16000000/13,&plan)||!ebm_lx6_program(&op,&plan))){Serial.println("PROGRAM_FAILED");break;}
  if(d)I2S0.sample_rate_conf.rx_bck_div_num=d;
  for(int a:{0,2,1})capture(0,d,a);
 }
 i2s_adc_disable(I2S_NUM_0);i2s_driver_uninstall(I2S_NUM_0);
}
static void pwm(int pin,int id,int hz,bool active){
 ledc_timer_config_t t={};t.speed_mode=pin==19?LEDC_LOW_SPEED_MODE:LEDC_HIGH_SPEED_MODE;t.timer_num=ledc_timer_t(id);t.duty_resolution=LEDC_TIMER_1_BIT;t.freq_hz=hz;t.clk_cfg=LEDC_USE_APB_CLK;
 ESP_ERROR_CHECK(ledc_timer_config(&t));ledc_channel_config_t c={};c.gpio_num=pin;c.speed_mode=t.speed_mode;c.timer_sel=t.timer_num;c.channel=ledc_channel_t(id);c.duty=1;
 ESP_ERROR_CHECK(ledc_channel_config(&c));if(!active)ledc_stop(c.speed_mode,c.channel,0);
 gpio_input_enable(gpio_num_t(pin));
}
static void camera(){
 periph_module_enable(PERIPH_I2S0_MODULE);periph_module_reset(PERIPH_I2S0_MODULE);
 auto &r=I2S0;r.conf.val=0;r.conf.rx_slave_mod=1;r.conf2.val=0;r.conf2.lcd_en=1;r.conf2.camera_en=1;
 r.clkm_conf.val=0;r.clkm_conf.clkm_div_num=2;r.clkm_conf.clkm_div_a=1;r.clkm_conf.clk_en=1;
 r.fifo_conf.val=0;r.fifo_conf.rx_fifo_mod_force_en=1;r.fifo_conf.rx_fifo_mod=1;r.fifo_conf.rx_data_num=32;
 r.conf_chan.rx_chan_mod=1;r.sample_rate_conf.rx_bck_div_num=2;r.timing.val=0;
 auto route=[](int p,int s){esp_rom_gpio_connect_in_signal(p,s,false);};
 int pins[]={18,21,22,25,23,26,0x38,0x30};
 SPI.begin(26,-1,23,-1);SPI.beginTransaction(SPISettings(1000000,MSBFIRST,SPI_MODE0));
 gpio_input_enable(gpio_num_t(23));gpio_input_enable(gpio_num_t(26));
 uint16_t l=0xace1;for(auto &v:burst){for(int k=0;k<8;k++)l=(l>>1)^((l&1)?0xb400:0);v=l;}
 route(19,I2S0I_WS_IN_IDX);
 route(0x38,I2S0I_H_SYNC_IDX);route(0x38,I2S0I_H_ENABLE_IDX);route(0x38,I2S0I_V_SYNC_IDX);
 r.sample_rate_conf.rx_bits_mod=8;
 for(int i=0;i<16;i++)route(i<8?pins[i]:0x30,I2S0I_DATA_IN0_IDX+i);
 for(int d:{16,8,4}){
  pwm(19,0,80000000/d,true);
  for(int a:{0,1}){
   for(int i=0;i<4;i++)pwm(pins[i],i,1000000>>i,a);
   for(int b:{1,4})capture(8,d,a,b);
   for(int i=0;i<4;i++)ledc_stop(LEDC_HIGH_SPEED_MODE,ledc_channel_t(i),0);
  }
  ledc_stop(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,0);
 }
 SPI.endTransaction();SPI.end();periph_module_disable(PERIPH_I2S0_MODULE);
}
static void pulses(){
 pcnt_config_t c={};c.pulse_gpio_num=18;c.ctrl_gpio_num=-1;c.pos_mode=PCNT_COUNT_INC;c.counter_h_lim=30000;c.counter_l_lim=-1;
 ESP_ERROR_CHECK(pcnt_unit_config(&c));pcnt_filter_disable(PCNT_UNIT_0);
 for(int mhz:{1,5,10,20})for(int a:{0,1}){
  pwm(18,0,mhz*1000000,a);delay(1);
  for(int ms:{10,50}){
   pcnt_counter_clear(PCNT_UNIT_0);pcnt_counter_resume(PCNT_UNIT_0);
   uint32_t goal=ms*240000, count=0,maxgap=0,prev=PCNT.cnt_unit[0].cnt_val,t=cc(),dt=0;
   do{uint32_t v=PCNT.cnt_unit[0].cnt_val,now=cc()-t;maxgap=max(maxgap,now-dt);dt=now;count+=(30000+v-prev)%30000;prev=v;}while(dt<goal);
   uint32_t m[]={uint32_t(mhz),uint32_t(a),goal,dt,count,maxgap};frame(m,sizeof m);
  }
  ledc_stop(LEDC_HIGH_SPEED_MODE,LEDC_CHANNEL_0,0);
 }
}
void measure(char m){if(m=='P'){pulses();return;}
 int n=m=='S'?10:66;
 for(int i=0;i<n;i++){page[i]=(uint8_t*)heap_caps_malloc(2048,MALLOC_CAP_DMA);assert(page[i]);}
 if(m=='S')sar();else camera();for(int i=0;i<n;i++)free(page[i]);}
