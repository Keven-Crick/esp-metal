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
static lldesc_t chain[18];
static uint8_t *buf;
static void pull(bool hi){update(nullptr,RTC_IO_XTAL_32K_PAD_REG,3<<22,hi?1<<22:2<<22);}
static void capture(int bits,int div,int active){
 auto &r=I2S0;int n=bits?32768:16384;
 memset(buf,0xa5,n+4096);memset(chain,0,sizeof chain);
 for(int i=0;i<n/2048+2;i++){
  auto &d=chain[i];d.owner=1;d.size=2048;d.buf=buf+i*2048;
  if(i<n/2048+1)d.qe.stqe_next=&chain[i+1];
 }
 r.int_ena.val=0;r.conf.rx_start=0;r.in_link.stop=1;
 r.lc_conf.in_rst=1;r.lc_conf.in_rst=0;
 r.conf.rx_reset=1;r.conf.rx_reset=0;r.conf.rx_fifo_reset=1;r.conf.rx_fifo_reset=0;
 r.fifo_conf.dscr_en=1;r.rx_eof_num=n/4;r.in_link.val=0;r.in_link.addr=uintptr_t(chain)&0xfffff;
 if(!bits)pull(false);
 delayMicroseconds(50);r.int_clr.val=~0u;r.in_link.start=1;
 uint32_t edges=0,t=cc();r.conf.rx_start=1;
 while(!r.int_raw.in_suc_eof && cc()-t<10000000){
  if(!bits&&active&&cc()-t>=(edges+1)*3000)pull(++edges&1);
 }
 uint32_t dt=cc()-t,flags=r.int_raw.val;
 int err=r.int_raw.rx_hung|r.int_raw.rx_wfull<<1|r.int_raw.in_err_eof<<2|r.int_raw.in_dscr_err<<3|r.int_raw.in_dscr_empty<<4;
 r.conf.rx_start=0;r.in_link.stop=1;
 int got=0;for(int i=0;i<n/2048;i++)got+=chain[i].length;
 if(!bits)pull(false);
 Serial.printf("BLOCK %d %d %d %u %u %u %d %d %d %x %x %x %x\n",bits,div,active,dt,edges,flags,err,got,n,REG_READ(0x3ff66018),REG_READ(0x3ff66010),r.clkm_conf.val,r.sample_rate_conf.val);
 Serial.write(buf,n);Serial.flush();
}
static void sar(){
 i2s_config_t c={};c.mode=i2s_mode_t(I2S_MODE_MASTER|I2S_MODE_RX|I2S_MODE_ADC_BUILT_IN);c.sample_rate=2000000;c.bits_per_sample=I2S_BITS_PER_SAMPLE_16BIT;c.channel_format=I2S_CHANNEL_FMT_ONLY_LEFT;c.communication_format=I2S_COMM_FORMAT_STAND_I2S;c.dma_buf_count=4;c.dma_buf_len=256;
 if(i2s_driver_install(I2S_NUM_0,&c,0,nullptr)||i2s_set_adc_mode(ADC_UNIT_1,ADC1_CHANNEL_4)||i2s_adc_enable(I2S_NUM_0)){Serial.println("SAR_INIT_FAILED");return;}
 i2s_stop(I2S_NUM_0);
 ebm_sar_timing_t plan;ebm_cap_reg_ops_t op={nullptr,update};
 for(int d:{0,13,12,11,10,9,8}){
  if(d==13 && (!ebm_lx6_solve(16000000/13,&plan)||!ebm_lx6_program(&op,&plan))){Serial.println("PROGRAM_FAILED");break;}
  if(d)I2S0.sample_rate_conf.rx_bck_div_num=d;
  for(int a:{0,1})capture(0,d,a);
 }
 i2s_adc_disable(I2S_NUM_0);i2s_driver_uninstall(I2S_NUM_0);
}
static void pwm(int pin,int id,int hz,bool active){
 ledc_timer_config_t t={};t.speed_mode=LEDC_HIGH_SPEED_MODE;t.timer_num=ledc_timer_t(id);t.duty_resolution=LEDC_TIMER_1_BIT;t.freq_hz=hz;t.clk_cfg=LEDC_USE_APB_CLK;
 ESP_ERROR_CHECK(ledc_timer_config(&t));ledc_channel_config_t c={};c.gpio_num=pin;c.speed_mode=t.speed_mode;c.timer_sel=t.timer_num;c.channel=ledc_channel_t(id);c.duty=1;
 ESP_ERROR_CHECK(ledc_channel_config(&c));if(!active)ledc_stop(c.speed_mode,c.channel,0);
 if(pin==18){PIN_INPUT_ENABLE(PERIPHS_IO_MUX_GPIO18_U);}else{PIN_INPUT_ENABLE(PERIPHS_IO_MUX_GPIO19_U);}
}
static void camera(){
 periph_module_enable(PERIPH_I2S0_MODULE);periph_module_reset(PERIPH_I2S0_MODULE);
 auto &r=I2S0;r.conf.val=0;r.conf.rx_slave_mod=1;r.conf2.val=0;r.conf2.lcd_en=1;r.conf2.camera_en=1;
 r.clkm_conf.val=0;r.clkm_conf.clkm_div_num=2;r.clkm_conf.clkm_div_a=1;r.clkm_conf.clk_en=1;
 r.fifo_conf.val=0;r.fifo_conf.rx_fifo_mod_force_en=1;r.fifo_conf.rx_fifo_mod=1;r.fifo_conf.rx_data_num=32;
 r.conf_chan.rx_chan_mod=1;r.sample_rate_conf.rx_bck_div_num=2;r.timing.val=0;
 auto route=[](int p,int s){esp_rom_gpio_connect_in_signal(p,s,false);};
 route(18,I2S0I_DATA_IN0_IDX);route(19,I2S0I_WS_IN_IDX);
 route(0x38,I2S0I_H_SYNC_IDX);route(0x38,I2S0I_H_ENABLE_IDX);route(0x38,I2S0I_V_SYNC_IDX);
 for(int bits:{8,16}){
  r.sample_rate_conf.rx_bits_mod=bits;
  for(int i=1;i<16;i++)route(i<bits && i%2?0x38:0x30,I2S0I_DATA_IN0_IDX+i);
  for(int d:{16,8,4,3,2})for(int a:{0,1}){
   pwm(18,0,1000000,a);pwm(19,1,80000000/d,true);capture(bits,d,a);
   for(int i=0;i<2;i++)ledc_stop(LEDC_HIGH_SPEED_MODE,ledc_channel_t(i),0);
  }
 }
 periph_module_disable(PERIPH_I2S0_MODULE);
}
void measure(char m){buf=(uint8_t*)heap_caps_malloc(36864,MALLOC_CAP_DMA);if(!buf)return;
 if(m=='S')sar();else camera();free(buf);}
