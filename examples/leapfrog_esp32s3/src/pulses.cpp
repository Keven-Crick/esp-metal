// SPDX-License-Identifier: MIT
#include <Arduino.h>
#include "driver/rmt_tx.h"
#include "driver/pulse_cnt.h"
#include "esp_cpu.h"
extern bool cool();
void pulses(){
 pcnt_unit_config_t u{}; u.low_limit=-30000;u.high_limit=30000;
 pcnt_unit_handle_t unit;pcnt_channel_handle_t channel;
 pcnt_chan_config_t pc{};pc.edge_gpio_num=18;pc.level_gpio_num=-1;pc.flags.io_loop_back=true;
 rmt_tx_channel_config_t cfg{};cfg.gpio_num=GPIO_NUM_18;cfg.clk_src=RMT_CLK_SRC_APB;
 cfg.resolution_hz=80000000;cfg.mem_block_symbols=48;cfg.trans_queue_depth=1;cfg.flags.io_loop_back=true;
 rmt_channel_handle_t tx;rmt_encoder_handle_t enc;rmt_copy_encoder_config_t ec{};
 #define OK(x) do{int e=(x);if(e){Serial.printf("ERR %d %d\n",__LINE__,e);return;}}while(0)
 OK(pcnt_new_unit(&u,&unit));OK(pcnt_new_channel(unit,&pc,&channel));
 OK(pcnt_channel_set_edge_action(channel,PCNT_CHANNEL_EDGE_ACTION_INCREASE,PCNT_CHANNEL_EDGE_ACTION_HOLD));
 OK(rmt_new_tx_channel(&cfg,&tx));OK(rmt_new_copy_encoder(&ec,&enc));OK(rmt_enable(tx));OK(pcnt_unit_enable(unit));OK(pcnt_unit_start(unit));
 for(int f:{0,1,5,10,20,40})for(int n:{1000,10000}){
 if(!cool())return;
 rmt_symbol_word_t sym[40]{};for(auto &s:sym){s.level0=1;s.duration0=s.duration1=f?40/f:1;}
 rmt_transmit_config_t tc{};tc.loop_count=250;
 OK(pcnt_unit_clear_count(unit));auto start=esp_cpu_get_cycle_count();
 if(f){OK(rmt_transmit(tx,enc,sym,n/250*sizeof(*sym),&tc));OK(rmt_tx_wait_all_done(tx,100));}else delayMicroseconds(n);
 auto dt=esp_cpu_get_cycle_count()-start;int count;OK(pcnt_unit_get_count(unit,&count));
 Serial.printf("P %d %d %d %u\n",f,n,count,dt);
 }
 OK(rmt_disable(tx));OK(rmt_del_channel(tx));OK(rmt_del_encoder(enc));OK(pcnt_unit_stop(unit));OK(pcnt_unit_disable(unit));OK(pcnt_del_channel(channel));OK(pcnt_del_unit(unit));
}
