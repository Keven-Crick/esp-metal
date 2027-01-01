/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2019-2026 Espressif Systems (Shanghai) CO LTD */
/* SPDX-FileCopyrightText: 2026 Keven Crick */
/* Start value for ADC1 of ESP32-S3 and ESP32-C3. The converter subtracts it from every reading. Without it an ESP32-S3 read
 * about 1,960 for 0 V and an ESP32-C3 about 1,680, and the readings reached 4,095 far too early. The factory stores the
 * right value for each chip in the eFuses. With it the readings are the raw codes that ESP-IDF gives.
 *
 * The input of the ADC can also be connected to voltages inside the chip. ESP-IDF's boot loader does that for a moment, to make
 * random numbers. If a USB reset comes just then, the connection stays, and every reading is wrong. So it is taken away here.
 *
 * Rewritten for this project after ESP-IDF v5.5.6, so this file is only under that project's licence.
 * From its components folder:
 *   efuse/esp32s3/esp_efuse_rtc_calib.c, efuse/esp32c3/esp_efuse_rtc_calib.c     the start value from the eFuses
 *   efuse/esp32s3/esp_efuse_table.csv, efuse/esp32c3/esp_efuse_table.csv         the eFuse fields
 *   hal/esp32s3/include/hal/adc_ll.h, hal/esp32c3/include/hal/adc_ll.h           which registers, and the reference
 *   bootloader_support/src/bootloader_random_esp32s3.c, bootloader_random_esp32c3.c     what the boot loader connects
 *   soc/esp32s3/include/soc/regi2c_saradc.h, soc/esp32c3/include/soc/regi2c_saradc.h    the bits for that */
#include "ebm.h"
#define WRITE(register,value) (void)analog_bus(BIT(24)|(value)<<16|(register)<<8|0x69u)
#define READ(register) analog_bus((register)<<8|0x69u)
/* For the widest input range (attenuation 3). Returns the start value, or 0 if the factory stored none. */
u32 adc_start_value(void) {
#ifdef S3
    u32 a=REG(0x6000706c), b=REG(0x60007070), reference=4;
    u32 start=2010+(a>>21&255)+((a>>29|b<<3)&63)+(b>>3&63)+(b>>9&63); /* one part for each attenuation from 0 to 3 */
#else
    u32 a=REG(0x6000886c), b=REG(0x60008870), reference=1;
    u32 start=1000+(b>>18&1023);
#endif
    if ((a&3)!=1) start=0;
    REG(0x60008034)|=BIT(22); /* power for this part of the bus */
    WRITE(0u,start&255);
    WRITE(1u,(READ(1u)&0xf0u)|start>>8);
    WRITE(2u,(READ(2u)&0x8fu)|reference<<4);
    WRITE(7u,0u); /* each bit connects something inside the chip */
    return start;
}
