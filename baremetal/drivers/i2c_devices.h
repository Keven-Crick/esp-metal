/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Thin I2C accessory probe and read helpers (FT3168, FT6336, CST816/820,
 * ES8311, AXP2101, PCF85063, QMI8658, SSD1306, BME280, INA219, MPU6050, TCA9554). */
#ifndef EBM_I2C_DEVICES_H
#define EBM_I2C_DEVICES_H

#include "i2c_master.h"

#define EBM_I2C_ADDR_CST816   0x15u
#define EBM_I2C_ADDR_ES8311   0x18u
#define EBM_I2C_ADDR_TCA9554  0x20u
#define EBM_I2C_ADDR_AXP2101  0x34u
#define EBM_I2C_ADDR_FT3168   0x38u /* Also FT6336 */
#define EBM_I2C_ADDR_SSD1306  0x3cu
#define EBM_I2C_ADDR_INA219   0x40u
#define EBM_I2C_ADDR_PCF85063 0x51u
#define EBM_I2C_ADDR_MPU6050  0x68u
#define EBM_I2C_ADDR_QMI8658  0x6bu
#define EBM_I2C_ADDR_BME280_A 0x76u
#define EBM_I2C_ADDR_BME280_B 0x77u

typedef struct {
    u16 x;
    u16 y;
    u8 points;
    u8 pressed;
} ebm_touch_pt_t;

typedef struct {
    u8 has_tca9554;
    u8 has_ft3168;
    u8 has_cst816;
    u8 has_ssd1306;
    u8 has_bme280;
    u8 bme280_id;
    u8 has_ina219;
    u16 ina219_bus_mv;
    u8 has_mpu6050;
    u8 mpu6050_whoami;
} ebm_i2c_inventory_t;

/* Host-verifiable parsers for touch (5 bytes from reg 0x02) and INA219 bus voltage reg 0x02. */
int ebm_touch_parse_5b(const u8 raw[5], u16 max_x, u16 max_y, ebm_touch_pt_t *out);
u16 ebm_ina219_parse_bus_mv(u8 msb, u8 lsb);

/* Generic 8-bit register read helper (1-byte write + repeated-START 1-byte read). */
ebm_i2c_err_t ebm_i2c_read_reg8(u8 addr7, u8 reg, u8 *val);

/* TCA9554 IO expander (0x20): read/write regs, and Waveshare AMOLED 1.8 reset pulse. */
ebm_i2c_err_t ebm_tca9554_read_reg(u8 addr7, u8 reg, u8 *val);
ebm_i2c_err_t ebm_tca9554_write_reg(u8 addr7, u8 reg, u8 val);
ebm_i2c_err_t ebm_tca9554_amoled18_reset(void);

/* Touch read for FT3168/FT6336 (0x38) or CST816/CST820 (0x15). */
ebm_i2c_err_t ebm_touch_read(u8 addr7, u16 max_x, u16 max_y, ebm_touch_pt_t *out);

/* Sensor / OLED probes. */
ebm_i2c_err_t ebm_ssd1306_probe_init(u8 addr7);
ebm_i2c_err_t ebm_bme280_read_id(u8 addr7, u8 *chip_id);
ebm_i2c_err_t ebm_ina219_read_bus_mv(u8 addr7, u16 *bus_mv);
ebm_i2c_err_t ebm_mpu6050_read_whoami(u8 addr7, u8 *whoami);

/* Probe all supported hobby accessories cleanly without hanging. */
void ebm_i2c_probe_inventory(ebm_i2c_inventory_t *inv);

#endif
