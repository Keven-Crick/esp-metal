/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Thin I2C accessory probes and parsers. */
#include "i2c_devices.h"

__attribute__((optimize("Os")))
int ebm_touch_parse_5b(const u8 raw[5], u16 max_x, u16 max_y, ebm_touch_pt_t *out)
{
    if (!raw || !out || max_x == 0u || max_y == 0u) return 0;
    u8 pts = raw[0] & 0x0fu;
    out->points = pts;
    if (pts == 0u) {
        out->pressed = 0u;
        out->x = 0u;
        out->y = 0u;
        return 1;
    }
    u16 x = (u16)((((u16)(raw[1] & 0x0fu)) << 8) | (u16)raw[2]);
    u16 y = (u16)((((u16)(raw[3] & 0x0fu)) << 8) | (u16)raw[4]);
    if (x >= max_x) x = (u16)(max_x - 1u);
    if (y >= max_y) y = (u16)(max_y - 1u);
    out->x = x;
    out->y = y;
    out->pressed = 1u;
    return 1;
}

u16 ebm_ina219_parse_bus_mv(u8 msb, u8 lsb)
{
    /* INA219 Bus Voltage Register 0x02: bits [15:3] * 4 mV. */
    u16 raw = (u16)(((u16)msb << 8) | (u16)lsb);
    return (u16)((raw >> 3) * 4u);
}

__attribute__((optimize("Os")))
ebm_i2c_err_t ebm_i2c_read_reg8(u8 addr7, u8 reg, u8 *val)
{
    if (!val) return EBM_I2C_ERR_ARG;
    return ebm_i2c_write_read(addr7, &reg, 1u, val, 1u);
}

__attribute__((optimize("Os")))
ebm_i2c_err_t ebm_tca9554_read_reg(u8 addr7, u8 reg, u8 *val)
{
    return ebm_i2c_read_reg8(addr7, reg, val);
}

__attribute__((optimize("Os")))
ebm_i2c_err_t ebm_tca9554_write_reg(u8 addr7, u8 reg, u8 val)
{
    u8 buf[2] = { reg, val };
    return ebm_i2c_write(addr7, buf, 2u);
}

__attribute__((optimize("Os")))
ebm_i2c_err_t ebm_tca9554_amoled18_reset(void)
{
    /* Waveshare AMOLED 1.8: TCA9554 (0x20) pins 0..2 = panel reset, panel power, touch reset.
     * Preserve upper expander bits [7:3] (e.g., P7 SD card CS). */
    ebm_i2c_err_t err = ebm_i2c_probe(EBM_I2C_ADDR_TCA9554);
    if (err != EBM_I2C_OK) return err;
    u8 cfg_cur = 0xffu;
    u8 out_cur = 0xffu;
    (void)ebm_tca9554_read_reg(EBM_I2C_ADDR_TCA9554, 0x03u, &cfg_cur);
    (void)ebm_tca9554_read_reg(EBM_I2C_ADDR_TCA9554, 0x01u, &out_cur);
    err = ebm_tca9554_write_reg(EBM_I2C_ADDR_TCA9554, 0x03u, (u8)(cfg_cur & 0xf8u)); /* P0..P2 outputs */
    if (err != EBM_I2C_OK) return err;
    err = ebm_tca9554_write_reg(EBM_I2C_ADDR_TCA9554, 0x01u, (u8)(out_cur & 0xf8u)); /* assert P0..P2 low */
    if (err != EBM_I2C_OK) return err;
#if !defined(EBM_HOST)
    delay_us(20000);
#endif
    err = ebm_tca9554_write_reg(EBM_I2C_ADDR_TCA9554, 0x01u, (u8)((out_cur & 0xf8u) | 0x07u)); /* release high */
    if (err != EBM_I2C_OK) return err;
#if !defined(EBM_HOST)
    delay_us(120000);
#endif
    return EBM_I2C_OK;
}

__attribute__((optimize("Os")))
ebm_i2c_err_t ebm_touch_read(u8 addr7, u16 max_x, u16 max_y, ebm_touch_pt_t *out)
{
    if (!out) return EBM_I2C_ERR_ARG;
    u8 reg = 0x02u;
    u8 raw[5] = { 0u, 0u, 0u, 0u, 0u };
    ebm_i2c_err_t err = ebm_i2c_write_read(addr7, &reg, 1u, raw, 5u);
    if (err != EBM_I2C_OK) return err;
    return ebm_touch_parse_5b(raw, max_x, max_y, out) ? EBM_I2C_OK : EBM_I2C_ERR_ARG;
}

ebm_i2c_err_t ebm_ssd1306_probe_init(u8 addr7)
{
    ebm_i2c_err_t err = ebm_i2c_probe(addr7);
    if (err != EBM_I2C_OK) return err;
    static const u8 init_cmds[8] = {
        0x00u, 0xaeu, 0x8du, 0x14u, 0x81u, 0x7fu, 0xa4u, 0xafu
    };
    return ebm_i2c_write(addr7, init_cmds, 8u);
}

ebm_i2c_err_t ebm_bme280_read_id(u8 addr7, u8 *chip_id)
{
    if (!chip_id) return EBM_I2C_ERR_ARG;
    u8 reg = 0xd0u;
    return ebm_i2c_write_read(addr7, &reg, 1u, chip_id, 1u);
}

ebm_i2c_err_t ebm_ina219_read_bus_mv(u8 addr7, u16 *bus_mv)
{
    if (!bus_mv) return EBM_I2C_ERR_ARG;
    u8 reg = 0x02u;
    u8 raw[2] = { 0u, 0u };
    ebm_i2c_err_t err = ebm_i2c_write_read(addr7, &reg, 1u, raw, 2u);
    if (err != EBM_I2C_OK) return err;
    *bus_mv = ebm_ina219_parse_bus_mv(raw[0], raw[1]);
    return EBM_I2C_OK;
}

ebm_i2c_err_t ebm_mpu6050_read_whoami(u8 addr7, u8 *whoami)
{
    if (!whoami) return EBM_I2C_ERR_ARG;
    u8 reg = 0x75u;
    return ebm_i2c_write_read(addr7, &reg, 1u, whoami, 1u);
}

void ebm_i2c_probe_inventory(ebm_i2c_inventory_t *inv)
{
    if (!inv) return;
    inv->has_tca9554 = (ebm_i2c_probe(EBM_I2C_ADDR_TCA9554) == EBM_I2C_OK) ? 1u : 0u;
    inv->has_ft3168  = (ebm_i2c_probe(EBM_I2C_ADDR_FT3168)  == EBM_I2C_OK) ? 1u : 0u;
    inv->has_cst816  = (ebm_i2c_probe(EBM_I2C_ADDR_CST816)  == EBM_I2C_OK) ? 1u : 0u;
    inv->has_ssd1306 = (ebm_i2c_probe(EBM_I2C_ADDR_SSD1306) == EBM_I2C_OK) ? 1u : 0u;

    inv->has_bme280 = 0u;
    inv->bme280_id = 0u;
    u8 id = 0u;
    if (ebm_bme280_read_id(EBM_I2C_ADDR_BME280_A, &id) == EBM_I2C_OK ||
        ebm_bme280_read_id(EBM_I2C_ADDR_BME280_B, &id) == EBM_I2C_OK) {
        inv->has_bme280 = 1u;
        inv->bme280_id = id;
    }

    inv->has_ina219 = 0u;
    inv->ina219_bus_mv = 0u;
    u16 mv = 0u;
    if (ebm_ina219_read_bus_mv(EBM_I2C_ADDR_INA219, &mv) == EBM_I2C_OK) {
        inv->has_ina219 = 1u;
        inv->ina219_bus_mv = mv;
    }

    inv->has_mpu6050 = 0u;
    inv->mpu6050_whoami = 0u;
    u8 who = 0u;
    if (ebm_mpu6050_read_whoami(EBM_I2C_ADDR_MPU6050, &who) == EBM_I2C_OK) {
        inv->has_mpu6050 = 1u;
        inv->mpu6050_whoami = who;
    }
}
