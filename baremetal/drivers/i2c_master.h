/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level I2C0 master driver for ESP32-S3, ESP32-C3, and classic ESP32 (LX6). */
#ifndef EBM_I2C_MASTER_H
#define EBM_I2C_MASTER_H

#include "ebm_types.h"

typedef enum {
    EBM_I2C_OK          =  0,
    EBM_I2C_ERR_ARG     = -1,
    EBM_I2C_ERR_NACK    = -2,
    EBM_I2C_ERR_TIMEOUT = -3,
    EBM_I2C_ERR_ARB     = -4,
    EBM_I2C_ERR_BUSY    = -5,
    EBM_I2C_ERR_STUCK   = -6
} ebm_i2c_err_t;

typedef enum {
    EBM_I2C_OP_RSTART = 0,
    EBM_I2C_OP_WRITE  = 1,
    EBM_I2C_OP_READ   = 2,
    EBM_I2C_OP_STOP   = 3,
    EBM_I2C_OP_END    = 4
} ebm_i2c_op_t;

typedef struct {
    u32 scl_low;
    u32 scl_high;
    u32 scl_wait_high;
    u32 sda_hold;
    u32 sda_sample;
    u32 start_hold;
    u32 rstart_setup;
    u32 stop_hold;
    u32 stop_setup;
} ebm_i2c_timing_t;

/* Host-verifiable I2C timing register calculation (100 kHz / 400 kHz). */
int ebm_i2c_calc_timing(u32 src_hz, u32 bus_hz, ebm_i2c_timing_t *out);

/* Host-verifiable I2C_COMDn_REG command encoder.
 * s3_c3_opcodes=1 uses S3/C3 encoding (6=RSTART,1=WRITE,3=READ,2=STOP,4=END).
 * s3_c3_opcodes=0 uses classic LX6 encoding (0=RSTART,1=WRITE,2=READ,3=STOP,4=END). */
u32 ebm_i2c_encode_cmd(int s3_c3_opcodes, ebm_i2c_op_t op,
                       int ack_val, int ack_exp, int ack_chk, u8 byte_num);

/* 9-clock bus-stuck recovery on SDA/SCL open-drain GPIOs. Returns 1 if idle high, 0 if still low. */
int ebm_i2c_bus_recover(u32 pin_sda, u32 pin_scl);

/* Initialize I2C0 master at 100000 or 400000 Hz. Never hangs on floating/stuck lines. */
ebm_i2c_err_t ebm_i2c_init(u32 pin_sda, u32 pin_scl, u32 bus_hz);

/* Bounded fail-closed I2C0 master transactions (addr7 in 0x08..0x77). */
ebm_i2c_err_t ebm_i2c_probe(u8 addr7);
ebm_i2c_err_t ebm_i2c_write(u8 addr7, const u8 *tx, u32 tx_len);
ebm_i2c_err_t ebm_i2c_read(u8 addr7, u8 *rx, u32 rx_len);
ebm_i2c_err_t ebm_i2c_write_read(u8 addr7, const u8 *tx, u32 tx_len, u8 *rx, u32 rx_len);

/* Scan 0x08..0x77; sets bit (addr & 31) in found_bitmap[addr >> 5]. Returns count found. */
u32 ebm_i2c_scan(u32 found_bitmap[4]);

#endif
