/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2022-2025 Espressif Systems (Shanghai) CO LTD */
/* SPDX-FileCopyrightText: 2026 Keven Crick */
/* The ESP32-C5 keeps some analog settings behind an internal I2C bus. This file reaches the three blocks that start-up
 * and the sensors need: the voltage regulators, the 480 MHz PLL, and the ADC with the temperature sensor. It sets the
 * core voltage, starts the PLL and powers the sensors.
 *
 * Rewritten for this project after ESP-IDF v5.5.6, so this file is only under that project's licence.
 * From its components folder:
 *   esp_rom/patches/esp_rom_hp_regi2c_esp32c5.c      a transfer on the bus
 *   esp_hw_support/port/esp32c5/rtc_clk_init.c       clocks for the bus, core voltage
 *   hal/esp32c5/include/hal/regi2c_ctrl_ll.h         the bus clock, power for the sensors, PLL calibration
 *   hal/esp32c5/include/hal/clk_tree_ll.h            PLL settings
 *   esp_hw_support/port/esp32c5/pmu_param.c          how much voltage */
#include "ebm_c5.h"

#define BUS(off)   REG(0x600AF800u + (off))
#define CALIBRATE  BUS(0x18u) /* bit 2: stop, 3: start, 24: done */
#define BLOCKS_OFF BUS(0x1Cu) /* one bit per block that is not addressed */
#define ROUTING    BUS(0x20u) /* one bit per block: 1 = first master, 0 = second */
#define WRITE      EBM_BIT(24)
#define BUSY       EBM_BIT(25)

/* One transfer. Returns the master's register, or all ones if the bus hangs for 2 ms or the block is not one of ours. */
static u32 transfer(u8 block, u32 request)
{
    const u32 bit = block == C5_ANA_PLL ? 7u : block == C5_ANA_SAR ? 9u : block == C5_ANA_REGULATORS ? 10u : 0u;
    if (!bit) return ~0u;
    BLOCKS_OFF = 0x00FFFFFFu & ~EBM_BIT(bit);
    volatile u32 *master = &BUS((ROUTING & EBM_BIT(bit + 2u)) ? 0x00u : 0x04u);
    const u32 start = cycles();
    while (*master & BUSY) if (cycles() - start > CPU_MHZ * 2000u) return ~0u;
    *master = request | block;
    while (*master & BUSY) if (cycles() - start > CPU_MHZ * 2000u) return ~0u;
    return *master;
}

u8 c5_ana_read(u8 block, u8 reg)
{
    return (u8)(transfer(block, (u32)reg << 8) >> 16);
}

void c5_ana_write(u8 block, u8 reg, u8 value)
{
    (void)transfer(block, WRITE | (u32)value << 16 | (u32)reg << 8);
}

void c5_ana_write_bits(u8 block, u8 reg, u32 msb, u32 lsb, u32 value)
{
    const u32 mask = ((2u << (msb - lsb)) - 1u) << lsb;
    c5_ana_write(block, reg, (u8)((c5_ana_read(block, reg) & ~mask) | (value << lsb & mask)));
}

/* The bus takes its clock from the PLL, so power that first: a boot without USB may have left it off. */
static void bus_on(void)
{
    REG(C5_PMU_IMM_HP_CK_PWR) = EBM_BIT(28) | EBM_BIT(29) | EBM_BIT(30) | EBM_BIT(25); /* the PLL and its settings */
    ebm_fence();
    delay_us(50u);
    REG(C5_PCR_PLL_DIV_CLK_EN) |= 0x1FFu; /* 240, 160, 120, 80, 60, 48 and 40 MHz outputs */
    ebm_fence();
    REG(C5_PCR_MODEM_CONF) = (REG(C5_PCR_MODEM_CONF) | EBM_BIT(0) | EBM_BIT(2)) & ~EBM_BIT(1); /* clocks on, reset off */
    ebm_fence();
    REG(C5_PMU_HP_ACT_ICG_MODEM) = (REG(C5_PMU_HP_ACT_ICG_MODEM) & ~(3u << 30)) | (2u << 30);
    REG(C5_MODEM_SYSCON_BASE + 0x0Cu) |= 0xFu << 28;                 /* do not gate MODEM_APB, */
    REG(C5_MODEM_LPCON_BASE + 0x20u)  |= (0xFu << 28) | (0xFu << 24); /* LP_APB and the bus */
    REG(C5_PMU_IMM_MODEM_ICG) = EBM_BIT(31);
    REG(C5_PMU_IMM_SLP_SYSCLK) = EBM_BIT(28);
    ebm_fence();
    REG(C5_MODEM_LPCON_BASE + 0x18u) |= EBM_BIT(2);   /* bus clock on */
    REG(C5_MODEM_LPCON_BASE + 0x1Cu) |= EBM_BIT(2);   /* and kept on */
    REG(C5_MODEM_SYSCON_BASE + 0x04u) |= EBM_BIT(12); /* from the 160 MHz clock */
    ebm_fence();
}

/* Call this first, with the CPU on the crystal: it also switches the bus on. After power-up the core voltage has one value for all chips. The factory
 * stores what each chip needs. The three steps on top are there because the voltage dips when the clock goes up. Without
 * a stored value the code is 28.
 * Returns 1 << 16 if the regulators really follow these codes | low-power part << 8 | core. */
u32 c5_core_voltage(void)
{
    const u32 stored = (REG(C5_EFUSE_BASE + 0x4Cu) >> 8 & 31u) >= 2u ? REG(C5_EFUSE_BASE + 0x50u) : 0u; /* block version */
    u32 core = stored >> 10 & 15u, lp = stored >> 14 & 15u;
    core = !core ? 28u : core > 12u ? 31u : core + 19u;
    lp = !lp ? 28u : lp > 12u ? 31u : lp + 19u;
    REG(C5_PMU_LP_REGULATOR) = (REG(C5_PMU_LP_REGULATOR) & ~(31u << 27)) | lp << 27;
    REG(C5_PMU_CORE_REGULATOR) = (REG(C5_PMU_CORE_REGULATOR) & ~(31u << 27)) | core << 27 | EBM_BIT(14); /* not automatic */
    ebm_fence();
    /* Until now the regulators used codes of their own. Let them follow these two. */
    bus_on();
    c5_ana_write_bits(C5_ANA_REGULATORS, 5u, 7u, 7u, 1u);
    c5_ana_write_bits(C5_ANA_REGULATORS, 7u, 7u, 7u, 1u);
    c5_ana_write_bits(C5_ANA_REGULATORS, 13u, 3u, 2u, 0u);
    delay_us(40u);
    const u32 follow = c5_ana_read(C5_ANA_REGULATORS, 5u) & c5_ana_read(C5_ANA_REGULATORS, 7u) & 0x80u;
    return follow << 9 | REG(C5_PMU_LP_REGULATOR) >> 27 << 8 | REG(C5_PMU_CORE_REGULATOR) >> 27;
}

/* The CPU must still run from the crystal, so the waits here take five times as long as they say.
 * Returns 1 << 8 if the PLL is ready to use | its status register: bits 3:0 calibration result, 4 and 5 out of range.
 * Bit 7 is called lock, but it reads 0 even while the PLL runs, so it says nothing. */
u32 c5_ana_start_pll(void)
{
    CALIBRATE = (CALIBRATE & ~EBM_BIT(2)) | EBM_BIT(3);
    c5_ana_write(C5_ANA_PLL, 2u, (5u << 4) | 1u);     /* 48 MHz crystal to 480 MHz */
    c5_ana_write(C5_ANA_PLL, 3u, 10u);
    c5_ana_write_bits(C5_ANA_PLL, 5u, 2u, 0u, 1u);
    c5_ana_write_bits(C5_ANA_PLL, 5u, 6u, 4u, 1u);
    c5_ana_write_bits(C5_ANA_PLL, 6u, 7u, 6u, 1u);
    c5_ana_write_bits(C5_ANA_PLL, 6u, 5u, 4u, 3u);
    c5_ana_write_bits(C5_ANA_PLL, 9u, 1u, 0u, 3u);
    const u32 start = cycles();
    u32 done;
    while (!(done = CALIBRATE & EBM_BIT(24))) if (cycles() - start > CPU_MHZ * 1000u) break;
    delay_us(20u);
    CALIBRATE = (CALIBRATE & ~EBM_BIT(3)) | EBM_BIT(2);
    ebm_fence();
    const u32 status = c5_ana_read(C5_ANA_PLL, 8u);
    const u32 ready = done && !(status & 0x30u) && c5_ana_read(C5_ANA_PLL, 2u) == ((5u << 4) | 1u) && c5_ana_read(C5_ANA_PLL, 3u) == 10u;
    return ready << 8 | status;
}

/* Power the bus to the ADC and the temperature sensor, and reset it. The transmitter's bit is cleared. */
void c5_ana_sensors_on(void)
{
    const u32 power = REG(C5_PMU_RF_PWC) & ~C5_PMU_XPD_TXRF_I2C;
    REG(C5_PMU_RF_PWC) = (power & ~C5_PMU_PERIF_I2C_RSTB) | C5_PMU_XPD_PERIF_I2C;
    ebm_fence();
    REG(C5_PMU_RF_PWC) = power | C5_PMU_XPD_PERIF_I2C | C5_PMU_PERIF_I2C_RSTB;
    ebm_fence();
}
