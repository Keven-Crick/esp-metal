/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level GPIO & IO_MUX helpers for ESP32-S3, ESP32-C3, and classic ESP32 (LX6).
 *
 * The S3 starts a program in RAM with GPIO38 to 40 as outputs, for an external USB chip. To read one of them, also call
 * ebm_gpio_route_out(pin, EBM_GPIO_SIMPLE, 1). ebm_gpio_simple_out() does that by itself. */
#ifndef EBM_GPIO_HAL_H
#define EBM_GPIO_HAL_H

#include "ebm_types.h"

/* Only for these three: on the other chips, something else is at these addresses. */
#if !defined(EBM_HOST) && (defined(LX6) || defined(S3) || defined(C3))

#if defined(LX6)
#define EBM_GPIO_BASE     0x3ff44000u
#define EBM_IOMUX_BASE    0x3ff49000u
#define EBM_GPIO_PIN0_OFF 0x0088u
#define EBM_GPIO_IN_OFF   0x0130u
#define EBM_GPIO_OUT_OFF  0x0530u
#define EBM_GPIO_SIMPLE   0x100u
#define EBM_GPIO_OEN_SEL  EBM_BIT(10)
#define EBM_GPIO_IN_SEL_EN EBM_BIT(7)
#define EBM_GPIO_IN_MASK  0x3fu
#define EBM_GPIO_CONST_1  0x38u
#define EBM_GPIO_CONST_0  0x30u
#define EBM_IOMUX_GPIO_FN (2u << 12)
#define EBM_GPIO_MAX      39u
#else
#define EBM_GPIO_BASE     0x60004000u
#define EBM_IOMUX_BASE    0x60009000u
#define EBM_GPIO_PIN0_OFF 0x0074u
#define EBM_GPIO_IN_OFF   0x0154u
#define EBM_GPIO_OUT_OFF  0x0554u
#define EBM_IOMUX_GPIO_FN (1u << 12)
#if defined(C3)
#define EBM_GPIO_SIMPLE    0x80u
#define EBM_GPIO_OEN_SEL   EBM_BIT(9)
#define EBM_GPIO_IN_SEL_EN EBM_BIT(6) /* ESP32-C3 TRM: SIG_IN_SEL is bit 6 (not bit 7!) */
#define EBM_GPIO_IN_MASK   0x1fu
#define EBM_GPIO_CONST_1   0x1eu
#define EBM_GPIO_CONST_0   0x1fu
#define EBM_GPIO_MAX       21u
#else
#define EBM_GPIO_SIMPLE    0x100u
#define EBM_GPIO_OEN_SEL   EBM_BIT(10)
#define EBM_GPIO_IN_SEL_EN EBM_BIT(7) /* ESP32-S3 TRM: SIG_IN_SEL is bit 7 */
#define EBM_GPIO_IN_MASK   0x3fu
#define EBM_GPIO_CONST_1   0x38u
#define EBM_GPIO_CONST_0   0x3cu
#define EBM_GPIO_MAX       48u
#endif
#endif

static inline u32 ebm_iomux_reg_addr(u32 pin)
{
#if defined(LX6)
    /* Classic ESP32 TRM Table 4-3: IO_MUX offsets are non-linear per GPIO. */
    static const u8 off[40] = {
        0x44, 0x88, 0x40, 0x84, 0x48, 0x6c, 0x60, 0x64,
        0x68, 0x54, 0x58, 0x5c, 0x34, 0x38, 0x30, 0x3c,
        0x4c, 0x50, 0x70, 0x74, 0x78, 0x7c, 0x80, 0x8c,
        0x90, 0x24, 0x28, 0x2c, 0x00, 0x00, 0x00, 0x00,
        0x1c, 0x20, 0x14, 0x18, 0x04, 0x08, 0x0c, 0x10
    };
    if (pin >= 40u || off[pin] == 0u) return 0u;
    return EBM_IOMUX_BASE + (u32)off[pin];
#else
    if (pin > EBM_GPIO_MAX) return 0u;
    return EBM_IOMUX_BASE + 4u + 4u * pin;
#endif
}

static inline void ebm_gpio_pad_cfg(u32 pin, int input_en, int pull_up, u32 drive)
{
    u32 addr = ebm_iomux_reg_addr(pin);
    if (!addr) return;
    u32 v = EBM_IOMUX_GPIO_FN | ((drive & 3u) << 10);
    if (input_en) v |= EBM_BIT(9);
    if (pull_up) v |= EBM_BIT(8);
    EBM_REG(addr) = v;
}

static inline void ebm_gpio_set_open_drain(u32 pin, int od)
{
    if (pin > EBM_GPIO_MAX) return;
    u32 addr = EBM_GPIO_BASE + EBM_GPIO_PIN0_OFF + 4u * pin;
    if (od) EBM_REG(addr) |= EBM_BIT(2);
    else    EBM_REG(addr) &= ~EBM_BIT(2);
}

static inline void ebm_gpio_out_enable(u32 pin, int en)
{
    if (pin > EBM_GPIO_MAX) return;
    if (pin < 32u) {
        EBM_REG(EBM_GPIO_BASE + (en ? 0x24u : 0x28u)) = EBM_BIT(pin);
    } else {
        EBM_REG(EBM_GPIO_BASE + (en ? 0x30u : 0x34u)) = EBM_BIT(pin - 32u);
    }
}

static inline void ebm_gpio_write(u32 pin, int level)
{
    if (pin > EBM_GPIO_MAX) return;
    if (pin < 32u) {
        EBM_REG(EBM_GPIO_BASE + (level ? 0x08u : 0x0cu)) = EBM_BIT(pin);
    } else {
        EBM_REG(EBM_GPIO_BASE + (level ? 0x14u : 0x18u)) = EBM_BIT(pin - 32u);
    }
}

static inline int ebm_gpio_read(u32 pin)
{
    if (pin > EBM_GPIO_MAX) return 0;
    if (pin < 32u) return (EBM_REG(EBM_GPIO_BASE + 0x3cu) >> pin) & 1u;
    return (EBM_REG(EBM_GPIO_BASE + 0x40u) >> (pin - 32u)) & 1u;
}

static inline void ebm_gpio_route_out(u32 pin, u32 sig, int force_oen)
{
    if (pin > EBM_GPIO_MAX) return;
    u32 v = sig;
    if (force_oen) v |= EBM_GPIO_OEN_SEL;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin) = v;
}

static inline void ebm_gpio_route_in(u32 sig, u32 pin)
{
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * sig) = EBM_GPIO_IN_SEL_EN | (pin & EBM_GPIO_IN_MASK);
}

static inline void ebm_gpio_route_in_const(u32 sig, int high)
{
    u32 code = high ? EBM_GPIO_CONST_1 : EBM_GPIO_CONST_0;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * sig) = EBM_GPIO_IN_SEL_EN | code;
}

static inline void ebm_gpio_simple_out(u32 pin, int initial_level)
{
    ebm_gpio_pad_cfg(pin, 1, 0, 2u);
    ebm_gpio_set_open_drain(pin, 0);
    ebm_gpio_write(pin, initial_level);
    ebm_gpio_route_out(pin, EBM_GPIO_SIMPLE, 1);
    ebm_gpio_out_enable(pin, 1);
}

#endif
#endif
