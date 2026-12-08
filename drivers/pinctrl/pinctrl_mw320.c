/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nxp_mw320_pinctrl

#include <errno.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define PINMUX_BASE DT_INST_REG_ADDR(0)
#define PINMUX_MAX_PINS 50U

#define PINMUX_FSEL_MASK 0x7U
#define PINMUX_FUNC0 0x0U
#define PINMUX_FUNC1 0x1U

#define PINMUX_DI_EN BIT(3)
#define PINMUX_PULL_DN BIT(13)
#define PINMUX_PULL_UP BIT(14)
#define PINMUX_PULL_SEL BIT(15)

#define PINMUX_MODE_DEFAULT PINMUX_DI_EN
#define PINMUX_MODE_PULLUP (PINMUX_DI_EN | PINMUX_PULL_UP | PINMUX_PULL_SEL)
#define PINMUX_MODE_PULLDOWN (PINMUX_DI_EN | PINMUX_PULL_DN | PINMUX_PULL_SEL)
#define PINMUX_MODE_NOPULL (PINMUX_DI_EN | PINMUX_PULL_SEL)

static bool pin_uses_func1_for_gpio(uint32_t pin) {
    return ((pin >= 6U) && (pin <= 10U)) || ((pin >= 22U) && (pin <= 26U)) ||
           ((pin >= 28U) && (pin <= 33U));
}

static int pinctrl_configure_pin(const pinctrl_soc_pin_t* pin) {
    if (pin->pin_num >= PINMUX_MAX_PINS) {
        return -EINVAL;
    }

    uint32_t modefunc = pin->alt_func & PINMUX_FSEL_MASK;

    if (pin->pull_up) {
        modefunc |= PINMUX_MODE_PULLUP;
    } else if (pin->pull_down) {
        modefunc |= PINMUX_MODE_PULLDOWN;
    } else if (pin->bias_disable) {
        modefunc |= PINMUX_MODE_NOPULL;
    } else {
        modefunc |= PINMUX_MODE_DEFAULT;
    }

    uintptr_t reg_addr = PINMUX_BASE + ((uintptr_t)pin->pin_num * 4U);
    uint32_t gpio_func =
        pin_uses_func1_for_gpio(pin->pin_num) ? PINMUX_FUNC1 : PINMUX_FUNC0;

    if ((modefunc & PINMUX_FSEL_MASK) != gpio_func) {
        /* Clear pull override before switching to a non-GPIO alt function */
        sys_write32(sys_read32(reg_addr) & ~PINMUX_PULL_SEL, reg_addr);
    }

    sys_write32(modefunc, reg_addr);
    return 0;
}

int pinctrl_configure_pins(const pinctrl_soc_pin_t* pins, uint8_t pin_cnt,
                           uintptr_t reg) {
    ARG_UNUSED(reg);

    /* Ensure GPIO clock is enabled for PINMUX register access */
    const struct device* clk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(0));
    if (!device_is_ready(clk_dev)) {
        return -ENODEV;
    }

    int err = clock_control_on(
        clk_dev, (clock_control_subsys_t)DT_INST_CLOCKS_CELL(0, id));
    if (err < 0) {
        return err;
    }

    for (uint8_t i = 0U; i < pin_cnt; i++) {
        err = pinctrl_configure_pin(pins++);
        if (err < 0) {
            return err;
        }
    }

    return 0;
}
