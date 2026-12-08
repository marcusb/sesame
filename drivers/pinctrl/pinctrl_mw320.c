/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nxp_mw320_pinctrl

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include "fsl_pinmux.h"

static void pinctrl_configure_pin(const pinctrl_soc_pin_t *pin)
{
    uint32_t modefunc = pin->alt_func;

    if (pin->pull_up) {
        modefunc |= PINMUX_MODE_PULLUP;
    } else if (pin->pull_down) {
        modefunc |= PINMUX_MODE_PULLDOWN;
    } else if (pin->bias_disable) {
        modefunc |= PINMUX_MODE_NOPULL;
    } else {
        modefunc |= PINMUX_MODE_DEFAULT;
    }

    PINMUX_PinMuxSet(pin->pin_num, modefunc);
}

int pinctrl_configure_pins(const pinctrl_soc_pin_t *pins, uint8_t pin_cnt,
                           uintptr_t reg)
{
    ARG_UNUSED(reg);

    /* Ensure GPIO clock is enabled for PINMUX register access */
    const struct device *clk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(0));
    if (!device_is_ready(clk_dev)) {
        return -ENODEV;
    }

    int err = clock_control_on(
        clk_dev, (clock_control_subsys_t)DT_INST_CLOCKS_CELL(0, id));
    if (err < 0) {
        return err;
    }

    for (uint8_t i = 0U; i < pin_cnt; i++) {
        pinctrl_configure_pin(pins++);
    }

    return 0;
}
