#define DT_DRV_COMPAT nxp_mw320_pinctrl

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "pmu_mw320.h"

#define PINMUX_BASE DT_INST_REG_ADDR(0)
#define PINMUX_MAX_PINS 50U
#define PINCTRL_MW320_INIT_PRIORITY 3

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

/* QSPI flash pins configured by boot ROM / boot2 */
#define MW320_QSPI_PIN_FIRST 28U
#define MW320_QSPI_PIN_LAST 33U

static uint32_t saved_pinmux[PINMUX_MAX_PINS];
static uint64_t configured_pins_mask;
static bool boot_qspi_saved;

static bool pin_uses_func1_for_gpio(uint32_t pin) {
    return ((pin >= 6U) && (pin <= 10U)) || ((pin >= 22U) && (pin <= 26U)) ||
           ((pin >= 28U) && (pin <= 33U));
}

static void pinctrl_write_pin_hw(uint32_t pin_num, uint32_t modefunc) {
    uintptr_t reg_addr = PINMUX_BASE + ((uintptr_t)pin_num * 4U);
    uint32_t gpio_func =
        pin_uses_func1_for_gpio(pin_num) ? PINMUX_FUNC1 : PINMUX_FUNC0;

    if ((modefunc & PINMUX_FSEL_MASK) != gpio_func) {
        /* Clear pull override before switching to a non-GPIO alt function */
        sys_write32(sys_read32(reg_addr) & ~PINMUX_PULL_SEL, reg_addr);
    }

    sys_write32(modefunc, reg_addr);
}

static int pinctrl_enable_clock(void) {
    const struct device* clk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(0));
    if (!device_is_ready(clk_dev)) {
        return -ENODEV;
    }

    clock_control_subsys_t clk_id =
        (clock_control_subsys_t)DT_INST_CLOCKS_CELL(0, id);
    if (clock_control_get_status(clk_dev, clk_id) != CLOCK_CONTROL_STATUS_ON) {
        return clock_control_on(clk_dev, clk_id);
    }
    return 0;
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

    pinctrl_write_pin_hw(pin->pin_num, modefunc);

    saved_pinmux[pin->pin_num] = modefunc;
    configured_pins_mask |= BIT64(pin->pin_num);
    pmu_mw320_pin_ref_set(pin->pin_num, true);
    return 0;
}

int pinctrl_configure_pins(const pinctrl_soc_pin_t* pins, uint8_t pin_cnt,
                           uintptr_t reg) {
    ARG_UNUSED(reg);

    int err = pinctrl_enable_clock();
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

static int pinctrl_mw320_pm_action(const struct device* dev,
                                   enum pm_device_action action) {
    ARG_UNUSED(dev);

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON: {
            int err = pinctrl_enable_clock();
            if (err < 0) {
                return err;
            }

            if (!boot_qspi_saved) {
                for (uint32_t p = MW320_QSPI_PIN_FIRST;
                     p <= MW320_QSPI_PIN_LAST; p++) {
                    saved_pinmux[p] =
                        sys_read32(PINMUX_BASE + ((uintptr_t)p * 4U));
                    configured_pins_mask |= BIT64(p);
                    pmu_mw320_pin_ref_set(p, true);
                }
                boot_qspi_saved = true;
            } else {
                for (uint32_t p = 0U; p < PINMUX_MAX_PINS; p++) {
                    if ((configured_pins_mask & BIT64(p)) != 0ULL) {
                        pinctrl_write_pin_hw(p, saved_pinmux[p]);
                    }
                }
            }
            return 0;
        }
        case PM_DEVICE_ACTION_RESUME:
        case PM_DEVICE_ACTION_SUSPEND:
        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;
        default:
            return -ENOTSUP;
    }
}

static int pinctrl_mw320_init(const struct device* dev) {
    return pm_device_driver_init(dev, pinctrl_mw320_pm_action);
}

PM_DEVICE_DT_INST_DEFINE(0, pinctrl_mw320_pm_action);
DEVICE_DT_INST_DEFINE(0, pinctrl_mw320_init, PM_DEVICE_DT_INST_GET(0), NULL,
                      NULL, PRE_KERNEL_1, PINCTRL_MW320_INIT_PRIORITY, NULL);
