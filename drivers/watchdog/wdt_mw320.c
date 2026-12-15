#define DT_DRV_COMPAT nxp_mw320_wdt

#include <errno.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/* DesignWare APB Watchdog Timer register offsets */
#define WDT_CR_OFF 0x00U
#define WDT_TORR_OFF 0x04U
#define WDT_CRR_OFF 0x0CU

#define WDT_CR_EN BIT(0)
#define WDT_CR_RMOD_MASK BIT(1)
#define WDT_CR_RPL_MASK 0x1CU
#define WDT_CR_RPL_8PCLK (2U << 2)

#define WDT_TORR_TOP_MASK 0x0FU
#define WDT_TORR_TOP_INIT_MASK 0xF0U
#define WDT_TORR_TOP_INIT_SHIFT 4U

#define WDT_REFRESH_KEY 0x76U
#define WDT_TIMEOUT_EXP_2_31 15U

struct wdt_mw320_config {
    uintptr_t base;
    const struct device* clock_dev;
    clock_control_subsys_t wdt_clock_subsys;
    clock_control_subsys_t apb_clock_subsys;
#ifdef CONFIG_RESET
    struct reset_dt_spec reset;
#endif
};

struct wdt_mw320_data {
    uint8_t timeout_val;
    uint32_t wdt_freq;
    bool configured;
    bool armed;
};

static struct wdt_mw320_data s_wdt_data;

static int wdt_mw320_setup(const struct device* dev, uint8_t options) {
    const struct wdt_mw320_config* wdt_cfg = dev->config;
    struct wdt_mw320_data* data = dev->data;
    uint8_t timeout_val;
    int err;

    ARG_UNUSED(options);

    if (!device_is_ready(wdt_cfg->clock_dev)) {
        return -ENODEV;
    }

    err = clock_control_on(wdt_cfg->clock_dev, wdt_cfg->wdt_clock_subsys);
    if (err < 0) {
        return err;
    }

    if (data->configured) {
        err = clock_control_set_rate(
            wdt_cfg->clock_dev, wdt_cfg->wdt_clock_subsys,
            (clock_control_subsys_rate_t)(uintptr_t)data->wdt_freq);
        if (err < 0) {
            return err;
        }
        timeout_val = data->timeout_val;
    } else {
        timeout_val = WDT_TIMEOUT_EXP_2_31;
    }

    uint32_t torr = sys_read32(wdt_cfg->base + WDT_TORR_OFF);
    torr &= ~(WDT_TORR_TOP_MASK | WDT_TORR_TOP_INIT_MASK);
    torr |= ((uint32_t)timeout_val & WDT_TORR_TOP_MASK) |
            (((uint32_t)timeout_val << WDT_TORR_TOP_INIT_SHIFT) &
             WDT_TORR_TOP_INIT_MASK);
    sys_write32(torr, wdt_cfg->base + WDT_TORR_OFF);

    uint32_t cr = sys_read32(wdt_cfg->base + WDT_CR_OFF);
    cr &= ~(WDT_CR_RMOD_MASK | WDT_CR_RPL_MASK | WDT_CR_EN);
    cr |= WDT_CR_RPL_8PCLK | WDT_CR_EN;
    sys_write32(cr, wdt_cfg->base + WDT_CR_OFF);
    data->armed = true;

    return 0;
}

static int wdt_mw320_disable(const struct device* dev) {
    const struct wdt_mw320_config* wdt_cfg = dev->config;
    struct wdt_mw320_data* data = dev->data;

#ifdef CONFIG_RESET
    if (wdt_cfg->reset.dev != NULL) {
        if (!device_is_ready(wdt_cfg->reset.dev)) {
            return -ENODEV;
        }
        int err = reset_line_toggle_dt(&wdt_cfg->reset);
        if (err < 0) {
            return err;
        }
    }
#endif
    sys_write32(0U, wdt_cfg->base + WDT_CR_OFF);
    data->armed = false;
    return 0;
}

static int wdt_mw320_install_timeout(const struct device* dev,
                                     const struct wdt_timeout_cfg* cfg) {
    const struct wdt_mw320_config* wdt_cfg = dev->config;
    struct wdt_mw320_data* data = dev->data;

    if (cfg->window.min != 0U || cfg->window.max == 0U) {
        return -EINVAL;
    }

    if (!device_is_ready(wdt_cfg->clock_dev)) {
        return -ENODEV;
    }

    uint32_t apb_freq = 0U;
    if (clock_control_get_rate(wdt_cfg->clock_dev, wdt_cfg->apb_clock_subsys,
                               &apb_freq) < 0 ||
        apb_freq == 0U) {
        apb_freq = 50000000U;
    }

    /* Target number of base clock cycles for requested timeout in milliseconds
     */
    uint64_t target_cycles =
        ((uint64_t)cfg->window.max * (uint64_t)apb_freq) / 1000ULL;

    /*
     * We need 2^(p + clk_div) >= target_cycles.
     * p is the hardware counter exponent: 16 <= p <= 31 (TORR 0..15).
     * clk_div is the peripheral divider exponent: wdt_freq = apb_freq >>
     * clk_div.
     */
    uint32_t total_exp = 16U;
    while (total_exp < 63U && ((1ULL << total_exp) < target_cycles)) {
        total_exp++;
    }

    uint32_t p = total_exp;
    uint32_t clk_div = 0U;
    if (p > 31U) {
        clk_div = p - 31U;
        p = 31U;
        if (clk_div > 0x3FU) {
            clk_div = 0x3FU;
        }
    }

    uint32_t wdt_freq = (clk_div < 32U) ? (apb_freq >> clk_div) : 0U;
    if (wdt_freq == 0U) {
        wdt_freq = 1U;
    }

    data->timeout_val = (uint8_t)(p - 16U);
    data->wdt_freq = wdt_freq;
    data->configured = true;

    return 0;
}

static int wdt_mw320_feed(const struct device* dev, int channel_id) {
    const struct wdt_mw320_config* wdt_cfg = dev->config;

    ARG_UNUSED(channel_id);
    sys_write32(WDT_REFRESH_KEY, wdt_cfg->base + WDT_CRR_OFF);
    return 0;
}

static DEVICE_API(wdt, wdt_mw320_api) = {
    .setup = wdt_mw320_setup,
    .disable = wdt_mw320_disable,
    .install_timeout = wdt_mw320_install_timeout,
    .feed = wdt_mw320_feed,
};

static int wdt_mw320_pm_action(const struct device* dev,
                               enum pm_device_action action) {
    const struct wdt_mw320_config* wdt_cfg = dev->config;
    struct wdt_mw320_data* data = dev->data;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON:
#ifdef CONFIG_RESET
            if (wdt_cfg->reset.dev != NULL &&
                !device_is_ready(wdt_cfg->reset.dev)) {
                return -ENODEV;
            }
#endif
            if (data->armed) {
                int err = wdt_mw320_setup(dev, 0U);
                if (err < 0) {
                    return err;
                }
                return wdt_mw320_feed(dev, 0);
            }
            return 0;

        case PM_DEVICE_ACTION_RESUME:
            if (data->armed) {
                if (clock_control_get_status(wdt_cfg->clock_dev,
                                             wdt_cfg->wdt_clock_subsys) !=
                    CLOCK_CONTROL_STATUS_ON) {
                    int err = clock_control_on(wdt_cfg->clock_dev,
                                               wdt_cfg->wdt_clock_subsys);
                    if (err < 0) {
                        return err;
                    }
                }
                return wdt_mw320_feed(dev, 0);
            }
            return 0;

        case PM_DEVICE_ACTION_SUSPEND:
            if (data->armed &&
                clock_control_get_status(wdt_cfg->clock_dev,
                                         wdt_cfg->wdt_clock_subsys) ==
                    CLOCK_CONTROL_STATUS_ON) {
                (void)wdt_mw320_feed(dev, 0);
                return clock_control_off(wdt_cfg->clock_dev,
                                         wdt_cfg->wdt_clock_subsys);
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int wdt_mw320_init(const struct device* dev) {
    return pm_device_driver_init(dev, wdt_mw320_pm_action);
}

static const struct wdt_mw320_config wdt_mw320_config_0 = {
    .base = DT_INST_REG_ADDR(0),
    .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(0, wdt)),
    .wdt_clock_subsys =
        (clock_control_subsys_t)DT_INST_CLOCKS_CELL_BY_NAME(0, wdt, id),
    .apb_clock_subsys =
        (clock_control_subsys_t)DT_INST_CLOCKS_CELL_BY_NAME(0, apb, id),
#ifdef CONFIG_RESET
    .reset = RESET_DT_SPEC_INST_GET_OR(0, {0}),
#endif
};

PM_DEVICE_DT_INST_DEFINE(0, wdt_mw320_pm_action);

DEVICE_DT_INST_DEFINE(0, wdt_mw320_init, PM_DEVICE_DT_INST_GET(0), &s_wdt_data,
                      &wdt_mw320_config_0, POST_KERNEL,
                      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &wdt_mw320_api);
