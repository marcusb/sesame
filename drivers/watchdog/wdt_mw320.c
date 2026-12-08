#include <errno.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>

#include "fsl_wdt.h"

#define DT_DRV_COMPAT nxp_mw320_wdt

struct wdt_mw320_config {
    const struct device* clock_dev;
    clock_control_subsys_t wdt_clock_subsys;
    clock_control_subsys_t apb_clock_subsys;
};

struct wdt_mw320_data {
    wdt_timeout_value_t timeout_val;
    uint32_t wdt_freq;
    bool configured;
};

static struct wdt_mw320_data s_wdt_data;

static int wdt_mw320_setup(const struct device* dev, uint8_t options) {
    const struct wdt_mw320_config* wdt_cfg = dev->config;
    struct wdt_mw320_data* data = dev->data;
    int err;

    ARG_UNUSED(options);

    if (!device_is_ready(wdt_cfg->clock_dev)) {
        return -ENODEV;
    }

    err = clock_control_on(wdt_cfg->clock_dev, wdt_cfg->wdt_clock_subsys);
    if (err < 0) {
        return err;
    }

    wdt_config_t config;
    WDT_GetDefaultConfig(&config);

    if (data->configured) {
        err = clock_control_set_rate(
            wdt_cfg->clock_dev, wdt_cfg->wdt_clock_subsys,
            (clock_control_subsys_rate_t)(uintptr_t)data->wdt_freq);
        if (err < 0) {
            return err;
        }
        config.timeoutValue = data->timeout_val;
    } else {
        config.timeoutValue = kWDT_TimeoutVal2ToThePowerOf31;
    }

    config.timeoutMode = kWDT_ModeTimeoutReset;
    config.enableWDT = true;

    WDT_Init(WDT, &config);
    return 0;
}

static int wdt_mw320_disable(const struct device* dev) {
    ARG_UNUSED(dev);
    /* Disable watchdog timer immediately */
    WDT->WDT_CR = 0;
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
        apb_freq = 100000000U;
    }

    /* Target number of base clock cycles for requested timeout in milliseconds
     */
    uint64_t target_cycles =
        ((uint64_t)cfg->window.max * (uint64_t)apb_freq) / 1000ULL;

    /*
     * We need 2^(p + clk_div) >= target_cycles.
     * p is the hardware counter exponent: 16 <= p <= 31
     * (kWDT_TimeoutVal2ToThePowerOf16..31). clk_div is the peripheral divider
     * exponent: wdt_freq = apb_freq >> clk_div.
     */
    uint32_t total_exp = 16;
    while (total_exp < 63 && ((1ULL << total_exp) < target_cycles)) {
        total_exp++;
    }

    uint32_t p = total_exp;
    uint32_t clk_div = 0;
    if (p > 31) {
        clk_div = p - 31;
        p = 31;
        if (clk_div > 0x3F) {
            clk_div = 0x3F;
        }
    }

    uint32_t wdt_freq = (clk_div < 32U) ? (apb_freq >> clk_div) : 0U;
    if (wdt_freq == 0U) {
        wdt_freq = 1U;
    }

    data->timeout_val = (wdt_timeout_value_t)(p - 16);
    data->wdt_freq = wdt_freq;
    data->configured = true;

    return 0;
}

static int wdt_mw320_feed(const struct device* dev, int channel_id) {
    ARG_UNUSED(dev);
    ARG_UNUSED(channel_id);
    WDT_Refresh(WDT);
    return 0;
}

static DEVICE_API(wdt, wdt_mw320_api) = {
    .setup = wdt_mw320_setup,
    .disable = wdt_mw320_disable,
    .install_timeout = wdt_mw320_install_timeout,
    .feed = wdt_mw320_feed,
};

static int wdt_mw320_init(const struct device* dev) {
    ARG_UNUSED(dev);
    return 0;
}

static const struct wdt_mw320_config wdt_mw320_config_0 = {
    .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR_BY_NAME(0, wdt)),
    .wdt_clock_subsys =
        (clock_control_subsys_t)DT_INST_CLOCKS_CELL_BY_NAME(0, wdt, id),
    .apb_clock_subsys =
        (clock_control_subsys_t)DT_INST_CLOCKS_CELL_BY_NAME(0, apb, id),
};

DEVICE_DT_INST_DEFINE(0, wdt_mw320_init, NULL, &s_wdt_data,
                      &wdt_mw320_config_0, POST_KERNEL,
                      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &wdt_mw320_api);
