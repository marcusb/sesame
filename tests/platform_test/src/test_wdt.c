#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

static const struct device* const wdt_dev = DEVICE_DT_GET(DT_NODELABEL(wdt0));

ZTEST_SUITE(mw320_wdt, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_wdt, test_device_ready) {
    zassert_true(device_is_ready(wdt_dev), "WDT device not ready");
}

ZTEST(mw320_wdt, test_invalid_timeout_rejected) {
    struct wdt_timeout_cfg bad_cfg = {
        .window.min = 100U,
        .window.max = 1000U,
        .flags = WDT_FLAG_RESET_SOC,
    };

    zassert_equal(wdt_install_timeout(wdt_dev, &bad_cfg), -EINVAL);

    bad_cfg.window.min = 0U;
    bad_cfg.window.max = 0U;
    zassert_equal(wdt_install_timeout(wdt_dev, &bad_cfg), -EINVAL);
}

ZTEST(mw320_wdt, test_setup_feed_and_disable) {
    struct wdt_timeout_cfg cfg = {
        .window.min = 0U,
        .window.max = 10000U,
        .callback = NULL,
        .flags = WDT_FLAG_RESET_SOC,
    };

    int chan = wdt_install_timeout(wdt_dev, &cfg);
    zassert_true(chan >= 0, "wdt_install_timeout failed: %d", chan);

    zassert_ok(wdt_setup(wdt_dev, 0U));
    k_msleep(20);
    zassert_ok(wdt_feed(wdt_dev, chan));
    zassert_ok(wdt_disable(wdt_dev));
}
