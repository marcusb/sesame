#include <dt-bindings/clock/mw320-clock.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/ztest.h>

static const struct device* const clk_dev = DEVICE_DT_GET(DT_NODELABEL(ccu));

ZTEST_SUITE(mw320_clock_control, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_clock_control, test_device_ready) {
    zassert_true(device_is_ready(clk_dev), "CCU device not ready");
}

ZTEST(mw320_clock_control, test_bus_and_peripheral_rates) {
    uint32_t rate = 0U;

    zassert_ok(clock_control_get_rate(
        clk_dev, (clock_control_subsys_t)MW320_CLK_CORE, &rate));
    zassert_equal(rate, 200000000U, "Expected 200 MHz core clock, got %u",
                  rate);

    zassert_ok(clock_control_get_rate(
        clk_dev, (clock_control_subsys_t)MW320_CLK_APB0, &rate));
    zassert_equal(rate, 50000000U, "Expected 50 MHz APB0 clock, got %u", rate);

    zassert_ok(clock_control_get_rate(
        clk_dev, (clock_control_subsys_t)MW320_CLK_APB1, &rate));
    zassert_equal(rate, 50000000U, "Expected 50 MHz APB1 clock, got %u", rate);

    zassert_ok(clock_control_get_rate(
        clk_dev, (clock_control_subsys_t)MW320_CLK_UART0, &rate));
    zassert_equal(rate, 100000000U, "Expected 100 MHz UART0 clock, got %u",
                  rate);

    zassert_ok(clock_control_get_rate(
        clk_dev, (clock_control_subsys_t)MW320_CLK_RTC, &rate));
    zassert_equal(rate, 32768U, "Expected 32768 Hz RTC clock, got %u", rate);
}

ZTEST(mw320_clock_control, test_gate_on_off_status) {
    clock_control_subsys_t subsys = (clock_control_subsys_t)MW320_CLK_GPT0;

    zassert_ok(clock_control_on(clk_dev, subsys));
    zassert_equal(clock_control_get_status(clk_dev, subsys),
                  CLOCK_CONTROL_STATUS_ON, "GPT0 clock should be ON");

    zassert_ok(clock_control_off(clk_dev, subsys));
    zassert_equal(clock_control_get_status(clk_dev, subsys),
                  CLOCK_CONTROL_STATUS_OFF, "GPT0 clock should be OFF");
}

ZTEST(mw320_clock_control, test_wdt_set_rate) {
    clock_control_subsys_t wdt_clk = (clock_control_subsys_t)MW320_CLK_WDT;
    uint32_t orig_rate = 0U;
    uint32_t rate = 0U;

    zassert_ok(clock_control_get_rate(clk_dev, wdt_clk, &orig_rate));

    uint32_t apb1_rate = 0U;
    zassert_ok(clock_control_get_rate(
        clk_dev, (clock_control_subsys_t)MW320_CLK_APB1, &apb1_rate));
    uint32_t target_rate = apb1_rate >> 2U;

    zassert_ok(clock_control_set_rate(
        clk_dev, wdt_clk, (clock_control_subsys_rate_t)(uintptr_t)target_rate));
    zassert_ok(clock_control_get_rate(clk_dev, wdt_clk, &rate));
    zassert_equal(rate, target_rate, "Expected %u Hz WDT clock, got %u",
                  target_rate, rate);

    /* Restore original rate */
    if (orig_rate > 0U) {
        zassert_ok(clock_control_set_rate(
            clk_dev, wdt_clk,
            (clock_control_subsys_rate_t)(uintptr_t)orig_rate));
    }
}

ZTEST(mw320_clock_control, test_invalid_subsys) {
    uint32_t rate = 0U;
    clock_control_subsys_t invalid = (clock_control_subsys_t)MW320_CLK_MAX;

    zassert_equal(clock_control_on(clk_dev, invalid), -EINVAL);
    zassert_equal(clock_control_off(clk_dev, invalid), -EINVAL);
    zassert_equal(clock_control_get_rate(clk_dev, invalid, &rate), -EINVAL);
    zassert_equal(clock_control_get_status(clk_dev, invalid),
                  CLOCK_CONTROL_STATUS_UNKNOWN);
}
