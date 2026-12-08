#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/ztest.h>

static const struct gpio_dt_spec test_led =
    GPIO_DT_SPEC_GET(DT_NODELABEL(led_ota_blue), gpios);
static const struct gpio_dt_spec test_btn =
    GPIO_DT_SPEC_GET(DT_NODELABEL(sw_wifi), gpios);

ZTEST_SUITE(mw320_gpio, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_gpio, test_ports_ready) {
    zassert_true(gpio_is_ready_dt(&test_led), "gpio0 not ready");
    zassert_true(device_is_ready(DEVICE_DT_GET(DT_NODELABEL(gpio1))),
                 "gpio1 not ready");
}

ZTEST(mw320_gpio, test_output_set_clear_toggle) {
    uint32_t orig_port = 0U;
    uint32_t val = 0U;
    uint32_t bit = BIT(test_led.pin);

    zassert_ok(gpio_port_get_raw(test_led.port, &orig_port));
    zassert_ok(gpio_pin_configure_dt(&test_led, GPIO_OUTPUT_INACTIVE));

    zassert_ok(gpio_port_set_bits_raw(test_led.port, bit));
    zassert_ok(gpio_port_get_raw(test_led.port, &val));
    zassert_true((val & bit) != 0U, "Expected pin bit high after set");

    zassert_ok(gpio_port_clear_bits_raw(test_led.port, bit));
    zassert_ok(gpio_port_get_raw(test_led.port, &val));
    zassert_true((val & bit) == 0U, "Expected pin bit low after clear");

    zassert_ok(gpio_port_toggle_bits(test_led.port, bit));
    zassert_ok(gpio_port_get_raw(test_led.port, &val));
    zassert_true((val & bit) != 0U, "Expected pin bit high after toggle");

    /* Restore original pin level */
    zassert_ok(gpio_port_set_masked_raw(test_led.port, bit, orig_port));
}

ZTEST(mw320_gpio, test_interrupt_configure) {
    zassert_ok(gpio_pin_configure_dt(&test_btn, GPIO_INPUT));
    zassert_ok(gpio_pin_interrupt_configure_dt(&test_btn, GPIO_INT_EDGE_BOTH));
    zassert_ok(gpio_pin_interrupt_configure_dt(&test_btn, GPIO_INT_DISABLE));
}
