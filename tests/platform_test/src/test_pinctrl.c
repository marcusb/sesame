#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>

#define PINMUX_BASE DT_REG_ADDR(DT_NODELABEL(pinctrl))
/* GPIO16 is LED OTA Blue (safe output pin on genie_idcm) */
#define TEST_PIN 16U

ZTEST_SUITE(mw320_pinctrl, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_pinctrl, test_configure_pull_modes) {
    uintptr_t reg_addr = PINMUX_BASE + (TEST_PIN * 4U);
    uint32_t orig_val = sys_read32(reg_addr);

    pinctrl_soc_pin_t pin_pu = {
        .pin_num = TEST_PIN,
        .alt_func = 0U,
        .pull_up = 1U,
    };
    zassert_ok(pinctrl_configure_pins(&pin_pu, 1U, 0U));
    uint32_t val_pu = sys_read32(reg_addr);
    zassert_equal(val_pu & 0x7U, 0U, "Expected alt_func 0");

    pinctrl_soc_pin_t pin_pd = {
        .pin_num = TEST_PIN,
        .alt_func = 0U,
        .pull_down = 1U,
    };
    zassert_ok(pinctrl_configure_pins(&pin_pd, 1U, 0U));
    uint32_t val_pd = sys_read32(reg_addr);
    zassert_not_equal(val_pu, val_pd,
                      "Pull-up and pull-down register values should differ");

    pinctrl_soc_pin_t pin_np = {
        .pin_num = TEST_PIN,
        .alt_func = 0U,
        .bias_disable = 1U,
    };
    zassert_ok(pinctrl_configure_pins(&pin_np, 1U, 0U));
    uint32_t val_np = sys_read32(reg_addr);
    zassert_not_equal(val_pd, val_np,
                      "Pull-down and bias-disable register values should differ");

    /* Restore original pinmux register */
    sys_write32(orig_val, reg_addr);
}
