#include <dt-bindings/clock/mw320-clock.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/crc.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/pm/state.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>

#include "pmu_mw320.h"

#define MW320_BBRAM_PM3_ENTRY_ADDR 0x480C0000UL
#define MW320_UART1_BASE DT_REG_ADDR(DT_NODELABEL(uart1))
#define MW320_UART_LCR_OFF 0x0CU
#define MW320_GPIO_BASE DT_REG_ADDR(DT_NODELABEL(gpio_ctrl))
#define MW320_GPIO_GPDR_OFF 0x0CU
#define MW320_PINMUX_BASE DT_REG_ADDR(DT_NODELABEL(pinctrl))

static uint32_t s_sram0_sentinel[8];
static uint32_t __attribute__((section("SRAM1.pm_test"))) s_sram1_sentinel[8];

ZTEST_SUITE(mw320_pm, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_pm, test_01_pm3_retention_fit) {
    zassert_true(pmu_mw320_pm3_is_supported(),
                 "platform_test image exceeds 192 KB PM3 retention SRAM");
}

ZTEST(mw320_pm, test_02_pm1_runtime_idle) {
    const struct device* rtc_dev = DEVICE_DT_GET(DT_NODELABEL(rtc));
    uint32_t t0 = 0U;
    uint32_t t1 = 0U;

    pm_policy_state_lock_get(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
    pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);

    uint32_t pm1_before = pmu_mw320_pm1_get_count();
    uint32_t pm2_before = pmu_mw320_pm2_get_count();
    uint32_t pm3_before = pmu_mw320_pm3_get_reset_count();

    zassert_ok(counter_get_value(rtc_dev, &t0));
    k_msleep(25);
    zassert_ok(counter_get_value(rtc_dev, &t1));

    pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
    pm_policy_state_lock_put(PM_STATE_STANDBY, PM_ALL_SUBSTATES);

    zassert_true(pmu_mw320_pm1_get_count() > pm1_before,
                 "Expected PM1 entry count to increment");
    zassert_equal(pmu_mw320_pm2_get_count(), pm2_before,
                  "PM2 must not enter while locked");
    zassert_equal(pmu_mw320_pm3_get_reset_count(), pm3_before,
                  "PM3 must not enter while locked");

    uint32_t delta = t1 - t0;
    zassert_true(delta >= 15U && delta <= 60U,
                 "Unexpected RTC delta across PM1 sleep: %u", delta);
}

ZTEST(mw320_pm, test_03_pm2_standby_rtc_wakeup) {
    const struct device* rtc_dev = DEVICE_DT_GET(DT_NODELABEL(rtc));
    const struct device* ccu = DEVICE_DT_GET(DT_NODELABEL(ccu));
    const struct device* flash_dev =
        DEVICE_DT_GET(DT_NODELABEL(flash_controller));
    uint8_t flash_before[16] = {0};
    uint8_t flash_after[16] = {0};
    uint32_t t0 = 0U;
    uint32_t t1 = 0U;

    zassert_ok(flash_read(flash_dev, 0, flash_before, sizeof(flash_before)));

    pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);

    uint32_t pm2_before = pmu_mw320_pm2_get_count();
    uint32_t pm3_before = pmu_mw320_pm3_get_reset_count();

    zassert_ok(counter_get_value(rtc_dev, &t0));
    k_msleep(90);
    zassert_ok(counter_get_value(rtc_dev, &t1));

    pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);

    zassert_true(pmu_mw320_pm2_get_count() > pm2_before,
                 "Expected PM2 entry count to increment");
    zassert_equal(pmu_mw320_pm3_get_reset_count(), pm3_before,
                  "PM3 must not enter while locked");
    zassert_not_equal(pmu_mw320_get_last_wakeup_status() & PMU_MW320_WAKEUP_RTC,
                      0U,
                      "Expected RTC wakeup status bit after PM2 (status=0x%x)",
                      pmu_mw320_get_last_wakeup_status());

    uint32_t delta = t1 - t0;
    zassert_true(delta >= 65U && delta <= 160U,
                 "Expected ~92 RTC ticks across 90 ms PM2 sleep, got %u",
                 delta);

    uint32_t core_hz = 0U;
    zassert_ok(clock_control_get_rate(
        ccu, (clock_control_subsys_t)MW320_CLK_CORE, &core_hz));
    zassert_equal(core_hz, 200000000U,
                  "SFLL 200 MHz core clock not restored after PM2 (%u Hz)",
                  core_hz);

    zassert_ok(flash_read(flash_dev, 0, flash_after, sizeof(flash_after)));
    zassert_mem_equal(flash_before, flash_after, sizeof(flash_before),
                      "Flash read mismatch after PM2 0xB9/0xAB cycle");
}

ZTEST(mw320_pm, test_04_pm3_suspend_to_ram_and_context_restore) {
    const struct device* rtc_dev = DEVICE_DT_GET(DT_NODELABEL(rtc));
    const struct device* ccu = DEVICE_DT_GET(DT_NODELABEL(ccu));
    const struct device* uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));
    const struct device* flash_dev =
        DEVICE_DT_GET(DT_NODELABEL(flash_controller));
    const struct device* crc_dev = DEVICE_DT_GET(DT_NODELABEL(crc0));
    const struct gpio_dt_spec led =
        GPIO_DT_SPEC_GET(DT_NODELABEL(led_ota_blue), gpios);

    for (uint32_t i = 0U; i < ARRAY_SIZE(s_sram0_sentinel); i++) {
        s_sram0_sentinel[i] = 0xA55A0000UL | i;
        s_sram1_sentinel[i] = 0x5AA50000UL | (i * 17U);
    }

    uint8_t flash_before[16] = {0};
    uint8_t flash_after[16] = {0};
    zassert_ok(flash_read(flash_dev, 0, flash_before, sizeof(flash_before)));

    struct uart_config orig_uart1_cfg;
    zassert_ok(uart_config_get(uart1, &orig_uart1_cfg));
    struct uart_config pm3_uart1_cfg = {
        .baudrate = 38400U,
        .parity = UART_CFG_PARITY_EVEN,
        .stop_bits = UART_CFG_STOP_BITS_2,
        .data_bits = UART_CFG_DATA_BITS_7,
        .flow_ctrl = UART_CFG_FLOW_CTRL_NONE,
    };
    zassert_ok(uart_configure(uart1, &pm3_uart1_cfg));
    uint32_t expected_lcr = sys_read32(MW320_UART1_BASE + MW320_UART_LCR_OFF);

    zassert_ok(gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE));
    uint32_t expected_pinmux44 = sys_read32(MW320_PINMUX_BASE + (44U * 4U));
    uint32_t led_bit = BIT(led.pin);

    uint32_t pm3_before = pmu_mw320_pm3_get_reset_count();
    uint32_t t0 = 0U;
    uint32_t t1 = 0U;

    zassert_ok(counter_get_value(rtc_dev, &t0));
    k_msleep(320);
    zassert_ok(counter_get_value(rtc_dev, &t1));

    uint32_t pm3_after = pmu_mw320_pm3_get_reset_count();
    uint32_t bbram_entry = sys_read32(MW320_BBRAM_PM3_ENTRY_ADDR);
    uint32_t restored_lcr = sys_read32(MW320_UART1_BASE + MW320_UART_LCR_OFF);
    uint32_t restored_pinmux44 = sys_read32(MW320_PINMUX_BASE + (44U * 4U));
    uint32_t restored_gpdr = sys_read32(MW320_GPIO_BASE + MW320_GPIO_GPDR_OFF);

    /* Always restore UART1 default configuration before assertions */
    zassert_ok(uart_configure(uart1, &orig_uart1_cfg));

    zassert_true(pm3_after > pm3_before,
                 "Expected real PM3 VDD_MCU reset+resume (before=%u after=%u, "
                 "fallthrough=%u)",
                 pm3_before, pm3_after, pmu_mw320_pm3_get_fallthrough_count());
    zassert_equal(bbram_entry, 0U,
                  "PM3 fast-boot vector at 0x480C0000 must be cleared on exit");
    zassert_not_equal(pmu_mw320_get_last_wakeup_status() & PMU_MW320_WAKEUP_RTC,
                      0U,
                      "Expected RTC wakeup status bit after PM3 (status=0x%x)",
                      pmu_mw320_get_last_wakeup_status());

    uint32_t delta = t1 - t0;
    zassert_true(delta >= 260U && delta <= 450U,
                 "Expected ~328 RTC ticks across 320 ms PM3 sleep, got %u",
                 delta);

    for (uint32_t i = 0U; i < ARRAY_SIZE(s_sram0_sentinel); i++) {
        zassert_equal(s_sram0_sentinel[i], 0xA55A0000UL | i,
                      "SRAM0 retention corrupted at index %u", i);
        zassert_equal(s_sram1_sentinel[i], 0x5AA50000UL | (i * 17U),
                      "SRAM1 retention corrupted at index %u", i);
    }

    uint32_t core_hz = 0U;
    zassert_ok(clock_control_get_rate(
        ccu, (clock_control_subsys_t)MW320_CLK_CORE, &core_hz));
    zassert_equal(core_hz, 200000000U,
                  "SFLL 200 MHz core clock not restored after PM3 (%u Hz)",
                  core_hz);

    zassert_equal(restored_lcr, expected_lcr,
                  "UART1 LCR not restored across PM3 VDD_MCU power-off");
    zassert_equal(restored_pinmux44, expected_pinmux44,
                  "PINMUX[44] not restored across PM3 VDD_MCU power-off");
    zassert_not_equal(restored_gpdr & led_bit, 0U,
                      "GPIO0 direction not restored across PM3");

    zassert_ok(flash_read(flash_dev, 0, flash_after, sizeof(flash_after)));
    zassert_mem_equal(flash_before, flash_after, sizeof(flash_before),
                      "Flash read mismatch after PM3 recovery");

    static const uint8_t crc_msg[] = "123456789";
    struct crc_ctx ctx = {
        .type = CRC32_IEEE,
    };
    zassert_ok(crc_begin(crc_dev, &ctx));
    zassert_ok(crc_update(crc_dev, &ctx, crc_msg, sizeof(crc_msg) - 1U));
    zassert_ok(crc_finish(crc_dev, &ctx));
    zassert_equal(ctx.result, 0xCBF43926U,
                  "CRC engine failed after PM3 VDD_MCU power-off");
}
