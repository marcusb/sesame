#include <dt-bindings/clock/mw320-clock.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>

#include "pmu_mw320.h"

#define MW320_PMU_BASE DT_REG_ADDR(DT_NODELABEL(pmu))
#define MW320_PMU_IO_PAD_PWR_CFG_OFF 0x0A4U
#define MW320_PMU_WAKEUP_MASK_OFF 0x114U
#define MW320_PMU_WLAN_CTRL_OFF 0x118U

#define MW320_PMU_IO_PAD_GPIO_PDB(idx) BIT((uint32_t)(idx))
#define MW320_PMU_IO_PAD_GPIO_LOW_VDDB(idx) BIT(12U + (uint32_t)(idx))
#define MW320_PMU_IO_PAD_GPIO_AON_PDB BIT(19)
#define MW320_PMU_WAKEUP_MASK_RTC BIT(5)
#define MW320_PMU_WLAN_CTRL_PD BIT(0)
#define MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ BIT(1)

#define MW320_UART1_BASE DT_REG_ADDR(DT_NODELABEL(uart1))
#define MW320_UART_LCR_OFF 0x0CU
#define MW320_GPIO_BASE DT_REG_ADDR(DT_NODELABEL(gpio_ctrl))
#define MW320_GPIO_GPDR_OFF 0x0CU
#define MW320_GPIO_GCDR_OFF 0x60U
#define MW320_PINMUX_BASE DT_REG_ADDR(DT_NODELABEL(pinctrl))

ZTEST_SUITE(mw320_power_domain, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_power_domain, test_domains_ready_and_active) {
    static const struct device* const domains[] = {
        DEVICE_DT_GET(DT_NODELABEL(pd_aon)),
        DEVICE_DT_GET(DT_NODELABEL(pd_mem)),
        DEVICE_DT_GET(DT_NODELABEL(pd_mcu)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio0)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio1)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio2)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio3)),
        DEVICE_DT_GET(DT_NODELABEL(pd_wlan)),
    };

    for (size_t i = 0U; i < ARRAY_SIZE(domains); i++) {
        enum pm_device_state state = PM_DEVICE_STATE_OFF;
        zassert_true(device_is_ready(domains[i]), "Domain %zu not ready", i);
        zassert_ok(pm_device_state_get(domains[i], &state));
        zassert_equal(state, PM_DEVICE_STATE_ACTIVE,
                      "Domain %zu not ACTIVE at boot (state=%d)", i, state);
    }

    uint32_t pad = sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    zassert_not_equal(pad & MW320_PMU_IO_PAD_GPIO_AON_PDB, 0U,
                      "AON PDB should be enabled at boot");
}

ZTEST(mw320_power_domain, test_all_drivers_bound_to_power_domains) {
    static const struct device* const devs[] = {
        DEVICE_DT_GET(DT_NODELABEL(ccu)),
        DEVICE_DT_GET(DT_NODELABEL(pinctrl)),
        DEVICE_DT_GET(DT_NODELABEL(gpio0)),
        DEVICE_DT_GET(DT_NODELABEL(gpio1)),
        DEVICE_DT_GET(DT_NODELABEL(uart0)),
        DEVICE_DT_GET(DT_NODELABEL(uart1)),
        DEVICE_DT_GET(DT_NODELABEL(flash_controller)),
        DEVICE_DT_GET(DT_NODELABEL(dma0)),
        DEVICE_DT_GET(DT_NODELABEL(sdhc0)),
        DEVICE_DT_GET(DT_NODELABEL(crc0)),
        DEVICE_DT_GET(DT_NODELABEL(aes0)),
        DEVICE_DT_GET(DT_NODELABEL(wdt0)),
        DEVICE_DT_GET(DT_NODELABEL(rtc)),
        DEVICE_DT_GET(DT_NODELABEL(bbram)),
#if defined(CONFIG_WIFI_MW320)
        DEVICE_DT_GET(DT_NODELABEL(wifi0)),
#endif
        DEVICE_DT_GET(DT_NODELABEL(entropy_mw320)),
    };

    for (size_t i = 0U; i < ARRAY_SIZE(devs); i++) {
        enum pm_device_state st = PM_DEVICE_STATE_OFF;
        zassert_true(device_is_ready(devs[i]), "Device %zu (%s) not ready", i,
                     devs[i]->name);
        zassert_true(pm_device_on_power_domain(devs[i]),
                     "Device %s missing power domain", devs[i]->name);
        zassert_ok(pm_device_state_get(devs[i], &st));
        zassert_equal(st, PM_DEVICE_STATE_ACTIVE,
                      "Device %s not ACTIVE at boot", devs[i]->name);
    }

    /* All 5 IO banks (VDDIO0..3 and AON) have active pins on genie_idcm */
    for (uint32_t bank = 0U; bank <= 4U; bank++) {
        zassert_true(pmu_mw320_vddio_active_pin_count(bank) > 0U,
                     "Expected active pins tracked in IO bank %u", bank);
    }
}

ZTEST(mw320_power_domain, test_vddio_each_bank) {
    static const struct device* const vddio_devs[] = {
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio0)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio1)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio2)),
        DEVICE_DT_GET(DT_NODELABEL(pd_vddio3)),
    };

    for (uint32_t i = 0U; i < ARRAY_SIZE(vddio_devs); i++) {
        const struct device* dev = vddio_devs[i];
        uint32_t pdb_bit = MW320_PMU_IO_PAD_GPIO_PDB(i);
        uint32_t low_vddb_bit = MW320_PMU_IO_PAD_GPIO_LOW_VDDB(i);
        uint32_t bank_mask = pdb_bit | low_vddb_bit;

        uint32_t before =
            sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
        zassert_equal(before & bank_mask, bank_mask,
                      "VDDIO%u PDB/LOW_VDDB should be set at boot (0x%08x)", i,
                      before);

        int susp_rc = pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND);
        uint32_t suspended_pad =
            sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
        /* Always resume before asserting so UART0 console on VDDIO0 is powered
         */
        int res_rc = pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME);
        uint32_t resumed_pad =
            sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);

        zassert_ok(susp_rc, "VDDIO%u SUSPEND failed: %d", i, susp_rc);
        zassert_ok(res_rc, "VDDIO%u RESUME failed: %d", i, res_rc);
        zassert_equal(suspended_pad & pdb_bit, 0U,
                      "VDDIO%u PDB should be cleared on SUSPEND", i);
        zassert_equal(suspended_pad & low_vddb_bit, 0U,
                      "VDDIO%u LOW_VDDB should be cleared on SUSPEND", i);
        zassert_equal(suspended_pad & ~bank_mask, before & ~bank_mask,
                      "Other IO_PAD_PWR_CFG bits modified on VDDIO%u SUSPEND",
                      i);
        zassert_equal(resumed_pad, before,
                      "IO_PAD_PWR_CFG should be restored on VDDIO%u RESUME", i);
    }
}

ZTEST(mw320_power_domain, test_wlan_toggle_preserves_refclk) {
    const struct device* dev = DEVICE_DT_GET(DT_NODELABEL(pd_wlan));
    zassert_true(device_is_ready(dev));

    uint32_t before = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    zassert_not_equal(before & MW320_PMU_WLAN_CTRL_PD, 0U,
                      "WLAN PD should be set at boot");
    zassert_not_equal(before & MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ, 0U,
                      "WLAN REFCLK_SYS_REQ should be set at boot");

    zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND));
    uint32_t suspended = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    zassert_ok(pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME));
    uint32_t resumed = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);

    zassert_equal(suspended & MW320_PMU_WLAN_CTRL_PD, 0U,
                  "WLAN PD should be cleared on SUSPEND");
    zassert_not_equal(suspended & MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ, 0U,
                      "WLAN REFCLK_SYS_REQ must be preserved on SUSPEND");
    zassert_not_equal(resumed & MW320_PMU_WLAN_CTRL_PD, 0U,
                      "WLAN PD should be restored on RESUME");
    zassert_not_equal(resumed & MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ, 0U,
                      "WLAN REFCLK_SYS_REQ must be preserved on RESUME");
}

ZTEST(mw320_power_domain, test_aon_mem_mcu_lifecycle_and_cascade) {
    const struct device* aon = DEVICE_DT_GET(DT_NODELABEL(pd_aon));
    const struct device* mem = DEVICE_DT_GET(DT_NODELABEL(pd_mem));
    const struct device* mcu = DEVICE_DT_GET(DT_NODELABEL(pd_mcu));
    const struct device* vddio1 = DEVICE_DT_GET(DT_NODELABEL(pd_vddio1));

    uint32_t before_pad =
        sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    uint32_t before_wlan = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);

    zassert_equal(pm_device_action_run(aon, PM_DEVICE_ACTION_TURN_OFF),
                  -ENOTSUP);

    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_TURN_OFF));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_TURN_OFF));

    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF),
                  before_pad, "AON/MEM TURN_OFF must not touch IO_PAD_PWR_CFG");
    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF),
                  before_wlan, "AON/MEM TURN_OFF must not touch WLAN_CTRL");

    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_action_run(aon, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_action_run(mem, PM_DEVICE_ACTION_RESUME));

    enum pm_device_state st = PM_DEVICE_STATE_ACTIVE;
    zassert_ok(pm_device_action_run(vddio1, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_OFF));

    zassert_ok(pm_device_state_get(vddio1, &st));
    zassert_equal(
        st, PM_DEVICE_STATE_OFF,
        "pd_mcu TURN_OFF should cascade to suspended child pd_vddio1");

    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_state_get(vddio1, &st));
    zassert_equal(st, PM_DEVICE_STATE_SUSPENDED,
                  "pd_mcu TURN_ON should cascade to child pd_vddio1");

    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(vddio1, PM_DEVICE_ACTION_RESUME));

    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF),
                  before_pad);
    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF),
                  before_wlan);
}

ZTEST(mw320_power_domain, test_uart1_pm_clock_gate_and_restore) {
    const struct device* ccu = DEVICE_DT_GET(DT_NODELABEL(ccu));
    const struct device* uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));
    const struct device* vddio3 = DEVICE_DT_GET(DT_NODELABEL(pd_vddio3));
    const struct device* mcu = DEVICE_DT_GET(DT_NODELABEL(pd_mcu));

    struct uart_config orig_cfg;
    zassert_ok(uart_config_get(uart1, &orig_cfg));

    struct uart_config custom_cfg = {
        .baudrate = 38400U,
        .parity = UART_CFG_PARITY_EVEN,
        .stop_bits = UART_CFG_STOP_BITS_2,
        .data_bits = UART_CFG_DATA_BITS_7,
        .flow_ctrl = UART_CFG_FLOW_CTRL_NONE,
    };
    zassert_ok(uart_configure(uart1, &custom_cfg));
    uint32_t expected_lcr = sys_read32(MW320_UART1_BASE + MW320_UART_LCR_OFF);
    zassert_not_equal(expected_lcr, 0U);

    /* SUSPEND should gate MW320_CLK_UART1 */
    zassert_ok(pm_device_action_run(uart1, PM_DEVICE_ACTION_SUSPEND));
    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_UART1),
        CLOCK_CONTROL_STATUS_OFF);

    /* Simulate VDD_MCU register loss across pd_mcu -> pd_vddio3 -> uart1 */
    zassert_ok(pm_device_action_run(vddio3, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_OFF));

    zassert_ok(clock_control_on(ccu, (clock_control_subsys_t)MW320_CLK_UART1));
    sys_write32(0U, MW320_UART1_BASE + MW320_UART_LCR_OFF);
    zassert_equal(sys_read32(MW320_UART1_BASE + MW320_UART_LCR_OFF), 0U);
    zassert_ok(clock_control_off(ccu, (clock_control_subsys_t)MW320_CLK_UART1));

    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(vddio3, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(uart1, PM_DEVICE_ACTION_RESUME));

    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_UART1),
        CLOCK_CONTROL_STATUS_ON);
    zassert_equal(sys_read32(MW320_UART1_BASE + MW320_UART_LCR_OFF),
                  expected_lcr, "UART1 LCR not restored on TURN_ON");

    struct uart_config restored_cfg;
    zassert_ok(uart_config_get(uart1, &restored_cfg));
    zassert_equal(restored_cfg.baudrate, custom_cfg.baudrate);
    zassert_equal(restored_cfg.parity, custom_cfg.parity);

    zassert_ok(uart_configure(uart1, &orig_cfg));
}

ZTEST(mw320_power_domain, test_gpio_and_pinctrl_pm_restore) {
    const struct device* ccu = DEVICE_DT_GET(DT_NODELABEL(ccu));
    const struct device* pinctrl_dev = DEVICE_DT_GET(DT_NODELABEL(pinctrl));
    const struct device* gpio0 = DEVICE_DT_GET(DT_NODELABEL(gpio0));
    const struct device* gpio1 = DEVICE_DT_GET(DT_NODELABEL(gpio1));
    const struct device* mcu = DEVICE_DT_GET(DT_NODELABEL(pd_mcu));
    const struct gpio_dt_spec led =
        GPIO_DT_SPEC_GET(DT_NODELABEL(led_ota_blue), gpios);
    uint32_t led_bit = BIT(led.pin);

    zassert_ok(gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE));
    uint32_t expected_pinmux44 = sys_read32(MW320_PINMUX_BASE + (44U * 4U));
    zassert_not_equal(
        sys_read32(MW320_GPIO_BASE + MW320_GPIO_GPDR_OFF) & led_bit, 0U);

    /* Shared GPIO clock remains ON until last port suspends */
    zassert_ok(pm_device_action_run(gpio0, PM_DEVICE_ACTION_SUSPEND));
    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_GPIO),
        CLOCK_CONTROL_STATUS_ON);
    zassert_ok(pm_device_action_run(gpio1, PM_DEVICE_ACTION_SUSPEND));
    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_GPIO),
        CLOCK_CONTROL_STATUS_OFF);

    zassert_ok(pm_device_action_run(pinctrl_dev, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_SUSPEND));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_OFF));

    /* Clobber GPIO0 direction and PINMUX[44] to simulate VDD_MCU power loss */
    zassert_ok(clock_control_on(ccu, (clock_control_subsys_t)MW320_CLK_GPIO));
    sys_write32(led_bit, MW320_GPIO_BASE + MW320_GPIO_GCDR_OFF);
    sys_write32(0U, MW320_PINMUX_BASE + (44U * 4U));
    zassert_equal(sys_read32(MW320_GPIO_BASE + MW320_GPIO_GPDR_OFF) & led_bit,
                  0U);
    zassert_ok(clock_control_off(ccu, (clock_control_subsys_t)MW320_CLK_GPIO));

    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_TURN_ON));
    zassert_ok(pm_device_action_run(mcu, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(pinctrl_dev, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(gpio0, PM_DEVICE_ACTION_RESUME));
    zassert_ok(pm_device_action_run(gpio1, PM_DEVICE_ACTION_RESUME));

    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_GPIO),
        CLOCK_CONTROL_STATUS_ON);
    zassert_equal(sys_read32(MW320_PINMUX_BASE + (44U * 4U)), expected_pinmux44,
                  "PINMUX[44] not restored on pinctrl TURN_ON");
    zassert_not_equal(
        sys_read32(MW320_GPIO_BASE + MW320_GPIO_GPDR_OFF) & led_bit, 0U,
        "GPIO0 direction not restored on gpio0 TURN_ON");
}

ZTEST(mw320_power_domain, test_flash_deep_power_down_and_periph_pm) {
    const struct device* ccu = DEVICE_DT_GET(DT_NODELABEL(ccu));
    const struct device* flash_dev =
        DEVICE_DT_GET(DT_NODELABEL(flash_controller));
    const struct device* dma_dev = DEVICE_DT_GET(DT_NODELABEL(dma0));
    const struct device* sdhc_dev = DEVICE_DT_GET(DT_NODELABEL(sdhc0));
    const struct device* rtc_dev = DEVICE_DT_GET(DT_NODELABEL(rtc));

    uint8_t before[16] = {0};
    uint8_t after[16] = {0};
    zassert_ok(flash_read(flash_dev, 0, before, sizeof(before)));

    zassert_ok(pm_device_action_run(flash_dev, PM_DEVICE_ACTION_SUSPEND));
    if (!IS_ENABLED(CONFIG_XIP)) {
        zassert_equal(flash_read(flash_dev, 0, after, sizeof(after)), -EBUSY);
    }
    zassert_ok(pm_device_action_run(flash_dev, PM_DEVICE_ACTION_RESUME));

    zassert_ok(flash_read(flash_dev, 0, after, sizeof(after)));
    zassert_mem_equal(before, after, sizeof(before),
                      "Flash contents mismatch after 0xB9/0xAB cycle");

    /* DMA and SDHC clock gating on SUSPEND/RESUME */
    zassert_ok(pm_device_action_run(dma_dev, PM_DEVICE_ACTION_SUSPEND));
    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_DMA),
        CLOCK_CONTROL_STATUS_OFF);
    zassert_ok(pm_device_action_run(dma_dev, PM_DEVICE_ACTION_RESUME));
    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_DMA),
        CLOCK_CONTROL_STATUS_ON);

    zassert_ok(pm_device_action_run(sdhc_dev, PM_DEVICE_ACTION_SUSPEND));
    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_SDIO),
        CLOCK_CONTROL_STATUS_OFF);
    zassert_ok(pm_device_action_run(sdhc_dev, PM_DEVICE_ACTION_RESUME));
    zassert_equal(
        clock_control_get_status(ccu, (clock_control_subsys_t)MW320_CLK_SDIO),
        CLOCK_CONTROL_STATUS_ON);

    /* RTC wakeup-source unmasking across SUSPEND/RESUME */
    zassert_true(pm_device_wakeup_is_capable(rtc_dev));
    zassert_true(pm_device_wakeup_enable(rtc_dev, true));
    zassert_ok(pm_device_action_run(rtc_dev, PM_DEVICE_ACTION_SUSPEND));
    zassert_not_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_WAKEUP_MASK_OFF) &
                          MW320_PMU_WAKEUP_MASK_RTC,
                      0U, "RTC wakeup mask should be enabled while suspended");
    zassert_ok(pm_device_action_run(rtc_dev, PM_DEVICE_ACTION_RESUME));
    zassert_equal(sys_read32(MW320_PMU_BASE + MW320_PMU_WAKEUP_MASK_OFF) &
                      MW320_PMU_WAKEUP_MASK_RTC,
                  0U, "RTC wakeup mask should be cleared on resume");
    (void)pm_device_wakeup_enable(rtc_dev, false);
}
