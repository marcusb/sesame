#include <dt-bindings/reset/mw320-reset.h>
#include <zephyr/device.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>

#define MW320_PERI_SW_RST_REG DT_REG_ADDR(DT_NODELABEL(reset))
#define MW320_PERI_SW_RST_RSVD_PRESERVE_MASK 0x01E9080CU

static const struct device* const reset_dev =
    DEVICE_DT_GET(DT_NODELABEL(reset));

ZTEST_SUITE(mw320_reset, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_reset, test_device_ready) {
    zassert_true(device_is_ready(reset_dev), "Reset controller not ready");
}

ZTEST(mw320_reset, test_reserved_bits_rejected) {
    static const uint32_t reserved_ids[] = {
        2U, 3U, 11U, 16U, 19U, 21U, 22U, 23U, 24U, 25U, 27U, 31U, 32U, 100U,
    };
    uint32_t before = sys_read32(MW320_PERI_SW_RST_REG) &
                      MW320_PERI_SW_RST_RSVD_PRESERVE_MASK;

    for (size_t i = 0U; i < ARRAY_SIZE(reserved_ids); i++) {
        uint8_t status = 0xFFU;
        zassert_equal(reset_status(reset_dev, reserved_ids[i], &status),
                      -EINVAL, "Expected -EINVAL for id %u", reserved_ids[i]);
        zassert_equal(reset_line_assert(reset_dev, reserved_ids[i]), -EINVAL,
                      "Expected -EINVAL on assert for id %u", reserved_ids[i]);
        zassert_equal(reset_line_deassert(reset_dev, reserved_ids[i]), -EINVAL,
                      "Expected -EINVAL on deassert for id %u",
                      reserved_ids[i]);
        zassert_equal(reset_line_toggle(reset_dev, reserved_ids[i]), -EINVAL,
                      "Expected -EINVAL on toggle for id %u", reserved_ids[i]);
    }

    zassert_equal(reset_status(reset_dev, MW320_RST_GPT0, NULL), -EINVAL);

    uint32_t after = sys_read32(MW320_PERI_SW_RST_REG) &
                     MW320_PERI_SW_RST_RSVD_PRESERVE_MASK;
    zassert_equal(after, before, "Reserved PERI_SW_RST bits modified");
}

ZTEST(mw320_reset, test_assert_deassert_and_toggle) {
    static const uint32_t test_ids[] = {
        MW320_RST_GPT0,
        MW320_RST_SSP0,
        MW320_RST_I2C0,
        MW320_RST_UART2,
    };

    for (size_t i = 0U; i < ARRAY_SIZE(test_ids); i++) {
        uint32_t id = test_ids[i];
        uint8_t status = 0xFFU;
        uint32_t other_mask = ~BIT(id);
        uint32_t before_other = sys_read32(MW320_PERI_SW_RST_REG) & other_mask;

        zassert_ok(reset_status(reset_dev, id, &status));
        zassert_equal(status, 0U, "Line %u should start deasserted", id);

        zassert_ok(reset_line_assert(reset_dev, id));
        zassert_ok(reset_status(reset_dev, id, &status));
        zassert_equal(status, 1U, "Line %u should report asserted", id);
        zassert_equal(sys_read32(MW320_PERI_SW_RST_REG) & BIT(id), 0U,
                      "Active-low PERI_SW_RST bit %u should be 0 when asserted",
                      id);
        zassert_equal(sys_read32(MW320_PERI_SW_RST_REG) & other_mask,
                      before_other,
                      "Other PERI_SW_RST bits modified while asserting %u", id);

        /* Toggle from asserted state must pulse and leave reset deasserted */
        zassert_ok(reset_line_toggle(reset_dev, id));
        zassert_ok(reset_status(reset_dev, id, &status));
        zassert_equal(status, 0U,
                      "Line %u should report deasserted after toggle", id);
        zassert_not_equal(sys_read32(MW320_PERI_SW_RST_REG) & BIT(id), 0U);

        /* Toggle from deasserted state must also leave reset deasserted */
        zassert_ok(reset_line_toggle(reset_dev, id));
        zassert_ok(reset_status(reset_dev, id, &status));
        zassert_equal(status, 0U);

        zassert_ok(reset_line_assert(reset_dev, id));
        zassert_ok(reset_line_deassert(reset_dev, id));
        zassert_ok(reset_status(reset_dev, id, &status));
        zassert_equal(status, 0U);
        zassert_equal(
            sys_read32(MW320_PERI_SW_RST_REG) & other_mask, before_other,
            "Other PERI_SW_RST bits modified after deasserting %u", id);
    }
}

ZTEST(mw320_reset, test_hwinfo_reset_cause) {
    uint32_t supported = 0U;
    uint32_t cause = 0U;

    zassert_equal(hwinfo_get_supported_reset_cause(NULL), -EINVAL);
    zassert_equal(hwinfo_get_reset_cause(NULL), -EINVAL);

    zassert_ok(hwinfo_get_supported_reset_cause(&supported));
    zassert_not_equal(supported, 0U);
    zassert_true((supported & (RESET_POR | RESET_SOFTWARE | RESET_WATCHDOG |
                               RESET_BROWNOUT | RESET_CPU_LOCKUP)) != 0U);

    zassert_ok(hwinfo_get_reset_cause(&cause));
    zassert_not_equal(cause, 0U);
    zassert_equal(cause & ~supported, 0U,
                  "Unexpected unsupported reset cause bits: 0x%x", cause);

    zassert_ok(hwinfo_clear_reset_cause());
    zassert_ok(hwinfo_get_reset_cause(&cause));
    zassert_equal(cause, RESET_POR,
                  "After clearing latched reset bits, cause should report POR");
}
