#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/entropy.h>
#include <zephyr/ztest.h>

static const struct device* const entropy_dev =
    DEVICE_DT_GET(DT_NODELABEL(entropy_mw320));

ZTEST_SUITE(mw320_entropy, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_entropy, test_entropy_output) {
    uint8_t buf1[32];
    uint8_t buf2[32];
    uint8_t zeros[32];

    zassert_true(device_is_ready(entropy_dev), "Entropy device not ready");

    memset(zeros, 0, sizeof(zeros));
    zassert_ok(entropy_get_entropy(entropy_dev, buf1, sizeof(buf1)));
    zassert_ok(entropy_get_entropy(entropy_dev, buf2, sizeof(buf2)));

    zassert_true(memcmp(buf1, zeros, sizeof(zeros)) != 0,
                 "Entropy returned all zeros");
    zassert_true(memcmp(buf1, buf2, sizeof(buf1)) != 0,
                 "Consecutive entropy reads should differ");
}

ZTEST(mw320_entropy, test_entropy_isr) {
    uint8_t buf[16];
    int ret = entropy_get_entropy_isr(entropy_dev, buf, sizeof(buf), 0U);
    zassert_true(ret >= 0, "entropy_get_entropy_isr failed: %d", ret);
}
