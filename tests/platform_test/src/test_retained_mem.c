#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/retained_mem.h>
#include <zephyr/ztest.h>

static const struct device* const rmem_dev =
    DEVICE_DT_GET(DT_NODELABEL(retainedmem));

#define TEST_OFFSET 64
#define TEST_LEN 32

static uint8_t saved_bytes[TEST_LEN];

static void* retained_mem_setup(void) {
    zassert_true(device_is_ready(rmem_dev), "retainedmem device not ready");
    zassert_ok(retained_mem_read(rmem_dev, TEST_OFFSET, saved_bytes,
                                 sizeof(saved_bytes)));
    return NULL;
}

static void retained_mem_teardown(void* fixture) {
    ARG_UNUSED(fixture);
    (void)retained_mem_write(rmem_dev, TEST_OFFSET, saved_bytes,
                             sizeof(saved_bytes));
}

ZTEST_SUITE(mw320_retained_mem, NULL, retained_mem_setup, NULL, NULL,
            retained_mem_teardown);

ZTEST(mw320_retained_mem, test_size_and_rw) {
    ssize_t sz = retained_mem_size(rmem_dev);
    zassert_equal(sz, 1024, "Expected 1024B retained SRAM, got %zd", sz);

    uint8_t pattern[TEST_LEN];
    uint8_t readback[TEST_LEN];
    for (size_t i = 0U; i < sizeof(pattern); i++) {
        pattern[i] = (uint8_t)((i * 11U) ^ 0xA5U);
    }

    zassert_ok(
        retained_mem_write(rmem_dev, TEST_OFFSET, pattern, sizeof(pattern)));
    memset(readback, 0, sizeof(readback));
    zassert_ok(
        retained_mem_read(rmem_dev, TEST_OFFSET, readback, sizeof(readback)));
    zassert_mem_equal(readback, pattern, sizeof(pattern));
}
