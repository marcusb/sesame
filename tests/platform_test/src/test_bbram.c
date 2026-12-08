#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/bbram.h>
#include <zephyr/ztest.h>

static const struct device* const bbram_dev =
    DEVICE_DT_GET(DT_NODELABEL(bbram));

/* Scratch region well past Boot2 flags (0x24) and time_util offset */
#define BBRAM_TEST_OFFSET 0x200U
#define BBRAM_TEST_LEN 19U

static uint8_t saved_bbram[BBRAM_TEST_LEN];

static void* bbram_setup(void) {
    zassert_true(device_is_ready(bbram_dev), "BBRAM device not ready");
    zassert_ok(bbram_read(bbram_dev, BBRAM_TEST_OFFSET, sizeof(saved_bbram),
                          saved_bbram));
    return NULL;
}

static void bbram_teardown(void* fixture) {
    ARG_UNUSED(fixture);
    (void)bbram_write(bbram_dev, BBRAM_TEST_OFFSET, sizeof(saved_bbram),
                      saved_bbram);
}

ZTEST_SUITE(mw320_bbram, NULL, bbram_setup, NULL, NULL, bbram_teardown);

ZTEST(mw320_bbram, test_size_and_bounds) {
    size_t size = 0U;
    uint8_t byte = 0U;

    zassert_ok(bbram_get_size(bbram_dev, &size));
    zassert_true(size >= 0x400U, "Unexpected small BBRAM size: %zu", size);

    zassert_equal(bbram_read(bbram_dev, size, 1U, &byte), -EINVAL);
    zassert_equal(bbram_write(bbram_dev, size, 1U, &byte), -EINVAL);
}

ZTEST(mw320_bbram, test_aligned_and_unaligned_rw) {
    uint8_t pattern[BBRAM_TEST_LEN];
    uint8_t readback[BBRAM_TEST_LEN];

    for (size_t i = 0U; i < sizeof(pattern); i++) {
        pattern[i] = (uint8_t)(0xA5U ^ (i * 13U));
    }

    /* Unaligned start (+1) and odd length */
    zassert_ok(bbram_write(bbram_dev, BBRAM_TEST_OFFSET + 1U,
                           sizeof(pattern) - 2U, &pattern[1]));
    memset(readback, 0, sizeof(readback));
    zassert_ok(bbram_read(bbram_dev, BBRAM_TEST_OFFSET + 1U,
                          sizeof(pattern) - 2U, &readback[1]));
    zassert_mem_equal(&readback[1], &pattern[1], sizeof(pattern) - 2U);

    /* Full aligned write/read */
    zassert_ok(
        bbram_write(bbram_dev, BBRAM_TEST_OFFSET, sizeof(pattern), pattern));
    memset(readback, 0, sizeof(readback));
    zassert_ok(
        bbram_read(bbram_dev, BBRAM_TEST_OFFSET, sizeof(readback), readback));
    zassert_mem_equal(readback, pattern, sizeof(pattern));
}
