#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/ztest.h>

static const struct device* const flash_dev =
    DEVICE_DT_GET(DT_NODELABEL(flash_controller));

/* Last 4 KB sector of slot1_partition (saved and restored) */
#define TEST_SECTOR_SIZE 4096U
#define TEST_SECTOR_OFFSET                               \
    (DT_REG_ADDR(DT_NODELABEL(slot1_partition)) +        \
     DT_REG_SIZE(DT_NODELABEL(slot1_partition)) - TEST_SECTOR_SIZE)

static uint8_t saved_sector[TEST_SECTOR_SIZE];
static uint8_t scratch_buf[256];
static uint8_t readback_buf[256];

static void* flash_setup(void) {
    zassert_true(device_is_ready(flash_dev), "Flash device not ready");
    zassert_ok(flash_read(flash_dev, TEST_SECTOR_OFFSET, saved_sector,
                          sizeof(saved_sector)));
    return NULL;
}

static void flash_teardown(void* fixture) {
    ARG_UNUSED(fixture);
    (void)flash_erase(flash_dev, TEST_SECTOR_OFFSET, TEST_SECTOR_SIZE);
    (void)flash_write(flash_dev, TEST_SECTOR_OFFSET, saved_sector,
                      sizeof(saved_sector));
}

ZTEST_SUITE(mw320_flash, NULL, flash_setup, NULL, NULL, flash_teardown);

ZTEST(mw320_flash, test_parameters_and_low_read) {
    const struct flash_parameters* params = flash_get_parameters(flash_dev);
    zassert_not_null(params);
    zassert_equal(params->write_block_size, 4U);
    zassert_equal(params->erase_value, 0xFFU);

    /* Read Boot2 header at physical offset 0 (exercises QSPI read path) */
    uint8_t hdr[16];
    zassert_ok(flash_read(flash_dev, 0x0U, hdr, sizeof(hdr)));
}

ZTEST(mw320_flash, test_erase_write_readback) {
    zassert_ok(flash_erase(flash_dev, TEST_SECTOR_OFFSET, TEST_SECTOR_SIZE));

    zassert_ok(flash_read(flash_dev, TEST_SECTOR_OFFSET, readback_buf,
                          sizeof(readback_buf)));
    for (size_t i = 0U; i < sizeof(readback_buf); i++) {
        zassert_equal(readback_buf[i], 0xFFU,
                      "Byte %zu not erased (got 0x%02x)", i, readback_buf[i]);
    }

    for (size_t i = 0U; i < sizeof(scratch_buf); i++) {
        scratch_buf[i] = (uint8_t)((i * 7U) ^ 0x5AU);
    }

    zassert_ok(flash_write(flash_dev, TEST_SECTOR_OFFSET, scratch_buf,
                           sizeof(scratch_buf)));
    memset(readback_buf, 0, sizeof(readback_buf));
    zassert_ok(flash_read(flash_dev, TEST_SECTOR_OFFSET, readback_buf,
                          sizeof(readback_buf)));
    zassert_mem_equal(readback_buf, scratch_buf, sizeof(scratch_buf));
}
