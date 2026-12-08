#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/crc.h>
#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>

static const struct device* const crc_dev = DEVICE_DT_GET(DT_NODELABEL(crc0));

static void* crc_setup(void) {
    zassert_true(device_is_ready(crc_dev), "CRC device not ready");
    return NULL;
}

ZTEST_SUITE(mw320_crc, NULL, crc_setup, NULL, NULL, NULL);

ZTEST(mw320_crc, test_crc32_ieee_check_value) {
    /* Standard CRC-32/ISO-HDLC ("123456789" -> 0xCBF43926) */
    static const uint8_t msg[] = "123456789";
    size_t len = sizeof(msg) - 1U;

    struct crc_ctx ctx = {
        .type = CRC32_IEEE,
    };

    zassert_ok(crc_begin(crc_dev, &ctx));
    zassert_ok(crc_update(crc_dev, &ctx, msg, len));
    zassert_ok(crc_finish(crc_dev, &ctx));

    uint32_t expected = crc32_ieee(msg, len);
    zassert_equal(ctx.result, expected, "CRC32 mismatch: hw=0x%08x sw=0x%08x",
                  ctx.result, expected);
}

ZTEST(mw320_crc, test_crc32_various_alignments) {
    uint8_t buf[35];
    for (size_t i = 0U; i < sizeof(buf); i++) {
        buf[i] = (uint8_t)((i * 29U) ^ 0xA5U);
    }

    static const size_t lengths[] = {1U, 2U, 3U, 4U, 5U, 15U, 16U, 35U};
    for (size_t i = 0U; i < ARRAY_SIZE(lengths); i++) {
        struct crc_ctx ctx = {
            .type = CRC32_IEEE,
        };
        zassert_ok(crc_begin(crc_dev, &ctx));
        zassert_ok(crc_update(crc_dev, &ctx, buf, lengths[i]));
        zassert_ok(crc_finish(crc_dev, &ctx));

        uint32_t expected = crc32_ieee(buf, lengths[i]);
        zassert_equal(ctx.result, expected,
                      "CRC32 len=%zu mismatch: hw=0x%08x sw=0x%08x", lengths[i],
                      ctx.result, expected);
    }
}

ZTEST(mw320_crc, test_crc16_ccitt_and_unsupported) {
    static const uint8_t msg[] = "123456789";
    size_t len = sizeof(msg) - 1U;

    struct crc_ctx ctx = {
        .type = CRC16_CCITT,
    };
    zassert_ok(crc_begin(crc_dev, &ctx));
    zassert_ok(crc_update(crc_dev, &ctx, msg, len));
    zassert_ok(crc_finish(crc_dev, &ctx));
    zassert_not_equal(ctx.result, 0U);

    struct crc_ctx bad = {
        .type = CRC8,
    };
    zassert_equal(crc_begin(crc_dev, &bad), -ENOTSUP);
}
