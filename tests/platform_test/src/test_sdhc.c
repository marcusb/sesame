#include <zephyr/device.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

static const struct device* const sdhc_dev = DEVICE_DT_GET(DT_NODELABEL(sdhc0));

static void* sdhc_setup(void) {
    zassert_true(device_is_ready(sdhc_dev), "SDHC device not ready");
    return NULL;
}

ZTEST_SUITE(mw320_sdhc, NULL, sdhc_setup, NULL, NULL, NULL);

ZTEST(mw320_sdhc, test_host_props_and_card_present) {
    struct sdhc_host_props props;
    zassert_ok(sdhc_get_host_props(sdhc_dev, &props));
    zassert_equal(props.f_max, 50000000U);
    zassert_true(props.bus_4_bit_support);
    zassert_equal(props.host_caps.sdma_support, 1U);

    /* Internal SD8801 Wi-Fi core is always present on the SDIO bus */
    zassert_equal(sdhc_card_present(sdhc_dev), 1,
                  "Internal SD8801 card not detected");
}

ZTEST(mw320_sdhc, test_sdio_enumerate_and_cccr_read) {
    struct sdhc_io ios = {
        .clock = 25000000U,
        .bus_mode = SDHC_BUSMODE_PUSHPULL,
        .power_mode = SDHC_POWER_ON,
        .bus_width = SDHC_BUS_WIDTH1BIT,
        .timing = SDHC_TIMING_LEGACY,
        .signal_voltage = SD_VOL_3_3_V,
    };
    zassert_ok(sdhc_set_io(sdhc_dev, &ios));
    k_msleep(5);

    /* CMD5 (IO_SEND_OP_COND) with arg=0 to read OCR */
    struct sdhc_command cmd = {
        .opcode = SDIO_SEND_OP_COND,
        .arg = 0U,
        .response_type = SD_RSP_TYPE_R4,
        .timeout_ms = 500,
    };
    zassert_ok(sdhc_request(sdhc_dev, &cmd, NULL), "CMD5 probe failed");
    uint32_t ocr = cmd.response[0] & 0x00FFFFFFU;
    zassert_not_equal(ocr, 0U, "SDIO OCR is zero");

    /* CMD5 with OCR until ready bit (31) is set */
    bool ready = false;
    for (int i = 0; i < 50; i++) {
        cmd.arg = ocr & 0x00FF8000U;
        zassert_ok(sdhc_request(sdhc_dev, &cmd, NULL));
        if ((cmd.response[0] & BIT(31)) != 0U) {
            ready = true;
            break;
        }
        k_msleep(2);
    }
    zassert_true(ready, "SDIO card did not become ready");

    /* CMD3 (SEND_RELATIVE_ADDR) */
    cmd.opcode = SD_SEND_RELATIVE_ADDR;
    cmd.arg = 0U;
    cmd.response_type = SD_RSP_TYPE_R6;
    zassert_ok(sdhc_request(sdhc_dev, &cmd, NULL), "CMD3 failed");
    uint32_t rca = (cmd.response[0] >> 16U) & 0xFFFFU;
    zassert_not_equal(rca, 0U, "SDIO RCA is zero");

    /* CMD7 (SELECT_CARD) */
    cmd.opcode = SD_SELECT_CARD;
    cmd.arg = rca << 16U;
    cmd.response_type = SD_RSP_TYPE_R1b;
    zassert_ok(sdhc_request(sdhc_dev, &cmd, NULL), "CMD7 failed");

    /* CMD52 read CCCR revision at fn 0, addr 0x00 */
    cmd.opcode = SDIO_RW_DIRECT;
    cmd.arg = 0U; /* read, fn=0, addr=0 */
    cmd.response_type = SD_RSP_TYPE_R5;
    zassert_ok(sdhc_request(sdhc_dev, &cmd, NULL), "CMD52 CCCR read failed");
    uint8_t cccr_rev = (uint8_t)(cmd.response[0] & 0xFFU);
    zassert_not_equal(cccr_rev, 0U, "CCCR revision is zero");
}
