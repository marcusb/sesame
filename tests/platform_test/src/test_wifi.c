#include <drivers/wifi/wifi_mw320.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/ztest.h>

#include "wifi_mw320_cmd.h"
#include "wifi_mw320_sdio.h"

#define TEST_WIFIFW_FLASH_OFFSET 0x350000
#define TEST_WIFIFW_MAX_SIZE 0xA0000U

static const struct device* const sdhc_dev = DEVICE_DT_GET(DT_NODELABEL(sdhc0));
static const struct device* const flash_dev =
    DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));

static int test_fw_flash_read_cb(size_t offset, void* buf, size_t len,
                                 void* user_data) {
    ARG_UNUSED(user_data);
    return flash_read(flash_dev, TEST_WIFIFW_FLASH_OFFSET + (off_t)offset, buf,
                      len);
}

static void count_bss_cb(const struct wifi_mw320_bss_desc* bss,
                         void* user_data) {
    ARG_UNUSED(bss);
    size_t* count = user_data;
    (*count)++;
}

ZTEST_SUITE(mw320_wifi, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_wifi, test_sdio_fw_boot_mac_and_scan) {
    zassert_true(device_is_ready(sdhc_dev), "SDHC0 not ready");
    zassert_true(device_is_ready(flash_dev), "Flash device not ready");

    zassert_ok(wifi_sdio_bus_init(sdhc_dev, NULL, NULL, NULL),
               "wifi_sdio_bus_init failed");

    bool already_ready = false;
    zassert_ok(
        wifi_sdio_download_firmware(test_fw_flash_read_cb, TEST_WIFIFW_MAX_SIZE,
                                    NULL, &already_ready),
        "wifi_sdio_download_firmware failed");

    uint8_t mac[6] = {0};
    char fw_ver[WIFI_MW320_VER_STR_MAX] = {0};
    zassert_ok(wifi_cmd_init_firmware(already_ready, mac, fw_ver),
               "wifi_cmd_init_firmware failed");

    /* Verify valid non-zero unicast burned-in MAC address */
    bool non_zero = false;
    for (size_t i = 0U; i < sizeof(mac); i++) {
        if (mac[i] != 0x00U) {
            non_zero = true;
        }
    }
    zassert_true(non_zero, "MAC address is all zeros");
    zassert_equal(mac[0] & 0x01U, 0U, "MAC address is multicast");
    zassert_true(strlen(fw_ver) > 0U, "Firmware version string is empty");

    /* Exercise HostCmd_CMD_802_11_SCAN on primary 2.4 GHz channels */
    static const uint8_t chans[3] = {1, 6, 11};
    size_t ap_count = 0U;
    zassert_ok(wifi_cmd_scan_channels(chans, sizeof(chans), NULL, 0U,
                                      count_bss_cb, &ap_count),
               "wifi_cmd_scan_channels failed");
}
