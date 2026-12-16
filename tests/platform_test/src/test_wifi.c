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

    /* Exercise WPM1 Auto Deep Sleep -> SLEEP_CONFIRM -> HOST_POWER_DOWN ->
     * MCI_WL_WAKEUP + HOST_POWER_UP round-trip
     */
    uint32_t sleep_before = 0U;
    wifi_sdio_get_ps_stats(&sleep_before, NULL, NULL);

    zassert_ok(wifi_cmd_ps_set_auto_ds(true, 100U),
               "Failed to enable SD8801 Auto Deep Sleep");

    bool entered_sleep = false;
    for (int i = 0; i < 20; i++) {
        uint32_t sleep_now = 0U;
        bool sleeping = false;
        wifi_sdio_get_ps_stats(&sleep_now, NULL, &sleeping);
        if (sleeping || sleep_now > sleep_before) {
            entered_sleep = true;
            break;
        }
        k_msleep(50);
    }
    zassert_true(entered_sleep, "SD8801 did not enter WPM1 Auto Deep Sleep");

    /* Outbound HostCmd must wake SD8801 cleanly via MCI_WL_WAKEUP */
    zassert_ok(wifi_cmd_ps_set_auto_ds(false, 0U),
               "Failed to wake SD8801 and disable Auto Deep Sleep");

    bool sleeping_after = true;
    wifi_sdio_get_ps_stats(NULL, NULL, &sleeping_after);
    zassert_false(sleeping_after, "SD8801 should be awake after HostCmd");
}
