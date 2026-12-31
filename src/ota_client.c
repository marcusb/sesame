#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/mgmt/fota_http.h>
#include <zephyr/sys/reboot.h>

#include "diag.h"
#include "mw_watchdog.h"
#include "ota.h"

LOG_MODULE_REGISTER(ota_client, LOG_LEVEL_INF);

static void ota_progress_cb(const struct fota_http_progress* progress,
                            void* user_data) {
    ARG_UNUSED(progress);
    ARG_UNUSED(user_data);
    feed_watchdog();
}

static void ota_done_cb(int result, void* user_data) {
    ARG_UNUSED(user_data);
    if (result == 0) {
        LOG_INF("Download complete, requesting boot of new image");
        int rc = fota_http_apply(0, false);
        if (rc < 0) {
            LOG_ERR("fota_http_apply failed: %d", rc);
            return;
        }
        ota_status = OTA_STATUS_UPLOADED;
        diag_record_snapshot(DIAG_REBOOT_OTA);
        k_msleep(250);
        sys_reboot(SYS_REBOOT_COLD);
    } else {
        LOG_ERR("Download failed: %d", result);
    }
}

void ota_client_start(const FirmwareUpgradeFetchRequest* msg) {
    if (!msg || msg->url[0] == '\0') {
        LOG_ERR("Invalid OTA request URL");
        return;
    }

    struct fota_http_download_params params = {
        .url = msg->url,
        .image_index = 0,
        .progress_cb = ota_progress_cb,
        .user_data = NULL,
    };

    LOG_INF("Starting OTA update from %s", msg->url);
    int ret = fota_http_download_async(&params, ota_done_cb);
    if (ret < 0) {
        LOG_ERR("fota_http_download_async failed: %d", ret);
    }
}
