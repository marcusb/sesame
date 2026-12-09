#ifndef INCLUDE_DRIVERS_WIFI_WIFI_MW320_H_
#define INCLUDE_DRIVERS_WIFI_WIFI_MW320_H_

#include <stddef.h>
#include <sys/types.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Chunk reader callback used by the MW320 Wi-Fi driver to stream
 *        firmware bytes from any storage medium without partition coupling.
 *
 * @param offset     Byte offset from the start of the firmware container.
 * @param buf        Destination RAM buffer to fill.
 * @param len        Number of bytes requested.
 * @param user_data  Opaque caller context pointer.
 * @return 0 on success, negative errno on failure.
 */
typedef int (*wifi_mw320_fw_read_cb_t)(size_t offset, void* buf, size_t len,
                                       void* user_data);

/**
 * @brief Probe the SDIO radio, stream firmware via @p read_cb (if not already
 *        active), initialize HostCmd state, configure the burned-in MAC on the
 *        Zephyr network interface, and bring the interface administratively up.
 *
 * @param dev        Wi-Fi device pointer (or NULL to use the default instance).
 * @param read_cb    Callback supplying firmware container bytes (starting at
 *                   the 8-byte 'WLFW' header, or raw firmware image).
 * @param max_size   Maximum readable bytes available from @p read_cb.
 * @param user_data  Context passed to @p read_cb.
 * @return 0 on success, negative errno on failure.
 */
int wifi_mw320_start(const struct device* dev, wifi_mw320_fw_read_cb_t read_cb,
                     size_t max_size, void* user_data);

/**
 * @brief Convenience wrapper around wifi_mw320_start() that streams firmware
 *        from a Zephyr flash device at an explicit offset and maximum size.
 *
 * @param dev           Wi-Fi device pointer (or NULL for default instance).
 * @param flash_dev     Zephyr flash controller device.
 * @param flash_offset  Physical byte offset of the firmware image in flash.
 * @param max_size      Maximum size of the firmware region in bytes.
 * @return 0 on success, negative errno on failure.
 */
int wifi_mw320_start_flash(const struct device* dev,
                           const struct device* flash_dev, off_t flash_offset,
                           size_t max_size);

#ifdef __cplusplus
}
#endif

#endif /* INCLUDE_DRIVERS_WIFI_WIFI_MW320_H_ */
