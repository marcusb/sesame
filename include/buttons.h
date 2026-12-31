#pragma once

#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>

#include "controller.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BUTTON_CODE_WIFI INPUT_KEY_WLAN
#define BUTTON_CODE_OTA_RAW INPUT_KEY_POWER
#define BUTTON_CODE_OTA_SHORT INPUT_KEY_F1
#define BUTTON_CODE_OTA_LONG INPUT_KEY_F2

/* Map a Zephyr input event to a controller message type (or CTRL_MSG_UNKNOWN).
 */
ctrl_msg_type_t buttons_map_input_event(const struct input_event* evt);

#ifdef __cplusplus
}
#endif
