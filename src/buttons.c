#include "buttons.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "controller.h"

LOG_MODULE_REGISTER(buttons, LOG_LEVEL_INF);

ctrl_msg_type_t buttons_map_input_event(const struct input_event* evt) {
    if (evt == NULL || evt->type != INPUT_EV_KEY || evt->value != 1) {
        return CTRL_MSG_UNKNOWN;
    }

    switch (evt->code) {
        case BUTTON_CODE_WIFI:
            return CTRL_MSG_WIFI_BUTTON;
        case BUTTON_CODE_OTA_SHORT:
            return CTRL_MSG_OTA_BUTTON;
        case BUTTON_CODE_OTA_LONG:
            return CTRL_MSG_OTA_BUTTON_DUMP;
        default:
            return CTRL_MSG_UNKNOWN;
    }
}

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(buttons)) || \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(longpress))
static void button_input_cb(struct input_event* evt, void* user_data) {
    ARG_UNUSED(user_data);
    ctrl_msg_type_t type = buttons_map_input_event(evt);
    if (type != CTRL_MSG_UNKNOWN) {
        ctrl_msg_t msg = {.type = type};
        (void)k_msgq_put(&ctrl_queue, &msg, K_NO_WAIT);
    }
}
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(buttons))
INPUT_CALLBACK_DEFINE_NAMED(DEVICE_DT_GET(DT_NODELABEL(buttons)),
                            button_input_cb, NULL, buttons_dev);
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(longpress))
INPUT_CALLBACK_DEFINE_NAMED(DEVICE_DT_GET(DT_NODELABEL(longpress)),
                            button_input_cb, NULL, longpress_dev);
#endif
