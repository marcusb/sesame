#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "buttons.h"
#include "controller.h"

K_MSGQ_DEFINE(ctrl_queue, sizeof(ctrl_msg_t), 8, 4);

static void buttons_before(void* fixture) {
    ARG_UNUSED(fixture);
    k_msgq_purge(&ctrl_queue);
}

ZTEST_SUITE(buttons_suite, NULL, NULL, buttons_before, NULL, NULL);

ZTEST(buttons_suite, test_map_input_event) {
    struct input_event evt = {
        .type = INPUT_EV_KEY,
        .code = BUTTON_CODE_WIFI,
        .value = 1,
    };
    zassert_equal(buttons_map_input_event(&evt), CTRL_MSG_WIFI_BUTTON);

    evt.code = BUTTON_CODE_OTA_SHORT;
    zassert_equal(buttons_map_input_event(&evt), CTRL_MSG_OTA_BUTTON);

    evt.code = BUTTON_CODE_OTA_LONG;
    zassert_equal(buttons_map_input_event(&evt), CTRL_MSG_OTA_BUTTON_DUMP);

    /* Raw OTA key from gpio-keys must be ignored directly (handled via
     * longpress) */
    evt.code = BUTTON_CODE_OTA_RAW;
    zassert_equal(buttons_map_input_event(&evt), CTRL_MSG_UNKNOWN);

    /* Key release (value=0) must be ignored */
    evt.code = BUTTON_CODE_OTA_SHORT;
    evt.value = 0;
    zassert_equal(buttons_map_input_event(&evt), CTRL_MSG_UNKNOWN);

    /* Non-key event must be ignored */
    evt.type = INPUT_EV_SYN;
    evt.value = 1;
    zassert_equal(buttons_map_input_event(&evt), CTRL_MSG_UNKNOWN);

    zassert_equal(buttons_map_input_event(NULL), CTRL_MSG_UNKNOWN);
}

ZTEST(buttons_suite, test_longpress_short_press_enqueues_reboot) {
    /* Press and release before 200 ms long-delay-ms */
    zassert_ok(input_report_key(NULL, BUTTON_CODE_OTA_RAW, 1));
    input_sync(NULL);
    k_msleep(50);

    /* No message yet while still held */
    ctrl_msg_t msg;
    zassert_not_equal(k_msgq_get(&ctrl_queue, &msg, K_NO_WAIT), 0);

    zassert_ok(input_report_key(NULL, BUTTON_CODE_OTA_RAW, 0));
    input_sync(NULL);

    zassert_ok(k_msgq_get(&ctrl_queue, &msg, K_MSEC(50)));
    zassert_equal(msg.type, CTRL_MSG_OTA_BUTTON);

    /* No duplicate message */
    zassert_not_equal(k_msgq_get(&ctrl_queue, &msg, K_NO_WAIT), 0);
}

ZTEST(buttons_suite, test_longpress_long_press_enqueues_dump_once) {
    /* Press and hold past 200 ms long-delay-ms */
    zassert_ok(input_report_key(NULL, BUTTON_CODE_OTA_RAW, 1));
    input_sync(NULL);

    ctrl_msg_t msg;
    zassert_ok(k_msgq_get(&ctrl_queue, &msg, K_MSEC(350)));
    zassert_equal(msg.type, CTRL_MSG_OTA_BUTTON_DUMP);

    /* Releasing after long press must NOT enqueue a short-press reboot */
    zassert_ok(input_report_key(NULL, BUTTON_CODE_OTA_RAW, 0));
    input_sync(NULL);
    k_msleep(50);
    zassert_not_equal(k_msgq_get(&ctrl_queue, &msg, K_NO_WAIT), 0);
}
