#include <zephyr/ztest.h>

#include "ota_button.h"

static struct ota_button_fsm s_fsm;

static void ota_btn_before(void* fixture) {
    ARG_UNUSED(fixture);
    ota_button_fsm_init(&s_fsm);
}

ZTEST_SUITE(ota_button_suite, NULL, NULL, ota_btn_before, NULL, NULL);

ZTEST(ota_button_suite, test_bounce_glitch_ignored) {
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 1000),
                  OTA_BTN_ACTION_NONE);
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, false,
                                         1000 + OTA_BUTTON_DEBOUNCE_MS - 1),
                  OTA_BTN_ACTION_NONE);
    zassert_false(s_fsm.pressed);
}

ZTEST(ota_button_suite, test_short_press_triggers_reboot) {
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 1000),
                  OTA_BTN_ACTION_NONE);
    zassert_true(s_fsm.pressed);

    /* Release right at debounce boundary -> reboot */
    zassert_equal(
        ota_button_fsm_on_edge(&s_fsm, false, 1000 + OTA_BUTTON_DEBOUNCE_MS),
        OTA_BTN_ACTION_REBOOT);
    zassert_false(s_fsm.pressed);

    /* Release just before long-press threshold -> still short reboot */
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 5000),
                  OTA_BTN_ACTION_NONE);
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, false,
                                         5000 + OTA_BUTTON_LONG_PRESS_MS - 1),
                  OTA_BTN_ACTION_REBOOT);
}

ZTEST(ota_button_suite, test_long_press_timer_triggers_dump_once) {
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 2000),
                  OTA_BTN_ACTION_NONE);

    /* Timer fires early -> nothing */
    zassert_equal(ota_button_fsm_on_hold_timer(
                      &s_fsm, true, 2000 + OTA_BUTTON_LONG_PRESS_MS - 1),
                  OTA_BTN_ACTION_NONE);

    /* Timer fires at threshold while still held -> dump & reboot */
    zassert_equal(ota_button_fsm_on_hold_timer(&s_fsm, true,
                                               2000 + OTA_BUTTON_LONG_PRESS_MS),
                  OTA_BTN_ACTION_DUMP_REBOOT);
    zassert_true(s_fsm.long_fired);

    /* Repeated timer expiry must not fire twice */
    zassert_equal(ota_button_fsm_on_hold_timer(
                      &s_fsm, true, 2000 + OTA_BUTTON_LONG_PRESS_MS + 500),
                  OTA_BTN_ACTION_NONE);

    /* Subsequent release must NOT fire a short-press reboot */
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, false,
                                         2000 + OTA_BUTTON_LONG_PRESS_MS + 600),
                  OTA_BTN_ACTION_NONE);
    zassert_false(s_fsm.pressed);
    zassert_false(s_fsm.long_fired);
}

ZTEST(ota_button_suite, test_hold_timer_after_missed_release) {
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 1000),
                  OTA_BTN_ACTION_NONE);

    /* Pin is no longer active when hold timer fires -> ignore and clear */
    zassert_equal(ota_button_fsm_on_hold_timer(&s_fsm, false,
                                               1000 + OTA_BUTTON_LONG_PRESS_MS),
                  OTA_BTN_ACTION_NONE);
    zassert_false(s_fsm.pressed);
}

ZTEST(ota_button_suite, test_long_press_fallback_on_release_if_timer_delayed) {
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 1000),
                  OTA_BTN_ACTION_NONE);
    zassert_equal(
        ota_button_fsm_on_edge(&s_fsm, false, 1000 + OTA_BUTTON_LONG_PRESS_MS),
        OTA_BTN_ACTION_DUMP_REBOOT);
}

ZTEST(ota_button_suite, test_stray_release_and_duplicate_press_edges) {
    /* Stray release while idle */
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, false, 500),
                  OTA_BTN_ACTION_NONE);

    /* Duplicate press edge must not reset press_start_ms */
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 1000),
                  OTA_BTN_ACTION_NONE);
    zassert_equal(ota_button_fsm_on_edge(&s_fsm, true, 2500),
                  OTA_BTN_ACTION_NONE);
    zassert_equal(ota_button_fsm_on_hold_timer(&s_fsm, true,
                                               1000 + OTA_BUTTON_LONG_PRESS_MS),
                  OTA_BTN_ACTION_DUMP_REBOOT);
}
