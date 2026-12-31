#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OTA_BUTTON_DEBOUNCE_MS 50
#define OTA_BUTTON_LONG_PRESS_MS 3000

typedef enum {
    OTA_BTN_ACTION_NONE = 0,
    OTA_BTN_ACTION_REBOOT = 1,
    OTA_BTN_ACTION_DUMP_REBOOT = 2,
} ota_btn_action_t;

struct ota_button_fsm {
    bool pressed;
    bool long_fired;
    int64_t press_start_ms;
};

/* Pure state machine for OTA button short/long press detection. */
void ota_button_fsm_init(struct ota_button_fsm* fsm);
ota_btn_action_t ota_button_fsm_on_edge(struct ota_button_fsm* fsm, bool active,
                                        int64_t now_ms);
ota_btn_action_t ota_button_fsm_on_hold_timer(struct ota_button_fsm* fsm,
                                              bool still_active,
                                              int64_t now_ms);

/* Configure sw_ota GPIO interrupt and hold timer (no-op if sw_ota absent). */
void ota_button_init(void);

#ifdef __cplusplus
}
#endif
