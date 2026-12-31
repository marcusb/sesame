#include "ota_button.h"

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "controller.h"

LOG_MODULE_REGISTER(ota_button, LOG_LEVEL_INF);

void ota_button_fsm_init(struct ota_button_fsm* fsm) {
    if (fsm == NULL) {
        return;
    }
    memset(fsm, 0, sizeof(*fsm));
}

ota_btn_action_t ota_button_fsm_on_edge(struct ota_button_fsm* fsm, bool active,
                                        int64_t now_ms) {
    if (fsm == NULL) {
        return OTA_BTN_ACTION_NONE;
    }

    if (active) {
        if (!fsm->pressed) {
            fsm->pressed = true;
            fsm->long_fired = false;
            fsm->press_start_ms = now_ms;
        }
        return OTA_BTN_ACTION_NONE;
    }

    /* Button released */
    if (!fsm->pressed) {
        return OTA_BTN_ACTION_NONE;
    }
    fsm->pressed = false;

    if (fsm->long_fired) {
        fsm->long_fired = false;
        return OTA_BTN_ACTION_NONE;
    }

    int64_t held_ms = now_ms - fsm->press_start_ms;
    if (held_ms < OTA_BUTTON_DEBOUNCE_MS) {
        return OTA_BTN_ACTION_NONE;
    }
    if (held_ms >= OTA_BUTTON_LONG_PRESS_MS) {
        return OTA_BTN_ACTION_DUMP_REBOOT;
    }
    return OTA_BTN_ACTION_REBOOT;
}

ota_btn_action_t ota_button_fsm_on_hold_timer(struct ota_button_fsm* fsm,
                                              bool still_active,
                                              int64_t now_ms) {
    if (fsm == NULL || !fsm->pressed || fsm->long_fired) {
        return OTA_BTN_ACTION_NONE;
    }

    if (!still_active) {
        fsm->pressed = false;
        return OTA_BTN_ACTION_NONE;
    }

    if ((now_ms - fsm->press_start_ms) >= OTA_BUTTON_LONG_PRESS_MS) {
        fsm->long_fired = true;
        return OTA_BTN_ACTION_DUMP_REBOOT;
    }

    return OTA_BTN_ACTION_NONE;
}

#if DT_NODE_EXISTS(DT_NODELABEL(sw_ota))
static const struct gpio_dt_spec s_ota_button =
    GPIO_DT_SPEC_GET(DT_NODELABEL(sw_ota), gpios);
static struct gpio_callback s_ota_button_cb_data;
static struct k_timer s_ota_hold_timer;
static struct ota_button_fsm s_ota_fsm;

static void dispatch_action(ota_btn_action_t action) {
    if (action == OTA_BTN_ACTION_REBOOT) {
        ctrl_msg_t msg = {.type = CTRL_MSG_OTA_BUTTON};
        (void)k_msgq_put(&ctrl_queue, &msg, K_NO_WAIT);
    } else if (action == OTA_BTN_ACTION_DUMP_REBOOT) {
        ctrl_msg_t msg = {.type = CTRL_MSG_OTA_BUTTON_DUMP};
        (void)k_msgq_put(&ctrl_queue, &msg, K_NO_WAIT);
    }
}

static void ota_hold_timer_expiry(struct k_timer* timer) {
    ARG_UNUSED(timer);
    bool active = (gpio_pin_get_dt(&s_ota_button) > 0);
    unsigned int key = irq_lock();
    ota_btn_action_t action =
        ota_button_fsm_on_hold_timer(&s_ota_fsm, active, k_uptime_get());
    irq_unlock(key);
    dispatch_action(action);
}

static void ota_button_isr(const struct device* dev, struct gpio_callback* cb,
                           uint32_t pins) {
    ARG_UNUSED(dev);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);

    bool active = (gpio_pin_get_dt(&s_ota_button) > 0);
    unsigned int key = irq_lock();
    bool was_pressed = s_ota_fsm.pressed;
    ota_btn_action_t action =
        ota_button_fsm_on_edge(&s_ota_fsm, active, k_uptime_get());
    bool now_pressed = s_ota_fsm.pressed;
    irq_unlock(key);

    if (!was_pressed && now_pressed) {
        k_timer_start(&s_ota_hold_timer, K_MSEC(OTA_BUTTON_LONG_PRESS_MS),
                      K_NO_WAIT);
    } else if (was_pressed && !now_pressed) {
        k_timer_stop(&s_ota_hold_timer);
    }

    dispatch_action(action);
}

void ota_button_init(void) {
    ota_button_fsm_init(&s_ota_fsm);
    k_timer_init(&s_ota_hold_timer, ota_hold_timer_expiry, NULL);

    if (!gpio_is_ready_dt(&s_ota_button)) {
        LOG_WRN("OTA button GPIO not ready");
        return;
    }

    gpio_pin_configure_dt(&s_ota_button, GPIO_INPUT | GPIO_PULL_UP);
    gpio_pin_interrupt_configure_dt(&s_ota_button, GPIO_INT_EDGE_BOTH);
    gpio_init_callback(&s_ota_button_cb_data, ota_button_isr,
                       BIT(s_ota_button.pin));
    gpio_add_callback(s_ota_button.port, &s_ota_button_cb_data);
    LOG_INF("OTA button initialized (short=reboot, long %d ms=dump+reboot)",
            OTA_BUTTON_LONG_PRESS_MS);
}
#else
void ota_button_init(void) {}
#endif
