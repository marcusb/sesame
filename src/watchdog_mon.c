#include "watchdog_mon.h"

#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>

#include "diag.h"
#include "network.h"
#if defined(CONFIG_SOC_88MW320) && defined(CONFIG_WATCHDOG) && \
    DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(watchdog0))
#include "mw_watchdog.h"
#define WDT_MON_HAVE_HW_WDT 1
#endif

LOG_MODULE_REGISTER(watchdog_mon, LOG_LEVEL_INF);

#define WDT_MAX_SUBSYS 2U

static struct k_mutex s_wdt_lock;
static bool s_wdt_lock_init;

static struct k_work_delayable s_workq_hb_work;
static bool s_workq_hb_started;

static int64_t s_last_checkin_ms[WDT_MAX_SUBSYS];
static uint32_t s_last_healthy_mask;
static bool s_subsys_hang_recorded;

static int64_t s_offline_since_ms = -1;
static bool s_offline_fallback_triggered;

static int64_t s_ap_idle_since_ms = -1;
static bool s_ap_idle_reboot_triggered;

static const struct watchdog_mon_ops* s_ops;

static void ensure_lock_init(void) {
    if (!s_wdt_lock_init) {
        k_mutex_init(&s_wdt_lock);
        s_wdt_lock_init = true;
    }
}

/* --- Default platform callbacks --- */

static int64_t do_get_uptime_ms(void) {
    if (s_ops != NULL && s_ops->get_uptime_ms != NULL) {
        return s_ops->get_uptime_ms();
    }
    return k_uptime_get();
}

static void do_feed_hw_wdt(void) {
    if (s_ops != NULL && s_ops->feed_hw_wdt != NULL) {
        s_ops->feed_hw_wdt();
        return;
    }
#if defined(WDT_MON_HAVE_HW_WDT)
    feed_watchdog();
#endif
}

static void do_reboot(void) {
    if (s_ops != NULL && s_ops->reboot != NULL) {
        s_ops->reboot();
        return;
    }
    k_msleep(250);
    sys_reboot(SYS_REBOOT_COLD);
}

static void do_start_ap_fallback(void) {
    if (s_ops != NULL && s_ops->start_ap_fallback != NULL) {
        s_ops->start_ap_fallback();
        return;
    }
    start_ap();
}

static bool do_is_sta_mode(void) {
    if (s_ops != NULL && s_ops->is_sta_mode != NULL) {
        return s_ops->is_sta_mode();
    }
    return network_is_sta_mode();
}

static bool do_is_ap_mode(void) {
    if (s_ops != NULL && s_ops->is_ap_mode != NULL) {
        return s_ops->is_ap_mode();
    }
    return network_is_ap_mode();
}

static bool do_has_ap_clients(void) {
    if (s_ops != NULL && s_ops->has_ap_clients != NULL) {
        return s_ops->has_ap_clients();
    }
    return network_has_ap_clients();
}

static bool do_is_net_up(void) {
    if (s_ops != NULL && s_ops->is_net_up != NULL) {
        return s_ops->is_net_up();
    }
    return network_is_up();
}

static void do_on_wdt_state(uint32_t heartbeat_mask, uint32_t expected_mask) {
    if (s_ops != NULL && s_ops->on_wdt_state != NULL) {
        s_ops->on_wdt_state(heartbeat_mask, expected_mask);
        return;
    }
    diag_set_wdt_state(heartbeat_mask, expected_mask);
}

static void do_on_subsys_hang(uint32_t heartbeat_mask, uint32_t expected_mask) {
    if (s_ops != NULL && s_ops->on_subsys_hang != NULL) {
        s_ops->on_subsys_hang(heartbeat_mask, expected_mask);
        return;
    }
    diag_set_wdt_state(heartbeat_mask, expected_mask);
    diag_record_snapshot(DIAG_REBOOT_WDT_SUBSYSTEM);
}

static void do_on_net_offline_ap_fallback(int64_t offline_ms) {
    if (s_ops != NULL && s_ops->on_net_offline_ap_fallback != NULL) {
        s_ops->on_net_offline_ap_fallback(offline_ms);
        return;
    }
    ARG_UNUSED(offline_ms);
    diag_record_update_live();
}

static void do_on_ap_idle_reboot(int64_t ap_idle_ms) {
    if (s_ops != NULL && s_ops->on_ap_idle_reboot != NULL) {
        s_ops->on_ap_idle_reboot(ap_idle_ms);
        return;
    }
    ARG_UNUSED(ap_idle_ms);
    diag_record_snapshot(DIAG_REBOOT_AP_IDLE_TIMEOUT);
}

static void workq_heartbeat_handler(struct k_work* work) {
    ARG_UNUSED(work);
    watchdog_mon_checkin(WDT_SUBSYS_SYS_WORKQ);
    k_work_reschedule(&s_workq_hb_work,
                      K_MSEC(WDT_WORKQ_HEARTBEAT_INTERVAL_MS));
}

void watchdog_mon_init(void) {
    ensure_lock_init();
    int64_t now = do_get_uptime_ms();

    k_mutex_lock(&s_wdt_lock, K_FOREVER);
    for (uint32_t i = 0U; i < WDT_MAX_SUBSYS; i++) {
        s_last_checkin_ms[i] = now;
    }
    s_last_healthy_mask = WDT_SUBSYS_REQUIRED_MASK;
    s_subsys_hang_recorded = false;
    s_offline_since_ms = -1;
    s_offline_fallback_triggered = false;
    s_ap_idle_since_ms = -1;
    s_ap_idle_reboot_triggered = false;
    k_mutex_unlock(&s_wdt_lock);

    do_on_wdt_state(WDT_SUBSYS_REQUIRED_MASK, WDT_SUBSYS_REQUIRED_MASK);

    if (!s_workq_hb_started) {
        k_work_init_delayable(&s_workq_hb_work, workq_heartbeat_handler);
        s_workq_hb_started = true;
    }
    k_work_reschedule(&s_workq_hb_work,
                      K_MSEC(WDT_WORKQ_HEARTBEAT_INTERVAL_MS));
}

void watchdog_mon_checkin(uint32_t subsys_mask) {
    ensure_lock_init();
    int64_t now = do_get_uptime_ms();

    if (k_mutex_lock(&s_wdt_lock, K_MSEC(50)) == 0) {
        for (uint32_t i = 0U; i < WDT_MAX_SUBSYS; i++) {
            if ((subsys_mask & BIT(i)) != 0U) {
                s_last_checkin_ms[i] = now;
            }
        }
        k_mutex_unlock(&s_wdt_lock);
    }
}

void watchdog_mon_tick(void) {
    ensure_lock_init();
    int64_t now = do_get_uptime_ms();

    uint32_t healthy_mask = 0U;
    bool newly_hung = false;

    k_mutex_lock(&s_wdt_lock, K_FOREVER);
    for (uint32_t i = 0U; i < WDT_MAX_SUBSYS; i++) {
        if ((now - s_last_checkin_ms[i]) <= WDT_SUBSYS_TIMEOUT_MS) {
            healthy_mask |= BIT(i);
        }
    }
    s_last_healthy_mask = healthy_mask;
    bool healthy =
        (healthy_mask & WDT_SUBSYS_REQUIRED_MASK) == WDT_SUBSYS_REQUIRED_MASK;

    if (healthy) {
        s_subsys_hang_recorded = false;
    } else if (!s_subsys_hang_recorded) {
        s_subsys_hang_recorded = true;
        newly_hung = true;
    }
    k_mutex_unlock(&s_wdt_lock);

    do_on_wdt_state(healthy_mask, WDT_SUBSYS_REQUIRED_MASK);

    if (healthy) {
        do_feed_hw_wdt();
    } else if (newly_hung) {
        LOG_ERR(
            "Watchdog subsystem hang detected (healthy=0x%x expected=0x%x); "
            "halting WDT feed",
            (unsigned int)healthy_mask, (unsigned int)WDT_SUBSYS_REQUIRED_MASK);
        do_on_subsys_hang(healthy_mask, WDT_SUBSYS_REQUIRED_MASK);
    }

    /* 10-minute STA offline failsafe -> fall back to AP mode (IP-agnostic L4)
     */
    bool sta_mode = do_is_sta_mode();
    bool net_up = do_is_net_up();
    bool should_fallback_ap = false;
    int64_t offline_ms = 0;

    k_mutex_lock(&s_wdt_lock, K_FOREVER);
    if (!sta_mode || net_up) {
        s_offline_since_ms = -1;
        s_offline_fallback_triggered = false;
    } else {
        if (s_offline_since_ms < 0) {
            s_offline_since_ms = now;
        }
        offline_ms = now - s_offline_since_ms;
        if (offline_ms >= WDT_NET_OFFLINE_TIMEOUT_MS &&
            !s_offline_fallback_triggered) {
            s_offline_fallback_triggered = true;
            should_fallback_ap = true;
        }
    }
    k_mutex_unlock(&s_wdt_lock);

    if (should_fallback_ap) {
        LOG_WRN(
            "Network offline for %lld ms (>= %d ms); falling back to AP mode",
            (long long)offline_ms, WDT_NET_OFFLINE_TIMEOUT_MS);
        do_on_net_offline_ap_fallback(offline_ms);
        do_start_ap_fallback();
    }

    /* 30-minute AP idle recovery -> reboot to retry STA mode */
    bool ap_mode = do_is_ap_mode();
    bool has_clients = ap_mode && do_has_ap_clients();
    bool should_ap_reboot = false;
    int64_t ap_idle_ms = 0;

    k_mutex_lock(&s_wdt_lock, K_FOREVER);
    if (!ap_mode || has_clients) {
        s_ap_idle_since_ms = -1;
        s_ap_idle_reboot_triggered = false;
    } else {
        if (s_ap_idle_since_ms < 0) {
            s_ap_idle_since_ms = now;
        }
        ap_idle_ms = now - s_ap_idle_since_ms;
        if (ap_idle_ms >= WDT_AP_IDLE_REBOOT_TIMEOUT_MS &&
            !s_ap_idle_reboot_triggered) {
            s_ap_idle_reboot_triggered = true;
            should_ap_reboot = true;
        }
    }
    k_mutex_unlock(&s_wdt_lock);

    if (should_ap_reboot) {
        LOG_WRN(
            "AP mode idle with no clients for %lld ms (>= %d ms); dumping "
            "diag and rebooting to retry STA",
            (long long)ap_idle_ms, WDT_AP_IDLE_REBOOT_TIMEOUT_MS);
        do_on_ap_idle_reboot(ap_idle_ms);
        do_reboot();
    }
}

void watchdog_mon_get_status(struct watchdog_mon_status* out) {
    if (out == NULL) {
        return;
    }
    ensure_lock_init();
    int64_t now = do_get_uptime_ms();
    bool sta_mode = do_is_sta_mode();
    bool ap_mode = do_is_ap_mode();

    k_mutex_lock(&s_wdt_lock, K_FOREVER);
    out->heartbeat_mask = s_last_healthy_mask;
    out->expected_mask = WDT_SUBSYS_REQUIRED_MASK;
    out->healthy = (s_last_healthy_mask & WDT_SUBSYS_REQUIRED_MASK) ==
                   WDT_SUBSYS_REQUIRED_MASK;
    out->net_watch_active = sta_mode;
    if (sta_mode && s_offline_since_ms >= 0 && now >= s_offline_since_ms) {
        out->offline_ms = now - s_offline_since_ms;
    } else {
        out->offline_ms = 0;
    }
    out->ap_watch_active = ap_mode;
    if (ap_mode && s_ap_idle_since_ms >= 0 && now >= s_ap_idle_since_ms) {
        out->ap_idle_ms = now - s_ap_idle_since_ms;
    } else {
        out->ap_idle_ms = 0;
    }
    k_mutex_unlock(&s_wdt_lock);
}

void watchdog_mon_set_ops(const struct watchdog_mon_ops* ops) { s_ops = ops; }

void watchdog_mon_reset_for_test(void) {
    ensure_lock_init();
    if (s_workq_hb_started) {
        k_work_cancel_delayable(&s_workq_hb_work);
    }
    int64_t now = do_get_uptime_ms();
    k_mutex_lock(&s_wdt_lock, K_FOREVER);
    for (uint32_t i = 0U; i < WDT_MAX_SUBSYS; i++) {
        s_last_checkin_ms[i] = now;
    }
    s_last_healthy_mask = WDT_SUBSYS_REQUIRED_MASK;
    s_subsys_hang_recorded = false;
    s_offline_since_ms = -1;
    s_offline_fallback_triggered = false;
    s_ap_idle_since_ms = -1;
    s_ap_idle_reboot_triggered = false;
    k_mutex_unlock(&s_wdt_lock);
}
