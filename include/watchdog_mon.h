#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WDT_SUBSYS_MAIN BIT(0)
#define WDT_SUBSYS_SYS_WORKQ BIT(1)
#define WDT_SUBSYS_REQUIRED_MASK (WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ)

#define WDT_SUBSYS_TIMEOUT_MS 15000
#define WDT_WORKQ_HEARTBEAT_INTERVAL_MS 2000
#define WDT_NET_OFFLINE_TIMEOUT_MS (10 * 60 * 1000)
#define WDT_AP_IDLE_REBOOT_TIMEOUT_MS (30 * 60 * 1000)

struct watchdog_mon_status {
    uint32_t heartbeat_mask;
    uint32_t expected_mask;
    bool healthy;
    bool net_watch_active;
    int64_t offline_ms;
    bool ap_watch_active;
    int64_t ap_idle_ms;
};

struct watchdog_mon_ops {
    int64_t (*get_uptime_ms)(void);
    void (*feed_hw_wdt)(void);
    void (*reboot)(void);
    void (*start_ap_fallback)(void);
    bool (*is_sta_mode)(void);
    bool (*is_ap_mode)(void);
    bool (*has_ap_clients)(void);
    bool (*is_net_up)(void);
    void (*on_subsys_hang)(uint32_t heartbeat_mask, uint32_t expected_mask);
    void (*on_net_offline_ap_fallback)(int64_t offline_ms);
    void (*on_ap_idle_reboot)(int64_t ap_idle_ms);
    void (*on_wdt_state)(uint32_t heartbeat_mask, uint32_t expected_mask);
};

/* Initialize watchdog monitor and start the system workqueue heartbeat work. */
void watchdog_mon_init(void);

/* Record a liveness check-in for one or more WDT_SUBSYS_* bits. */
void watchdog_mon_checkin(uint32_t subsys_mask);

/* Evaluate subsystem liveness, 10-minute STA offline -> AP failsafe, and
 * 30-minute idle AP -> reboot recovery. Feeds the hardware watchdog only if
 * all required subsystems are healthy. */
void watchdog_mon_tick(void);

/* Query current watchdog and connectivity failsafe status. */
void watchdog_mon_get_status(struct watchdog_mon_status* out);

/* Test hooks (pass NULL to restore defaults). */
void watchdog_mon_set_ops(const struct watchdog_mon_ops* ops);
void watchdog_mon_reset_for_test(void);

#ifdef __cplusplus
}
#endif
