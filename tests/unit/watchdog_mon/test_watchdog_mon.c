#include <string.h>
#include <zephyr/ztest.h>

#include "diag.h"
#include "network.h"
#include "watchdog_mon.h"

/* Link stubs for default callbacks (overridden via ops in tests) */
bool network_is_sta_mode(void) { return false; }
bool network_is_ap_mode(void) { return false; }
bool network_has_ap_clients(void) { return false; }
bool network_is_up(void) { return false; }
void start_ap(void) {}
void diag_set_wdt_state(uint32_t heartbeat_mask, uint32_t expected_mask) {
    ARG_UNUSED(heartbeat_mask);
    ARG_UNUSED(expected_mask);
}
void diag_record_snapshot(diag_reboot_reason_t reason) { ARG_UNUSED(reason); }
void diag_record_update_live(void) {}

/* Mock state */
static int64_t s_now_ms;
static int s_feed_count;
static int s_reboot_count;
static int s_start_ap_count;
static bool s_sta_mode;
static bool s_ap_mode;
static bool s_ap_clients;
static bool s_net_up;
static int s_hang_count;
static uint32_t s_last_hang_mask;
static int s_ap_fallback_cb_count;
static int64_t s_last_offline_ms;
static int s_ap_idle_cb_count;
static int64_t s_last_ap_idle_ms;
static uint32_t s_last_wdt_mask;
static uint32_t s_last_wdt_expected;

static int64_t mock_uptime(void) { return s_now_ms; }
static void mock_feed(void) { s_feed_count++; }
static void mock_reboot(void) { s_reboot_count++; }
static void mock_start_ap(void) {
    s_start_ap_count++;
    s_sta_mode = false;
    s_ap_mode = true;
    s_ap_clients = false;
}
static bool mock_is_sta(void) { return s_sta_mode; }
static bool mock_is_ap(void) { return s_ap_mode; }
static bool mock_has_ap_clients(void) { return s_ap_clients; }
static bool mock_is_net_up(void) { return s_net_up; }
static void mock_on_hang(uint32_t hb, uint32_t exp) {
    ARG_UNUSED(exp);
    s_hang_count++;
    s_last_hang_mask = hb;
}
static void mock_on_ap_fallback(int64_t offline_ms) {
    s_ap_fallback_cb_count++;
    s_last_offline_ms = offline_ms;
}
static void mock_on_ap_idle_reboot(int64_t ap_idle_ms) {
    s_ap_idle_cb_count++;
    s_last_ap_idle_ms = ap_idle_ms;
}
static void mock_on_wdt_state(uint32_t hb, uint32_t exp) {
    s_last_wdt_mask = hb;
    s_last_wdt_expected = exp;
}

static const struct watchdog_mon_ops s_mock_ops = {
    .get_uptime_ms = mock_uptime,
    .feed_hw_wdt = mock_feed,
    .reboot = mock_reboot,
    .start_ap_fallback = mock_start_ap,
    .is_sta_mode = mock_is_sta,
    .is_ap_mode = mock_is_ap,
    .has_ap_clients = mock_has_ap_clients,
    .is_net_up = mock_is_net_up,
    .on_subsys_hang = mock_on_hang,
    .on_net_offline_ap_fallback = mock_on_ap_fallback,
    .on_ap_idle_reboot = mock_on_ap_idle_reboot,
    .on_wdt_state = mock_on_wdt_state,
};

static void wdt_before(void* fixture) {
    ARG_UNUSED(fixture);
    s_now_ms = 1000;
    s_feed_count = 0;
    s_reboot_count = 0;
    s_start_ap_count = 0;
    s_sta_mode = false;
    s_ap_mode = false;
    s_ap_clients = false;
    s_net_up = false;
    s_hang_count = 0;
    s_last_hang_mask = 0;
    s_ap_fallback_cb_count = 0;
    s_last_offline_ms = 0;
    s_ap_idle_cb_count = 0;
    s_last_ap_idle_ms = 0;
    s_last_wdt_mask = 0;
    s_last_wdt_expected = 0;

    watchdog_mon_set_ops(&s_mock_ops);
    watchdog_mon_reset_for_test();
}

static void wdt_after(void* fixture) {
    ARG_UNUSED(fixture);
    watchdog_mon_reset_for_test();
    watchdog_mon_set_ops(NULL);
}

ZTEST_SUITE(watchdog_mon_suite, NULL, NULL, wdt_before, wdt_after, NULL);

ZTEST(watchdog_mon_suite, test_healthy_subsystems_feed_wdt) {
    s_now_ms = 2000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    zassert_equal(s_feed_count, 1);
    zassert_equal(s_hang_count, 0);
    zassert_equal(s_last_wdt_mask, WDT_SUBSYS_REQUIRED_MASK);

    struct watchdog_mon_status st;
    watchdog_mon_get_status(&st);
    zassert_true(st.healthy);
    zassert_equal(st.heartbeat_mask, WDT_SUBSYS_REQUIRED_MASK);
    zassert_equal(st.expected_mask, WDT_SUBSYS_REQUIRED_MASK);
}

ZTEST(watchdog_mon_suite, test_stale_workq_stops_feeding_wdt) {
    /* Main keeps checking in, sys_workq stops at t=1000 */
    s_now_ms = 1000 + WDT_SUBSYS_TIMEOUT_MS;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN);
    watchdog_mon_tick();
    /* Still right at boundary <= timeout -> healthy */
    zassert_equal(s_feed_count, 1);
    zassert_equal(s_hang_count, 0);

    /* 1 ms past timeout -> sys_workq is stale */
    s_now_ms = 1000 + WDT_SUBSYS_TIMEOUT_MS + 1;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN);
    watchdog_mon_tick();

    zassert_equal(s_feed_count, 1, "Must not feed WDT when sys_workq is hung");
    zassert_equal(s_hang_count, 1, "Hang callback must fire once");
    zassert_equal(s_last_hang_mask, WDT_SUBSYS_MAIN);

    /* Subsequent ticks while still hung do not spam snapshot or feed WDT */
    s_now_ms += 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN);
    watchdog_mon_tick();
    zassert_equal(s_feed_count, 1);
    zassert_equal(s_hang_count, 1);

    struct watchdog_mon_status st;
    watchdog_mon_get_status(&st);
    zassert_false(st.healthy);
    zassert_equal(st.heartbeat_mask, WDT_SUBSYS_MAIN);

    /* If sys_workq recovers before WDT expires, feeding resumes */
    watchdog_mon_checkin(WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_feed_count, 2);
}

ZTEST(watchdog_mon_suite, test_stale_main_stops_feeding_wdt) {
    s_now_ms = 1000 + WDT_SUBSYS_TIMEOUT_MS + 5;
    watchdog_mon_checkin(WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    zassert_equal(s_feed_count, 0);
    zassert_equal(s_hang_count, 1);
    zassert_equal(s_last_hang_mask, WDT_SUBSYS_SYS_WORKQ);
}

ZTEST(watchdog_mon_suite, test_sta_offline_falls_back_to_ap_then_reboots) {
    s_sta_mode = true;
    s_net_up = false;

    /* First tick at t=1000 starts the offline timer */
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_start_ap_count, 0);
    zassert_equal(s_reboot_count, 0);

    /* Just before 10 minutes: still no AP fallback */
    s_now_ms = 1000 + WDT_NET_OFFLINE_TIMEOUT_MS - 1;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_start_ap_count, 0);
    zassert_equal(s_ap_fallback_cb_count, 0);
    zassert_equal(s_reboot_count, 0);

    struct watchdog_mon_status st;
    watchdog_mon_get_status(&st);
    zassert_true(st.net_watch_active);
    zassert_equal(st.offline_ms, WDT_NET_OFFLINE_TIMEOUT_MS - 1);

    /* At 10 minutes: falls back to AP mode (no immediate reboot) */
    int64_t ap_start_ms = 1000 + WDT_NET_OFFLINE_TIMEOUT_MS;
    s_now_ms = ap_start_ms;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_ap_fallback_cb_count, 1);
    zassert_equal(s_last_offline_ms, WDT_NET_OFFLINE_TIMEOUT_MS);
    zassert_equal(s_start_ap_count, 1);
    zassert_equal(s_reboot_count, 0);
    zassert_true(s_ap_mode);

    /* AP idle for 29m59.999s: still no reboot */
    s_now_ms = ap_start_ms + WDT_AP_IDLE_REBOOT_TIMEOUT_MS - 1;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_reboot_count, 0);
    zassert_equal(s_ap_idle_cb_count, 0);

    watchdog_mon_get_status(&st);
    zassert_true(st.ap_watch_active);
    zassert_equal(st.ap_idle_ms, WDT_AP_IDLE_REBOOT_TIMEOUT_MS - 1);

    /* AP idle for 30 minutes with no clients -> dumps diag and reboots */
    s_now_ms = ap_start_ms + WDT_AP_IDLE_REBOOT_TIMEOUT_MS;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_ap_idle_cb_count, 1);
    zassert_equal(s_last_ap_idle_ms, WDT_AP_IDLE_REBOOT_TIMEOUT_MS);
    zassert_equal(s_reboot_count, 1);
}

ZTEST(watchdog_mon_suite, test_sta_recovery_resets_offline_timer) {
    s_sta_mode = true;
    s_net_up = false;

    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    /* Offline for 9 minutes */
    s_now_ms += 9 * 60 * 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_start_ap_count, 0);

    /* Network comes back up -> timer resets */
    s_net_up = true;
    s_now_ms += 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    struct watchdog_mon_status st;
    watchdog_mon_get_status(&st);
    zassert_equal(st.offline_ms, 0);

    /* Goes offline again for 5 minutes -> must NOT fall back to AP */
    s_net_up = false;
    s_now_ms += 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    s_now_ms += 5 * 60 * 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_start_ap_count, 0);
}

ZTEST(watchdog_mon_suite, test_ap_client_resets_idle_reboot_timer) {
    s_ap_mode = true;
    s_ap_clients = false;

    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    /* Idle 25 minutes */
    s_now_ms += 25 * 60 * 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_reboot_count, 0);

    /* Client connects and stays connected for 40 minutes -> no reboot */
    s_ap_clients = true;
    s_now_ms += 40 * 60 * 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_reboot_count, 0);

    struct watchdog_mon_status st;
    watchdog_mon_get_status(&st);
    zassert_equal(st.ap_idle_ms, 0);

    /* Client disconnects -> fresh 30-minute countdown begins */
    s_ap_clients = false;
    s_now_ms += 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    s_now_ms += 20 * 60 * 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_reboot_count, 0);

    s_now_ms += 10 * 60 * 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();
    zassert_equal(s_reboot_count, 1);
}

ZTEST(watchdog_mon_suite, test_neither_sta_nor_ap_never_triggers_recovery) {
    s_sta_mode = false;
    s_ap_mode = false;
    s_net_up = false;

    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    s_now_ms += 60 * 60 * 1000;
    watchdog_mon_checkin(WDT_SUBSYS_MAIN | WDT_SUBSYS_SYS_WORKQ);
    watchdog_mon_tick();

    zassert_equal(s_start_ap_count, 0);
    zassert_equal(s_reboot_count, 0);
    zassert_equal(s_ap_fallback_cb_count, 0);
    zassert_equal(s_ap_idle_cb_count, 0);

    struct watchdog_mon_status st;
    watchdog_mon_get_status(&st);
    zassert_false(st.net_watch_active);
    zassert_false(st.ap_watch_active);
    zassert_equal(st.offline_ms, 0);
    zassert_equal(st.ap_idle_ms, 0);
}
