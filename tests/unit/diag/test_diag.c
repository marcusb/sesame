#include <errno.h>
#include <string.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "diag.h"
#include "log_ring_buf.h"
#include "ws_logs.h"

/* Stubs for log_ring_buf dependency */
void ws_logs_broadcast(const char* data, size_t len) {
    ARG_UNUSED(data);
    ARG_UNUSED(len);
}

bool ws_logs_has_clients(void) { return false; }

/* Mock storage/clock/hwinfo backend */
static uint8_t s_fake_retained[DIAG_RETAINED_MAX_SIZE];
static bool s_fake_retained_fail;

static struct diag_record s_fake_persisted;
static bool s_fake_has_persisted;
static int s_persist_save_count;

static uint32_t s_fake_reset_cause;
static int s_clear_reset_cause_count;
static int64_t s_fake_uptime_ms;

static int mock_retained_read(void* buf, size_t len) {
    if (s_fake_retained_fail || len > sizeof(s_fake_retained)) {
        return -EIO;
    }
    memcpy(buf, s_fake_retained, len);
    return 0;
}

static int mock_retained_write(const void* buf, size_t len) {
    if (s_fake_retained_fail || len > sizeof(s_fake_retained)) {
        return -EIO;
    }
    memcpy(s_fake_retained, buf, len);
    return 0;
}

static int mock_persist_save(const struct diag_record* rec) {
    s_fake_persisted = *rec;
    s_fake_has_persisted = true;
    s_persist_save_count++;
    return 0;
}

static int mock_persist_load(struct diag_record* rec) {
    if (!s_fake_has_persisted) {
        return -ENOENT;
    }
    *rec = s_fake_persisted;
    return 0;
}

static uint32_t mock_get_reset_cause(void) { return s_fake_reset_cause; }

static void mock_clear_reset_cause(void) { s_clear_reset_cause_count++; }

static int64_t mock_get_uptime_ms(void) { return s_fake_uptime_ms; }

static const struct diag_storage_ops s_mock_ops = {
    .retained_read = mock_retained_read,
    .retained_write = mock_retained_write,
    .persist_save = mock_persist_save,
    .persist_load = mock_persist_load,
    .get_reset_cause = mock_get_reset_cause,
    .clear_reset_cause = mock_clear_reset_cause,
    .get_uptime_ms = mock_get_uptime_ms,
};

static void diag_before(void* fixture) {
    ARG_UNUSED(fixture);
    memset(s_fake_retained, 0, sizeof(s_fake_retained));
    s_fake_retained_fail = false;
    memset(&s_fake_persisted, 0, sizeof(s_fake_persisted));
    s_fake_has_persisted = false;
    s_persist_save_count = 0;
    s_fake_reset_cause = 0U;
    s_clear_reset_cause_count = 0;
    s_fake_uptime_ms = 1000;

    log_ring_buf_init();
    log_ring_buf_clear();
    diag_reset_state_for_test();
    diag_set_storage_ops(&s_mock_ops);
}

static void diag_after(void* fixture) {
    ARG_UNUSED(fixture);
    diag_set_storage_ops(NULL);
}

ZTEST_SUITE(diag_suite, NULL, NULL, diag_before, diag_after, NULL);

ZTEST(diag_suite, test_record_size_within_retained_budget) {
    zassert_true(sizeof(struct diag_record) <= DIAG_RETAINED_MAX_SIZE,
                 "diag_record (%zu) exceeds %u bytes",
                 sizeof(struct diag_record), DIAG_RETAINED_MAX_SIZE);
}

ZTEST(diag_suite, test_crc_finalize_and_corruption_detection) {
    struct diag_record rec;
    memset(&rec, 0, sizeof(rec));
    rec.uptime_ms = 42000;
    rec.reboot_reason = DIAG_REBOOT_NET_OFFLINE;
    rec.disconnect_count = 5;
    strcpy(rec.log_tail, "last line\n");
    rec.log_tail_len = (uint16_t)strlen(rec.log_tail);

    diag_record_finalize(&rec);
    zassert_true(diag_record_validate(&rec),
                 "Finalized record should validate");

    /* Corrupt payload byte */
    rec.disconnect_count = 6;
    zassert_false(diag_record_validate(&rec),
                  "Corrupted payload must fail CRC validation");
    rec.disconnect_count = 5;
    zassert_true(diag_record_validate(&rec));

    /* Corrupt magic */
    rec.magic ^= 1U;
    zassert_false(diag_record_validate(&rec), "Bad magic must fail");
    rec.magic = DIAG_MAGIC;

    /* Corrupt version */
    rec.version = DIAG_VERSION + 1U;
    zassert_false(diag_record_validate(&rec), "Bad version must fail");
    rec.version = DIAG_VERSION;

    /* Corrupt log_tail_len out of bounds */
    rec.log_tail_len = DIAG_LOG_TAIL_SIZE;
    rec.crc32 = diag_record_compute_crc(&rec);
    zassert_false(diag_record_validate(&rec),
                  "Out-of-bounds log_tail_len must fail");
}

ZTEST(diag_suite, test_copy_tail_from_chunks) {
    char dst[16];

    /* Shorter than buffer */
    size_t n =
        diag_copy_tail_from_chunks(dst, sizeof(dst), "hello ", 6, "world", 5);
    zassert_equal(n, 11);
    zassert_str_equal(dst, "hello world");

    /* Combined longer than buffer, spans chunk1 + chunk2 */
    n = diag_copy_tail_from_chunks(dst, sizeof(dst), "0123456789", 10,
                                   "abcdefghij", 10);
    zassert_equal(n, 15);
    zassert_str_equal(dst, "56789abcdefghij");

    /* chunk2 alone longer than buffer */
    n = diag_copy_tail_from_chunks(dst, sizeof(dst), "old", 3,
                                   "0123456789ABCDEFGHIJ", 20);
    zassert_equal(n, 15);
    zassert_str_equal(dst, "56789ABCDEFGHIJ");

    /* Empty chunks */
    n = diag_copy_tail_from_chunks(dst, sizeof(dst), NULL, 0, NULL, 0);
    zassert_equal(n, 0);
    zassert_str_equal(dst, "");
}

ZTEST(diag_suite, test_cold_boot_no_prev_record) {
    s_fake_reset_cause = BIT(0); /* RESET_POR */
    s_fake_uptime_ms = 500;

    diag_init();

    zassert_equal(s_clear_reset_cause_count, 1);
    zassert_equal(diag_get_reset_cause(), BIT(0));

    struct diag_record prev;
    zassert_false(diag_get_prev_boot(&prev),
                  "Cold boot with empty retained/settings has no prev boot");
    zassert_equal(s_persist_save_count, 0);

    /* Retained RAM should now hold a valid live record */
    struct diag_record retained_copy;
    memcpy(&retained_copy, s_fake_retained, sizeof(retained_copy));
    zassert_true(diag_record_validate(&retained_copy));
    zassert_equal(retained_copy.reboot_reason, DIAG_REBOOT_NONE);
}

ZTEST(diag_suite, test_watchdog_reset_harvests_and_persists_prev_boot) {
    /* Boot 1: running normally, updates live state + writes logs */
    s_fake_reset_cause = BIT(0); /* POR */
    s_fake_uptime_ms = 1000;
    diag_init();

    diag_set_net_mode(DIAG_NET_MODE_STA);
    diag_set_net_flags(true, true, false);
    diag_record_net_event(0x12345678ULL);
    diag_record_wifi_disconnect(-5, 4);
    diag_record_reconnect_attempt(4);
    s_fake_uptime_ms = 50000;
    diag_record_http_activity();
    diag_set_wdt_state(0x1, 0x3);

    log_ring_buf_write("line 1\n", 7);
    log_ring_buf_write("line 2 before hang\n", 19);

    s_fake_uptime_ms = 123456;
    diag_record_update_live();
    /* Live updates must NOT wear flash */
    zassert_equal(s_persist_save_count, 0);

    /* Boot 2: hardware watchdog resets the SoC (retained RAM preserved!) */
    diag_reset_state_for_test();
    s_fake_reset_cause = BIT(4); /* RESET_WATCHDOG */
    s_fake_uptime_ms = 200;
    diag_init();

    struct diag_record prev;
    zassert_true(diag_get_prev_boot(&prev),
                 "Prev boot record must be recovered from retained RAM");
    zassert_equal(prev.uptime_ms, 123456);
    zassert_equal(prev.reset_cause, BIT(4));
    zassert_equal(prev.net_mode, DIAG_NET_MODE_STA);
    zassert_equal(prev.l4_up, 1);
    zassert_equal(prev.ipv4_up, 1);
    zassert_equal(prev.ipv6_up, 0);
    zassert_equal(prev.last_net_event, 0x12345678ULL);
    zassert_equal(prev.last_disconnect_status, -5);
    zassert_equal(prev.disconnect_count, 1);
    zassert_equal(prev.reconnect_attempts, 1);
    zassert_equal(prev.sta_backoff_sec, 4);
    zassert_equal(prev.last_http_ms, 50000);
    zassert_equal(prev.wdt_heartbeat_mask, 0x1);
    zassert_equal(prev.wdt_expected_mask, 0x3);
    zassert_true(strstr(prev.log_tail, "line 2 before hang") != NULL,
                 "Log tail should contain recent log text: %s", prev.log_tail);

    /* Abnormal WDT reset must also have been persisted to settings */
    zassert_equal(s_persist_save_count, 1);

    /* Boot 3: full power cycle wipes retained RAM; settings fallback restores
     * the last abnormal boot! */
    memset(s_fake_retained, 0xFF, sizeof(s_fake_retained));
    diag_reset_state_for_test();
    s_fake_reset_cause = BIT(0); /* POR */
    s_fake_uptime_ms = 100;
    diag_init();

    memset(&prev, 0, sizeof(prev));
    zassert_true(diag_get_prev_boot(&prev),
                 "Prev boot record must fall back to persisted settings");
    zassert_equal(prev.uptime_ms, 123456);
    zassert_equal(prev.reset_cause, BIT(4));
    zassert_equal(prev.wdt_heartbeat_mask, 0x1);
}

ZTEST(diag_suite, test_snapshot_persists_only_for_abnormal_reboots) {
    s_fake_reset_cause = BIT(0);
    diag_init();

    /* Normal HTTP restart writes retained RAM, does not persist to settings */
    diag_record_snapshot(DIAG_REBOOT_HTTP_RESTART);
    zassert_equal(s_persist_save_count, 0);

    /* Long-press OTA dump persists immediately to settings */
    log_ring_buf_write("manual dump requested\n", 22);
    s_fake_uptime_ms = 99999;
    diag_record_snapshot(DIAG_REBOOT_OTA_BTN_LONG);
    zassert_equal(s_persist_save_count, 1);
    zassert_equal(s_fake_persisted.reboot_reason, DIAG_REBOOT_OTA_BTN_LONG);
    zassert_equal(s_fake_persisted.uptime_ms, 99999);
    zassert_true(strstr(s_fake_persisted.log_tail, "manual dump requested") !=
                 NULL);
}

ZTEST(diag_suite, test_log_tail_truncation_over_512_bytes) {
    s_fake_reset_cause = BIT(0);
    diag_init();

    char chunk[128];
    memset(chunk, 'A', sizeof(chunk));
    for (int i = 0; i < 6; i++) {
        log_ring_buf_write(chunk, sizeof(chunk));
    }
    log_ring_buf_write("END_MARKER\n", 11);

    diag_record_snapshot(DIAG_REBOOT_NET_OFFLINE);
    zassert_equal(s_fake_persisted.log_tail_len, DIAG_LOG_TAIL_SIZE - 1U);
    zassert_true(strstr(s_fake_persisted.log_tail, "END_MARKER\n") != NULL,
                 "Truncated tail must keep newest bytes including END_MARKER");
}

ZTEST(diag_suite, test_string_formatters) {
    zassert_str_equal(diag_reboot_reason_str(DIAG_REBOOT_NONE), "none");
    zassert_str_equal(diag_reboot_reason_str(DIAG_REBOOT_OTA_BTN_SHORT),
                      "ota_button_short");
    zassert_str_equal(diag_reboot_reason_str(DIAG_REBOOT_OTA_BTN_LONG),
                      "ota_button_long_dump");
    zassert_str_equal(diag_reboot_reason_str(DIAG_REBOOT_NET_OFFLINE),
                      "net_offline_timeout");
    zassert_str_equal(diag_reboot_reason_str(DIAG_REBOOT_WDT_SUBSYSTEM),
                      "wdt_subsystem_hang");

    zassert_str_equal(diag_net_mode_str(DIAG_NET_MODE_STA), "sta");
    zassert_str_equal(diag_net_mode_str(DIAG_NET_MODE_AP), "ap");
    zassert_str_equal(diag_net_mode_str(DIAG_NET_MODE_NONE), "none");

    char buf[64];
    diag_format_reset_cause(0U, buf, sizeof(buf));
    zassert_str_equal(buf, "unknown");

    diag_format_reset_cause(BIT(4), buf, sizeof(buf));
    zassert_str_equal(buf, "watchdog");

    diag_format_reset_cause(BIT(4) | BIT(3), buf, sizeof(buf));
    zassert_str_equal(buf, "watchdog|software");
}
