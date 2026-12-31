#include <errno.h>
#include <string.h>
#include <zephyr/data/json.h>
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

struct parsed_heap {
    uint32_t free;
    uint32_t allocated;
    uint32_t max_allocated;
};

struct parsed_net_buffers {
    uint32_t pkt_rx_free;
    uint32_t pkt_tx_free;
    uint32_t buf_rx_free;
    uint32_t buf_tx_free;
};

struct parsed_wifi {
    int32_t state;
    int32_t rssi;
    uint32_t channel;
};

struct parsed_network {
    const char* mode;
    bool l4_up;
    bool ipv4_up;
    bool ipv6_up;
    struct parsed_wifi wifi;
};

struct parsed_watchdog {
    uint32_t heartbeat_mask;
    uint32_t expected_mask;
    bool healthy;
    bool net_watch_active;
};

struct parsed_thread {
    const char* name;
    const char* state;
    int32_t prio;
    uint32_t stack_size;
    uint32_t stack_unused;
};

struct parsed_prev_boot {
    int64_t uptime_ms;
    const char* reset_cause;
    const char* reboot_reason;
    const char* net_mode;
    bool l4_up;
    const char* log_tail;
};

struct parsed_diag_no_prev {
    const char* version;
    int64_t uptime_ms;
    const char* reset_cause;
    uint32_t reset_cause_raw;
    struct parsed_heap heap;
    struct parsed_heap libc_heap;
    struct parsed_net_buffers net_buffers;
    struct parsed_network network;
    struct parsed_watchdog watchdog;
    struct parsed_thread threads[4];
    size_t thread_count;
};

struct parsed_diag_with_prev {
    const char* version;
    struct parsed_prev_boot previous_boot;
};

static const struct json_obj_descr parsed_heap_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_heap, free, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_heap, allocated, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_heap, max_allocated, JSON_TOK_UINT),
};

static const struct json_obj_descr parsed_net_buf_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_net_buffers, pkt_rx_free, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_net_buffers, pkt_tx_free, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_net_buffers, buf_rx_free, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_net_buffers, buf_tx_free, JSON_TOK_UINT),
};

static const struct json_obj_descr parsed_wifi_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_wifi, state, JSON_TOK_INT),
    JSON_OBJ_DESCR_PRIM(struct parsed_wifi, rssi, JSON_TOK_INT),
    JSON_OBJ_DESCR_PRIM(struct parsed_wifi, channel, JSON_TOK_UINT),
};

static const struct json_obj_descr parsed_network_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_network, mode, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_network, l4_up, JSON_TOK_TRUE),
    JSON_OBJ_DESCR_PRIM(struct parsed_network, ipv4_up, JSON_TOK_TRUE),
    JSON_OBJ_DESCR_PRIM(struct parsed_network, ipv6_up, JSON_TOK_TRUE),
    JSON_OBJ_DESCR_OBJECT(struct parsed_network, wifi, parsed_wifi_descr),
};

static const struct json_obj_descr parsed_wdt_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_watchdog, heartbeat_mask, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_watchdog, expected_mask, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_watchdog, healthy, JSON_TOK_TRUE),
    JSON_OBJ_DESCR_PRIM(struct parsed_watchdog, net_watch_active,
                        JSON_TOK_TRUE),
};

static const struct json_obj_descr parsed_thread_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_thread, name, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_thread, state, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_thread, prio, JSON_TOK_INT),
    JSON_OBJ_DESCR_PRIM(struct parsed_thread, stack_size, JSON_TOK_UINT),
    JSON_OBJ_DESCR_PRIM(struct parsed_thread, stack_unused, JSON_TOK_UINT),
};

static const struct json_obj_descr parsed_prev_boot_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_prev_boot, uptime_ms, JSON_TOK_INT64),
    JSON_OBJ_DESCR_PRIM(struct parsed_prev_boot, reset_cause, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_prev_boot, reboot_reason,
                        JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_prev_boot, net_mode, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_prev_boot, l4_up, JSON_TOK_TRUE),
    JSON_OBJ_DESCR_PRIM(struct parsed_prev_boot, log_tail, JSON_TOK_STRING),
};

static const struct json_obj_descr parsed_diag_no_prev_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_diag_no_prev, version, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_diag_no_prev, uptime_ms, JSON_TOK_INT64),
    JSON_OBJ_DESCR_PRIM(struct parsed_diag_no_prev, reset_cause,
                        JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct parsed_diag_no_prev, reset_cause_raw,
                        JSON_TOK_UINT),
    JSON_OBJ_DESCR_OBJECT(struct parsed_diag_no_prev, heap, parsed_heap_descr),
    JSON_OBJ_DESCR_OBJECT(struct parsed_diag_no_prev, libc_heap,
                          parsed_heap_descr),
    JSON_OBJ_DESCR_OBJECT(struct parsed_diag_no_prev, net_buffers,
                          parsed_net_buf_descr),
    JSON_OBJ_DESCR_OBJECT(struct parsed_diag_no_prev, network,
                          parsed_network_descr),
    JSON_OBJ_DESCR_OBJECT(struct parsed_diag_no_prev, watchdog,
                          parsed_wdt_descr),
    JSON_OBJ_DESCR_OBJ_ARRAY(struct parsed_diag_no_prev, threads, 4,
                             thread_count, parsed_thread_descr,
                             ARRAY_SIZE(parsed_thread_descr)),
};

static const struct json_obj_descr parsed_diag_with_prev_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct parsed_diag_with_prev, version, JSON_TOK_STRING),
    JSON_OBJ_DESCR_OBJECT(struct parsed_diag_with_prev, previous_boot,
                          parsed_prev_boot_descr),
};

ZTEST(diag_suite, test_format_json_with_and_without_prev_boot) {
    struct diag_report_input in;
    memset(&in, 0, sizeof(in));
    in.version = "0.3.0+test";
    in.live.uptime_ms = 54321;
    in.live.reset_cause = BIT(0);
    in.live.net_mode = DIAG_NET_MODE_STA;
    in.live.l4_up = 1;
    in.live.ipv6_up = 1;
    in.live.heap_free = 40000;
    in.live.heap_allocated = 12000;
    in.live.heap_max_allocated = 18000;
    in.live.libc_heap_free = 25000;
    in.live.libc_heap_allocated = 15000;
    in.live.libc_heap_max_allocated = 22000;
    in.live.net_pkt_rx_free = 30;
    in.live.net_pkt_tx_free = 31;
    in.live.net_buf_rx_free = 120;
    in.live.net_buf_tx_free = 125;
    in.wdt_heartbeat_mask = 3;
    in.wdt_expected_mask = 3;
    in.wdt_healthy = true;
    in.net_watch_active = true;
    in.offline_ms = 0;
    in.wifi.valid = true;
    in.wifi.state = 4;
    in.wifi.rssi = -52;
    in.wifi.channel = 11;

    struct diag_thread_info threads[2];
    memset(threads, 0, sizeof(threads));
    strcpy(threads[0].name, "main");
    strcpy(threads[0].state, "pending");
    threads[0].priority = 0;
    threads[0].stack_size = 8192;
    threads[0].stack_unused = 5000;
    strcpy(threads[1].name, "sysworkq");
    strcpy(threads[1].state, "pending");
    threads[1].priority = -1;
    threads[1].stack_size = 4096;
    threads[1].stack_unused = 2500;
    in.threads = threads;
    in.thread_count = 2;

    char json[2048];
    size_t len = diag_format_json(json, sizeof(json), &in);
    zassert_true(len > 0 && len < sizeof(json));

    /* Parse encoded JSON with Zephyr's JSON parser */
    struct parsed_diag_no_prev parsed;
    memset(&parsed, 0, sizeof(parsed));
    int ret = json_obj_parse(json, len, parsed_diag_no_prev_descr,
                             ARRAY_SIZE(parsed_diag_no_prev_descr), &parsed);
    zassert_true(ret >= 0, "json_obj_parse failed: %d", ret);
    zassert_str_equal(parsed.version, "0.3.0+test");
    zassert_equal(parsed.uptime_ms, 54321);
    zassert_str_equal(parsed.reset_cause, "por");
    zassert_equal(parsed.reset_cause_raw, BIT(0));
    zassert_equal(parsed.heap.free, 40000);
    zassert_equal(parsed.heap.allocated, 12000);
    zassert_equal(parsed.heap.max_allocated, 18000);
    zassert_equal(parsed.libc_heap.free, 25000);
    zassert_equal(parsed.libc_heap.allocated, 15000);
    zassert_equal(parsed.libc_heap.max_allocated, 22000);
    zassert_equal(parsed.net_buffers.pkt_rx_free, 30);
    zassert_equal(parsed.net_buffers.pkt_tx_free, 31);
    zassert_equal(parsed.net_buffers.buf_rx_free, 120);
    zassert_equal(parsed.net_buffers.buf_tx_free, 125);
    zassert_str_equal(parsed.network.mode, "sta");
    zassert_true(parsed.network.l4_up);
    zassert_false(parsed.network.ipv4_up);
    zassert_true(parsed.network.ipv6_up);
    zassert_equal(parsed.network.wifi.state, 4);
    zassert_equal(parsed.network.wifi.rssi, -52);
    zassert_equal(parsed.network.wifi.channel, 11);
    zassert_equal(parsed.watchdog.heartbeat_mask, 3);
    zassert_equal(parsed.watchdog.expected_mask, 3);
    zassert_true(parsed.watchdog.healthy);
    zassert_true(parsed.watchdog.net_watch_active);
    zassert_equal(parsed.thread_count, 2);
    zassert_str_equal(parsed.threads[0].name, "main");
    zassert_str_equal(parsed.threads[0].state, "pending");
    zassert_equal(parsed.threads[0].prio, 0);
    zassert_equal(parsed.threads[0].stack_size, 8192);
    zassert_equal(parsed.threads[0].stack_unused, 5000);
    zassert_str_equal(parsed.threads[1].name, "sysworkq");
    zassert_equal(parsed.threads[1].prio, -1);

    /* Verify previous_boot is omitted when absent */
    len = diag_format_json(json, sizeof(json), &in);
    struct parsed_diag_with_prev absent_prev;
    memset(&absent_prev, 0, sizeof(absent_prev));
    ret = json_obj_parse(json, len, parsed_diag_with_prev_descr,
                         ARRAY_SIZE(parsed_diag_with_prev_descr), &absent_prev);
    zassert_true(ret >= 0, "json_obj_parse without prev_boot failed: %d", ret);
    zassert_equal(ret & BIT(1), 0,
                  "previous_boot must be omitted when has_prev_boot is false");

    /* Now include a previous_boot record with quotes/newlines/control chars */
    in.has_prev_boot = true;
    in.prev_boot.uptime_ms = 90000;
    in.prev_boot.reset_cause = BIT(4);
    in.prev_boot.reboot_reason = DIAG_REBOOT_OTA_BTN_LONG;
    in.prev_boot.net_mode = DIAG_NET_MODE_STA;
    in.prev_boot.l4_up = 1;
    strcpy(in.prev_boot.log_tail, "err \"wifi\"\nline2\x01\n");
    in.prev_boot.log_tail_len = (uint16_t)strlen(in.prev_boot.log_tail);

    len = diag_format_json(json, sizeof(json), &in);
    zassert_true(len > 0 && len < sizeof(json));

    struct parsed_diag_with_prev parsed_prev;
    memset(&parsed_prev, 0, sizeof(parsed_prev));
    ret = json_obj_parse(json, len, parsed_diag_with_prev_descr,
                         ARRAY_SIZE(parsed_diag_with_prev_descr), &parsed_prev);
    zassert_true(ret >= 0, "json_obj_parse with prev_boot failed: %d", ret);
    zassert_equal(parsed_prev.previous_boot.uptime_ms, 90000);
    zassert_str_equal(parsed_prev.previous_boot.reset_cause, "watchdog");
    zassert_str_equal(parsed_prev.previous_boot.reboot_reason,
                      "ota_button_long_dump");
    zassert_str_equal(parsed_prev.previous_boot.net_mode, "sta");
    zassert_true(parsed_prev.previous_boot.l4_up);
    /* Control char 0x01 was sanitized to space; quotes/newlines preserved */
    zassert_str_equal(parsed_prev.previous_boot.log_tail,
                      "err \\\"wifi\\\"\\nline2 \\n");
}
