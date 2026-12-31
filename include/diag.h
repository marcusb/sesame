#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DIAG_MAGIC 0x44494147U /* 'DIAG' */
#define DIAG_VERSION 2U
#define DIAG_RETAINED_OFFSET 0x100U
#define DIAG_RETAINED_MAX_SIZE 768U
#define DIAG_LOG_TAIL_SIZE 512U
#define DIAG_MAX_THREADS 24U

typedef enum {
    DIAG_REBOOT_NONE = 0,
    DIAG_REBOOT_UNKNOWN = 1,
    DIAG_REBOOT_OTA_BTN_SHORT = 2,
    DIAG_REBOOT_OTA_BTN_LONG = 3,
    DIAG_REBOOT_NET_OFFLINE = 4,
    DIAG_REBOOT_WDT_SUBSYSTEM = 5,
    DIAG_REBOOT_HTTP_RESTART = 6,
    DIAG_REBOOT_CONFIG_SAVE = 7,
    DIAG_REBOOT_OTA = 8,
    DIAG_REBOOT_AP_IDLE_TIMEOUT = 9,
} diag_reboot_reason_t;

typedef enum {
    DIAG_NET_MODE_NONE = 0,
    DIAG_NET_MODE_STA = 1,
    DIAG_NET_MODE_AP = 2,
} diag_net_mode_t;

struct diag_record {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved0;
    uint32_t crc32;

    int64_t uptime_ms;
    uint32_t reset_cause;   /* hwinfo RESET_* flags */
    uint32_t reboot_reason; /* diag_reboot_reason_t */

    uint8_t net_mode; /* diag_net_mode_t */
    uint8_t l4_up;
    uint8_t ipv4_up;
    uint8_t ipv6_up;

    uint64_t last_net_event;
    int32_t last_disconnect_status;
    uint32_t disconnect_count;
    uint32_t reconnect_attempts;
    uint32_t sta_backoff_sec;
    int64_t last_http_ms;

    uint32_t wdt_heartbeat_mask;
    uint32_t wdt_expected_mask;

    uint32_t heap_free;
    uint32_t heap_allocated;
    uint32_t heap_max_allocated;

    uint32_t libc_heap_free;
    uint32_t libc_heap_allocated;
    uint32_t libc_heap_max_allocated;

    uint16_t net_pkt_rx_free;
    uint16_t net_pkt_tx_free;
    uint16_t net_buf_rx_free;
    uint16_t net_buf_tx_free;
    uint16_t net_buf_rx_max_used;
    uint16_t net_buf_tx_max_used;

    uint16_t log_tail_len;
    uint16_t reserved1;
    char log_tail[DIAG_LOG_TAIL_SIZE];
};

struct diag_storage_ops {
    int (*retained_read)(void* buf, size_t len);
    int (*retained_write)(const void* buf, size_t len);
    int (*persist_save)(const struct diag_record* rec);
    int (*persist_load)(struct diag_record* rec);
    uint32_t (*get_reset_cause)(void);
    void (*clear_reset_cause)(void);
    int64_t (*get_uptime_ms)(void);
};

/* Initialize diagnostics: harvest retained RAM, reset cause, and persisted
 * record. Call once during boot after settings/config init. */
void diag_init(void);

/* Capture current runtime metrics + log tail into retained RAM (and persist to
 * Settings for abnormal/dump reboots). */
void diag_record_snapshot(diag_reboot_reason_t reason);

/* Lightweight periodic update of retained RAM breadcrumbs (no flash write). */
void diag_record_update_live(void);

/* State tracking hooks called by network, HTTP, and watchdog subsystems. */
void diag_set_net_mode(diag_net_mode_t mode);
void diag_set_net_flags(bool l4_up, bool ipv4_up, bool ipv6_up);
void diag_record_net_event(uint64_t mgmt_event);
void diag_record_wifi_disconnect(int32_t status, uint32_t backoff_sec);
void diag_record_reconnect_attempt(uint32_t backoff_sec);
void diag_record_http_activity(void);
void diag_set_wdt_state(uint32_t heartbeat_mask, uint32_t expected_mask);

/* Query current and previous-boot diagnostics. */
bool diag_get_prev_boot(struct diag_record* out);
void diag_get_live_snapshot(struct diag_record* out);
uint32_t diag_get_reset_cause(void);

struct diag_wifi_info {
    bool valid;
    int32_t state;
    int8_t rssi;
    uint8_t channel;
};

struct diag_thread_info {
    char name[24];
    char state[16];
    int priority;
    size_t stack_size;
    size_t stack_unused;
};

struct diag_report_input {
    const char* version;
    struct diag_record live;
    bool has_prev_boot;
    struct diag_record prev_boot;
    uint32_t wdt_heartbeat_mask;
    uint32_t wdt_expected_mask;
    bool wdt_healthy;
    bool net_watch_active;
    int64_t offline_ms;
    bool ap_watch_active;
    int64_t ap_idle_ms;
    struct diag_wifi_info wifi;
    const struct diag_thread_info* threads;
    size_t thread_count;
};

/* Pure helpers (also used by unit tests and HTTP formatting). */
uint32_t diag_record_compute_crc(const struct diag_record* rec);
void diag_record_finalize(struct diag_record* rec);
bool diag_record_validate(const struct diag_record* rec);
bool diag_is_abnormal_boot(uint32_t reset_cause, diag_reboot_reason_t reason);
size_t diag_copy_tail_from_chunks(char* dst, size_t dst_cap, const char* chunk1,
                                  size_t len1, const char* chunk2, size_t len2);
const char* diag_reboot_reason_str(diag_reboot_reason_t reason);
const char* diag_net_mode_str(diag_net_mode_t mode);
void diag_format_reset_cause(uint32_t cause, char* buf, size_t buf_size);
size_t diag_format_json(char* buf, size_t buf_size,
                        const struct diag_report_input* in);
size_t diag_collect_threads(struct diag_thread_info* out, size_t max_threads);
void diag_dump_threads_to_log(void);

/* Test hook to inject storage/clock/hwinfo backends (pass NULL to restore
 * defaults). */
void diag_set_storage_ops(const struct diag_storage_ops* ops);
void diag_reset_state_for_test(void);

#ifdef __cplusplus
}
#endif
