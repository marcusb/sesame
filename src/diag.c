#include "diag.h"

#include <errno.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_HWINFO)
#include <zephyr/drivers/hwinfo.h>
#endif

#if defined(CONFIG_RETAINED_MEM) && \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(retainedmem))
#include <zephyr/drivers/retained_mem.h>
#define DIAG_USE_RETAINED_MEM 1
#endif

#if defined(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif

#if defined(CONFIG_SYS_HEAP_RUNTIME_STATS) && defined(CONFIG_HEAP_MEM_POOL_SIZE)
#if CONFIG_HEAP_MEM_POOL_SIZE > 0
#include <zephyr/sys/sys_heap.h>

#include "system_heap.h"
#define DIAG_HAVE_SYS_HEAP 1
#endif
#endif

#if defined(CONFIG_NETWORKING)
#include <zephyr/net/net_pkt.h>
#include <zephyr/net_buf.h>
#define DIAG_HAVE_NET_POOLS 1
#endif

#include "log_ring_buf.h"
#include "mcuboot_info.h"

LOG_MODULE_REGISTER(diag, LOG_LEVEL_INF);

BUILD_ASSERT(sizeof(struct diag_record) <= DIAG_RETAINED_MAX_SIZE,
             "struct diag_record exceeds 768-byte retained RAM budget");

/* Hardware reset cause flags fallback when CONFIG_HWINFO is disabled */
#ifndef RESET_POR
#define RESET_POR BIT(0)
#endif
#ifndef RESET_BROWNOUT
#define RESET_BROWNOUT BIT(2)
#endif
#ifndef RESET_SOFTWARE
#define RESET_SOFTWARE BIT(3)
#endif
#ifndef RESET_WATCHDOG
#define RESET_WATCHDOG BIT(4)
#endif
#ifndef RESET_CPU_LOCKUP
#define RESET_CPU_LOCKUP BIT(12)
#endif

static struct k_mutex s_diag_lock;
static bool s_diag_lock_init;

static struct diag_record s_live;
static struct diag_record s_prev_boot;
static bool s_has_prev_boot;
static uint32_t s_reset_cause;

static const struct diag_storage_ops* s_ops;

#if !defined(DIAG_USE_RETAINED_MEM) && !defined(CONFIG_SOC_88MW320)
static uint8_t s_fallback_retained[DIAG_RETAINED_MAX_SIZE];
#endif

static void ensure_lock_init(void) {
    if (!s_diag_lock_init) {
        k_mutex_init(&s_diag_lock);
        s_diag_lock_init = true;
    }
}

/* --- Default storage backends --- */

static int default_retained_read(void* buf, size_t len) {
    if (len > DIAG_RETAINED_MAX_SIZE) {
        return -EINVAL;
    }
#if defined(DIAG_USE_RETAINED_MEM)
    const struct device* rmem = DEVICE_DT_GET(DT_NODELABEL(retainedmem));
    if (device_is_ready(rmem)) {
        return retained_mem_read(rmem, DIAG_RETAINED_OFFSET, (uint8_t*)buf,
                                 len);
    }
    return -ENODEV;
#elif defined(CONFIG_SOC_88MW320)
    memcpy(buf, (const void*)(MCUBOOT_INFO_ADDR + DIAG_RETAINED_OFFSET), len);
    return 0;
#else
    memcpy(buf, s_fallback_retained, len);
    return 0;
#endif
}

static int default_retained_write(const void* buf, size_t len) {
    if (len > DIAG_RETAINED_MAX_SIZE) {
        return -EINVAL;
    }
#if defined(DIAG_USE_RETAINED_MEM)
    const struct device* rmem = DEVICE_DT_GET(DT_NODELABEL(retainedmem));
    if (device_is_ready(rmem)) {
        return retained_mem_write(rmem, DIAG_RETAINED_OFFSET,
                                  (const uint8_t*)buf, len);
    }
    return -ENODEV;
#elif defined(CONFIG_SOC_88MW320)
    memcpy((void*)(MCUBOOT_INFO_ADDR + DIAG_RETAINED_OFFSET), buf, len);
    return 0;
#else
    memcpy(s_fallback_retained, buf, len);
    return 0;
#endif
}

#if defined(CONFIG_SETTINGS)
static struct diag_record s_settings_loaded;
static bool s_settings_has_loaded;

static int diag_settings_set(const char* name, size_t len,
                             settings_read_cb read_cb, void* cb_arg) {
    const char* next;
    if (settings_name_steq(name, "last", &next) && !next) {
        if (len != sizeof(struct diag_record)) {
            LOG_WRN("Ignoring persisted diag of unexpected size %zu", len);
            return -EINVAL;
        }
        struct diag_record tmp;
        ssize_t rc = read_cb(cb_arg, &tmp, sizeof(tmp));
        if (rc != (ssize_t)sizeof(tmp)) {
            return -EIO;
        }
        if (diag_record_validate(&tmp)) {
            s_settings_loaded = tmp;
            s_settings_has_loaded = true;
            return 0;
        }
        LOG_WRN("Persisted diag record failed validation");
        return -EINVAL;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(sesame_diag, "diag", NULL, diag_settings_set,
                               NULL, NULL);

static int default_persist_save(const struct diag_record* rec) {
    if (k_is_in_isr()) {
        return -EPERM;
    }
    int rc = settings_subsys_init();
    if (rc != 0) {
        return rc;
    }
    return settings_save_one("diag/last", rec, sizeof(*rec));
}

static int default_persist_load(struct diag_record* rec) {
    s_settings_has_loaded = false;
    int rc = settings_subsys_init();
    if (rc != 0) {
        return rc;
    }
    rc = settings_load_subtree("diag");
    if (rc != 0) {
        return rc;
    }
    if (!s_settings_has_loaded) {
        return -ENOENT;
    }
    *rec = s_settings_loaded;
    return 0;
}
#else
static int default_persist_save(const struct diag_record* rec) {
    ARG_UNUSED(rec);
    return -ENOTSUP;
}

static int default_persist_load(struct diag_record* rec) {
    ARG_UNUSED(rec);
    return -ENOENT;
}
#endif

static uint32_t default_get_reset_cause(void) {
#if defined(CONFIG_HWINFO)
    uint32_t cause = 0U;
    if (hwinfo_get_reset_cause(&cause) == 0) {
        return cause;
    }
#endif
    return 0U;
}

static void default_clear_reset_cause(void) {
#if defined(CONFIG_HWINFO)
    (void)hwinfo_clear_reset_cause();
#endif
}

static int64_t default_get_uptime_ms(void) { return k_uptime_get(); }

static int do_retained_read(void* buf, size_t len) {
    if (s_ops != NULL && s_ops->retained_read != NULL) {
        return s_ops->retained_read(buf, len);
    }
    return default_retained_read(buf, len);
}

static int do_retained_write(const void* buf, size_t len) {
    if (s_ops != NULL && s_ops->retained_write != NULL) {
        return s_ops->retained_write(buf, len);
    }
    return default_retained_write(buf, len);
}

static int do_persist_save(const struct diag_record* rec) {
    if (s_ops != NULL && s_ops->persist_save != NULL) {
        return s_ops->persist_save(rec);
    }
    return default_persist_save(rec);
}

static int do_persist_load(struct diag_record* rec) {
    if (s_ops != NULL && s_ops->persist_load != NULL) {
        return s_ops->persist_load(rec);
    }
    return default_persist_load(rec);
}

static uint32_t do_get_reset_cause(void) {
    if (s_ops != NULL && s_ops->get_reset_cause != NULL) {
        return s_ops->get_reset_cause();
    }
    return default_get_reset_cause();
}

static void do_clear_reset_cause(void) {
    if (s_ops != NULL && s_ops->clear_reset_cause != NULL) {
        s_ops->clear_reset_cause();
        return;
    }
    default_clear_reset_cause();
}

static int64_t do_get_uptime_ms(void) {
    if (s_ops != NULL && s_ops->get_uptime_ms != NULL) {
        return s_ops->get_uptime_ms();
    }
    return default_get_uptime_ms();
}

/* --- Pure helpers --- */

uint32_t diag_record_compute_crc(const struct diag_record* rec) {
    if (rec == NULL) {
        return 0U;
    }
    const uint8_t* base = (const uint8_t*)rec;
    size_t crc_off = offsetof(struct diag_record, crc32);
    size_t after_off = crc_off + sizeof(rec->crc32);

    uint32_t crc = crc32_ieee(base, crc_off);
    crc = crc32_ieee_update(crc, base + after_off,
                            sizeof(struct diag_record) - after_off);
    return crc;
}

void diag_record_finalize(struct diag_record* rec) {
    if (rec == NULL) {
        return;
    }
    rec->magic = DIAG_MAGIC;
    rec->version = DIAG_VERSION;
    rec->reserved0 = 0U;
    rec->reserved1 = 0U;
    if (rec->log_tail_len >= DIAG_LOG_TAIL_SIZE) {
        rec->log_tail_len = DIAG_LOG_TAIL_SIZE - 1U;
    }
    rec->log_tail[rec->log_tail_len] = '\0';
    rec->crc32 = diag_record_compute_crc(rec);
}

bool diag_record_validate(const struct diag_record* rec) {
    if (rec == NULL) {
        return false;
    }
    if (rec->magic != DIAG_MAGIC || rec->version != DIAG_VERSION) {
        return false;
    }
    if (rec->log_tail_len >= DIAG_LOG_TAIL_SIZE) {
        return false;
    }
    return rec->crc32 == diag_record_compute_crc(rec);
}

bool diag_is_abnormal_boot(uint32_t reset_cause, diag_reboot_reason_t reason) {
    if ((reset_cause & (RESET_WATCHDOG | RESET_CPU_LOCKUP | RESET_BROWNOUT)) !=
        0U) {
        return true;
    }
    switch (reason) {
        case DIAG_REBOOT_OTA_BTN_LONG:
        case DIAG_REBOOT_NET_OFFLINE:
        case DIAG_REBOOT_WDT_SUBSYSTEM:
        case DIAG_REBOOT_AP_IDLE_TIMEOUT:
            return true;
        default:
            return false;
    }
}

size_t diag_copy_tail_from_chunks(char* dst, size_t dst_cap, const char* chunk1,
                                  size_t len1, const char* chunk2,
                                  size_t len2) {
    if (dst == NULL || dst_cap == 0U) {
        return 0U;
    }
    size_t max_copy = dst_cap - 1U;
    if (max_copy == 0U) {
        dst[0] = '\0';
        return 0U;
    }

    if (chunk1 == NULL) {
        len1 = 0U;
    }
    if (chunk2 == NULL) {
        len2 = 0U;
    }

    size_t copied = 0U;
    if (len2 >= max_copy) {
        memcpy(dst, chunk2 + (len2 - max_copy), max_copy);
        copied = max_copy;
    } else {
        size_t total = len1 + len2;
        if (total >= max_copy) {
            size_t from1 = max_copy - len2;
            memcpy(dst, chunk1 + (len1 - from1), from1);
            copied = from1;
        } else if (len1 > 0U) {
            memcpy(dst, chunk1, len1);
            copied = len1;
        }
        if (len2 > 0U) {
            memcpy(dst + copied, chunk2, len2);
            copied += len2;
        }
    }

    dst[copied] = '\0';
    return copied;
}

const char* diag_reboot_reason_str(diag_reboot_reason_t reason) {
    switch (reason) {
        case DIAG_REBOOT_NONE:
            return "none";
        case DIAG_REBOOT_UNKNOWN:
            return "unknown";
        case DIAG_REBOOT_OTA_BTN_SHORT:
            return "ota_button_short";
        case DIAG_REBOOT_OTA_BTN_LONG:
            return "ota_button_long_dump";
        case DIAG_REBOOT_NET_OFFLINE:
            return "net_offline_timeout";
        case DIAG_REBOOT_WDT_SUBSYSTEM:
            return "wdt_subsystem_hang";
        case DIAG_REBOOT_HTTP_RESTART:
            return "http_restart";
        case DIAG_REBOOT_CONFIG_SAVE:
            return "config_save";
        case DIAG_REBOOT_OTA:
            return "ota_update";
        case DIAG_REBOOT_AP_IDLE_TIMEOUT:
            return "ap_idle_timeout";
        default:
            return "invalid";
    }
}

const char* diag_net_mode_str(diag_net_mode_t mode) {
    switch (mode) {
        case DIAG_NET_MODE_STA:
            return "sta";
        case DIAG_NET_MODE_AP:
            return "ap";
        case DIAG_NET_MODE_NONE:
        default:
            return "none";
    }
}

void diag_format_reset_cause(uint32_t cause, char* buf, size_t buf_size) {
    if (buf == NULL || buf_size == 0U) {
        return;
    }
    if (cause == 0U) {
        snprintf(buf, buf_size, "unknown");
        return;
    }

    buf[0] = '\0';
    size_t pos = 0U;

    static const struct {
        uint32_t bit;
        const char* name;
    } cause_names[] = {
        {RESET_WATCHDOG, "watchdog"}, {RESET_CPU_LOCKUP, "cpu_lockup"},
        {RESET_BROWNOUT, "brownout"}, {RESET_SOFTWARE, "software"},
        {RESET_POR, "por"},
    };

    for (size_t i = 0U; i < ARRAY_SIZE(cause_names); i++) {
        if ((cause & cause_names[i].bit) != 0U) {
            int n = snprintf(buf + pos, buf_size - pos, "%s%s",
                             pos > 0U ? "|" : "", cause_names[i].name);
            if (n < 0 || (size_t)n >= (buf_size - pos)) {
                return;
            }
            pos += (size_t)n;
        }
    }

    if (pos == 0U) {
        snprintf(buf, buf_size, "0x%x", (unsigned int)cause);
    }
}

/* --- Runtime resource & log tail sampling --- */

struct tail_cb_ctx {
    char* dst;
    size_t cap;
    size_t len;
};

static int tail_chunk_cb(const char* chunk, size_t len, void* user_data) {
    struct tail_cb_ctx* ctx = (struct tail_cb_ctx*)user_data;
    if (chunk == NULL || len == 0U || ctx->cap == 0U) {
        return 0;
    }
    if (len >= ctx->cap) {
        memcpy(ctx->dst, chunk + (len - ctx->cap), ctx->cap);
        ctx->len = ctx->cap;
    } else {
        size_t total = ctx->len + len;
        if (total > ctx->cap) {
            size_t drop = total - ctx->cap;
            memmove(ctx->dst, ctx->dst + drop, ctx->len - drop);
            ctx->len -= drop;
        }
        memcpy(ctx->dst + ctx->len, chunk, len);
        ctx->len += len;
    }
    return 0;
}

static void sample_runtime_stats(struct diag_record* rec,
                                 bool include_log_tail) {
    rec->uptime_ms = do_get_uptime_ms();

#if defined(DIAG_HAVE_SYS_HEAP)
    struct sys_memory_stats stats;
    if (sys_heap_runtime_stats_get(&_system_heap.heap, &stats) == 0) {
        rec->heap_free = (uint32_t)stats.free_bytes;
        rec->heap_allocated = (uint32_t)stats.allocated_bytes;
        rec->heap_max_allocated = (uint32_t)stats.max_allocated_bytes;
    }
#endif

#if defined(DIAG_HAVE_NET_POOLS)
    struct k_mem_slab* rx_slab = NULL;
    struct k_mem_slab* tx_slab = NULL;
    struct net_buf_pool* rx_data = NULL;
    struct net_buf_pool* tx_data = NULL;
    net_pkt_get_info(&rx_slab, &tx_slab, &rx_data, &tx_data);
    if (rx_slab != NULL) {
        rec->net_pkt_rx_free = (uint16_t)k_mem_slab_num_free_get(rx_slab);
    }
    if (tx_slab != NULL) {
        rec->net_pkt_tx_free = (uint16_t)k_mem_slab_num_free_get(tx_slab);
    }
#if defined(CONFIG_NET_BUF_POOL_USAGE)
    if (rx_data != NULL) {
        rec->net_buf_rx_free = (uint16_t)net_buf_get_available(rx_data);
        rec->net_buf_rx_max_used = (uint16_t)net_buf_get_max_used(rx_data);
    }
    if (tx_data != NULL) {
        rec->net_buf_tx_free = (uint16_t)net_buf_get_available(tx_data);
        rec->net_buf_tx_max_used = (uint16_t)net_buf_get_max_used(tx_data);
    }
#endif
#endif

    if (include_log_tail) {
        struct tail_cb_ctx ctx = {
            .dst = rec->log_tail,
            .cap = DIAG_LOG_TAIL_SIZE - 1U,
            .len = 0U,
        };
        if (log_ring_buf_read_chunks(tail_chunk_cb, &ctx) == 0) {
            rec->log_tail[ctx.len] = '\0';
            rec->log_tail_len = (uint16_t)ctx.len;
        }
    }
}

/* --- Public lifecycle & hooks --- */

void diag_init(void) {
    ensure_lock_init();

    s_reset_cause = do_get_reset_cause();
    do_clear_reset_cause();

    char cause_str[64];
    diag_format_reset_cause(s_reset_cause, cause_str, sizeof(cause_str));
    LOG_INF("Boot reset cause: %s (0x%x)", cause_str,
            (unsigned int)s_reset_cause);

    struct diag_record prev;
    memset(&prev, 0, sizeof(prev));
    bool loaded_from_retained = false;

    if (do_retained_read(&prev, sizeof(prev)) == 0 &&
        diag_record_validate(&prev)) {
        prev.reset_cause = s_reset_cause;
        diag_record_finalize(&prev);
        s_prev_boot = prev;
        s_has_prev_boot = true;
        loaded_from_retained = true;

        LOG_INF(
            "Previous boot diag (retained): uptime=%lld ms, reason=%s, "
            "l4=%u, disconnects=%u, wdt=0x%x/0x%x",
            (long long)s_prev_boot.uptime_ms,
            diag_reboot_reason_str(
                (diag_reboot_reason_t)s_prev_boot.reboot_reason),
            s_prev_boot.l4_up, s_prev_boot.disconnect_count,
            s_prev_boot.wdt_heartbeat_mask, s_prev_boot.wdt_expected_mask);

        if (diag_is_abnormal_boot(
                s_reset_cause,
                (diag_reboot_reason_t)s_prev_boot.reboot_reason)) {
            int save_rc = do_persist_save(&s_prev_boot);
            if (save_rc == 0) {
                LOG_INF("Persisted abnormal previous boot diag to settings");
            } else if (save_rc != -ENOTSUP) {
                LOG_WRN("Failed to persist previous boot diag: %d", save_rc);
            }
        }
    }

    if (!loaded_from_retained) {
        if (do_persist_load(&prev) == 0 && diag_record_validate(&prev)) {
            s_prev_boot = prev;
            s_has_prev_boot = true;
            char prev_cause[64];
            diag_format_reset_cause(s_prev_boot.reset_cause, prev_cause,
                                    sizeof(prev_cause));
            LOG_INF(
                "Previous boot diag (settings): uptime=%lld ms, cause=%s, "
                "reason=%s",
                (long long)s_prev_boot.uptime_ms, prev_cause,
                diag_reboot_reason_str(
                    (diag_reboot_reason_t)s_prev_boot.reboot_reason));
        } else {
            memset(&s_prev_boot, 0, sizeof(s_prev_boot));
            s_has_prev_boot = false;
        }
    }

    k_mutex_lock(&s_diag_lock, K_FOREVER);
    memset(&s_live, 0, sizeof(s_live));
    s_live.reset_cause = s_reset_cause;
    s_live.reboot_reason = DIAG_REBOOT_NONE;
    sample_runtime_stats(&s_live, false);
    diag_record_finalize(&s_live);
    (void)do_retained_write(&s_live, sizeof(s_live));
    k_mutex_unlock(&s_diag_lock);
}

void diag_record_snapshot(diag_reboot_reason_t reason) {
    ensure_lock_init();

    struct diag_record snap;
    bool locked =
        !k_is_in_isr() && (k_mutex_lock(&s_diag_lock, K_MSEC(100)) == 0);

    s_live.reboot_reason = (uint32_t)reason;
    sample_runtime_stats(&s_live, !k_is_in_isr());
    diag_record_finalize(&s_live);
    snap = s_live;

    if (locked) {
        k_mutex_unlock(&s_diag_lock);
    }

    (void)do_retained_write(&snap, sizeof(snap));

    if (!k_is_in_isr() && diag_is_abnormal_boot(0U, reason)) {
        int rc = do_persist_save(&snap);
        if (rc != 0 && rc != -ENOTSUP) {
            LOG_WRN("Failed to persist diag snapshot: %d", rc);
        }
    }
}

void diag_record_update_live(void) {
    ensure_lock_init();
    if (k_is_in_isr()) {
        return;
    }

    struct diag_record snap;
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) != 0) {
        return;
    }
    sample_runtime_stats(&s_live, true);
    diag_record_finalize(&s_live);
    snap = s_live;
    k_mutex_unlock(&s_diag_lock);

    (void)do_retained_write(&snap, sizeof(snap));
}

void diag_set_net_mode(diag_net_mode_t mode) {
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) == 0) {
        s_live.net_mode = (uint8_t)mode;
        k_mutex_unlock(&s_diag_lock);
    }
}

void diag_set_net_flags(bool l4_up, bool ipv4_up, bool ipv6_up) {
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) == 0) {
        s_live.l4_up = l4_up ? 1U : 0U;
        s_live.ipv4_up = ipv4_up ? 1U : 0U;
        s_live.ipv6_up = ipv6_up ? 1U : 0U;
        k_mutex_unlock(&s_diag_lock);
    }
}

void diag_record_net_event(uint64_t mgmt_event) {
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) == 0) {
        s_live.last_net_event = mgmt_event;
        k_mutex_unlock(&s_diag_lock);
    }
}

void diag_record_wifi_disconnect(int32_t status, uint32_t backoff_sec) {
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) == 0) {
        s_live.last_disconnect_status = status;
        s_live.disconnect_count++;
        s_live.sta_backoff_sec = backoff_sec;
        k_mutex_unlock(&s_diag_lock);
    }
}

void diag_record_reconnect_attempt(uint32_t backoff_sec) {
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) == 0) {
        s_live.reconnect_attempts++;
        s_live.sta_backoff_sec = backoff_sec;
        k_mutex_unlock(&s_diag_lock);
    }
}

void diag_record_http_activity(void) {
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) == 0) {
        s_live.last_http_ms = do_get_uptime_ms();
        k_mutex_unlock(&s_diag_lock);
    }
}

void diag_set_wdt_state(uint32_t heartbeat_mask, uint32_t expected_mask) {
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(50)) == 0) {
        s_live.wdt_heartbeat_mask = heartbeat_mask;
        s_live.wdt_expected_mask = expected_mask;
        k_mutex_unlock(&s_diag_lock);
    }
}

bool diag_get_prev_boot(struct diag_record* out) {
    if (out == NULL || !s_has_prev_boot) {
        return false;
    }
    *out = s_prev_boot;
    return true;
}

void diag_get_live_snapshot(struct diag_record* out) {
    if (out == NULL) {
        return;
    }
    ensure_lock_init();
    if (k_mutex_lock(&s_diag_lock, K_MSEC(100)) == 0) {
        sample_runtime_stats(&s_live, false);
        *out = s_live;
        k_mutex_unlock(&s_diag_lock);
    } else {
        memset(out, 0, sizeof(*out));
    }
}

uint32_t diag_get_reset_cause(void) { return s_reset_cause; }

void diag_set_storage_ops(const struct diag_storage_ops* ops) { s_ops = ops; }

void diag_reset_state_for_test(void) {
    ensure_lock_init();
    memset(&s_live, 0, sizeof(s_live));
    memset(&s_prev_boot, 0, sizeof(s_prev_boot));
    s_has_prev_boot = false;
    s_reset_cause = 0U;
#if !defined(DIAG_USE_RETAINED_MEM) && !defined(CONFIG_SOC_88MW320)
    memset(s_fallback_retained, 0, sizeof(s_fallback_retained));
#endif
}
