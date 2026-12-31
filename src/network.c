#include <string.h>
#include <time.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/hostname.h>
#include <zephyr/net/sntp.h>
#include <zephyr/sys/clock.h>

#include "mqtt.h"
#include "sesame_syslog.h"
// clang-format off
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_core.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/dhcpv4.h>
#include <zephyr/net/dhcpv4_server.h>
#include <zephyr/net/dhcpv6.h>
#include <zephyr/net/dns_resolve.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
// clang-format on
#include <zephyr/random/random.h>

#include "config_manager.h"
#ifdef CONFIG_WIFI_MW320
#include <drivers/wifi/wifi_mw320.h>
#include <zephyr/storage/flash_map.h>
#endif
#include "diag.h"
#include "leds.h"
#include "network.h"
#include "time_util.h"

LOG_MODULE_REGISTER(network, LOG_LEVEL_INF);

static struct net_mgmt_event_callback ipv4_mgmt_cb;
static struct net_mgmt_event_callback ipv6_mgmt_cb;
static struct net_mgmt_event_callback dns_mgmt_cb;

#define SNTP_RETRY_INTERVAL_SEC 60
#define SNTP_SYNC_INTERVAL_SEC 3600
#define SNTP_SYNC_JITTER_SEC 600

static struct k_work_delayable sntp_sync_work;

static void sntp_sync_handler(struct k_work* work) {
    struct sntp_time ts;
    int ret = -1;

    if (strlen(app_config.network_config.ntp_server) > 0) {
        LOG_DBG("SNTP: querying configured server %s",
                app_config.network_config.ntp_server);
        ret = sntp_simple(app_config.network_config.ntp_server, 5000, &ts);
    }

    if (ret < 0) {
        struct net_if* iface = net_if_get_default();
#ifdef CONFIG_NET_DHCPV4_OPTION_NTP_SERVER
        if (iface &&
            !net_ipv4_is_addr_unspecified(&iface->config.dhcpv4.ntp_addr)) {
            struct net_sockaddr_in sntp_addr = {0};
            sntp_addr.sin_family = NET_AF_INET;
            sntp_addr.sin_addr.s_addr = iface->config.dhcpv4.ntp_addr.s_addr;
            sntp_addr.sin_port = htons(123);

            char addr_str[NET_IPV4_ADDR_LEN];
            net_addr_ntop(NET_AF_INET, &sntp_addr.sin_addr, addr_str,
                          sizeof(addr_str));
            LOG_INF("SNTP: querying DHCP server %s", addr_str);

            ret = sntp_simple_addr((struct net_sockaddr*)&sntp_addr,
                                   sizeof(sntp_addr), 5000, &ts);
        } else {
            LOG_DBG("SNTP: DHCP option 42 (NTP server) not provided");
        }
#endif
    }

    if (ret == 0) {
        struct timespec tspec;
        tspec.tv_sec = ts.seconds;
        tspec.tv_nsec = ((uint64_t)ts.fraction * (uint64_t)1000000000) >> 32;
        hwrtc_timespec_set(&tspec);
        uint32_t delay_sec =
            SNTP_SYNC_INTERVAL_SEC + (sys_rand32_get() % SNTP_SYNC_JITTER_SEC);
        LOG_INF("SNTP sync success, next sync in %u seconds", delay_sec);
        k_work_reschedule(&sntp_sync_work, K_SECONDS(delay_sec));
    } else {
        k_work_reschedule(&sntp_sync_work, K_SECONDS(SNTP_RETRY_INTERVAL_SEC));
    }
}

static struct net_mgmt_event_callback wifi_mgmt_cb;
static struct net_mgmt_event_callback l4_mgmt_cb;

K_EVENT_DEFINE(network_events);

static struct k_work_delayable rs_retry_work;
static int rs_retry_count;

static struct k_work_delayable sta_reconnect_work;
static bool sta_mode_desired;
static bool ap_mode_active;
static uint32_t ap_client_count;
static uint32_t sta_reconnect_backoff_sec = 1U;

static int request_sta_connect(struct net_if* iface);

static void sta_reconnect_handler(struct k_work* work) {
    ARG_UNUSED(work);
    if (!sta_mode_desired) {
        return;
    }

    struct net_if* iface = net_if_get_default();
    if (iface == NULL) {
        return;
    }

    diag_record_reconnect_attempt(sta_reconnect_backoff_sec);
    if (request_sta_connect(iface) != 0) {
        k_work_reschedule(&sta_reconnect_work,
                          K_SECONDS(sta_reconnect_backoff_sec));
    }
}

static void log_existing_ipv6_addresses(struct net_if* iface) {
    if (iface && iface->config.ip.ipv6) {
        for (int i = 0; i < NET_IF_MAX_IPV6_ADDR; i++) {
            if (iface->config.ip.ipv6->unicast[i].is_used) {
                static char buf[NET_IPV6_ADDR_LEN];
                LOG_INF("IPv6 address: %s",
                        net_addr_ntop(
                            AF_INET6,
                            &iface->config.ip.ipv6->unicast[i].address.in6_addr,
                            buf, sizeof(buf)));
                if (!net_ipv6_is_ll_addr(
                        &iface->config.ip.ipv6->unicast[i].address.in6_addr)) {
                    k_event_post(&network_events, IPV6_UP_EVENT);
                    k_work_cancel_delayable(&rs_retry_work);
                }
            }
        }
    }
}

static void rs_retry_handler(struct k_work* work) {
    if (network_has_ipv6()) {
        return;
    }

    struct net_if* iface = net_if_get_default();
    if (!iface) {
        return;
    }

    log_existing_ipv6_addresses(iface);
    if (network_has_ipv6()) {
        return;
    }

#if defined(CONFIG_NET_IPV6_ND) && defined(CONFIG_NET_NATIVE_IPV6)
    if (rs_retry_count < 15) {
        rs_retry_count++;
        if (iface->config.ip.ipv6) {
            LOG_INF("Soliciting IPv6 routers (attempt %d)...", rs_retry_count);
            iface->config.ip.ipv6->rs_count = 0;
            net_if_start_rs(iface);
        }
        k_work_reschedule(&rs_retry_work, K_SECONDS(2));
    } else {
        LOG_WRN("IPv6 Router Solicitation retry limit reached");
    }
#endif
}

static void sync_diag_net_flags(void) {
    diag_set_net_flags(network_is_up(), network_has_ipv4(), network_has_ipv6());
}

static void ip_mgmt_event_handler(struct net_mgmt_event_callback* cb,
                                  uint64_t mgmt_event, struct net_if* iface) {
    diag_record_net_event(mgmt_event);
    switch (mgmt_event) {
        case NET_EVENT_IPV4_ADDR_ADD: {
            if (cb->info) {
                static char buf[NET_IPV4_ADDR_LEN];
                LOG_INF("IPv4 address: %s",
                        net_addr_ntop(AF_INET, cb->info, buf, sizeof(buf)));
                k_event_post(&network_events, IPV4_UP_EVENT);
                sync_diag_net_flags();
                k_work_reschedule(&sntp_sync_work, K_NO_WAIT);
            }
            break;
        }
        case NET_EVENT_IPV6_ADDR_ADD: {
            if (cb->info) {
                static char buf[NET_IPV6_ADDR_LEN];
                LOG_INF("IPv6 address: %s",
                        net_addr_ntop(AF_INET6, cb->info, buf, sizeof(buf)));
                if (!net_ipv6_is_ll_addr((struct in6_addr*)cb->info)) {
                    k_event_post(&network_events, IPV6_UP_EVENT);
                    sync_diag_net_flags();
                    k_work_cancel_delayable(&rs_retry_work);
                }
            }
            break;
        }
        case NET_EVENT_IPV4_ROUTER_ADD: {
            if (cb->info) {
                static char buf[NET_IPV4_ADDR_LEN];
                LOG_INF("IPv4 gateway: %s",
                        net_addr_ntop(AF_INET, cb->info, buf, sizeof(buf)));
            }
            break;
        }
        case NET_EVENT_IPV6_ROUTER_ADD: {
            if (cb->info) {
                static struct in6_addr last_gw;
                if (memcmp(&last_gw, cb->info, sizeof(struct in6_addr)) != 0) {
                    memcpy(&last_gw, cb->info, sizeof(struct in6_addr));
                    static char buf[NET_IPV6_ADDR_LEN];
                    LOG_INF(
                        "IPv6 gateway: %s",
                        net_addr_ntop(AF_INET6, cb->info, buf, sizeof(buf)));
                }
            }
            break;
        }
        case NET_EVENT_DNS_SERVER_ADD: {
            if (cb->info) {
                struct sockaddr* addr = (struct sockaddr*)cb->info;
                if (addr->sa_family == AF_INET) {
                    static char buf[NET_IPV4_ADDR_LEN];
                    LOG_INF("DNS server: %s",
                            net_addr_ntop(AF_INET, &net_sin(addr)->sin_addr,
                                          buf, sizeof(buf)));
                } else if (addr->sa_family == AF_INET6) {
                    static char buf[NET_IPV6_ADDR_LEN];
                    LOG_INF("DNS server: %s",
                            net_addr_ntop(AF_INET6, &net_sin6(addr)->sin6_addr,
                                          buf, sizeof(buf)));
                }
            }
            break;
        }
        default:
            break;
    }
}

static void wifi_mgmt_event_handler(struct net_mgmt_event_callback* cb,
                                    uint64_t mgmt_event, struct net_if* iface) {
    diag_record_net_event(mgmt_event);
    if (mgmt_event == NET_EVENT_WIFI_CONNECT_RESULT) {
        const struct wifi_status* status = (const struct wifi_status*)cb->info;
        if (status != NULL && status->status != 0) {
            LOG_WRN("WiFi connect failed (status=%d)", status->status);
            diag_record_wifi_disconnect(status->status,
                                        sta_reconnect_backoff_sec);
            if (sta_mode_desired) {
                LOG_INF("Retrying WiFi STA connect in %u s...",
                        sta_reconnect_backoff_sec);
                k_work_reschedule(&sta_reconnect_work,
                                  K_SECONDS(sta_reconnect_backoff_sec));
                sta_reconnect_backoff_sec =
                    MIN(sta_reconnect_backoff_sec * 2U, 8U);
            }
            return;
        }

        sta_reconnect_backoff_sec = 1U;
        k_work_cancel_delayable(&sta_reconnect_work);

        struct net_if* target_iface = iface ? iface : net_if_get_default();
        LOG_INF("WiFi connected, starting DHCP");
        net_dhcpv4_start(target_iface);

        struct net_dhcpv6_params params = {.request_addr = false,
                                           .request_prefix = false};
        net_dhcpv6_start(target_iface, &params);

        rs_retry_count = 0;
        k_work_reschedule(&rs_retry_work, K_MSEC(200));
    } else if (mgmt_event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
        const struct wifi_status* status = (const struct wifi_status*)cb->info;
        int32_t st = (status != NULL) ? status->status : 0;
        diag_record_wifi_disconnect(st, sta_reconnect_backoff_sec);
        k_work_cancel_delayable(&rs_retry_work);
        if (sta_mode_desired) {
            LOG_WRN("WiFi disconnected, reconnecting in %u s...",
                    sta_reconnect_backoff_sec);
            k_work_reschedule(&sta_reconnect_work,
                              K_SECONDS(sta_reconnect_backoff_sec));
            sta_reconnect_backoff_sec = MIN(sta_reconnect_backoff_sec * 2U, 8U);
        }
    } else if (mgmt_event == NET_EVENT_WIFI_AP_ENABLE_RESULT) {
        struct wifi_status* status = (struct wifi_status*)cb->info;
        if (status->status == 0) {
            struct in_addr dhcp_base_ip;
            net_addr_pton(AF_INET, "192.168.4.2", &dhcp_base_ip);
            int ret = net_dhcpv4_server_start(iface, &dhcp_base_ip);
            if (ret < 0 && ret != -EALREADY) {
                LOG_ERR("Failed to start DHCPv4 server: %d", ret);
            } else if (ret == 0) {
                LOG_INF("DHCPv4 server started");
            }
        }
    } else if (mgmt_event == NET_EVENT_WIFI_AP_STA_CONNECTED) {
        ap_client_count++;
        LOG_INF("AP client connected (active clients: %u)", ap_client_count);
    } else if (mgmt_event == NET_EVENT_WIFI_AP_STA_DISCONNECTED) {
        if (ap_client_count > 0U) {
            ap_client_count--;
        }
        LOG_INF("AP client disconnected (active clients: %u)", ap_client_count);
    }
}

static void l4_event_handler(struct net_mgmt_event_callback* cb,
                             uint64_t mgmt_event, struct net_if* iface) {
    diag_record_net_event(mgmt_event);
    if (mgmt_event == NET_EVENT_L4_CONNECTED) {
        k_work_reschedule(&sntp_sync_work, K_NO_WAIT);
        k_event_post(&network_events, L4_UP_EVENT);
        sync_diag_net_flags();
    } else if (mgmt_event == NET_EVENT_L4_DISCONNECTED) {
        k_work_cancel_delayable(&rs_retry_work);
        k_work_cancel_delayable(&sntp_sync_work);
        k_event_set(&network_events, 0);
        sync_diag_net_flags();
    }
}

void network_init(void) {
    k_work_init_delayable(&sntp_sync_work, sntp_sync_handler);
    k_work_init_delayable(&rs_retry_work, rs_retry_handler);
    k_work_init_delayable(&sta_reconnect_work, sta_reconnect_handler);
    net_mgmt_init_event_callback(
        &ipv4_mgmt_cb, ip_mgmt_event_handler,
        NET_EVENT_IPV4_ADDR_ADD | NET_EVENT_IPV4_ROUTER_ADD);
    net_mgmt_add_event_callback(&ipv4_mgmt_cb);

    net_mgmt_init_event_callback(
        &ipv6_mgmt_cb, ip_mgmt_event_handler,
        NET_EVENT_IPV6_ADDR_ADD | NET_EVENT_IPV6_ROUTER_ADD);
    net_mgmt_add_event_callback(&ipv6_mgmt_cb);

    net_mgmt_init_event_callback(&dns_mgmt_cb, ip_mgmt_event_handler,
                                 NET_EVENT_DNS_SERVER_ADD);
    net_mgmt_add_event_callback(&dns_mgmt_cb);

    net_mgmt_init_event_callback(
        &wifi_mgmt_cb, wifi_mgmt_event_handler,
        NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT |
            NET_EVENT_WIFI_AP_ENABLE_RESULT | NET_EVENT_WIFI_AP_STA_CONNECTED |
            NET_EVENT_WIFI_AP_STA_DISCONNECTED);
    net_mgmt_add_event_callback(&wifi_mgmt_cb);

    net_mgmt_init_event_callback(
        &l4_mgmt_cb, l4_event_handler,
        NET_EVENT_L4_CONNECTED | NET_EVENT_L4_DISCONNECTED);
    net_mgmt_add_event_callback(&l4_mgmt_cb);

#ifdef CONFIG_WIFI_MW320
    struct net_if* def_iface = net_if_get_default();
    const struct device* wifi_dev =
        (def_iface != NULL) ? net_if_get_device(def_iface) : NULL;
    int fw_rc = wifi_mw320_start_flash(
        wifi_dev, PARTITION_DEVICE(wififw_partition),
        PARTITION_OFFSET(wififw_partition), PARTITION_SIZE(wififw_partition));
    if (fw_rc != 0) {
        LOG_ERR("Failed to initialize MW320 Wi-Fi firmware (%d)", fw_rc);
    }
#endif

#ifdef CONFIG_NET_HOSTNAME_ENABLE
    const char* hn = app_config.network_config.hostname;
    if (hn[0] == '\0') {
        hn = "sesame";
    }
    net_hostname_set(hn, strlen(hn));
#endif

    log_existing_ipv6_addresses(net_if_get_default());
}

void network_wait_for_up(void) {
    k_event_wait(&network_events, L4_UP_EVENT, false, K_FOREVER);
}

bool network_is_up(void) {
    return (k_event_test(&network_events, L4_UP_EVENT) != 0);
}

bool network_has_ipv4(void) {
    return (k_event_test(&network_events, IPV4_UP_EVENT) != 0);
}

bool network_has_ipv6(void) {
    return (k_event_test(&network_events, IPV6_UP_EVENT) != 0);
}

bool network_is_sta_mode(void) { return sta_mode_desired; }

bool network_is_ap_mode(void) { return ap_mode_active; }

bool network_has_ap_clients(void) { return ap_client_count > 0U; }

void start_ap(void) {
    struct net_if* iface = net_if_get_default();
    if (!iface) {
        LOG_ERR("No default network interface");
        return;
    }

    struct in_addr ap_ip;
    net_addr_pton(AF_INET, "192.168.4.1", &ap_ip);
    struct in_addr ap_mask;
    net_addr_pton(AF_INET, "255.255.255.0", &ap_mask);
    if (!net_if_ipv4_addr_add(iface, &ap_ip, NET_ADDR_MANUAL, 0)) {
        LOG_ERR("Failed to add IPv4 address");
    }
    net_if_ipv4_set_netmask_by_addr(iface, &ap_ip, &ap_mask);

    static struct wifi_connect_req_params ap_params;
    memset(&ap_params, 0, sizeof(ap_params));
    ap_params.ssid = (uint8_t*)"sesame";
    ap_params.ssid_length = strlen("sesame");
    ap_params.channel = 6;
    ap_params.security = WIFI_SECURITY_TYPE_NONE;

    LOG_INF("Starting WiFi AP...");
    sta_mode_desired = false;
    ap_mode_active = true;
    ap_client_count = 0U;
    diag_set_net_mode(DIAG_NET_MODE_AP);
    k_work_cancel_delayable(&sta_reconnect_work);
    k_work_cancel_delayable(&rs_retry_work);
    mqtt_stop();
    syslog_stop();

    net_dhcpv4_stop(iface);
    net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);

    if (net_mgmt(NET_REQUEST_WIFI_AP_ENABLE, iface, &ap_params,
                 sizeof(ap_params))) {
        LOG_ERR("Failed to start AP");
    } else {
        char ip_str[INET_ADDRSTRLEN];
        char mask_str[INET_ADDRSTRLEN];
        net_addr_ntop(AF_INET, &ap_ip, ip_str, sizeof(ip_str));
        net_addr_ntop(AF_INET, &ap_mask, mask_str, sizeof(mask_str));
        LOG_INF("AP started successfully. IP: %s, Netmask: %s", ip_str,
                mask_str);
    }
}

static int request_sta_connect(struct net_if* iface) {
    static struct wifi_connect_req_params sta_params;
    memset(&sta_params, 0, sizeof(sta_params));
    sta_params.ssid = (uint8_t*)app_config.network_config.ssid;
    sta_params.ssid_length = strlen(app_config.network_config.ssid);

    if (app_config.network_config.security > 0) {
        sta_params.psk = (uint8_t*)app_config.network_config.password;
        sta_params.psk_length = strlen(app_config.network_config.password);
        sta_params.security = WIFI_SECURITY_TYPE_PSK;
    } else {
        sta_params.security = WIFI_SECURITY_TYPE_NONE;
    }

    return net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &sta_params,
                    sizeof(sta_params));
}

void start_sta(void) {
    struct net_if* iface = net_if_get_default();
    if (!iface) {
        LOG_ERR("No default network interface");
        return;
    }

    sta_mode_desired = true;
    ap_mode_active = false;
    ap_client_count = 0U;
    diag_set_net_mode(DIAG_NET_MODE_STA);
    sta_reconnect_backoff_sec = 1U;
    k_work_cancel_delayable(&sta_reconnect_work);

    LOG_INF("Starting WiFi STA connection to %s...",
            app_config.network_config.ssid);
    while (request_sta_connect(iface) != 0) {
        LOG_WRN("Failed to request STA connect, retrying...");
        k_msleep(500);
    }
}
