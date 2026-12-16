#define DT_DRV_COMPAT marvell_sd8801_wifi

#include <drivers/wifi/wifi_mw320.h>
#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "wifi_mw320_cmd.h"
#include "wifi_mw320_sdio.h"

LOG_MODULE_REGISTER(wifi_mw320, CONFIG_WIFI_LOG_LEVEL);

#define WIFI_MW320_DRV_VERSION "2.0.0-sdio"
#define WIFI_MW320_MAX_ETH_FRAME 1536U
#define WIFI_MW320_4WAY_TIMEOUT_MS 8000U

struct wifi_mw320_config {
    const struct device* sdhc_dev;
};

struct wifi_mw320_data {
    struct net_if* iface;
    struct k_mutex state_lock;
    struct k_mutex mgmt_op_lock;
    struct k_mutex tx_frame_lock;
    struct k_sem port_release_sem;

    struct k_work_q mgmt_wq;
    struct k_work connect_work;
    struct k_work scan_work;
    struct k_work mcast_work;
    struct k_work addba_work;
    struct k_work hs_activate_work;

    uint8_t mac_addr[6];
    char fw_ver[WIFI_MW320_VER_STR_MAX];
    uint8_t tx_frame_buf[WIFI_MW320_MAX_ETH_FRAME];

    bool fw_ready;
    uint8_t active_bss_type;
    enum wifi_iface_state state;
    bool sta_connected;
    bool uap_active;

    /* Pending STA connect parameters */
    uint8_t req_ssid[WIFI_SSID_MAX_LEN];
    uint8_t req_ssid_len;
    uint8_t req_psk[64];
    uint8_t req_psk_len;
    uint8_t req_channel;
    enum wifi_security_type req_security;
    volatile bool abort_connect;
    volatile bool port_released;
    volatile bool auth_failed;

    /* Active BSS metadata for iface_status */
    uint8_t curr_ssid[WIFI_SSID_MAX_LEN];
    uint8_t curr_ssid_len;
    uint8_t curr_bssid[6];
    uint8_t curr_channel;
    enum wifi_security_type curr_security;
    bool curr_is_11n;
    int8_t last_rssi;

    /* Pending scan state */
    scan_result_cb_t scan_cb;
    bool scan_in_progress;

    /* Hardware multicast MAC filter table */
    uint8_t mcast_addrs[WIFI_MW320_MAX_MCAST_ADDRS][6];
    size_t mcast_count;

    /* Latest ADDBA request to decline */
    struct wifi_mw320_addba_req pending_addba;
    bool has_pending_addba;

    /* Saved firmware source for automatic reload across WPM2 -> WPM0 */
    const struct device* fw_flash_dev;
    off_t fw_flash_offset;
    wifi_mw320_fw_read_cb_t fw_read_cb;
    void* fw_user_data;
    size_t fw_max_size;
    bool reload_on_resume;

    /* WLAN WPM1 power-save policy (IEEE 802.11 DTIM PS for STA) */
    bool ps_enabled;
    uint16_t ps_listen_interval;
    uint16_t ps_timeout_ms;
};

K_THREAD_STACK_DEFINE(wifi_mgmt_wq_stack, CONFIG_WIFI_MW320_MGMT_STACK_SIZE);

static void wifi_mw320_sync_mcast(struct wifi_mw320_data* drv) {
    uint8_t snapshot[WIFI_MW320_MAX_MCAST_ADDRS][6];
    size_t count = 0U;

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    count = drv->mcast_count;
    if (count > 0U) {
        memcpy(snapshot, drv->mcast_addrs, count * 6U);
    }
    k_mutex_unlock(&drv->state_lock);

    int rc = wifi_cmd_set_mcast_filter(snapshot, count);
    if (rc != 0) {
        LOG_WRN("Failed to program multicast filter (%zu addrs, rc=%d)", count,
                rc);
    }
}

static void mcast_work_fn(struct k_work* work) {
    struct wifi_mw320_data* drv =
        CONTAINER_OF(work, struct wifi_mw320_data, mcast_work);
    if (!drv->fw_ready) {
        return;
    }
    wifi_mw320_sync_mcast(drv);
}

static void addba_work_fn(struct k_work* work) {
    struct wifi_mw320_data* drv =
        CONTAINER_OF(work, struct wifi_mw320_data, addba_work);
    struct wifi_mw320_addba_req req;
    bool valid = false;

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    if (drv->has_pending_addba) {
        req = drv->pending_addba;
        drv->has_pending_addba = false;
        valid = true;
    }
    k_mutex_unlock(&drv->state_lock);

    if (valid && drv->fw_ready) {
        (void)wifi_cmd_decline_addba(&req);
    }
}

static void hs_activate_work_fn(struct k_work* work) {
    struct wifi_mw320_data* drv =
        CONTAINER_OF(work, struct wifi_mw320_data, hs_activate_work);

    if (!drv->fw_ready) {
        return;
    }

    int rc = wifi_cmd_hs_activate();
    if (rc != 0) {
        LOG_WRN("HS_ACTIVATE failed (%d)", rc);
    }
}

static void deliver_eth_or_llc(struct net_if* iface, const uint8_t* payload,
                               size_t payload_len) {
    if (iface == NULL || payload_len < sizeof(struct net_eth_hdr)) {
        return;
    }

    static const uint8_t rfc1042_llc[6] = {0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00};
    bool is_llc = (payload_len >= (sizeof(struct net_eth_hdr) + 8U)) &&
                  (memcmp(payload + sizeof(struct net_eth_hdr), rfc1042_llc,
                          sizeof(rfc1042_llc)) == 0);

    size_t out_len = is_llc ? (payload_len - 8U) : payload_len;
    struct net_pkt* pkt =
        net_pkt_rx_alloc_with_buffer(iface, out_len, AF_UNSPEC, 0, K_MSEC(50));
    if (pkt == NULL) {
        LOG_WRN("Dropped RX frame (%zu B): net_pkt alloc failed", out_len);
        return;
    }

    int rc;
    if (is_llc) {
        /* Alignment-safe rewrite: [DA(6), SA(6)] + [EtherType(2)] + body */
        uint8_t eth_hdr[14];
        memcpy(&eth_hdr[0], payload, 12U);
        memcpy(&eth_hdr[12], payload + 12U + 6U, 2U);
        rc = net_pkt_write(pkt, eth_hdr, sizeof(eth_hdr));
        if (rc == 0 && payload_len > 22U) {
            rc = net_pkt_write(pkt, payload + 22U, payload_len - 22U);
        }
    } else {
        rc = net_pkt_write(pkt, payload, payload_len);
    }

    if (rc < 0) {
        net_pkt_unref(pkt);
        return;
    }

    net_pkt_cursor_init(pkt);
    if (net_recv_data(iface, pkt) < 0) {
        net_pkt_unref(pkt);
    }
}

static void deliver_amsdu(struct net_if* iface, const uint8_t* buf,
                          size_t total_len) {
    size_t off = 0U;
    while ((off + 14U) <= total_len) {
        uint16_t sub_len = sys_get_be16(&buf[off + 12U]);
        size_t frame_len = 14U + (size_t)sub_len;
        if (sub_len == 0U || (off + frame_len) > total_len) {
            break;
        }
        deliver_eth_or_llc(iface, &buf[off], frame_len);
        size_t padded = (frame_len + 3U) & ~((size_t)3U);
        off += padded;
    }
}

static void wifi_mw320_rx_data_cb(const uint8_t* rxpd_buf, size_t len,
                                  void* user_data) {
    struct wifi_mw320_data* drv = user_data;
    if (drv == NULL || drv->iface == NULL || len < 10U) {
        return;
    }

    uint8_t bss_type = rxpd_buf[0];
    uint16_t rx_pkt_len = sys_get_le16(&rxpd_buf[2]);
    uint16_t rx_pkt_off = sys_get_le16(&rxpd_buf[4]);
    uint16_t rx_pkt_type = sys_get_le16(&rxpd_buf[6]);

    if (rx_pkt_type == SD8801_RX_PKT_TYPE_BAR ||
        rx_pkt_type == SD8801_RX_PKT_TYPE_MGMT ||
        rx_pkt_type == SD8801_RX_PKT_TYPE_DEBUG) {
        return;
    }

    if (bss_type == SD8801_BSS_TYPE_STA && len >= 16U) {
        int snr = (int)(int8_t)rxpd_buf[14];
        int nf = (int)rxpd_buf[15];
        int rssi = snr - nf;
        if (rssi >= -110 && rssi <= 0) {
            drv->last_rssi = (int8_t)rssi;
        }
    }

    if (rx_pkt_len == 0U || ((size_t)rx_pkt_off + (size_t)rx_pkt_len) > len) {
        return;
    }

    const uint8_t* payload = rxpd_buf + rx_pkt_off;
    if (rx_pkt_type == SD8801_RX_PKT_TYPE_AMSDU) {
        deliver_amsdu(drv->iface, payload, rx_pkt_len);
    } else {
        deliver_eth_or_llc(drv->iface, payload, rx_pkt_len);
    }
}

static void wifi_mw320_event_cb(const uint8_t* evt_buf, size_t len,
                                void* user_data) {
    struct wifi_mw320_data* drv = user_data;
    if (drv == NULL || len < 4U) {
        return;
    }

    uint16_t event_id = sys_get_le16(&evt_buf[0]);
    uint8_t bss_type = evt_buf[3];
    uint16_t reason = (len >= 6U) ? sys_get_le16(&evt_buf[4]) : 0U;

    switch (event_id) {
        case SD8801_EVENT_PORT_RELEASE:
            LOG_INF("WPA handshake complete (EVENT_PORT_RELEASE)");
            drv->port_released = true;
            k_sem_give(&drv->port_release_sem);
            break;

        case SD8801_EVENT_LINK_LOST:
        case SD8801_EVENT_DEAUTHENTICATED:
        case SD8801_EVENT_DISASSOCIATED: {
            if (bss_type != SD8801_BSS_TYPE_STA) {
                break;
            }
            bool was_connected = false;
            bool in_handshake = false;
            k_mutex_lock(&drv->state_lock, K_FOREVER);
            was_connected = drv->sta_connected;
            in_handshake = (drv->state == WIFI_STATE_4WAY_HANDSHAKE ||
                            drv->state == WIFI_STATE_ASSOCIATING);
            if (was_connected) {
                drv->sta_connected = false;
                drv->state = WIFI_STATE_DISCONNECTED;
            }
            k_mutex_unlock(&drv->state_lock);

            if (in_handshake) {
                LOG_WRN("Deauthenticated during handshake (evt=0x%x reason=%u)",
                        event_id, reason);
                drv->auth_failed = true;
                k_sem_give(&drv->port_release_sem);
            } else if (was_connected && drv->iface != NULL) {
                LOG_WRN("Wi-Fi STA link lost (evt=0x%x reason=%u)", event_id,
                        reason);
                net_eth_carrier_off(drv->iface);
                wifi_mgmt_raise_disconnect_result_event(
                    drv->iface, WIFI_REASON_DISCONN_AP_LEAVING);
            }
            break;
        }

        case SD8801_EVENT_ADDBA:
            /* evt_buf[4..17] = HostCmd_DS_11N_ADDBA_REQ (14 bytes) */
            if (len >= 18U) {
                k_mutex_lock(&drv->state_lock, K_FOREVER);
                memcpy(drv->pending_addba.peer_mac, &evt_buf[5], 6U);
                drv->pending_addba.dialog_token = evt_buf[11];
                drv->pending_addba.block_ack_param_set =
                    sys_get_le16(&evt_buf[12]);
                drv->pending_addba.block_ack_tmo = sys_get_le16(&evt_buf[14]);
                drv->pending_addba.ssn = sys_get_le16(&evt_buf[16]);
                drv->has_pending_addba = true;
                k_mutex_unlock(&drv->state_lock);
                k_work_submit_to_queue(&drv->mgmt_wq, &drv->addba_work);
            }
            break;

        case SD8801_EVENT_UAP_STA_ASSOC:
            if (len >= 12U && drv->iface != NULL) {
                struct wifi_ap_sta_info sta = {
                    .link_mode = WIFI_4,
                    .mac_length = WIFI_MAC_ADDR_LEN,
                    .twt_capable = false,
                };
                memcpy(sta.mac, &evt_buf[6], WIFI_MAC_ADDR_LEN);
                LOG_INF("SoftAP client joined: %02x:%02x:%02x:%02x:%02x:%02x",
                        sta.mac[0], sta.mac[1], sta.mac[2], sta.mac[3],
                        sta.mac[4], sta.mac[5]);
                wifi_mgmt_raise_ap_sta_connected_event(drv->iface, &sta);
            }
            break;

        case SD8801_EVENT_UAP_STA_DEAUTH:
            if (len >= 12U && drv->iface != NULL) {
                struct wifi_ap_sta_info sta = {
                    .link_mode = WIFI_4,
                    .mac_length = WIFI_MAC_ADDR_LEN,
                    .twt_capable = false,
                };
                memcpy(sta.mac, &evt_buf[6], WIFI_MAC_ADDR_LEN);
                LOG_INF("SoftAP client left: %02x:%02x:%02x:%02x:%02x:%02x",
                        sta.mac[0], sta.mac[1], sta.mac[2], sta.mac[3],
                        sta.mac[4], sta.mac[5]);
                wifi_mgmt_raise_ap_sta_disconnected_event(drv->iface, &sta);
            }
            break;

        case SD8801_EVENT_HS_ACT_REQ:
            k_work_submit_to_queue(&drv->mgmt_wq, &drv->hs_activate_work);
            break;

        default:
            LOG_DBG("SD8801 event 0x%04x (len=%zu bss=%u)", event_id, len,
                    bss_type);
            break;
    }
}

static void connect_work_fn(struct k_work* work) {
    struct wifi_mw320_data* drv =
        CONTAINER_OF(work, struct wifi_mw320_data, connect_work);

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);

    uint8_t ssid[WIFI_SSID_MAX_LEN];
    uint8_t ssid_len;
    uint8_t psk[64];
    uint8_t psk_len;
    uint8_t req_ch;
    enum wifi_security_type sec;

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    if (drv->abort_connect) {
        k_mutex_unlock(&drv->state_lock);
        k_mutex_unlock(&drv->mgmt_op_lock);
        return;
    }
    ssid_len = drv->req_ssid_len;
    memcpy(ssid, drv->req_ssid, ssid_len);
    psk_len = drv->req_psk_len;
    memcpy(psk, drv->req_psk, psk_len);
    req_ch = drv->req_channel;
    sec = drv->req_security;

    bool stop_uap = drv->uap_active;
    bool was_sta = drv->sta_connected;
    uint8_t old_bssid[6];
    memcpy(old_bssid, drv->curr_bssid, 6U);

    drv->uap_active = false;
    drv->sta_connected = false;
    drv->active_bss_type = SD8801_BSS_TYPE_STA;
    drv->state = WIFI_STATE_SCANNING;
    k_mutex_unlock(&drv->state_lock);

    if (stop_uap) {
        (void)wifi_cmd_uap_stop();
    }
    if (was_sta) {
        (void)wifi_cmd_ps_set_ieee(false, 0U, 0U);
        (void)wifi_cmd_deauthenticate(old_bssid);
    }

    struct wifi_mw320_bss_desc bss;
    int rc = wifi_cmd_find_bss(ssid, ssid_len, req_ch, &bss);
    if (drv->abort_connect) {
        goto aborted;
    }
    if (rc != 0) {
        LOG_WRN("SSID '%.*s' not found in scan (%d)", (int)ssid_len, ssid, rc);
        k_mutex_lock(&drv->state_lock, K_FOREVER);
        drv->state = WIFI_STATE_DISCONNECTED;
        k_mutex_unlock(&drv->state_lock);
        net_eth_carrier_off(drv->iface);
        wifi_mgmt_raise_connect_result_event(drv->iface,
                                             WIFI_STATUS_CONN_AP_NOT_FOUND);
        k_mutex_unlock(&drv->mgmt_op_lock);
        return;
    }

    LOG_INF(
        "Found '%.*s' on ch %u (BSSID %02x:%02x:%02x:%02x:%02x:%02x, RSSI %d)",
        (int)ssid_len, ssid, bss.channel, bss.bssid[0], bss.bssid[1],
        bss.bssid[2], bss.bssid[3], bss.bssid[4], bss.bssid[5], (int)bss.rssi);

    if (sec == WIFI_SECURITY_TYPE_NONE) {
        (void)wifi_cmd_supplicant_clear_psk(ssid, ssid_len);
    } else {
        rc = wifi_cmd_supplicant_set_psk(ssid, ssid_len, psk, psk_len,
                                         sec == WIFI_SECURITY_TYPE_SAE);
        if (rc != 0) {
            LOG_ERR("Failed to program embedded supplicant PSK (%d)", rc);
            k_mutex_lock(&drv->state_lock, K_FOREVER);
            drv->state = WIFI_STATE_DISCONNECTED;
            k_mutex_unlock(&drv->state_lock);
            net_eth_carrier_off(drv->iface);
            wifi_mgmt_raise_connect_result_event(drv->iface,
                                                 WIFI_STATUS_CONN_FAIL);
            k_mutex_unlock(&drv->mgmt_op_lock);
            return;
        }
    }

    if (drv->abort_connect) {
        goto aborted;
    }

    drv->port_released = false;
    drv->auth_failed = false;
    k_sem_reset(&drv->port_release_sem);

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    drv->state = WIFI_STATE_ASSOCIATING;
    k_mutex_unlock(&drv->state_lock);

    rc = wifi_cmd_associate(&bss, sec);
    if (drv->abort_connect) {
        goto aborted;
    }
    if (rc != 0) {
        k_mutex_lock(&drv->state_lock, K_FOREVER);
        drv->state = WIFI_STATE_DISCONNECTED;
        k_mutex_unlock(&drv->state_lock);
        net_eth_carrier_off(drv->iface);
        wifi_mgmt_raise_connect_result_event(drv->iface, WIFI_STATUS_CONN_FAIL);
        k_mutex_unlock(&drv->mgmt_op_lock);
        return;
    }

    if (sec != WIFI_SECURITY_TYPE_NONE && !drv->port_released) {
        k_mutex_lock(&drv->state_lock, K_FOREVER);
        drv->state = WIFI_STATE_4WAY_HANDSHAKE;
        k_mutex_unlock(&drv->state_lock);

        (void)k_sem_take(&drv->port_release_sem,
                         K_MSEC(WIFI_MW320_4WAY_TIMEOUT_MS));

        if (drv->abort_connect) {
            (void)wifi_cmd_deauthenticate(bss.bssid);
            goto aborted;
        }

        if (!drv->port_released || drv->auth_failed) {
            bool wrong_pw = drv->auth_failed;
            LOG_WRN("WPA handshake failed (%s)",
                    wrong_pw ? "deauthenticated" : "timeout");
            (void)wifi_cmd_deauthenticate(bss.bssid);
            k_mutex_lock(&drv->state_lock, K_FOREVER);
            drv->state = WIFI_STATE_DISCONNECTED;
            k_mutex_unlock(&drv->state_lock);
            net_eth_carrier_off(drv->iface);
            wifi_mgmt_raise_connect_result_event(
                drv->iface, wrong_pw ? WIFI_STATUS_CONN_WRONG_PASSWORD
                                     : WIFI_STATUS_CONN_TIMEOUT);
            k_mutex_unlock(&drv->mgmt_op_lock);
            return;
        }
    }

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    memcpy(drv->curr_ssid, ssid, ssid_len);
    drv->curr_ssid_len = ssid_len;
    memcpy(drv->curr_bssid, bss.bssid, 6U);
    drv->curr_channel = bss.channel;
    drv->curr_security = sec;
    drv->curr_is_11n = bss.has_ht_cap;
    drv->last_rssi = bss.rssi;
    drv->active_bss_type = SD8801_BSS_TYPE_STA;
    drv->sta_connected = true;
    drv->state = WIFI_STATE_COMPLETED;
    k_mutex_unlock(&drv->state_lock);

    wifi_mw320_sync_mcast(drv);
    if (drv->ps_enabled) {
        int ps_rc = wifi_cmd_ps_set_ieee(true, drv->ps_listen_interval,
                                         drv->ps_timeout_ms);
        if (ps_rc != 0) {
            LOG_WRN("Failed to enable WPM1 IEEE PS (%d)", ps_rc);
        }
    }
    net_eth_carrier_on(drv->iface);
    wifi_mgmt_raise_connect_result_event(drv->iface, WIFI_STATUS_CONN_SUCCESS);
    k_mutex_unlock(&drv->mgmt_op_lock);
    return;

aborted:
    k_mutex_lock(&drv->state_lock, K_FOREVER);
    if (!drv->uap_active && !drv->sta_connected) {
        drv->state = WIFI_STATE_DISCONNECTED;
    }
    k_mutex_unlock(&drv->state_lock);
    k_mutex_unlock(&drv->mgmt_op_lock);
}

struct scan_dedup_ctx {
    struct net_if* iface;
    scan_result_cb_t cb;
    uint8_t seen_bssids[24][6];
    size_t seen_count;
};

static void scan_report_bss_cb(const struct wifi_mw320_bss_desc* bss,
                               void* user_data) {
    struct scan_dedup_ctx* ctx = user_data;
    if (ctx->cb == NULL) {
        return;
    }

    for (size_t i = 0U; i < ctx->seen_count; i++) {
        if (memcmp(ctx->seen_bssids[i], bss->bssid, 6U) == 0) {
            return;
        }
    }
    if (ctx->seen_count < ARRAY_SIZE(ctx->seen_bssids)) {
        memcpy(ctx->seen_bssids[ctx->seen_count++], bss->bssid, 6U);
    }

    struct wifi_scan_result res;
    memset(&res, 0, sizeof(res));
    memcpy(res.ssid, bss->ssid, bss->ssid_len);
    res.ssid_length = bss->ssid_len;
    res.band = WIFI_FREQ_BAND_2_4_GHZ;
    res.channel = bss->channel;
    res.rssi = bss->rssi;
    memcpy(res.mac, bss->bssid, WIFI_MAC_ADDR_LEN);
    res.mac_length = WIFI_MAC_ADDR_LEN;

    if (bss->rsn_ie_len > 0U || bss->wpa_ie_len > 0U) {
        res.security = WIFI_SECURITY_TYPE_PSK;
    } else if (bss->privacy) {
        res.security = WIFI_SECURITY_TYPE_WEP;
    } else {
        res.security = WIFI_SECURITY_TYPE_NONE;
    }

    ctx->cb(ctx->iface, 0, &res);
}

static void scan_work_fn(struct k_work* work) {
    struct wifi_mw320_data* drv =
        CONTAINER_OF(work, struct wifi_mw320_data, scan_work);

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);

    scan_result_cb_t cb;
    k_mutex_lock(&drv->state_lock, K_FOREVER);
    cb = drv->scan_cb;
    k_mutex_unlock(&drv->state_lock);

    struct scan_dedup_ctx ctx = {
        .iface = drv->iface,
        .cb = cb,
        .seen_count = 0U,
    };

    static const uint8_t batches[3][4] = {
        {1, 2, 3, 4},
        {5, 6, 7, 8},
        {9, 10, 11, 0},
    };
    static const size_t batch_lens[3] = {4U, 4U, 3U};

    int rc = 0;
    for (size_t b = 0U; b < 3U; b++) {
        rc = wifi_cmd_scan_channels(batches[b], batch_lens[b], NULL, 0U,
                                    scan_report_bss_cb, &ctx);
        if (rc != 0) {
            break;
        }
        /* Brief pause between scan batches to let active BSS traffic pass */
        if (b < 2U && (drv->uap_active || drv->sta_connected)) {
            k_msleep(25);
        }
    }

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    drv->scan_in_progress = false;
    drv->scan_cb = NULL;
    k_mutex_unlock(&drv->state_lock);

    if (cb != NULL) {
        cb(drv->iface, rc, NULL);
    }

    k_mutex_unlock(&drv->mgmt_op_lock);
}

static void wifi_mw320_iface_init(struct net_if* iface) {
    const struct device* dev = net_if_get_device(iface);
    struct wifi_mw320_data* drv = dev->data;

    drv->iface = iface;

    /* Hold interface down until wifi_mw320_start() loads FW and burned-in MAC
     */
    net_if_flag_set(iface, NET_IF_NO_AUTO_START);

    ethernet_init(iface);

    struct ethernet_context* eth_ctx = net_if_l2_data(iface);
    if (eth_ctx != NULL) {
        eth_ctx->eth_if_type = L2_ETH_IF_TYPE_WIFI;
    }

    net_eth_carrier_off(iface);
}

static int wifi_mw320_send(const struct device* dev, struct net_pkt* pkt) {
    struct wifi_mw320_data* drv = dev->data;

    if (pkt == NULL) {
        return -EINVAL;
    }

    if (!drv->fw_ready || (!drv->sta_connected && !drv->uap_active)) {
        return -ENETDOWN;
    }

    size_t pkt_len = net_pkt_get_len(pkt);
    if (pkt_len == 0U || pkt_len > sizeof(drv->tx_frame_buf)) {
        return -EMSGSIZE;
    }

    k_mutex_lock(&drv->tx_frame_lock, K_FOREVER);
    int rc = net_pkt_read(pkt, drv->tx_frame_buf, pkt_len);
    if (rc == 0) {
        rc = wifi_sdio_send_data(drv->active_bss_type, drv->tx_frame_buf,
                                 pkt_len);
    }
    k_mutex_unlock(&drv->tx_frame_lock);

    return rc;
}

static int wifi_mw320_mgmt_scan(const struct device* dev, struct net_if* iface,
                                struct wifi_scan_params* params,
                                scan_result_cb_t cb) {
    ARG_UNUSED(iface);
    ARG_UNUSED(params);

    struct wifi_mw320_data* drv = dev->data;
    if (!drv->fw_ready) {
        return -ENODEV;
    }

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    if (drv->scan_in_progress) {
        k_mutex_unlock(&drv->state_lock);
        return -EBUSY;
    }
    drv->scan_in_progress = true;
    drv->scan_cb = cb;
    k_mutex_unlock(&drv->state_lock);

    k_work_submit_to_queue(&drv->mgmt_wq, &drv->scan_work);
    return 0;
}

static int wifi_mw320_mgmt_connect(const struct device* dev,
                                   struct net_if* iface,
                                   struct wifi_connect_req_params* params) {
    ARG_UNUSED(iface);
    struct wifi_mw320_data* drv = dev->data;

    if (!drv->fw_ready) {
        return -ENODEV;
    }
    if (params == NULL || params->ssid == NULL || params->ssid_length == 0U ||
        params->ssid_length > WIFI_SSID_MAX_LEN) {
        return -EINVAL;
    }

    enum wifi_security_type sec = params->security;
    const uint8_t* cred = NULL;
    size_t cred_len = 0U;

    if (sec != WIFI_SECURITY_TYPE_NONE) {
        if (sec == WIFI_SECURITY_TYPE_SAE && params->sae_password != NULL &&
            params->sae_password_length > 0U) {
            cred = params->sae_password;
            cred_len = params->sae_password_length;
        } else {
            cred = params->psk;
            cred_len = params->psk_length;
        }
        if (cred == NULL || cred_len < 8U || cred_len > sizeof(drv->req_psk)) {
            return -EINVAL;
        }
    }

    /* Signal any previous connect attempt to abort */
    drv->abort_connect = true;
    k_sem_give(&drv->port_release_sem);

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);
    k_mutex_lock(&drv->state_lock, K_FOREVER);
    memcpy(drv->req_ssid, params->ssid, params->ssid_length);
    drv->req_ssid_len = (uint8_t)params->ssid_length;
    if (cred_len > 0U) {
        memcpy(drv->req_psk, cred, cred_len);
    }
    drv->req_psk_len = (uint8_t)cred_len;
    drv->req_security = sec;
    drv->req_channel = (params->channel > 0U && params->channel <= 13U)
                           ? (uint8_t)params->channel
                           : 0U;
    drv->abort_connect = false;
    k_mutex_unlock(&drv->state_lock);
    k_mutex_unlock(&drv->mgmt_op_lock);

    k_work_submit_to_queue(&drv->mgmt_wq, &drv->connect_work);
    return 0;
}

static int wifi_mw320_mgmt_disconnect(const struct device* dev,
                                      struct net_if* iface) {
    struct wifi_mw320_data* drv = dev->data;
    if (!drv->fw_ready) {
        return -ENODEV;
    }

    drv->abort_connect = true;
    k_sem_give(&drv->port_release_sem);

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);

    bool was_connected;
    uint8_t bssid[6];
    k_mutex_lock(&drv->state_lock, K_FOREVER);
    was_connected = drv->sta_connected;
    memcpy(bssid, drv->curr_bssid, 6U);
    drv->sta_connected = false;
    if (!drv->uap_active) {
        drv->state = WIFI_STATE_DISCONNECTED;
    }
    k_mutex_unlock(&drv->state_lock);

    if (was_connected) {
        (void)wifi_cmd_ps_set_ieee(false, 0U, 0U);
        (void)wifi_cmd_deauthenticate(bssid);
        net_eth_carrier_off(iface);
        wifi_mgmt_raise_disconnect_result_event(iface, 0);
    }

    k_mutex_unlock(&drv->mgmt_op_lock);
    return 0;
}

static int wifi_mw320_mgmt_ap_enable(const struct device* dev,
                                     struct net_if* iface,
                                     struct wifi_connect_req_params* params) {
    struct wifi_mw320_data* drv = dev->data;
    if (!drv->fw_ready) {
        return -ENODEV;
    }
    if (params == NULL || params->ssid == NULL || params->ssid_length == 0U ||
        params->ssid_length > WIFI_SSID_MAX_LEN) {
        return -EINVAL;
    }

    drv->abort_connect = true;
    k_sem_give(&drv->port_release_sem);

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);

    bool stop_uap;
    bool was_sta;
    uint8_t old_bssid[6];
    k_mutex_lock(&drv->state_lock, K_FOREVER);
    stop_uap = drv->uap_active;
    was_sta = drv->sta_connected;
    memcpy(old_bssid, drv->curr_bssid, 6U);
    drv->sta_connected = false;
    drv->uap_active = false;
    k_mutex_unlock(&drv->state_lock);

    if (was_sta) {
        (void)wifi_cmd_ps_set_ieee(false, 0U, 0U);
        (void)wifi_cmd_deauthenticate(old_bssid);
    }
    if (stop_uap) {
        (void)wifi_cmd_uap_stop();
    }

    uint8_t ch = (params->channel >= 1U && params->channel <= 13U)
                     ? (uint8_t)params->channel
                     : 6U;
    int rc =
        wifi_cmd_uap_start(params->ssid, params->ssid_length, ch,
                           params->security, params->psk, params->psk_length);
    if (rc != 0) {
        wifi_mgmt_raise_ap_enable_result_event(iface, WIFI_STATUS_AP_FAIL);
        k_mutex_unlock(&drv->mgmt_op_lock);
        return rc;
    }

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    memcpy(drv->curr_ssid, params->ssid, params->ssid_length);
    drv->curr_ssid_len = (uint8_t)params->ssid_length;
    memcpy(drv->curr_bssid, drv->mac_addr, 6U);
    drv->curr_channel = ch;
    drv->curr_security = params->security;
    drv->curr_is_11n = true;
    drv->last_rssi = 0;
    drv->active_bss_type = SD8801_BSS_TYPE_UAP;
    drv->uap_active = true;
    drv->state = WIFI_STATE_COMPLETED;
    k_mutex_unlock(&drv->state_lock);

    net_eth_carrier_on(iface);
    wifi_mgmt_raise_ap_enable_result_event(iface, WIFI_STATUS_AP_SUCCESS);
    k_mutex_unlock(&drv->mgmt_op_lock);
    return 0;
}

static int wifi_mw320_mgmt_ap_disable(const struct device* dev,
                                      struct net_if* iface) {
    struct wifi_mw320_data* drv = dev->data;
    if (!drv->fw_ready) {
        return -ENODEV;
    }

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);

    int rc = wifi_cmd_uap_stop();
    if (rc != 0) {
        wifi_mgmt_raise_ap_disable_result_event(iface, WIFI_STATUS_AP_FAIL);
        k_mutex_unlock(&drv->mgmt_op_lock);
        return rc;
    }

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    drv->uap_active = false;
    drv->state = WIFI_STATE_DISCONNECTED;
    k_mutex_unlock(&drv->state_lock);

    net_eth_carrier_off(iface);
    wifi_mgmt_raise_ap_disable_result_event(iface, WIFI_STATUS_AP_SUCCESS);
    k_mutex_unlock(&drv->mgmt_op_lock);
    return 0;
}

static int wifi_mw320_mgmt_iface_status(const struct device* dev,
                                        struct net_if* iface,
                                        struct wifi_iface_status* status) {
    ARG_UNUSED(iface);
    struct wifi_mw320_data* drv = dev->data;
    if (status == NULL) {
        return -EINVAL;
    }

    memset(status, 0, sizeof(*status));
    k_mutex_lock(&drv->state_lock, K_FOREVER);
    status->state = drv->state;
    status->band = WIFI_FREQ_BAND_2_4_GHZ;
    status->iface_mode = drv->uap_active ? WIFI_MODE_AP : WIFI_MODE_INFRA;
    status->wpa3_ent_type = WIFI_WPA3_ENTERPRISE_NA;
    status->mfp = WIFI_MFP_DISABLE;

    if (drv->sta_connected || drv->uap_active) {
        status->ssid_len = drv->curr_ssid_len;
        memcpy(status->ssid, drv->curr_ssid, drv->curr_ssid_len);
        memcpy(status->bssid, drv->curr_bssid, WIFI_MAC_ADDR_LEN);
        status->channel = drv->curr_channel;
        status->security = drv->curr_security;
        status->link_mode = drv->curr_is_11n ? WIFI_4 : WIFI_3;
        status->rssi = drv->last_rssi;
        status->dtim_period = 1U;
        status->beacon_interval = 100U;
    }
    k_mutex_unlock(&drv->state_lock);
    return 0;
}

static int wifi_mw320_mgmt_get_version(const struct device* dev,
                                       struct net_if* iface,
                                       struct wifi_version* params) {
    ARG_UNUSED(iface);
    struct wifi_mw320_data* drv = dev->data;
    if (params == NULL) {
        return -EINVAL;
    }

    params->drv_version = WIFI_MW320_DRV_VERSION;
    params->fw_version = drv->fw_ready ? drv->fw_ver : "unloaded";
    return 0;
}

static int wifi_mw320_mgmt_set_ps(const struct device* dev,
                                  struct net_if* iface,
                                  struct wifi_ps_params* params) {
    ARG_UNUSED(iface);
    struct wifi_mw320_data* drv = dev->data;

    if (params == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);

    int rc = 0;
    switch (params->type) {
        case WIFI_PS_PARAM_STATE: {
            bool enable = (params->enabled == WIFI_PS_ENABLED);
            drv->ps_enabled = enable;
            if (drv->fw_ready && drv->sta_connected && !drv->uap_active) {
                rc = wifi_cmd_ps_set_ieee(enable, drv->ps_listen_interval,
                                          drv->ps_timeout_ms);
            }
            break;
        }
        case WIFI_PS_PARAM_LISTEN_INTERVAL:
            drv->ps_listen_interval =
                (params->listen_interval == 0U) ? 1U : params->listen_interval;
            if (drv->fw_ready && drv->sta_connected && drv->ps_enabled) {
                rc = wifi_cmd_ps_set_ieee(true, drv->ps_listen_interval,
                                          drv->ps_timeout_ms);
            }
            break;
        case WIFI_PS_PARAM_TIMEOUT:
            drv->ps_timeout_ms = (uint16_t)params->timeout_ms;
            if (drv->fw_ready && drv->sta_connected && drv->ps_enabled) {
                rc = wifi_cmd_ps_set_ieee(true, drv->ps_listen_interval,
                                          drv->ps_timeout_ms);
            }
            break;
        default:
            params->fail_reason = WIFI_PS_PARAM_FAIL_OPERATION_NOT_SUPPORTED;
            rc = -ENOTSUP;
            break;
    }

    k_mutex_unlock(&drv->mgmt_op_lock);
    return rc;
}

static int wifi_mw320_mgmt_get_ps_config(const struct device* dev,
                                         struct net_if* iface,
                                         struct wifi_ps_config* config) {
    ARG_UNUSED(iface);
    struct wifi_mw320_data* drv = dev->data;

    if (config == NULL) {
        return -EINVAL;
    }

    memset(config, 0, sizeof(*config));
    config->ps_params.enabled =
        drv->ps_enabled ? WIFI_PS_ENABLED : WIFI_PS_DISABLED;
    config->ps_params.listen_interval = drv->ps_listen_interval;
    config->ps_params.timeout_ms = drv->ps_timeout_ms;
    config->ps_params.wakeup_mode = WIFI_PS_WAKEUP_MODE_DTIM;
    return 0;
}

static const struct wifi_mgmt_ops wifi_mw320_mgmt_ops = {
    .scan = wifi_mw320_mgmt_scan,
    .connect = wifi_mw320_mgmt_connect,
    .disconnect = wifi_mw320_mgmt_disconnect,
    .ap_enable = wifi_mw320_mgmt_ap_enable,
    .ap_disable = wifi_mw320_mgmt_ap_disable,
    .iface_status = wifi_mw320_mgmt_iface_status,
    .get_version = wifi_mw320_mgmt_get_version,
    .set_power_save = wifi_mw320_mgmt_set_ps,
    .get_power_save_config = wifi_mw320_mgmt_get_ps_config,
};

static int wifi_mw320_set_config(const struct device* dev, struct net_if* iface,
                                 enum ethernet_config_type type,
                                 const struct ethernet_config* config) {
    ARG_UNUSED(iface);
    struct wifi_mw320_data* drv = dev->data;

    if (type != ETHERNET_CONFIG_TYPE_FILTER || config == NULL ||
        config->filter.type != ETHERNET_FILTER_TYPE_DST_MAC_ADDRESS) {
        return -ENOTSUP;
    }

    const uint8_t* mac = config->filter.mac_address.addr;
    bool changed = false;
    bool sync_now = false;

    k_mutex_lock(&drv->state_lock, K_FOREVER);
    if (config->filter.set) {
        bool exists = false;
        for (size_t i = 0U; i < drv->mcast_count; i++) {
            if (memcmp(drv->mcast_addrs[i], mac, 6U) == 0) {
                exists = true;
                break;
            }
        }
        if (!exists && drv->mcast_count < WIFI_MW320_MAX_MCAST_ADDRS) {
            memcpy(drv->mcast_addrs[drv->mcast_count++], mac, 6U);
            changed = true;
        }
    } else {
        for (size_t i = 0U; i < drv->mcast_count; i++) {
            if (memcmp(drv->mcast_addrs[i], mac, 6U) == 0) {
                drv->mcast_count--;
                if (i < drv->mcast_count) {
                    memcpy(drv->mcast_addrs[i],
                           drv->mcast_addrs[drv->mcast_count], 6U);
                }
                changed = true;
                break;
            }
        }
    }
    sync_now = changed && drv->fw_ready;
    k_mutex_unlock(&drv->state_lock);

    LOG_DBG("mcast_filter: %s %02x:%02x:%02x:%02x:%02x:%02x (total=%zu)",
            config->filter.set ? "ADD" : "DEL", mac[0], mac[1], mac[2], mac[3],
            mac[4], mac[5], drv->mcast_count);

    if (sync_now) {
        k_work_submit_to_queue(&drv->mgmt_wq, &drv->mcast_work);
    }
    return 0;
}

static enum ethernet_hw_caps wifi_mw320_get_capabilities(
    const struct device* dev, struct net_if* iface) {
    ARG_UNUSED(dev);
    ARG_UNUSED(iface);
    return ETHERNET_HW_FILTERING;
}

static const struct net_wifi_mgmt_offload wifi_mw320_api = {
    .wifi_iface.iface_api.init = wifi_mw320_iface_init,
    .wifi_iface.get_capabilities = wifi_mw320_get_capabilities,
    .wifi_iface.send = wifi_mw320_send,
    .wifi_iface.set_config = wifi_mw320_set_config,
    .wifi_mgmt_api = &wifi_mw320_mgmt_ops,
};

struct flash_fw_ctx {
    const struct device* flash_dev;
    off_t base_offset;
};

static int flash_fw_read_cb(size_t offset, void* buf, size_t len,
                            void* user_data) {
    const struct flash_fw_ctx* ctx = user_data;
    return flash_read(ctx->flash_dev, ctx->base_offset + (off_t)offset, buf,
                      len);
}

static int wifi_mw320_pm_action(const struct device* dev,
                                enum pm_device_action action) {
    struct wifi_mw320_data* drv = dev->data;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_OFF:
            if (drv->fw_ready) {
                drv->reload_on_resume =
                    (drv->fw_flash_dev != NULL) || (drv->fw_read_cb != NULL);
                drv->fw_ready = false;
                drv->sta_connected = false;
                drv->uap_active = false;
                drv->state = WIFI_STATE_INACTIVE;
                if (drv->iface != NULL) {
                    net_eth_carrier_off(drv->iface);
                }
                wifi_sdio_bus_shutdown();
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_ON:
            return 0;

        case PM_DEVICE_ACTION_RESUME:
            if (drv->reload_on_resume && !k_is_pre_kernel() && k_can_yield()) {
                drv->reload_on_resume = false;
                if (drv->fw_flash_dev != NULL) {
                    return wifi_mw320_start_flash(dev, drv->fw_flash_dev,
                                                  drv->fw_flash_offset,
                                                  drv->fw_max_size);
                }
                if (drv->fw_read_cb != NULL) {
                    return wifi_mw320_start(dev, drv->fw_read_cb,
                                            drv->fw_max_size,
                                            drv->fw_user_data);
                }
            }
            return 0;

        case PM_DEVICE_ACTION_SUSPEND:
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int wifi_mw320_init(const struct device* dev) {
    struct wifi_mw320_data* drv = dev->data;

    k_mutex_init(&drv->state_lock);
    k_mutex_init(&drv->mgmt_op_lock);
    k_mutex_init(&drv->tx_frame_lock);
    k_sem_init(&drv->port_release_sem, 0, 1);

    k_work_init(&drv->connect_work, connect_work_fn);
    k_work_init(&drv->scan_work, scan_work_fn);
    k_work_init(&drv->mcast_work, mcast_work_fn);
    k_work_init(&drv->addba_work, addba_work_fn);
    k_work_init(&drv->hs_activate_work, hs_activate_work_fn);

    drv->ps_enabled = true;
    drv->ps_listen_interval = 1U;
    drv->ps_timeout_ms = 500U;

    k_work_queue_init(&drv->mgmt_wq);
    struct k_work_queue_config wq_cfg = {
        .name = "wifi_mgmt_wq",
        .no_yield = false,
    };
    k_work_queue_start(&drv->mgmt_wq, wifi_mgmt_wq_stack,
                       K_THREAD_STACK_SIZEOF(wifi_mgmt_wq_stack),
                       K_PRIO_PREEMPT(CONFIG_WIFI_MW320_MGMT_PRIORITY),
                       &wq_cfg);

    drv->state = WIFI_STATE_INACTIVE;
    drv->fw_ready = false;
    return pm_device_driver_init(dev, wifi_mw320_pm_action);
}

int wifi_mw320_start(const struct device* dev, wifi_mw320_fw_read_cb_t read_cb,
                     size_t max_size, void* user_data) {
    if (dev == NULL) {
        dev = DEVICE_DT_INST_GET(0);
    }
    if (dev == NULL || !device_is_ready(dev)) {
        return -ENODEV;
    }

    const struct wifi_mw320_config* cfg = dev->config;
    struct wifi_mw320_data* drv = dev->data;

    k_mutex_lock(&drv->mgmt_op_lock, K_FOREVER);

    if (drv->fw_flash_dev == NULL) {
        drv->fw_read_cb = read_cb;
        drv->fw_user_data = user_data;
        drv->fw_max_size = max_size;
    }

    if (drv->fw_ready) {
        k_mutex_unlock(&drv->mgmt_op_lock);
        return 0;
    }

    int rc = wifi_sdio_bus_init(cfg->sdhc_dev, wifi_mw320_rx_data_cb,
                                wifi_mw320_event_cb, drv);
    if (rc != 0) {
        k_mutex_unlock(&drv->mgmt_op_lock);
        return rc;
    }

    bool already_ready = false;
    rc = wifi_sdio_download_firmware(read_cb, max_size, user_data,
                                     &already_ready);
    if (rc != 0) {
        k_mutex_unlock(&drv->mgmt_op_lock);
        return rc;
    }

    rc = wifi_cmd_init_firmware(already_ready, drv->mac_addr, drv->fw_ver);
    if (rc != 0) {
        k_mutex_unlock(&drv->mgmt_op_lock);
        return rc;
    }

    drv->fw_ready = true;
    drv->state = WIFI_STATE_DISCONNECTED;

    LOG_INF("MW320 Wi-Fi ready (MAC %02x:%02x:%02x:%02x:%02x:%02x)",
            drv->mac_addr[0], drv->mac_addr[1], drv->mac_addr[2],
            drv->mac_addr[3], drv->mac_addr[4], drv->mac_addr[5]);

    if (drv->iface != NULL) {
        net_if_set_link_addr(drv->iface, drv->mac_addr, sizeof(drv->mac_addr),
                             NET_LINK_ETHERNET);
        net_if_flag_clear(drv->iface, NET_IF_NO_AUTO_START);
        net_if_up(drv->iface);
        net_eth_carrier_off(drv->iface);
    }

    if (drv->mcast_count > 0U) {
        wifi_mw320_sync_mcast(drv);
    }

    k_mutex_unlock(&drv->mgmt_op_lock);
    return 0;
}

int wifi_mw320_start_flash(const struct device* dev,
                           const struct device* flash_dev, off_t flash_offset,
                           size_t max_size) {
    if (dev == NULL) {
        dev = DEVICE_DT_INST_GET(0);
    }
    if (dev == NULL || !device_is_ready(dev) || flash_dev == NULL ||
        !device_is_ready(flash_dev) || flash_offset < 0 || max_size == 0U) {
        return -EINVAL;
    }

    struct wifi_mw320_data* drv = dev->data;
    drv->fw_flash_dev = flash_dev;
    drv->fw_flash_offset = flash_offset;
    drv->fw_max_size = max_size;

    struct flash_fw_ctx ctx = {
        .flash_dev = flash_dev,
        .base_offset = flash_offset,
    };
    return wifi_mw320_start(dev, flash_fw_read_cb, max_size, &ctx);
}

static const struct wifi_mw320_config mw320_cfg = {
    .sdhc_dev = DEVICE_DT_GET(DT_INST_PARENT(0)),
};

static struct wifi_mw320_data mw320_data;

PM_DEVICE_DT_INST_DEFINE(0, wifi_mw320_pm_action);

NET_DEVICE_DT_INST_DEFINE(0, wifi_mw320_init, PM_DEVICE_DT_INST_GET(0),
                          &mw320_data, &mw320_cfg, CONFIG_WIFI_INIT_PRIORITY,
                          &wifi_mw320_api, ETHERNET_L2,
                          NET_L2_GET_CTX_TYPE(ETHERNET_L2), NET_ETH_MTU);
