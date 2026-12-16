#include "wifi_mw320_cmd.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "wifi_mw320_sdio.h"

LOG_MODULE_REGISTER(wifi_mw320_cmd, CONFIG_WIFI_LOG_LEVEL);

/* HostCmd action codes */
#define HOSTCMD_ACT_GEN_GET 0x0000U
#define HOSTCMD_ACT_GEN_SET 0x0001U
#define HOSTCMD_ACT_GEN_REMOVE 0x0003U

/* HostCmd_CMD_MAC_CONTROL action bitmask */
#define HOSTCMD_ACT_MAC_RX_ON 0x0001U
#define HOSTCMD_ACT_MAC_TX_ON 0x0002U
#define HOSTCMD_ACT_MAC_WEP_ENABLE 0x0008U
#define HOSTCMD_ACT_MAC_ETHERNETII_ENABLE 0x0010U
#define HOSTCMD_ACT_MAC_ALL_MULTICAST_ENABLE 0x0100U

/* IEEE 802.11 / Marvell TLV type IDs */
#define TLV_TYPE_SSID 0x0000U
#define TLV_TYPE_RATES 0x0001U
#define TLV_TYPE_PHY_DS 0x0003U
#define TLV_TYPE_CF 0x0004U
#define TLV_TYPE_HT_CAP_IE 0x002DU
#define TLV_TYPE_RSN_IE 0x0030U
#define TLV_TYPE_EXT_RATES_IE 0x0032U
#define TLV_TYPE_HT_INFO_IE 0x003DU
#define TLV_TYPE_VENDOR_IE 0x00DDU

#define TLV_TYPE_CHANLIST 0x0101U
#define TLV_TYPE_AUTH_TYPE 0x011FU
#define TLV_TYPE_UAP_CHAN_BAND_CONFIG 0x012AU
#define TLV_TYPE_UAP_BEACON_PERIOD 0x012CU
#define TLV_TYPE_UAP_DTIM_PERIOD 0x012DU
#define TLV_TYPE_UAP_BCAST_SSID_CTL 0x0130U
#define TLV_TYPE_PASSPHRASE 0x013CU
#define TLV_TYPE_UAP_ENCRYPT_PROTOCOL 0x0140U
#define TLV_TYPE_UAP_AKMP 0x0141U
#define TLV_TYPE_PWK_CIPHER 0x0191U
#define TLV_TYPE_GWK_CIPHER 0x0192U
#define TLV_TYPE_WPA3_SAE_PASSWORD 0x0241U

/* uAP security constants */
#define UAP_PROTO_NONE 0x0001U
#define UAP_PROTO_WPA2 0x0020U
#define UAP_KEY_MGMT_PSK 0x0002U
#define UAP_CIPHER_CCMP 0x08U

/* IEEE 802.11 capability mask (clear reserved/CF/QoS bits per mlan) */
#define IEEE_CAPINFO_PRIVACY BIT(4)
#define IEEE_CAPINFO_MASK \
    ((uint16_t)(~(BIT(15) | BIT(14) | BIT(12) | BIT(11) | BIT(9))))

/* ADDBA response constants */
#define ADDBA_RSP_STATUS_DECLINED 37U
#define BLOCKACKPARAM_AMSDU_SUPP_MASK BIT(0)

/* HostCmd_DS_GET_HW_SPEC layout */
#define HW_SPEC_PAYLOAD_LEN 63U
#define HW_SPEC_PERM_ADDR_OFF 8U
#define HW_SPEC_FW_REL_OFF 18U
#define HW_SPEC_MP_END_PORT_OFF 43U

/* Scan command constants */
#define MLAN_SCAN_MODE_ANY 0x03U
#define SCAN_ACTIVE_MAX_TIME_MS 100U
#define SCAN_RESP_BUF_MAX 2300U

static uint8_t scan_resp_buf[SCAN_RESP_BUF_MAX];

static bool mac_is_valid(const uint8_t mac[6]) {
    bool non_zero = false;
    bool all_ff = true;

    for (size_t i = 0U; i < 6U; i++) {
        if (mac[i] != 0x00U) {
            non_zero = true;
        }
        if (mac[i] != 0xFFU) {
            all_ff = false;
        }
    }
    return non_zero && !all_ff && ((mac[0] & 0x01U) == 0U);
}

static size_t tlv_put(uint8_t* dst, uint16_t type, const void* val,
                      uint16_t len) {
    sys_put_le16(type, &dst[0]);
    sys_put_le16(len, &dst[2]);
    if (len > 0U && val != NULL) {
        memcpy(&dst[4], val, len);
    }
    return 4U + (size_t)len;
}

static size_t tlv_put_u8(uint8_t* dst, uint16_t type, uint8_t val) {
    return tlv_put(dst, type, &val, 1U);
}

static size_t tlv_put_le16(uint8_t* dst, uint16_t type, uint16_t val) {
    uint8_t b[2];
    sys_put_le16(val, b);
    return tlv_put(dst, type, b, sizeof(b));
}

int wifi_cmd_init_firmware(bool warm_reset, uint8_t mac_out[6],
                           char fw_ver_out[WIFI_MW320_VER_STR_MAX]) {
    if (warm_reset) {
        /* Best-effort shutdown+reinit so firmware resets SDIO port rings to 1
         */
        (void)wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_FUNC_SHUTDOWN,
                                 NULL, 0U, NULL, 0U, NULL, 500U);
    }

    int rc = wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_FUNC_INIT,
                                NULL, 0U, NULL, 0U, NULL, 2000U);
    if (rc != 0) {
        LOG_ERR("FUNC_INIT failed (%d)", rc);
        return rc;
    }

    /* Query HW spec (mp_end_port, FW release, permanent MAC) */
    uint8_t hw_req[HW_SPEC_PAYLOAD_LEN];
    uint8_t hw_rsp[HW_SPEC_PAYLOAD_LEN];
    size_t rsp_len = 0U;

    memset(hw_req, 0, sizeof(hw_req));
    memset(&hw_req[HW_SPEC_PERM_ADDR_OFF], 0xFF, 6U);

    rc = wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_GET_HW_SPEC,
                            hw_req, sizeof(hw_req), hw_rsp, sizeof(hw_rsp),
                            &rsp_len, 2000U);
    if (rc != 0) {
        LOG_ERR("GET_HW_SPEC failed (%d)", rc);
        return rc;
    }

    uint8_t hw_mac[6] = {0};
    uint32_t fw_rel = 0U;
    uint16_t end_port = 16U;

    if (rsp_len >= (HW_SPEC_MP_END_PORT_OFF + 2U)) {
        memcpy(hw_mac, &hw_rsp[HW_SPEC_PERM_ADDR_OFF], 6U);
        fw_rel = sys_get_le32(&hw_rsp[HW_SPEC_FW_REL_OFF]);
        end_port = sys_get_le16(&hw_rsp[HW_SPEC_MP_END_PORT_OFF]);
        wifi_sdio_set_mp_end_port(end_port);
        LOG_INF("SD8801 HW spec: fw_rel=0x%08x mp_end_port=%u",
                (unsigned int)fw_rel, (unsigned int)end_port);
    }

    /* Query extended firmware version string */
    if (fw_ver_out != NULL) {
        uint8_t ver_req[129] = {0};
        uint8_t ver_rsp[129] = {0};
        size_t ver_len = 0U;
        if (wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_VERSION_EXT,
                               ver_req, sizeof(ver_req), ver_rsp,
                               sizeof(ver_rsp), &ver_len, 1000U) == 0 &&
            ver_len > 1U) {
            size_t copy_len =
                MIN(ver_len - 1U, (size_t)(WIFI_MW320_VER_STR_MAX - 1U));
            memcpy(fw_ver_out, &ver_rsp[1], copy_len);
            fw_ver_out[copy_len] = '\0';
            LOG_INF("SD8801 FW version: %s", fw_ver_out);
        } else {
            snprintf(fw_ver_out, WIFI_MW320_VER_STR_MAX, "0x%08x",
                     (unsigned int)fw_rel);
        }
    }

    /* Read burned-in MAC address via 802_11_MAC_ADDRESS (0x004D) */
    uint8_t mac_req[8] = {0};
    uint8_t mac_rsp[8] = {0};
    sys_put_le16(HOSTCMD_ACT_GEN_GET, &mac_req[0]);

    rc = wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_802_11_MAC_ADDRESS,
                            mac_req, sizeof(mac_req), mac_rsp, sizeof(mac_rsp),
                            &rsp_len, 2000U);
    if (mac_out != NULL) {
        if (rc == 0 && rsp_len >= 8U && mac_is_valid(&mac_rsp[2])) {
            memcpy(mac_out, &mac_rsp[2], 6U);
        } else if (mac_is_valid(hw_mac)) {
            memcpy(mac_out, hw_mac, 6U);
        } else {
            LOG_ERR("Failed to read valid burned-in MAC address");
            return -EIO;
        }
    }

    /* Enable RX, TX, Ethernet-II, and hardware crypto engine */
    uint8_t mac_ctrl[4];
    uint16_t ctrl_bits = HOSTCMD_ACT_MAC_RX_ON | HOSTCMD_ACT_MAC_TX_ON |
                         HOSTCMD_ACT_MAC_WEP_ENABLE |
                         HOSTCMD_ACT_MAC_ETHERNETII_ENABLE;
    sys_put_le16(ctrl_bits, &mac_ctrl[0]);
    sys_put_le16(0U, &mac_ctrl[2]);

    rc = wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_MAC_CONTROL,
                            mac_ctrl, sizeof(mac_ctrl), NULL, 0U, NULL, 2000U);
    if (rc != 0) {
        LOG_ERR("MAC_CONTROL failed (%d)", rc);
        return rc;
    }

    /* Configure 802.11n HT TX (Greenfield + Short GI 20/40MHz, RIFS, B/G/N) */
    uint8_t cfg_11n[8];
    sys_put_le16(HOSTCMD_ACT_GEN_SET, &cfg_11n[0]);
    sys_put_le16(0x0070U, &cfg_11n[2]); /* GF | SGI20 | SGI40 */
    sys_put_le16(0x0008U, &cfg_11n[4]); /* RIFS */
    sys_put_le16(0x0003U, &cfg_11n[6]); /* BAND_SELECT_BOTH */
    (void)wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_11N_CFG, cfg_11n,
                             sizeof(cfg_11n), NULL, 0U, NULL, 1000U);

    /* Disable TX AMSDU aggregation */
    uint8_t amsdu_cfg[6];
    sys_put_le16(HOSTCMD_ACT_GEN_SET, &amsdu_cfg[0]);
    sys_put_le16(0U, &amsdu_cfg[2]);
    sys_put_le16(0U, &amsdu_cfg[4]);
    (void)wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_AMSDU_AGGR_CTRL,
                             amsdu_cfg, sizeof(amsdu_cfg), NULL, 0U, NULL,
                             1000U);

    return 0;
}

int wifi_cmd_set_mcast_filter(const uint8_t (*addrs)[6], size_t count) {
    if (count > WIFI_MW320_MAX_MCAST_ADDRS) {
        count = WIFI_MW320_MAX_MCAST_ADDRS;
    }

    uint8_t req[4U + (WIFI_MW320_MAX_MCAST_ADDRS * 6U)];
    memset(req, 0, sizeof(req));
    sys_put_le16(HOSTCMD_ACT_GEN_SET, &req[0]);
    sys_put_le16((uint16_t)count, &req[2]);
    if (count > 0U && addrs != NULL) {
        memcpy(&req[4], addrs, count * 6U);
    }

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA,
                              HOSTCMD_CMD_MAC_MULTICAST_ADR, req, sizeof(req),
                              NULL, 0U, NULL, 2000U);
}

static bool parse_bss_entry(const uint8_t* entry, size_t entry_len,
                            struct wifi_mw320_bss_desc* out) {
    /* Minimum: BSSID(6) + RSSI(1) + TSF(8) + BeaconInt(2) + CapInfo(2) = 19 */
    if (entry_len < 19U) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    memcpy(out->bssid, &entry[0], 6U);
    out->rssi = -(int8_t)entry[6];
    out->beacon_period = sys_get_le16(&entry[15]);
    if (out->beacon_period == 0U) {
        out->beacon_period = 100U;
    }
    out->cap_info = sys_get_le16(&entry[17]);
    out->privacy = (out->cap_info & IEEE_CAPINFO_PRIVACY) != 0U;

    size_t pos = 19U;
    while ((pos + 2U) <= entry_len) {
        uint8_t id = entry[pos];
        uint8_t len = entry[pos + 1U];
        pos += 2U;
        if ((pos + len) > entry_len) {
            break;
        }
        const uint8_t* data = &entry[pos];

        switch (id) {
            case TLV_TYPE_SSID:
                if (len <= WIFI_SSID_MAX_LEN) {
                    memcpy(out->ssid, data, len);
                    out->ssid_len = len;
                }
                break;
            case TLV_TYPE_RATES:
            case TLV_TYPE_EXT_RATES_IE:
                for (uint8_t i = 0U;
                     i < len && out->rates_len < WIFI_MW320_MAX_RATES; i++) {
                    out->rates[out->rates_len++] = data[i];
                }
                break;
            case TLV_TYPE_PHY_DS:
                if (len >= 1U) {
                    out->channel = data[0];
                }
                break;
            case TLV_TYPE_HT_CAP_IE:
                if (len == sizeof(out->ht_cap_ie)) {
                    memcpy(out->ht_cap_ie, data, sizeof(out->ht_cap_ie));
                    out->has_ht_cap = true;
                }
                break;
            case TLV_TYPE_HT_INFO_IE:
                if (len >= 1U && out->channel == 0U) {
                    out->channel = data[0];
                }
                if (len == sizeof(out->ht_info_ie)) {
                    memcpy(out->ht_info_ie, data, sizeof(out->ht_info_ie));
                    out->has_ht_info = true;
                }
                break;
            case TLV_TYPE_RSN_IE:
                if (len <= WIFI_MW320_MAX_IE_LEN) {
                    memcpy(out->rsn_ie, data, len);
                    out->rsn_ie_len = len;
                }
                break;
            case TLV_TYPE_VENDOR_IE: {
                static const uint8_t wpa_oui[4] = {0x00, 0x50, 0xF2, 0x01};
                static const uint8_t wmm_oui[4] = {0x00, 0x50, 0xF2, 0x02};
                if (len >= 4U && len <= WIFI_MW320_MAX_IE_LEN &&
                    memcmp(data, wpa_oui, 4U) == 0) {
                    memcpy(out->wpa_ie, data, len);
                    out->wpa_ie_len = len;
                } else if (len >= 7U && memcmp(data, wmm_oui, 4U) == 0) {
                    out->has_wmm = true;
                }
                break;
            }
            default:
                break;
        }
        pos += len;
    }

    return true;
}

int wifi_cmd_scan_channels(const uint8_t* channels, size_t num_channels,
                           const uint8_t* ssid, size_t ssid_len,
                           wifi_mw320_bss_cb_t cb, void* user_data) {
    if (channels == NULL || num_channels == 0U || num_channels > 14U) {
        return -EINVAL;
    }

    /* Request: bss_mode(1) + bssid(6) + SSID TLV (opt) + ChanList TLV */
    uint8_t req[256];
    memset(req, 0, sizeof(req));
    req[0] = MLAN_SCAN_MODE_ANY;
    memset(&req[1], 0xFF, 6U); /* broadcast BSSID */
    size_t pos = 7U;

    if (ssid != NULL && ssid_len > 0U && ssid_len <= WIFI_SSID_MAX_LEN) {
        pos += tlv_put(&req[pos], TLV_TYPE_SSID, ssid, (uint16_t)ssid_len);
    }

    /* TLV_TYPE_CHANLIST: each ChanScanParamSet_t is 7 bytes */
    uint16_t chan_tlv_len = (uint16_t)(num_channels * 7U);
    sys_put_le16(TLV_TYPE_CHANLIST, &req[pos]);
    sys_put_le16(chan_tlv_len, &req[pos + 2U]);
    pos += 4U;

    for (size_t i = 0U; i < num_channels; i++) {
        req[pos + 0U] = 0U; /* radio_type = BG (2.4 GHz) */
        req[pos + 1U] = channels[i];
        /* chan_scan_mode = 0 (active scan, broadcast probe enabled) */
        req[pos + 2U] = 0U;
        sys_put_le16(0U, &req[pos + 3U]);
        sys_put_le16(SCAN_ACTIVE_MAX_TIME_MS, &req[pos + 5U]);
        pos += 7U;
    }

    size_t rsp_len = 0U;
    int rc = wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_802_11_SCAN,
                                req, pos, scan_resp_buf, sizeof(scan_resp_buf),
                                &rsp_len, 5000U);
    if (rc != 0) {
        return rc;
    }

    if (rsp_len < 3U) {
        return 0;
    }

    uint16_t bss_desc_size = sys_get_le16(&scan_resp_buf[0]);
    uint8_t num_sets = scan_resp_buf[2];
    size_t avail = rsp_len - 3U;
    if (bss_desc_size < avail) {
        avail = bss_desc_size;
    }

    size_t off = 3U;
    size_t end = 3U + avail;
    for (uint8_t idx = 0U; idx < num_sets && (off + 2U) <= end; idx++) {
        uint16_t entry_size = sys_get_le16(&scan_resp_buf[off]);
        off += 2U;
        if (entry_size == 0U || (off + entry_size) > end) {
            break;
        }

        struct wifi_mw320_bss_desc desc;
        if (cb != NULL &&
            parse_bss_entry(&scan_resp_buf[off], entry_size, &desc)) {
            cb(&desc, user_data);
        }
        off += entry_size;
    }

    return 0;
}

struct find_bss_ctx {
    const uint8_t* ssid;
    size_t ssid_len;
    struct wifi_mw320_bss_desc best;
    bool found;
};

static void find_bss_cb(const struct wifi_mw320_bss_desc* bss,
                        void* user_data) {
    struct find_bss_ctx* ctx = user_data;
    if (bss->ssid_len != ctx->ssid_len ||
        memcmp(bss->ssid, ctx->ssid, ctx->ssid_len) != 0) {
        return;
    }
    if (!ctx->found || bss->rssi > ctx->best.rssi) {
        ctx->best = *bss;
        ctx->found = true;
    }
}

int wifi_cmd_find_bss(const uint8_t* ssid, size_t ssid_len, uint8_t channel,
                      struct wifi_mw320_bss_desc* best_out) {
    if (ssid == NULL || ssid_len == 0U || ssid_len > WIFI_SSID_MAX_LEN ||
        best_out == NULL) {
        return -EINVAL;
    }

    struct find_bss_ctx ctx = {
        .ssid = ssid,
        .ssid_len = ssid_len,
        .found = false,
    };

    if (channel >= 1U && channel <= 13U) {
        int rc = wifi_cmd_scan_channels(&channel, 1U, ssid, ssid_len,
                                        find_bss_cb, &ctx);
        if (rc != 0) {
            return rc;
        }
    } else {
        static const uint8_t batches[3][4] = {
            {1, 6, 11, 2},
            {3, 4, 5, 7},
            {8, 9, 10, 0},
        };
        static const size_t batch_lens[3] = {4U, 4U, 3U};

        for (size_t b = 0U; b < 3U; b++) {
            int rc = wifi_cmd_scan_channels(batches[b], batch_lens[b], ssid,
                                            ssid_len, find_bss_cb, &ctx);
            if (rc != 0) {
                return rc;
            }
            /* Early exit if strong AP already found on primary channels */
            if (ctx.found && ctx.best.rssi >= -70) {
                break;
            }
        }
    }

    if (!ctx.found) {
        return -ENOENT;
    }

    *best_out = ctx.best;
    return 0;
}

int wifi_cmd_supplicant_clear_psk(const uint8_t* ssid, size_t ssid_len) {
    uint8_t req[4U + 4U + WIFI_SSID_MAX_LEN];
    sys_put_le16(HOSTCMD_ACT_GEN_REMOVE, &req[0]);
    sys_put_le16(0U, &req[2]);
    size_t pos = 4U;

    if (ssid != NULL && ssid_len > 0U && ssid_len <= WIFI_SSID_MAX_LEN) {
        pos += tlv_put(&req[pos], TLV_TYPE_SSID, ssid, (uint16_t)ssid_len);
    }

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_SUPPLICANT_PMK,
                              req, pos, NULL, 0U, NULL, 2000U);
}

int wifi_cmd_supplicant_set_psk(const uint8_t* ssid, size_t ssid_len,
                                const uint8_t* psk, size_t psk_len,
                                bool is_sae) {
    if (ssid == NULL || ssid_len == 0U || ssid_len > WIFI_SSID_MAX_LEN ||
        psk == NULL || psk_len == 0U || psk_len > 64U) {
        return -EINVAL;
    }

    (void)wifi_cmd_supplicant_clear_psk(ssid, ssid_len);

    /* Omit TLV_TYPE_BSSID: SD8801 embedded supplicant requires SSID + PSK only
     */
    uint8_t req[4U + (4U + WIFI_SSID_MAX_LEN) + (4U + 64U)];
    sys_put_le16(HOSTCMD_ACT_GEN_SET, &req[0]);
    sys_put_le16(0U, &req[2]);
    size_t pos = 4U;

    pos += tlv_put(&req[pos], TLV_TYPE_SSID, ssid, (uint16_t)ssid_len);
    pos += tlv_put(&req[pos],
                   is_sae ? TLV_TYPE_WPA3_SAE_PASSWORD : TLV_TYPE_PASSPHRASE,
                   psk, (uint16_t)psk_len);

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_SUPPLICANT_PMK,
                              req, pos, NULL, 0U, NULL, 3000U);
}

int wifi_cmd_associate(const struct wifi_mw320_bss_desc* bss,
                       enum wifi_security_type security) {
    if (bss == NULL) {
        return -EINVAL;
    }

    uint8_t req[384];
    memset(req, 0, sizeof(req));

    /* Fixed 13-byte HostCmd_DS_802_11_ASSOCIATE header */
    memcpy(&req[0], bss->bssid, 6U);
    sys_put_le16(bss->cap_info & IEEE_CAPINFO_MASK, &req[6]);
    sys_put_le16(10U, &req[8]); /* listen_interval */
    sys_put_le16(bss->beacon_period, &req[10]);
    req[12] = 0U; /* dtim_period */

    size_t pos = 13U;

    /* SSID, DS channel, CF param set */
    pos += tlv_put(&req[pos], TLV_TYPE_SSID, bss->ssid, bss->ssid_len);
    uint8_t ch = (bss->channel != 0U) ? bss->channel : 6U;
    pos += tlv_put_u8(&req[pos], TLV_TYPE_PHY_DS, ch);

    uint8_t cf_zeros[6] = {0};
    pos += tlv_put(&req[pos], TLV_TYPE_CF, cf_zeros, sizeof(cf_zeros));

    /* Supported rates */
    static const uint8_t default_bg_rates[12] = {
        0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24, 0x30, 0x48, 0x60, 0x6C};
    if (bss->rates_len > 0U) {
        pos += tlv_put(&req[pos], TLV_TYPE_RATES, bss->rates, bss->rates_len);
    } else {
        pos += tlv_put(&req[pos], TLV_TYPE_RATES, default_bg_rates,
                       sizeof(default_bg_rates));
    }

    /* Auth type: Open (0x0000) or SAE (0x0003) */
    uint16_t auth_mode = (security == WIFI_SECURITY_TYPE_SAE) ? 3U : 0U;
    pos += tlv_put_le16(&req[pos], TLV_TYPE_AUTH_TYPE, auth_mode);

    /* Channel TLV */
    uint8_t chan_param[7] = {0U, ch, 0U, 0U, 0U, 0U, 0U};
    pos +=
        tlv_put(&req[pos], TLV_TYPE_CHANLIST, chan_param, sizeof(chan_param));

    /* Verbatim AP beacon WPA/RSN IEs required by SD8801 embedded supplicant */
    if (security != WIFI_SECURITY_TYPE_NONE) {
        if (bss->wpa_ie_len == 0U && bss->rsn_ie_len == 0U) {
            LOG_ERR("Target AP does not advertise WPA/RSN IE");
            return -EACCES;
        }
        if (bss->wpa_ie_len > 0U) {
            pos += tlv_put(&req[pos], TLV_TYPE_VENDOR_IE, bss->wpa_ie,
                           bss->wpa_ie_len);
        }
        if (bss->rsn_ie_len > 0U) {
            pos += tlv_put(&req[pos], TLV_TYPE_RSN_IE, bss->rsn_ie,
                           bss->rsn_ie_len);
        }
    }

    /* 802.11n HT Capabilities + WMM Info IE when AP supports 11n */
    if (bss->has_ht_cap) {
        uint8_t ht_cap[26] = {0};
        /* HT20, Greenfield, Short GI 20MHz, RX STBC 1SS */
        sys_put_le16(0x0130U, &ht_cap[0]);
        ht_cap[2] = 0x03U; /* Max RX AMPDU 64KB, no min spacing */
        ht_cap[3] = 0xFFU; /* RX MCS 0..7 (1 spatial stream) */
        pos += tlv_put(&req[pos], TLV_TYPE_HT_CAP_IE, ht_cap, sizeof(ht_cap));
    }

    if (bss->has_wmm || bss->has_ht_cap) {
        static const uint8_t wmm_info[7] = {0x00, 0x50, 0xF2, 0x02,
                                            0x00, 0x01, 0x00};
        pos +=
            tlv_put(&req[pos], TLV_TYPE_VENDOR_IE, wmm_info, sizeof(wmm_info));
    }

    uint8_t rsp[64];
    size_t rsp_len = 0U;
    int rc =
        wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_802_11_ASSOCIATE,
                           req, pos, rsp, sizeof(rsp), &rsp_len, 4000U);
    if (rc != 0) {
        return rc;
    }

    if (rsp_len < 4U) {
        LOG_ERR("Short ASSOCIATE response (%zu bytes)", rsp_len);
        return -EIO;
    }

    uint16_t status_code = sys_get_le16(&rsp[2]);
    if (status_code != 0U) {
        LOG_WRN("802.11 association rejected (status_code=0x%04x)",
                status_code);
        return -ECONNREFUSED;
    }

    return 0;
}

int wifi_cmd_deauthenticate(const uint8_t bssid[6]) {
    uint8_t req[8];
    if (bssid != NULL) {
        memcpy(&req[0], bssid, 6U);
    } else {
        memset(&req[0], 0, 6U);
    }
    sys_put_le16(3U, &req[6]); /* IEEE 802.11 reason 3: DEAUTH_LEAVING */

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA,
                              HOSTCMD_CMD_802_11_DEAUTHENTICATE, req,
                              sizeof(req), NULL, 0U, NULL, 2000U);
}

int wifi_cmd_decline_addba(const struct wifi_mw320_addba_req* req) {
    if (req == NULL) {
        return -EINVAL;
    }

    uint8_t body[16] = {0};
    body[0] = 0U; /* add_rsp_result = 0 */
    memcpy(&body[1], req->peer_mac, 6U);
    body[7] = req->dialog_token;
    sys_put_le16(ADDBA_RSP_STATUS_DECLINED, &body[8]);
    uint16_t param =
        (uint16_t)(req->block_ack_param_set & ~BLOCKACKPARAM_AMSDU_SUPP_MASK);
    sys_put_le16(param, &body[10]);
    sys_put_le16(req->block_ack_tmo, &body[12]);
    sys_put_le16(req->ssn, &body[14]);

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA, HOSTCMD_CMD_11N_ADDBA_RSP,
                              body, sizeof(body), NULL, 0U, NULL, 1000U);
}

int wifi_cmd_uap_start(const uint8_t* ssid, size_t ssid_len, uint8_t channel,
                       enum wifi_security_type security, const uint8_t* psk,
                       size_t psk_len) {
    if (ssid == NULL || ssid_len == 0U || ssid_len > WIFI_SSID_MAX_LEN) {
        return -EINVAL;
    }

    bool use_wpa2 = (security != WIFI_SECURITY_TYPE_NONE);
    if (use_wpa2 && (psk == NULL || psk_len < 8U || psk_len > 64U)) {
        return -EINVAL;
    }

    uint8_t ch = (channel >= 1U && channel <= 13U) ? channel : 6U;

    uint8_t req[256];
    memset(req, 0, sizeof(req));
    sys_put_le16(HOSTCMD_ACT_GEN_SET, &req[0]);
    size_t pos = 2U;

    pos += tlv_put(&req[pos], TLV_TYPE_SSID, ssid, (uint16_t)ssid_len);
    pos += tlv_put_le16(&req[pos], TLV_TYPE_UAP_BEACON_PERIOD, 100U);
    pos += tlv_put_u8(&req[pos], TLV_TYPE_UAP_DTIM_PERIOD, 1U);
    pos += tlv_put_u8(&req[pos], TLV_TYPE_UAP_BCAST_SSID_CTL, 1U);

    uint8_t chan_band[2] = {0x00U /* 2.4GHz manual */, ch};
    pos += tlv_put(&req[pos], TLV_TYPE_UAP_CHAN_BAND_CONFIG, chan_band,
                   sizeof(chan_band));

    static const uint8_t uap_rates[12] = {0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12,
                                          0x18, 0x24, 0x30, 0x48, 0x60, 0x6C};
    pos += tlv_put(&req[pos], TLV_TYPE_RATES, uap_rates, sizeof(uap_rates));

    if (!use_wpa2) {
        pos += tlv_put_le16(&req[pos], TLV_TYPE_UAP_ENCRYPT_PROTOCOL,
                            UAP_PROTO_NONE);
    } else {
        pos += tlv_put_le16(&req[pos], TLV_TYPE_UAP_ENCRYPT_PROTOCOL,
                            UAP_PROTO_WPA2);

        uint8_t akmp[4];
        sys_put_le16(UAP_KEY_MGMT_PSK, &akmp[0]);
        sys_put_le16(0U, &akmp[2]);
        pos += tlv_put(&req[pos], TLV_TYPE_UAP_AKMP, akmp, sizeof(akmp));

        uint8_t pwk[4];
        sys_put_le16(UAP_PROTO_WPA2, &pwk[0]);
        pwk[2] = UAP_CIPHER_CCMP;
        pwk[3] = 0U;
        pos += tlv_put(&req[pos], TLV_TYPE_PWK_CIPHER, pwk, sizeof(pwk));

        uint8_t gwk[2] = {UAP_CIPHER_CCMP, 0U};
        pos += tlv_put(&req[pos], TLV_TYPE_GWK_CIPHER, gwk, sizeof(gwk));

        pos += tlv_put(&req[pos], TLV_TYPE_PASSPHRASE, psk, (uint16_t)psk_len);
    }

    int rc = wifi_sdio_exec_cmd(SD8801_BSS_TYPE_UAP, HOSTCMD_CMD_UAP_SYS_CONFIG,
                                req, pos, NULL, 0U, NULL, 2000U);
    if (rc != 0) {
        LOG_ERR("UAP_SYS_CONFIG failed (%d)", rc);
        return rc;
    }

    rc = wifi_sdio_exec_cmd(SD8801_BSS_TYPE_UAP, HOSTCMD_CMD_UAP_BSS_START,
                            NULL, 0U, NULL, 0U, NULL, 3000U);
    if (rc != 0) {
        LOG_ERR("UAP_BSS_START failed (%d)", rc);
        return rc;
    }

    return 0;
}

int wifi_cmd_uap_stop(void) {
    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_UAP, HOSTCMD_CMD_UAP_BSS_STOP,
                              NULL, 0U, NULL, 0U, NULL, 2000U);
}

#define TLV_TYPE_AUTO_DS_PARAM 0x0171U
#define TLV_TYPE_PS_PARAM 0x0172U

int wifi_cmd_ps_set_auto_ds(bool enable, uint16_t idle_timeout_ms) {
    uint8_t req[16];
    size_t pos = 0U;

    sys_put_le16(enable ? SD8801_PS_ACT_EN_AUTO_PS : SD8801_PS_ACT_DIS_AUTO_PS,
                 &req[pos]);
    pos += 2U;
    sys_put_le16(SD8801_PS_BITMAP_AUTO_DS, &req[pos]);
    pos += 2U;

    if (enable) {
        uint8_t ds_val[2];
        sys_put_le16(idle_timeout_ms, ds_val);
        pos +=
            tlv_put(&req[pos], TLV_TYPE_AUTO_DS_PARAM, ds_val, sizeof(ds_val));
    }

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA,
                              HOSTCMD_CMD_802_11_PS_MODE_ENH, req, pos, NULL,
                              0U, NULL, 2000U);
}

int wifi_cmd_ps_set_ieee(bool enable, uint16_t dtims, uint16_t delay_to_ps_ms) {
    uint8_t req[32];
    size_t pos = 0U;

    sys_put_le16(enable ? SD8801_PS_ACT_EN_AUTO_PS : SD8801_PS_ACT_DIS_AUTO_PS,
                 &req[pos]);
    pos += 2U;
    sys_put_le16(SD8801_PS_BITMAP_STA_PS, &req[pos]);
    pos += 2U;

    if (enable) {
        uint8_t ps_body[14];
        /* null_pkt_interval=0, multiple_dtims, bcn_miss_timeout=30,
         * local_listen_interval=0, adhoc_wake_period=0, mode=1 (auto),
         * delay_to_ps
         */
        sys_put_le16(0U, &ps_body[0]);
        sys_put_le16((dtims == 0U) ? 1U : dtims, &ps_body[2]);
        sys_put_le16(30U, &ps_body[4]);
        sys_put_le16(0U, &ps_body[6]);
        sys_put_le16(0U, &ps_body[8]);
        sys_put_le16(1U, &ps_body[10]);
        sys_put_le16(delay_to_ps_ms, &ps_body[12]);
        pos += tlv_put(&req[pos], TLV_TYPE_PS_PARAM, ps_body, sizeof(ps_body));
    }

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA,
                              HOSTCMD_CMD_802_11_PS_MODE_ENH, req, pos, NULL,
                              0U, NULL, 2000U);
}

int wifi_cmd_hs_configure(uint32_t conditions, uint8_t gpio, uint8_t gap) {
    uint8_t req[8];
    sys_put_le16(SD8801_HS_ACT_CONFIGURE, &req[0]);
    sys_put_le32(conditions, &req[2]);
    req[6] = gpio;
    req[7] = gap;

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA,
                              HOSTCMD_CMD_802_11_HS_CFG_ENH, req, sizeof(req),
                              NULL, 0U, NULL, 2000U);
}

int wifi_cmd_hs_activate(void) {
    uint8_t req[4];
    sys_put_le16(SD8801_HS_ACT_ACTIVATE, &req[0]);
    sys_put_le16(1U, &req[2]); /* resp_ctrl = RESP_NEEDED */

    return wifi_sdio_exec_cmd(SD8801_BSS_TYPE_STA,
                              HOSTCMD_CMD_802_11_HS_CFG_ENH, req, sizeof(req),
                              NULL, 0U, NULL, 2000U);
}
