#ifndef DRIVERS_WIFI_MW320_WIFI_MW320_CMD_H_
#define DRIVERS_WIFI_MW320_WIFI_MW320_CMD_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/net/wifi.h>

/* Marvell SD8801 HostCmd IDs */
#define HOSTCMD_CMD_GET_HW_SPEC 0x0003U
#define HOSTCMD_CMD_802_11_SCAN 0x0006U
#define HOSTCMD_CMD_MAC_MULTICAST_ADR 0x0010U
#define HOSTCMD_CMD_802_11_ASSOCIATE 0x0012U
#define HOSTCMD_CMD_802_11_DEAUTHENTICATE 0x0024U
#define HOSTCMD_CMD_MAC_CONTROL 0x0028U
#define HOSTCMD_CMD_802_11_MAC_ADDRESS 0x004DU
#define HOSTCMD_CMD_VERSION_EXT 0x0097U
#define HOSTCMD_CMD_FUNC_INIT 0x00A9U
#define HOSTCMD_CMD_FUNC_SHUTDOWN 0x00AAU
#define HOSTCMD_CMD_UAP_SYS_CONFIG 0x00B0U
#define HOSTCMD_CMD_UAP_BSS_START 0x00B1U
#define HOSTCMD_CMD_UAP_BSS_STOP 0x00B2U
#define HOSTCMD_CMD_SUPPLICANT_PMK 0x00C4U
#define HOSTCMD_CMD_11N_CFG 0x00CDU
#define HOSTCMD_CMD_11N_ADDBA_RSP 0x00CFU
#define HOSTCMD_CMD_AMSDU_AGGR_CTRL 0x00DFU
#define HOSTCMD_CMD_802_11_PS_MODE_ENH 0x00E4U
#define HOSTCMD_CMD_802_11_HS_CFG_ENH 0x00E5U

/* Enhanced PS actions & bitmaps */
#define SD8801_PS_ACT_GET_PS 0x0000U
#define SD8801_PS_ACT_SLEEP_CONFIRM 0x0005U
#define SD8801_PS_ACT_DIS_AUTO_PS 0x00FEU
#define SD8801_PS_ACT_EN_AUTO_PS 0x00FFU
#define SD8801_PS_BITMAP_AUTO_DS 0x0001U
#define SD8801_PS_BITMAP_STA_PS 0x0010U
#define SD8801_HS_ACT_CONFIGURE 0x0001U
#define SD8801_HS_ACT_ACTIVATE 0x0002U

/* Firmware async Event IDs (MLAN_TYPE_EVENT) */
#define SD8801_EVENT_LINK_LOST 0x0003U
#define SD8801_EVENT_DEAUTHENTICATED 0x0008U
#define SD8801_EVENT_DISASSOCIATED 0x0009U
#define SD8801_EVENT_PS_AWAKE 0x000AU
#define SD8801_EVENT_PS_SLEEP 0x000BU
#define SD8801_EVENT_PORT_RELEASE 0x002BU
#define SD8801_EVENT_UAP_STA_DEAUTH 0x002CU
#define SD8801_EVENT_UAP_STA_ASSOC 0x002DU
#define SD8801_EVENT_UAP_BSS_START 0x002EU
#define SD8801_EVENT_UAP_BSS_IDLE 0x0043U
#define SD8801_EVENT_UAP_BSS_ACTIVE 0x0044U
#define SD8801_EVENT_HS_ACT_REQ 0x0047U
#define SD8801_EVENT_ADDBA 0x0033U

/* Special RxPD rx_pkt_type values */
#define SD8801_RX_PKT_TYPE_MGMT 0xE5U
#define SD8801_RX_PKT_TYPE_AMSDU 0xE6U
#define SD8801_RX_PKT_TYPE_BAR 0xE7U
#define SD8801_RX_PKT_TYPE_DEBUG 0xEFU

#define WIFI_MW320_MAX_MCAST_ADDRS 32U
#define WIFI_MW320_MAX_RATES 16U
#define WIFI_MW320_MAX_IE_LEN 64U
#define WIFI_MW320_VER_STR_MAX 64U

struct wifi_mw320_bss_desc {
    uint8_t bssid[6];
    uint8_t ssid[WIFI_SSID_MAX_LEN];
    uint8_t ssid_len;
    uint8_t channel;
    int8_t rssi;
    uint16_t beacon_period;
    uint16_t cap_info;
    uint8_t rates[WIFI_MW320_MAX_RATES];
    uint8_t rates_len;
    /* Raw IE payloads (excluding 2-byte [id, len] header) from AP beacon */
    uint8_t rsn_ie[WIFI_MW320_MAX_IE_LEN];
    uint8_t rsn_ie_len;
    uint8_t wpa_ie[WIFI_MW320_MAX_IE_LEN];
    uint8_t wpa_ie_len;
    uint8_t ht_cap_ie[26];
    bool has_ht_cap;
    bool has_ht_info;
    uint8_t ht_info_ie[22];
    bool has_wmm;
    bool privacy;
};

struct wifi_mw320_addba_req {
    uint8_t peer_mac[6];
    uint8_t dialog_token;
    uint16_t block_ack_param_set;
    uint16_t block_ack_tmo;
    uint16_t ssn;
};

typedef void (*wifi_mw320_bss_cb_t)(const struct wifi_mw320_bss_desc* bss,
                                    void* user_data);

int wifi_cmd_init_firmware(bool warm_reset, uint8_t mac_out[6],
                           char fw_ver_out[WIFI_MW320_VER_STR_MAX]);

int wifi_cmd_set_mcast_filter(const uint8_t (*addrs)[6], size_t count);

int wifi_cmd_scan_channels(const uint8_t* channels, size_t num_channels,
                           const uint8_t* ssid, size_t ssid_len,
                           wifi_mw320_bss_cb_t cb, void* user_data);

int wifi_cmd_find_bss(const uint8_t* ssid, size_t ssid_len, uint8_t channel,
                      struct wifi_mw320_bss_desc* best_out);

int wifi_cmd_supplicant_clear_psk(const uint8_t* ssid, size_t ssid_len);

int wifi_cmd_supplicant_set_psk(const uint8_t* ssid, size_t ssid_len,
                                const uint8_t* psk, size_t psk_len,
                                bool is_sae);

int wifi_cmd_associate(const struct wifi_mw320_bss_desc* bss,
                       enum wifi_security_type security);

int wifi_cmd_deauthenticate(const uint8_t bssid[6]);

int wifi_cmd_decline_addba(const struct wifi_mw320_addba_req* req);

int wifi_cmd_uap_start(const uint8_t* ssid, size_t ssid_len, uint8_t channel,
                       enum wifi_security_type security, const uint8_t* psk,
                       size_t psk_len);

int wifi_cmd_uap_stop(void);

int wifi_cmd_ps_set_auto_ds(bool enable, uint16_t idle_timeout_ms);

int wifi_cmd_ps_set_ieee(bool enable, uint16_t dtims, uint16_t delay_to_ps_ms);

int wifi_cmd_hs_configure(uint32_t conditions, uint8_t gpio, uint8_t gap);

int wifi_cmd_hs_activate(void);

#endif /* DRIVERS_WIFI_MW320_WIFI_MW320_CMD_H_ */
