#ifndef DRIVERS_WIFI_MW320_WIFI_MW320_SDIO_H_
#define DRIVERS_WIFI_MW320_WIFI_MW320_SDIO_H_

#include <drivers/wifi/wifi_mw320.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>

#ifndef CONFIG_WIFI_LOG_LEVEL
#define CONFIG_WIFI_LOG_LEVEL CONFIG_LOG_DEFAULT_LEVEL
#endif

#ifndef CONFIG_WIFI_MW320_RX_STACK_SIZE
#define CONFIG_WIFI_MW320_RX_STACK_SIZE 2560
#endif

#ifndef CONFIG_WIFI_MW320_RX_PRIORITY
#define CONFIG_WIFI_MW320_RX_PRIORITY 5
#endif

/* SDIO CCCR / FBR registers (Function 0) */
#define SDIO_CCCR_IO_ENABLE 0x02U
#define SDIO_CCCR_IO_READY 0x03U
#define SDIO_CCCR_INT_ENABLE 0x04U
#define SDIO_CCCR_BUS_IF_CTRL 0x07U
#define SDIO_CCCR_HIGH_SPEED 0x13U

/* Marvell SD8801 Function 1 registers */
#define SD8801_HOST_TO_CARD_EVENT_REG 0x00U
#define SD8801_HOST_TERM_CMD53 BIT(2)
#define SD8801_HOST_POWER_UP BIT(1)
#define SD8801_HOST_POWER_DOWN BIT(0)

#define SD8801_HOST_INT_RSR_REG 0x01U
#define SD8801_HOST_INT_RSR_MASK 0x3FU

#define SD8801_HOST_INT_MASK_REG 0x02U
#define SD8801_UP_LD_HOST_INT_MASK BIT(0)
#define SD8801_DN_LD_HOST_INT_MASK BIT(1)
#define SD8801_HIM_ENABLE \
    (SD8801_UP_LD_HOST_INT_MASK | SD8801_DN_LD_HOST_INT_MASK)

#define SD8801_HOST_INT_STATUS_REG 0x03U
#define SD8801_UP_LD_HOST_INT_STATUS BIT(0)
#define SD8801_DN_LD_HOST_INT_STATUS BIT(1)

#define SD8801_RD_BITMAP_L 0x04U
#define SD8801_RD_BITMAP_U 0x05U
#define SD8801_WR_BITMAP_L 0x06U
#define SD8801_WR_BITMAP_U 0x07U
#define SD8801_RD_LEN_P0_L 0x08U
#define SD8801_RD_LEN_P0_U 0x09U

#define SD8801_HOST_RESTART_REG 0x28U
#define SD8801_DN_LD_CRC_ERR BIT(2)

#define SD8801_CARD_TO_HOST_EVENT_REG 0x30U
#define SD8801_CARD_IO_READY BIT(3)
#define SD8801_CIS_CARD_RDY BIT(2)
#define SD8801_UP_LD_CARD_RDY BIT(1)
#define SD8801_DN_LD_CARD_RDY BIT(0)

#define SD8801_READ_BASE_0_REG 0x40U
#define SD8801_READ_BASE_1_REG 0x41U

#define SD8801_CARD_REVISION_REG 0x5CU
#define SD8801_CARD_FW_STATUS0_REG 0x60U
#define SD8801_CARD_FW_STATUS1_REG 0x61U
#define SD8801_FIRMWARE_READY 0xFEDCU

/* SD8801 32-bit scratch upload length registers (0x64..0x67); OCR is 0x68..0x6A
 */
#define SD8801_SCRATCH_RD_LEN_0_REG 0x64U
#define SD8801_CARD_OCR_0_REG 0x68U
#define SD8801_CARD_MISC_CFG_REG 0x6CU
#define SD8801_AUTO_RE_ENABLE_INT BIT(4)

#define SD8801_IO_PORT_0_REG 0x78U
#define SD8801_IO_PORT_1_REG 0x79U
#define SD8801_IO_PORT_2_REG 0x7AU

#define SD8801_SDIO_BLOCK_SIZE 256U
#define SD8801_MAX_MP_REGS 64U
#define SD8801_MAX_PORT 16U
#define SD8801_CTRL_PORT 0U
#define SD8801_CTRL_PORT_MASK 0x0001U
#define SD8801_DATA_PORT_MASK 0xFFFEU

/* Marvell SDIO packet header (4 bytes: le16 size, le16 type) */
#define SD8801_INTF_HDR_LEN 4U
#define SD8801_PKT_TYPE_DATA 0U
#define SD8801_PKT_TYPE_CMD 1U
#define SD8801_PKT_TYPE_EVENT 3U

/* BSS types used in TxPD, RxPD, and HostCmd seq_num[15:12] */
#define SD8801_BSS_TYPE_STA 0U
#define SD8801_BSS_TYPE_UAP 1U

/* TxPD descriptor size (22 bytes for both STA and uAP on SD8801) */
#define SD8801_TXPD_LEN 22U

typedef void (*wifi_sdio_rx_data_cb_t)(const uint8_t* rxpd_buf, size_t len,
                                       void* user_data);
typedef void (*wifi_sdio_event_cb_t)(const uint8_t* evt_buf, size_t len,
                                     void* user_data);

int wifi_sdio_bus_init(const struct device* sdhc_dev,
                       wifi_sdio_rx_data_cb_t rx_cb,
                       wifi_sdio_event_cb_t evt_cb, void* cb_user_data);

void wifi_sdio_bus_shutdown(void);

int wifi_sdio_download_firmware(wifi_mw320_fw_read_cb_t read_cb,
                                size_t max_size, void* user_data,
                                bool* was_already_ready);

void wifi_sdio_set_mp_end_port(uint16_t end_port);

int wifi_sdio_exec_cmd(uint8_t bss_type, uint16_t cmd_id,
                       const uint8_t* req_body, size_t req_body_len,
                       uint8_t* resp_body, size_t resp_body_max,
                       size_t* resp_body_len, uint32_t timeout_ms);

int wifi_sdio_send_data(uint8_t bss_type, const uint8_t* eth_frame,
                        size_t frame_len);

int wifi_sdio_wakeup_card(void);

void wifi_sdio_get_ps_stats(uint32_t* sleep_cnt, uint32_t* awake_cnt,
                            bool* sleeping);

#endif /* DRIVERS_WIFI_MW320_WIFI_MW320_SDIO_H_ */
