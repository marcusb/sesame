#include "wifi_mw320_sdio.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/policy.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "pmu_mw320.h"
#include "wifi_mw320_cmd.h"

LOG_MODULE_REGISTER(wifi_mw320_sdio, CONFIG_WIFI_LOG_LEVEL);

#define MW320_WIFIWKUP_IRQN 62

/* 'WLFW' flash wrapper header magic (little-endian) or raw helper cmd 1 */
#define WLAN_FW_MAGIC_WLFW 0x57464C57UL
#define WLAN_FW_MAGIC_RAW_HELPER 0x00000001UL
#define WLAN_FW_WLFW_HDR_LEN 8U

#define HOSTCMD_HDR_LEN 8U
#define HOSTCMD_RESP_BIT 0x8000U
#define HOSTCMD_ID_MASK 0x0FFFU

#define SDIO_CMD_BUF_SIZE 1024U
#define SDIO_DATA_TX_BUF_SIZE 2048U
#define SDIO_RX_BUF_SIZE 2560U
#define MAX_FW_CRC_RETRIES 3U

static const struct device* g_sdhc_dev;
static wifi_sdio_rx_data_cb_t g_rx_data_cb;
static wifi_sdio_event_cb_t g_event_cb;
static void* g_cb_user_data;

static struct k_mutex sdio_bus_lock;
static struct k_mutex cmd_lock;
static struct k_mutex data_tx_lock;
static struct k_mutex cmd_wait_lock;
static struct k_mutex ps_lock;

static struct k_sem sdio_int_sem;
static struct k_sem cmd_resp_sem;
static struct k_sem tx_port_sem;

static uint32_t card_ioport;
static uint16_t mp_end_port = 16U;
static uint16_t mp_wr_bitmap;
static uint8_t curr_wr_port = 1U;
static uint8_t curr_rd_port = 1U;
static uint8_t cmd_seq_num;
static bool rx_thread_started;
static bool wifi_wkup_irq_connected;
static volatile bool sdio_bus_active;
static volatile bool card_sleeping;
static uint32_t ps_sleep_count;
static uint32_t ps_awake_count;
#if defined(CONFIG_PM)
static bool sdio_pm_locked;
#endif

static void sdio_pm_lock_acquire(void);
static void sdio_pm_lock_release(void);

/* Pending synchronous HostCmd waiter state (protected by cmd_wait_lock) */
static struct {
    bool active;
    uint16_t expected_cmd;
    uint16_t resp_result;
    uint8_t* resp_buf;
    size_t resp_max;
    size_t resp_len;
} cmd_waiter;

static uint8_t sdio_cmd_buf[SDIO_CMD_BUF_SIZE] __aligned(4);
static uint8_t sdio_data_tx_buf[SDIO_DATA_TX_BUF_SIZE] __aligned(4);
static uint8_t sdio_rx_buf[SDIO_RX_BUF_SIZE] __aligned(4);
static uint8_t sdio_mp_regs[SD8801_MAX_MP_REGS] __aligned(4);

K_THREAD_STACK_DEFINE(sdio_rx_stack, CONFIG_WIFI_MW320_RX_STACK_SIZE);
static struct k_thread sdio_rx_thread_data;

static uint32_t sdio_cmd52_arg(bool write, uint32_t fn, uint32_t addr,
                               uint8_t data, bool raw) {
    uint32_t arg = ((fn & 0x7U) << 28U) | ((addr & 0x1FFFFU) << 9U);
    if (write) {
        arg |= BIT(31) | data;
        if (raw) {
            arg |= BIT(27);
        }
    }
    return arg;
}

static int sdio_cmd52(bool write, uint32_t fn, uint32_t addr, uint8_t data,
                      bool raw, uint8_t* out_val) {
    struct sdhc_command cmd = {
        .opcode = SDIO_RW_DIRECT,
        .arg = sdio_cmd52_arg(write, fn, addr, data, raw),
        .response_type = SD_RSP_TYPE_R5,
        .timeout_ms = 2000,
    };

    k_mutex_lock(&sdio_bus_lock, K_FOREVER);
    int rc = sdhc_request(g_sdhc_dev, &cmd, NULL);
    k_mutex_unlock(&sdio_bus_lock);

    if (rc != 0) {
        return rc;
    }

    if (out_val != NULL) {
        *out_val = (uint8_t)(cmd.response[0] & 0xFFU);
    }
    return 0;
}

static int sdio_cmd52_read(uint32_t fn, uint32_t addr, uint8_t* val) {
    return sdio_cmd52(false, fn, addr, 0U, false, val);
}

static int sdio_cmd52_write(uint32_t fn, uint32_t addr, uint8_t val) {
    return sdio_cmd52(true, fn, addr, val, true, NULL);
}

static int sdio_cmd53(bool write, uint32_t fn, uint32_t addr, uint32_t bcnt,
                      uint32_t bsize, uint8_t* buf) {
    bool block_mode = (bcnt > 1U);
    uint32_t count = block_mode ? bcnt : (bsize & 0x1FFU);

    uint32_t arg =
        ((fn & 0x7U) << 28U) | ((addr & 0x1FFFFU) << 9U) | (count & 0x1FFU);
    if (write) {
        arg |= BIT(31);
    }
    if (block_mode) {
        arg |= BIT(27);
    }

    struct sdhc_command cmd = {
        .opcode = SDIO_RW_EXTENDED,
        .arg = arg,
        .response_type = SD_RSP_TYPE_R5,
        .timeout_ms = 2000,
    };

    struct sdhc_data data = {
        .block_size = bsize,
        .blocks = block_mode ? bcnt : 1U,
        .data = buf,
        .timeout_ms = 2000,
    };

    k_mutex_lock(&sdio_bus_lock, K_FOREVER);
    int rc = sdhc_request(g_sdhc_dev, &cmd, &data);
    k_mutex_unlock(&sdio_bus_lock);

    return rc;
}

/* Match SD8801/sdhc_mw320 CMD53 framing: byte-mode up to 512B, 256B blocks
 * >512B */
static void sdio_calc_write_params(size_t len, uint32_t* tx_blocks,
                                   uint32_t* blk_size) {
    uint32_t blocks = (uint32_t)((len + SD8801_SDIO_BLOCK_SIZE - 1U) /
                                 SD8801_SDIO_BLOCK_SIZE);
    if (blocks == 0U) {
        blocks = 1U;
    }

    if (len > 512U) {
        *tx_blocks = blocks;
        *blk_size = SD8801_SDIO_BLOCK_SIZE;
    } else {
        *tx_blocks = 1U;
        *blk_size = blocks * SD8801_SDIO_BLOCK_SIZE;
    }
}

static int sdio_set_block_size(uint32_t fn, uint16_t blk_size) {
    uint32_t base = (fn * 0x100U) + 0x10U;
    int rc =
        sdio_cmd52(true, 0U, base, (uint8_t)(blk_size & 0xFFU), false, NULL);
    if (rc != 0) {
        return rc;
    }
    return sdio_cmd52(true, 0U, base + 1U, (uint8_t)((blk_size >> 8U) & 0xFFU),
                      false, NULL);
}

static int sdio_read_fw_status(uint16_t* status) {
    uint8_t s0 = 0U;
    uint8_t s1 = 0U;

    int rc = sdio_cmd52_read(1U, SD8801_CARD_FW_STATUS0_REG, &s0);
    if (rc != 0) {
        return rc;
    }
    rc = sdio_cmd52_read(1U, SD8801_CARD_FW_STATUS1_REG, &s1);
    if (rc != 0) {
        return rc;
    }

    *status = (uint16_t)(((uint16_t)s1 << 8U) | s0);
    return 0;
}

static int sdio_poll_card_status(uint8_t mask, uint32_t max_tries) {
    uint8_t reg = 0U;
    for (uint32_t i = 0U; i < max_tries; i++) {
        int rc = sdio_cmd52_read(1U, SD8801_CARD_TO_HOST_EVENT_REG, &reg);
        if (rc != 0) {
            return rc;
        }
        if ((reg & mask) == mask) {
            return 0;
        }
        k_msleep(1);
    }
    return -ETIMEDOUT;
}

static void sdio_card_int_cb(const struct device* dev, int reason,
                             const void* user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    if ((reason & SDHC_INT_SDIO) != 0) {
        (void)sdhc_disable_interrupt(g_sdhc_dev, SDHC_INT_SDIO);
        k_sem_give(&sdio_int_sem);
    }
}

static void sdio_arm_card_interrupt(void) {
    (void)sdhc_enable_interrupt(g_sdhc_dev, sdio_card_int_cb, SDHC_INT_SDIO,
                                NULL);
}

static int sdio_refresh_mp_regs(uint8_t* ireg_out, uint16_t* rd_bitmap_out) {
    int rc = sdio_cmd53(false, 1U, 0U, 1U, SD8801_MAX_MP_REGS, sdio_mp_regs);
    if (rc != 0) {
        return rc;
    }

    uint16_t wr_bmap =
        (uint16_t)(((uint16_t)sdio_mp_regs[SD8801_WR_BITMAP_U] << 8U) |
                   sdio_mp_regs[SD8801_WR_BITMAP_L]);
    uint16_t rd_bmap =
        (uint16_t)(((uint16_t)sdio_mp_regs[SD8801_RD_BITMAP_U] << 8U) |
                   sdio_mp_regs[SD8801_RD_BITMAP_L]);
    uint8_t ireg = sdio_mp_regs[SD8801_HOST_INT_STATUS_REG];

    k_mutex_lock(&sdio_bus_lock, K_FOREVER);
    mp_wr_bitmap = wr_bmap;
    k_mutex_unlock(&sdio_bus_lock);

    if ((wr_bmap & SD8801_DATA_PORT_MASK) != 0U) {
        k_sem_give(&tx_port_sem);
    }

    if (ireg_out != NULL) {
        *ireg_out = ireg;
    }
    if (rd_bitmap_out != NULL) {
        *rd_bitmap_out = rd_bmap;
    }
    return 0;
}

static void wifi_wkup_isr(const void* arg) {
    ARG_UNUSED(arg);
    pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_WLAN);
    pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_WLAN, false);
    k_sem_give(&sdio_int_sem);
}

static void sdio_send_sleep_confirm_and_power_down(void) {
    if (k_mutex_lock(&cmd_lock, K_NO_WAIT) != 0) {
        return;
    }
    if (k_mutex_lock(&data_tx_lock, K_NO_WAIT) != 0) {
        k_mutex_unlock(&cmd_lock);
        return;
    }

    k_mutex_lock(&ps_lock, K_FOREVER);
    if (!card_sleeping && sdio_bus_active) {
        /* 4-byte SDIO header + 8-byte HostCmd header + 4-byte SLEEP_CONFIRM */
        uint8_t cfm[16] = {0};
        sys_put_le16((uint16_t)sizeof(cfm), &cfm[0]);
        sys_put_le16(SD8801_PKT_TYPE_CMD, &cfm[2]);
        sys_put_le16(HOSTCMD_CMD_802_11_PS_MODE_ENH, &cfm[4]);
        sys_put_le16(12U, &cfm[6]);
        sys_put_le16(0U, &cfm[8]);
        sys_put_le16(0U, &cfm[10]);
        sys_put_le16(SD8801_PS_ACT_SLEEP_CONFIRM, &cfm[12]);
        sys_put_le16(0U, &cfm[14]); /* resp_ctrl = RESP_NOT_NEEDED */

        int rc = sdio_cmd53(true, 1U, card_ioport + SD8801_CTRL_PORT, 1U,
                            sizeof(cfm), cfm);
        if (rc == 0) {
            (void)sdio_cmd52_write(1U, SD8801_HOST_TO_CARD_EVENT_REG,
                                   SD8801_HOST_POWER_DOWN);
            card_sleeping = true;
            ps_sleep_count++;
            pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_WLAN);
            pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_WLAN, true);
            sdio_pm_lock_release();
        }
    }
    k_mutex_unlock(&ps_lock);

    k_mutex_unlock(&data_tx_lock);
    k_mutex_unlock(&cmd_lock);
}

int wifi_sdio_wakeup_card(void) {
    if (!card_sleeping) {
        return 0;
    }

    k_mutex_lock(&ps_lock, K_FOREVER);
    if (!card_sleeping) {
        k_mutex_unlock(&ps_lock);
        return 0;
    }

    sdio_pm_lock_acquire();
    pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_WLAN, false);
    pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_WLAN);

    pmu_mw320_wlan_wakeup_pulse();
    int rc = sdio_cmd52_write(1U, SD8801_HOST_TO_CARD_EVENT_REG,
                              SD8801_HOST_POWER_UP);
    if (rc == 0) {
        rc = sdio_poll_card_status(SD8801_DN_LD_CARD_RDY, 50U);
    }

    card_sleeping = false;
    k_mutex_unlock(&ps_lock);

    k_sem_give(&sdio_int_sem);
    return rc;
}

void wifi_sdio_get_ps_stats(uint32_t* sleep_cnt, uint32_t* awake_cnt,
                            bool* sleeping) {
    if (sleep_cnt != NULL) {
        *sleep_cnt = ps_sleep_count;
    }
    if (awake_cnt != NULL) {
        *awake_cnt = ps_awake_count;
    }
    if (sleeping != NULL) {
        *sleeping = card_sleeping;
    }
}

static void sdio_handle_ctrl_packet(const uint8_t* buf, size_t total_read) {
    if (total_read < (SD8801_INTF_HDR_LEN + 4U)) {
        return;
    }

    uint16_t pkt_len = sys_get_le16(&buf[0]);
    uint16_t pkt_type = sys_get_le16(&buf[2]);

    if (pkt_len < SD8801_INTF_HDR_LEN || pkt_len > total_read) {
        LOG_WRN("Invalid SDIO ctrl packet length %u (read %zu)", pkt_len,
                total_read);
        return;
    }

    if (pkt_type == SD8801_PKT_TYPE_EVENT) {
        uint32_t event_id = sys_get_le32(&buf[SD8801_INTF_HDR_LEN]) & 0xFFFFU;
        if (event_id == SD8801_EVENT_PS_SLEEP) {
            sdio_send_sleep_confirm_and_power_down();
            return;
        }
        if (event_id == SD8801_EVENT_PS_AWAKE) {
            card_sleeping = false;
            sdio_pm_lock_acquire();
            ps_awake_count++;
            return;
        }
        if (g_event_cb != NULL) {
            g_event_cb(buf + SD8801_INTF_HDR_LEN, pkt_len - SD8801_INTF_HDR_LEN,
                       g_cb_user_data);
        }
        return;
    }

    if (pkt_type != SD8801_PKT_TYPE_CMD ||
        pkt_len < (SD8801_INTF_HDR_LEN + HOSTCMD_HDR_LEN)) {
        LOG_WRN("Unexpected packet on ctrl port (type=%u len=%u)", pkt_type,
                pkt_len);
        return;
    }

    uint16_t resp_cmd = sys_get_le16(&buf[4]);
    uint16_t resp_size = sys_get_le16(&buf[6]);
    uint16_t resp_result = sys_get_le16(&buf[10]);
    uint16_t cmd_id = resp_cmd & HOSTCMD_ID_MASK;

    k_mutex_lock(&cmd_wait_lock, K_FOREVER);
    if (cmd_waiter.active && cmd_waiter.expected_cmd == cmd_id) {
        cmd_waiter.resp_result =
            ((resp_cmd & HOSTCMD_RESP_BIT) != 0U) ? resp_result : 0xFFFFU;
        size_t body_len = 0U;
        if (resp_size >= HOSTCMD_HDR_LEN &&
            (SD8801_INTF_HDR_LEN + resp_size) <= total_read) {
            body_len = (size_t)resp_size - HOSTCMD_HDR_LEN;
        }
        cmd_waiter.resp_len = body_len;
        if (cmd_waiter.resp_buf != NULL && cmd_waiter.resp_max > 0U &&
            body_len > 0U) {
            size_t copy_len = MIN(body_len, cmd_waiter.resp_max);
            memcpy(cmd_waiter.resp_buf,
                   &buf[SD8801_INTF_HDR_LEN + HOSTCMD_HDR_LEN], copy_len);
        }
        cmd_waiter.active = false;
        k_sem_give(&cmd_resp_sem);
    } else {
        LOG_DBG("Unmatched HostCmd resp 0x%04x (result=0x%04x)", resp_cmd,
                resp_result);
    }
    k_mutex_unlock(&cmd_wait_lock);
}

static int sdio_read_port(uint8_t port, uint16_t rx_len, size_t* padded_out) {
    if (rx_len == 0U) {
        return -EINVAL;
    }

    uint32_t rx_blocks =
        (rx_len + SD8801_SDIO_BLOCK_SIZE - 1U) / SD8801_SDIO_BLOCK_SIZE;
    size_t padded = (size_t)rx_blocks * SD8801_SDIO_BLOCK_SIZE;
    if (padded > sizeof(sdio_rx_buf)) {
        LOG_ERR("SDIO RX port %u packet too large (%u bytes, padded %zu)", port,
                rx_len, padded);
        /* Terminate oversized CMD53 cleanly if needed */
        (void)sdio_cmd52_write(1U, SD8801_HOST_TO_CARD_EVENT_REG,
                               SD8801_HOST_TERM_CMD53);
        return -EMSGSIZE;
    }

    int rc = sdio_cmd53(false, 1U, card_ioport + port, rx_blocks,
                        SD8801_SDIO_BLOCK_SIZE, sdio_rx_buf);
    if (rc != 0) {
        LOG_ERR("SDIO CMD53 read failed on port %u (%d)", port, rc);
        (void)sdio_cmd52_write(1U, SD8801_HOST_TO_CARD_EVENT_REG,
                               SD8801_HOST_TERM_CMD53);
        return rc;
    }

    *padded_out = padded;
    return 0;
}

static void sdio_rx_thread_fn(void* p1, void* p2, void* p3) {
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    while (true) {
        if (!sdio_bus_active) {
            (void)k_sem_take(&sdio_int_sem, K_FOREVER);
            if (!sdio_bus_active) {
                continue;
            }
        } else if (card_sleeping) {
            (void)k_sem_take(&sdio_int_sem, K_FOREVER);
            if (!sdio_bus_active) {
                continue;
            }
            if (card_sleeping) {
                (void)wifi_sdio_wakeup_card();
            }
        } else {
            bool cmd_inflight;
            k_mutex_lock(&cmd_wait_lock, K_FOREVER);
            cmd_inflight = cmd_waiter.active;
            k_mutex_unlock(&cmd_wait_lock);

            (void)k_sem_take(&sdio_int_sem,
                             cmd_inflight ? K_MSEC(20) : K_MSEC(250));
            if (!sdio_bus_active) {
                continue;
            }
            if (card_sleeping) {
                (void)wifi_sdio_wakeup_card();
            }
        }

        uint32_t desync_retries = 0U;
        while (!card_sleeping) {
            uint8_t ireg = 0U;
            uint16_t rd_bitmap = 0U;
            if (sdio_refresh_mp_regs(&ireg, &rd_bitmap) != 0) {
                break;
            }

            if (rd_bitmap == 0U &&
                (ireg & (SD8801_UP_LD_HOST_INT_STATUS |
                         SD8801_DN_LD_HOST_INT_STATUS)) == 0U) {
                break;
            }

            bool did_work = false;

            /* 1. Service Port 0 (HostCmd responses and async events) */
            if ((rd_bitmap & SD8801_CTRL_PORT_MASK) != 0U) {
                uint16_t rx_len =
                    (uint16_t)(((uint16_t)sdio_mp_regs[SD8801_RD_LEN_P0_U]
                                << 8U) |
                               sdio_mp_regs[SD8801_RD_LEN_P0_L]);
                size_t padded = 0U;
                if (rx_len > 0U &&
                    sdio_read_port(SD8801_CTRL_PORT, rx_len, &padded) == 0) {
                    sdio_handle_ctrl_packet(sdio_rx_buf, padded);
                    did_work = true;
                }
            }

            /* 2. Service Data Ports (1 .. SD8801_MAX_PORT-1) in strict ring
             * order */
            uint16_t data_bmap = rd_bitmap & SD8801_DATA_PORT_MASK;
            while ((data_bmap & BIT(curr_rd_port)) != 0U) {
                uint8_t port = curr_rd_port;
                data_bmap &= (uint16_t)(~BIT(port));
                curr_rd_port++;
                if (curr_rd_port >= SD8801_MAX_PORT) {
                    curr_rd_port = 1U;
                }

                uint32_t off_l = SD8801_RD_LEN_P0_L + ((uint32_t)port * 2U);
                uint32_t off_u = SD8801_RD_LEN_P0_U + ((uint32_t)port * 2U);
                uint16_t rx_len =
                    (uint16_t)(((uint16_t)sdio_mp_regs[off_u] << 8U) |
                               sdio_mp_regs[off_l]);
                size_t padded = 0U;
                if (rx_len > 0U && sdio_read_port(port, rx_len, &padded) == 0) {
                    did_work = true;
                    if (padded >= SD8801_INTF_HDR_LEN) {
                        uint16_t pkt_len = sys_get_le16(&sdio_rx_buf[0]);
                        uint16_t pkt_type = sys_get_le16(&sdio_rx_buf[2]);
                        if (pkt_len >= SD8801_INTF_HDR_LEN &&
                            pkt_len <= padded) {
                            if (pkt_type == SD8801_PKT_TYPE_DATA &&
                                g_rx_data_cb != NULL) {
                                g_rx_data_cb(sdio_rx_buf + SD8801_INTF_HDR_LEN,
                                             pkt_len - SD8801_INTF_HDR_LEN,
                                             g_cb_user_data);
                            } else if (pkt_type == SD8801_PKT_TYPE_EVENT ||
                                       pkt_type == SD8801_PKT_TYPE_CMD) {
                                sdio_handle_ctrl_packet(sdio_rx_buf, padded);
                            }
                        }
                    }
                }
            }

            if (!did_work) {
                if (data_bmap != 0U) {
                    /* Port ring temporarily ahead or out of sync; retry once,
                     * then realign curr_rd_port to next set bit in ring order.
                     */
                    desync_retries++;
                    if (desync_retries < 2U) {
                        k_msleep(1);
                        continue;
                    }
                    for (uint8_t step = 1U; step < SD8801_MAX_PORT; step++) {
                        uint8_t cand = curr_rd_port + step;
                        if (cand >= SD8801_MAX_PORT) {
                            cand = (uint8_t)(cand - SD8801_MAX_PORT + 1U);
                        }
                        if (cand >= 1U && cand < SD8801_MAX_PORT &&
                            (data_bmap & BIT(cand)) != 0U) {
                            LOG_WRN(
                                "Realigned SDIO RD port %u -> %u (bmap=0x%04x)",
                                curr_rd_port, cand, data_bmap);
                            curr_rd_port = cand;
                            desync_retries = 0U;
                            break;
                        }
                    }
                    if (desync_retries == 0U) {
                        continue;
                    }
                }
                break;
            }
            desync_retries = 0U;
        }

        if (sdio_bus_active) {
            sdio_arm_card_interrupt();
        }
    }
}

static void sdio_drain_stale_scratch(void) {
    uint8_t ev = 0U;
    if (sdio_cmd52_read(1U, SD8801_CARD_TO_HOST_EVENT_REG, &ev) != 0) {
        return;
    }
    if ((ev & SD8801_DN_LD_CARD_RDY) != 0U) {
        return;
    }
    if (sdio_poll_card_status(SD8801_UP_LD_CARD_RDY, 20U) != 0) {
        return;
    }

    uint8_t b[4] = {0};
    for (uint32_t i = 0U; i < 4U; i++) {
        (void)sdio_cmd52_read(1U, SD8801_SCRATCH_RD_LEN_0_REG + i, &b[i]);
    }
    uint32_t rd_len = sys_get_le32(b);
    if (rd_len > 0U && (rd_len * 8U) <= sizeof(sdio_rx_buf)) {
        (void)sdio_set_block_size(1U, 8U);
        (void)sdio_cmd53(false, 1U, 0x10000U, rd_len, 8U, sdio_rx_buf);
        (void)sdio_set_block_size(1U, SD8801_SDIO_BLOCK_SIZE);
    }
}

static int sdio_init_ioport(void) {
    uint8_t p0 = 0U;
    uint8_t p1 = 0U;
    uint8_t p2 = 0U;

    int rc = sdio_cmd52_read(1U, SD8801_IO_PORT_0_REG, &p0);
    if (rc != 0) {
        return rc;
    }
    rc = sdio_cmd52_read(1U, SD8801_IO_PORT_1_REG, &p1);
    if (rc != 0) {
        return rc;
    }
    rc = sdio_cmd52_read(1U, SD8801_IO_PORT_2_REG, &p2);
    if (rc != 0) {
        return rc;
    }

    card_ioport = ((uint32_t)p2 << 16U) | ((uint32_t)p1 << 8U) | p0;
    LOG_INF("SD8801 IOPORT: 0x%05x", (unsigned int)card_ioport);

    /* Configure host interrupt status to read-to-clear */
    uint8_t rsr = 0U;
    rc = sdio_cmd52_read(1U, SD8801_HOST_INT_RSR_REG, &rsr);
    if (rc != 0) {
        return rc;
    }
    rc = sdio_cmd52_write(1U, SD8801_HOST_INT_RSR_REG,
                          (uint8_t)(rsr | SD8801_HOST_INT_RSR_MASK));
    if (rc != 0) {
        return rc;
    }

    /* Configure automatic interrupt re-enable after CMD53 */
    uint8_t misc = 0U;
    rc = sdio_cmd52_read(1U, SD8801_CARD_MISC_CFG_REG, &misc);
    if (rc != 0) {
        return rc;
    }
    return sdio_cmd52_write(1U, SD8801_CARD_MISC_CFG_REG,
                            (uint8_t)(misc | SD8801_AUTO_RE_ENABLE_INT));
}

int wifi_sdio_bus_init(const struct device* sdhc_dev,
                       wifi_sdio_rx_data_cb_t rx_cb,
                       wifi_sdio_event_cb_t evt_cb, void* cb_user_data) {
    if (sdhc_dev == NULL || !device_is_ready(sdhc_dev)) {
        LOG_ERR("Parent SDHC device not ready");
        return -ENODEV;
    }

    g_sdhc_dev = sdhc_dev;
    g_rx_data_cb = rx_cb;
    g_event_cb = evt_cb;
    g_cb_user_data = cb_user_data;

    if (!rx_thread_started) {
        k_mutex_init(&sdio_bus_lock);
        k_mutex_init(&cmd_lock);
        k_mutex_init(&data_tx_lock);
        k_mutex_init(&cmd_wait_lock);
        k_mutex_init(&ps_lock);
        k_sem_init(&sdio_int_sem, 0, 1);
        k_sem_init(&cmd_resp_sem, 0, 1);
        k_sem_init(&tx_port_sem, 0, 1);
    }

    card_sleeping = false;
    if (!wifi_wkup_irq_connected) {
        wifi_wkup_irq_connected = true;
        IRQ_CONNECT(MW320_WIFIWKUP_IRQN, 3, wifi_wkup_isr, NULL, 0);
        irq_enable(MW320_WIFIWKUP_IRQN);
    }

    struct sdhc_io ios = {
        .clock = 25000000U,
        .bus_mode = SDHC_BUSMODE_PUSHPULL,
        .power_mode = SDHC_POWER_OFF,
        .bus_width = SDHC_BUS_WIDTH1BIT,
        .timing = SDHC_TIMING_LEGACY,
        .signal_voltage = SD_VOL_3_3_V,
    };
    (void)sdhc_set_io(g_sdhc_dev, &ios);
    k_msleep(5);

    if (sdhc_card_present(g_sdhc_dev) != 1) {
        LOG_ERR("SD8801 SDIO radio not detected");
        return -ENODEV;
    }

    ios.power_mode = SDHC_POWER_ON;
    int rc = sdhc_set_io(g_sdhc_dev, &ios);
    if (rc != 0) {
        return rc;
    }
    k_msleep(5);

    /* CMD5: Probe SDIO OCR and wait for IORDY */
    struct sdhc_command cmd = {
        .opcode = SDIO_SEND_OP_COND,
        .arg = 0U,
        .response_type = SD_RSP_TYPE_R4,
        .timeout_ms = 500,
    };
    rc = sdhc_request(g_sdhc_dev, &cmd, NULL);
    if (rc != 0) {
        LOG_ERR("SDIO CMD5 probe failed (%d)", rc);
        return rc;
    }

    uint32_t ocr = cmd.response[0] & 0x00FF8000U;
    if (ocr == 0U) {
        ocr = 0x00300000U;
    }

    bool iordy = false;
    for (int i = 0; i < 100; i++) {
        cmd.arg = ocr;
        rc = sdhc_request(g_sdhc_dev, &cmd, NULL);
        if (rc != 0) {
            return rc;
        }
        if ((cmd.response[0] & BIT(31)) != 0U) {
            iordy = true;
            break;
        }
        k_msleep(2);
    }
    if (!iordy) {
        LOG_ERR("SDIO CMD5 IORDY timeout");
        return -ETIMEDOUT;
    }

    /* CMD3: Query Relative Card Address */
    cmd.opcode = SD_SEND_RELATIVE_ADDR;
    cmd.arg = 0U;
    cmd.response_type = SD_RSP_TYPE_R6;
    rc = sdhc_request(g_sdhc_dev, &cmd, NULL);
    if (rc != 0) {
        LOG_ERR("SDIO CMD3 failed (%d)", rc);
        return rc;
    }
    uint32_t rca = (cmd.response[0] >> 16U) & 0xFFFFU;

    /* CMD7: Select card */
    cmd.opcode = SD_SELECT_CARD;
    cmd.arg = rca << 16U;
    cmd.response_type = SD_RSP_TYPE_R1b;
    rc = sdhc_request(g_sdhc_dev, &cmd, NULL);
    if (rc != 0) {
        LOG_ERR("SDIO CMD7 failed (%d)", rc);
        return rc;
    }

    /* Switch to 4-bit SDIO bus (CCCR 0x07) */
    uint8_t bus_ctrl = 0U;
    if (sdio_cmd52_read(0U, SDIO_CCCR_BUS_IF_CTRL, &bus_ctrl) == 0) {
        bus_ctrl = (uint8_t)((bus_ctrl & ~0x03U) | 0x02U);
        if (sdio_cmd52(true, 0U, SDIO_CCCR_BUS_IF_CTRL, bus_ctrl, false,
                       NULL) == 0) {
            ios.bus_width = SDHC_BUS_WIDTH4BIT;
            (void)sdhc_set_io(g_sdhc_dev, &ios);
        }
    }

    /* Switch to 50 MHz SDIO High-Speed if supported (CCCR 0x13 SHS bit 0) */
    uint8_t hs = 0U;
    if (sdio_cmd52_read(0U, SDIO_CCCR_HIGH_SPEED, &hs) == 0 &&
        (hs & 0x01U) != 0U) {
        if (sdio_cmd52(true, 0U, SDIO_CCCR_HIGH_SPEED, (uint8_t)(hs | 0x02U),
                       false, NULL) == 0) {
            ios.clock = 50000000U;
            ios.timing = SDHC_TIMING_HS;
            (void)sdhc_set_io(g_sdhc_dev, &ios);
        }
    }

    /* Enable CCCR Master + Fn1 interrupts (0x03) and Fn1 I/O (0x02) */
    rc = sdio_cmd52_write(0U, SDIO_CCCR_INT_ENABLE, 0x03U);
    if (rc != 0) {
        return rc;
    }
    rc = sdio_cmd52_write(0U, SDIO_CCCR_IO_ENABLE, 0x02U);
    if (rc != 0) {
        return rc;
    }

    uint8_t io_ready = 0U;
    for (int i = 0; i < 100; i++) {
        if (sdio_cmd52_read(0U, SDIO_CCCR_IO_READY, &io_ready) == 0 &&
            (io_ready & 0x02U) != 0U) {
            break;
        }
        k_msleep(5);
    }
    if ((io_ready & 0x02U) == 0U) {
        LOG_ERR("SD8801 Function 1 failed to become ready (0x%02x)", io_ready);
        return -ETIMEDOUT;
    }

    /* Set 256-byte block size on Functions 0, 1, 2 */
    (void)sdio_set_block_size(0U, SD8801_SDIO_BLOCK_SIZE);
    rc = sdio_set_block_size(1U, SD8801_SDIO_BLOCK_SIZE);
    if (rc != 0) {
        return rc;
    }
    (void)sdio_set_block_size(2U, SD8801_SDIO_BLOCK_SIZE);

    sdio_drain_stale_scratch();

    rc = sdio_init_ioport();
    if (rc != 0) {
        LOG_ERR("Failed to configure SD8801 IOPORT (%d)", rc);
        return rc;
    }

    LOG_INF("SDIO Function 1 initialized (%u MHz, %u-bit, blk=%u)",
            (unsigned int)(ios.clock / 1000000U),
            (ios.bus_width == SDHC_BUS_WIDTH4BIT) ? 4U : 1U,
            SD8801_SDIO_BLOCK_SIZE);
    sdio_pm_lock_acquire();
    return 0;
}

static void sdio_pm_lock_acquire(void) {
#if defined(CONFIG_PM)
    if (!sdio_pm_locked) {
        sdio_pm_locked = true;
        pm_policy_state_lock_get(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
        pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
    }
#endif
}

static void sdio_pm_lock_release(void) {
#if defined(CONFIG_PM)
    if (sdio_pm_locked) {
        sdio_pm_locked = false;
        pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
        pm_policy_state_lock_put(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
    }
#endif
}

static void sdio_ensure_rx_thread_running(void) {
    sdio_bus_active = true;
    sdio_pm_lock_acquire();
    if (!rx_thread_started) {
        rx_thread_started = true;
        k_thread_create(
            &sdio_rx_thread_data, sdio_rx_stack,
            K_THREAD_STACK_SIZEOF(sdio_rx_stack), sdio_rx_thread_fn, NULL, NULL,
            NULL, K_PRIO_COOP(CONFIG_WIFI_MW320_RX_PRIORITY), 0, K_NO_WAIT);
        k_thread_name_set(&sdio_rx_thread_data, "wifi_sdio_rx");
    }
    sdio_arm_card_interrupt();
    k_sem_give(&sdio_int_sem);
}

void wifi_sdio_bus_shutdown(void) {
    sdio_bus_active = false;
    card_sleeping = false;
    pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_WLAN, false);
    pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_WLAN);
    sdio_pm_lock_release();
    if (g_sdhc_dev != NULL) {
        (void)sdhc_disable_interrupt(g_sdhc_dev, SDHC_INT_SDIO);
    }
    if (rx_thread_started) {
        k_sem_give(&sdio_int_sem);
    }
}

int wifi_sdio_download_firmware(wifi_mw320_fw_read_cb_t read_cb,
                                size_t max_size, void* user_data,
                                bool* was_already_ready) {
    if (was_already_ready != NULL) {
        *was_already_ready = false;
    }

    mp_end_port = 16U;
    curr_wr_port = 1U;
    curr_rd_port = 1U;
    cmd_seq_num = 0U;

    uint16_t fw_status = 0U;
    if (sdio_read_fw_status(&fw_status) == 0 &&
        fw_status == SD8801_FIRMWARE_READY) {
        LOG_INF("SD8801 firmware already active (0x%04x)", fw_status);
        if (was_already_ready != NULL) {
            *was_already_ready = true;
        }
        (void)sdio_cmd52_write(1U, SD8801_HOST_INT_MASK_REG, SD8801_HIM_ENABLE);
        sdio_ensure_rx_thread_running();
        return 0;
    }

    if (read_cb == NULL || max_size <= WLAN_FW_WLFW_HDR_LEN) {
        return -EINVAL;
    }

    uint8_t hdr[WLAN_FW_WLFW_HDR_LEN];
    int rc = read_cb(0U, hdr, sizeof(hdr), user_data);
    if (rc != 0) {
        LOG_ERR("Failed to read Wi-Fi firmware header (%d)", rc);
        return rc;
    }

    uint32_t magic = sys_get_le32(&hdr[0]);
    size_t base_off = 0U;
    size_t fw_size = 0U;

    if (magic == WLAN_FW_MAGIC_WLFW) {
        uint32_t len = sys_get_le32(&hdr[4]);
        if (len == 0U || (WLAN_FW_WLFW_HDR_LEN + (size_t)len) > max_size) {
            LOG_ERR("Invalid WLFW firmware length %u (max %zu)",
                    (unsigned int)len, max_size);
            return -EINVAL;
        }
        base_off = WLAN_FW_WLFW_HDR_LEN;
        fw_size = (size_t)len;
    } else if (magic == WLAN_FW_MAGIC_RAW_HELPER) {
        base_off = 0U;
        fw_size = max_size;
    } else {
        LOG_ERR("Missing or invalid Wi-Fi firmware magic (0x%08x)",
                (unsigned int)magic);
        return -ENOENT;
    }

    rc = sdio_set_block_size(1U, SD8801_SDIO_BLOCK_SIZE);
    if (rc != 0) {
        return rc;
    }

    LOG_INF("Streaming SD8801 Wi-Fi firmware (%zu bytes)...", fw_size);

    size_t offset = 0U;
    uint32_t crc_retries = 0U;

    while (offset < fw_size) {
        rc = sdio_poll_card_status(SD8801_CARD_IO_READY | SD8801_DN_LD_CARD_RDY,
                                   1000U);
        if (rc != 0) {
            LOG_ERR("Timeout waiting for DN_LD_CARD_RDY at offset %zu", offset);
            return rc;
        }

        uint16_t req_len = 0U;
        for (uint32_t tries = 0U; tries < 500U; tries++) {
            uint8_t b0 = 0U;
            uint8_t b1 = 0U;
            rc = sdio_cmd52_read(1U, SD8801_READ_BASE_0_REG, &b0);
            if (rc != 0) {
                return rc;
            }
            rc = sdio_cmd52_read(1U, SD8801_READ_BASE_1_REG, &b1);
            if (rc != 0) {
                return rc;
            }
            req_len = (uint16_t)(((uint16_t)b1 << 8U) | b0);
            if (req_len != 0U) {
                break;
            }
            k_busy_wait(50);
        }

        if (req_len == 0U) {
            break;
        }

        if ((req_len & ~1U) > sizeof(sdio_data_tx_buf)) {
            LOG_ERR("Helper requested oversized chunk %u at offset %zu",
                    req_len, offset);
            return -EPROTO;
        }

        size_t step_len = 0U;
        uint32_t tx_blocks = 0U;
        uint32_t blk_size = 0U;

        if ((req_len & BIT(0)) != 0U) {
            /* Odd length indicates helper CRC error; retransmit previous buf */
            crc_retries++;
            if (crc_retries > MAX_FW_CRC_RETRIES) {
                LOG_ERR("Exceeded firmware CRC retries at offset %zu", offset);
                return -EIO;
            }
            uint16_t resend_len = (uint16_t)(req_len & ~1U);
            LOG_WRN("Helper requested CRC retransmit (%u bytes) at offset %zu",
                    resend_len, offset);
            sdio_calc_write_params(resend_len, &tx_blocks, &blk_size);
        } else {
            crc_retries = 0U;
            step_len = MIN((size_t)req_len, fw_size - offset);
            sdio_calc_write_params(step_len, &tx_blocks, &blk_size);
            size_t total_xfer = (size_t)tx_blocks * blk_size;
            if (total_xfer > step_len) {
                memset(&sdio_data_tx_buf[step_len], 0, total_xfer - step_len);
            }

            rc = read_cb(base_off + offset, sdio_data_tx_buf, step_len,
                         user_data);
            if (rc != 0) {
                LOG_ERR("Firmware read callback failed at +%zu (%d)",
                        base_off + offset, rc);
                return rc;
            }
        }

        rc = sdio_cmd53(true, 1U, card_ioport, tx_blocks, blk_size,
                        sdio_data_tx_buf);
        if (rc != 0) {
            LOG_ERR("Firmware CMD53 write failed at offset %zu (%d)", offset,
                    rc);
            (void)sdio_cmd52_write(1U, SD8801_HOST_RESTART_REG,
                                   SD8801_DN_LD_CRC_ERR);
            return rc;
        }

        offset += step_len;
    }

    for (uint32_t tries = 0U; tries < 1000U; tries++) {
        if (sdio_read_fw_status(&fw_status) == 0 &&
            fw_status == SD8801_FIRMWARE_READY) {
            rc = sdio_cmd52_write(1U, SD8801_HOST_INT_MASK_REG,
                                  SD8801_HIM_ENABLE);
            if (rc != 0) {
                return rc;
            }
            LOG_INF("SD8801 firmware ready (%zu bytes loaded)", offset);
            sdio_ensure_rx_thread_running();
            return 0;
        }
        k_msleep(5);
    }

    LOG_ERR("SD8801 firmware ready timeout (last status=0x%04x)", fw_status);
    return -ETIMEDOUT;
}

void wifi_sdio_set_mp_end_port(uint16_t end_port) {
    if (end_port > 1U && end_port <= 16U) {
        mp_end_port = end_port;
    }
    curr_wr_port = 1U;
    curr_rd_port = 1U;
    (void)sdio_refresh_mp_regs(NULL, NULL);
}

int wifi_sdio_exec_cmd(uint8_t bss_type, uint16_t cmd_id,
                       const uint8_t* req_body, size_t req_body_len,
                       uint8_t* resp_body, size_t resp_body_max,
                       size_t* resp_body_len, uint32_t timeout_ms) {
    size_t hostcmd_size = HOSTCMD_HDR_LEN + req_body_len;
    size_t sdio_pkt_size = SD8801_INTF_HDR_LEN + hostcmd_size;

    uint32_t tx_blocks = 0U;
    uint32_t blk_size = 0U;
    sdio_calc_write_params(sdio_pkt_size, &tx_blocks, &blk_size);
    size_t padded_len = (size_t)tx_blocks * blk_size;

    if (padded_len > sizeof(sdio_cmd_buf)) {
        return -EMSGSIZE;
    }

    k_mutex_lock(&cmd_lock, K_FOREVER);

    int wake_rc = wifi_sdio_wakeup_card();
    if (wake_rc != 0) {
        k_mutex_unlock(&cmd_lock);
        return wake_rc;
    }

    memset(sdio_cmd_buf, 0, padded_len);
    cmd_seq_num++;
    uint16_t seq_field = (uint16_t)((uint16_t)cmd_seq_num |
                                    (((uint16_t)bss_type & 0x0FU) << 12U));

    /* 4-byte SDIOPkt header */
    sys_put_le16((uint16_t)sdio_pkt_size, &sdio_cmd_buf[0]);
    sys_put_le16(SD8801_PKT_TYPE_CMD, &sdio_cmd_buf[2]);

    /* 8-byte HostCmd_DS_GEN header */
    sys_put_le16(cmd_id, &sdio_cmd_buf[4]);
    sys_put_le16((uint16_t)hostcmd_size, &sdio_cmd_buf[6]);
    sys_put_le16(seq_field, &sdio_cmd_buf[8]);
    sys_put_le16(0U, &sdio_cmd_buf[10]);

    if (req_body != NULL && req_body_len > 0U) {
        memcpy(&sdio_cmd_buf[SD8801_INTF_HDR_LEN + HOSTCMD_HDR_LEN], req_body,
               req_body_len);
    }

    k_sem_reset(&cmd_resp_sem);
    k_mutex_lock(&cmd_wait_lock, K_FOREVER);
    cmd_waiter.active = true;
    cmd_waiter.expected_cmd = cmd_id & HOSTCMD_ID_MASK;
    cmd_waiter.resp_result = 0xFFFFU;
    cmd_waiter.resp_buf = resp_body;
    cmd_waiter.resp_max = resp_body_max;
    cmd_waiter.resp_len = 0U;
    k_mutex_unlock(&cmd_wait_lock);

    int rc = sdio_cmd53(true, 1U, card_ioport + SD8801_CTRL_PORT, tx_blocks,
                        blk_size, sdio_cmd_buf);
    if (rc != 0) {
        k_mutex_lock(&cmd_wait_lock, K_FOREVER);
        cmd_waiter.active = false;
        k_mutex_unlock(&cmd_wait_lock);
        k_mutex_unlock(&cmd_lock);
        LOG_ERR("HostCmd 0x%04x CMD53 write failed (%d)", cmd_id, rc);
        return rc;
    }

    /* Nudge RX thread in case response arrives before next IRQ wait cycle */
    k_sem_give(&sdio_int_sem);

    uint32_t wait_ms = (timeout_ms > 0U) ? timeout_ms : 2000U;
    rc = k_sem_take(&cmd_resp_sem, K_MSEC(wait_ms));

    k_mutex_lock(&cmd_wait_lock, K_FOREVER);
    cmd_waiter.active = false;
    uint16_t result = cmd_waiter.resp_result;
    size_t out_len = cmd_waiter.resp_len;
    k_mutex_unlock(&cmd_wait_lock);

    k_mutex_unlock(&cmd_lock);

    if (rc != 0) {
        LOG_ERR("Timeout waiting for HostCmd 0x%04x response", cmd_id);
        return -ETIMEDOUT;
    }

    if (result != 0U) {
        LOG_WRN("HostCmd 0x%04x returned firmware error 0x%04x", cmd_id,
                result);
        return -EIO;
    }

    if (resp_body_len != NULL) {
        *resp_body_len = out_len;
    }
    return 0;
}

int wifi_sdio_send_data(uint8_t bss_type, const uint8_t* eth_frame,
                        size_t frame_len) {
    if (eth_frame == NULL || frame_len == 0U) {
        return -EINVAL;
    }

    size_t total_len = SD8801_INTF_HDR_LEN + SD8801_TXPD_LEN + frame_len;
    uint32_t tx_blocks = 0U;
    uint32_t blk_size = 0U;
    sdio_calc_write_params(total_len, &tx_blocks, &blk_size);
    size_t padded_len = (size_t)tx_blocks * blk_size;

    if (padded_len > sizeof(sdio_data_tx_buf)) {
        return -EMSGSIZE;
    }

    k_mutex_lock(&data_tx_lock, K_FOREVER);

    int wake_rc = wifi_sdio_wakeup_card();
    if (wake_rc != 0) {
        k_mutex_unlock(&data_tx_lock);
        return wake_rc;
    }

    uint16_t port_mask = (uint16_t)BIT(curr_wr_port);
    bool port_ready = false;

    for (int attempt = 0; attempt < 10; attempt++) {
        k_mutex_lock(&sdio_bus_lock, K_FOREVER);
        port_ready = (mp_wr_bitmap & port_mask) != 0U;
        if (port_ready) {
            mp_wr_bitmap &= (uint16_t)(~port_mask);
        }
        k_mutex_unlock(&sdio_bus_lock);

        if (port_ready) {
            break;
        }

        (void)sdio_refresh_mp_regs(NULL, NULL);

        k_mutex_lock(&sdio_bus_lock, K_FOREVER);
        port_ready = (mp_wr_bitmap & port_mask) != 0U;
        if (port_ready) {
            mp_wr_bitmap &= (uint16_t)(~port_mask);
        }
        k_mutex_unlock(&sdio_bus_lock);

        if (port_ready) {
            break;
        }

        (void)k_sem_take(&tx_port_sem, K_MSEC(10));
    }

    if (!port_ready) {
        k_mutex_unlock(&data_tx_lock);
        return -ENOBUFS;
    }

    memset(sdio_data_tx_buf, 0, SD8801_INTF_HDR_LEN + SD8801_TXPD_LEN);
    if (padded_len > total_len) {
        memset(&sdio_data_tx_buf[total_len], 0, padded_len - total_len);
    }

    /* 4-byte SDIOPkt header */
    sys_put_le16((uint16_t)total_len, &sdio_data_tx_buf[0]);
    sys_put_le16(SD8801_PKT_TYPE_DATA, &sdio_data_tx_buf[2]);

    /* 22-byte SD8801 TxPD header */
    uint8_t* txpd = &sdio_data_tx_buf[SD8801_INTF_HDR_LEN];
    txpd[0] = bss_type;
    txpd[1] = 0U; /* bss_num = 0 */
    sys_put_le16((uint16_t)frame_len, &txpd[2]);
    sys_put_le16((uint16_t)SD8801_TXPD_LEN, &txpd[4]);

    memcpy(&sdio_data_tx_buf[SD8801_INTF_HDR_LEN + SD8801_TXPD_LEN], eth_frame,
           frame_len);

    uint32_t dst_addr = card_ioport + curr_wr_port;
    curr_wr_port++;
    if (curr_wr_port >= mp_end_port) {
        curr_wr_port = 1U;
    }

    int rc =
        sdio_cmd53(true, 1U, dst_addr, tx_blocks, blk_size, sdio_data_tx_buf);

    k_mutex_unlock(&data_tx_lock);
    return rc;
}
