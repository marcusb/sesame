/*
 * Copyright (c) 2026 Marcus Brito
 * SPDX-License-Identifier: Apache-2.0
 *
 * Thin SDIO shim bridging MW320 Wi-Fi middleware (mlan/wifi-sdio)
 * onto Zephyr's native sdhc_mw320 driver.
 */

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <mlan_sdio_api.h>
#include <wifi.h>
#include <wm_os.h>

static const struct device* const sdhc_dev =
    DEVICE_DT_GET(DT_NODELABEL(sdhc0));

static struct k_mutex sdio_lock;
static bool sdio_host_ready;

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

    int rc = sdhc_request(sdhc_dev, &cmd, NULL);
    if (rc != 0) {
        return rc;
    }

    if (out_val != NULL) {
        *out_val = (uint8_t)(cmd.response[0] & 0xFFU);
    }
    return 0;
}

static int sdio_set_block_size(uint32_t fn, uint16_t blk_size) {
    uint32_t base = (fn * 0x100U) + 0x10U;
    int rc = sdio_cmd52(true, 0U, base, (uint8_t)(blk_size & 0xFFU), false,
                        NULL);
    if (rc != 0) {
        return rc;
    }
    return sdio_cmd52(true, 0U, base + 1U, (uint8_t)((blk_size >> 8U) & 0xFFU),
                      false, NULL);
}

static void sdio_card_int_cb(const struct device* dev, int reason,
                             const void* user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    if ((reason & SDHC_INT_SDIO) != 0) {
        (void)sdhc_disable_interrupt(sdhc_dev, SDHC_INT_SDIO);
        handle_cdint(0);
    }
}

void sdio_enable_interrupt(void) {
    if (sdio_host_ready) {
        (void)sdhc_enable_interrupt(sdhc_dev, sdio_card_int_cb, SDHC_INT_SDIO,
                                    NULL);
    }
}

int sdio_drv_creg_read(int addr, int fn, uint32_t* resp) {
    k_mutex_lock(&sdio_lock, K_FOREVER);

    uint8_t val = 0U;
    int rc = sdio_cmd52(false, (uint32_t)fn, (uint32_t)addr, 0U, false, &val);
    if (rc == 0 && resp != NULL) {
        *resp = val;
    }

    k_mutex_unlock(&sdio_lock);
    return (rc == 0) ? 1 : 0;
}

int sdio_drv_creg_write(int addr, int fn, uint8_t data, uint32_t* resp) {
    k_mutex_lock(&sdio_lock, K_FOREVER);

    uint8_t val = data;
    int rc = sdio_cmd52(true, (uint32_t)fn, (uint32_t)addr, data, true, &val);
    if (rc == 0 && resp != NULL) {
        *resp = val;
    }

    k_mutex_unlock(&sdio_lock);
    return (rc == 0) ? 1 : 0;
}

static int sdio_cmd53(bool write, uint32_t addr, uint32_t fn, uint32_t bcnt,
                      uint32_t bsize, uint8_t* buf) {
    bool block_mode = (bcnt > 1U);
    uint32_t count = block_mode ? bcnt : (bsize & 0x1FFU);

    uint32_t arg = ((fn & 0x7U) << 28U) | ((addr & 0x1FFFFU) << 9U) |
                   (count & 0x1FFU);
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

    k_mutex_lock(&sdio_lock, K_FOREVER);
    int rc = sdhc_request(sdhc_dev, &cmd, &data);
    k_mutex_unlock(&sdio_lock);

    return (rc == 0) ? 1 : 0;
}

int sdio_drv_read(uint32_t addr, uint32_t fn, uint32_t bcnt, uint32_t bsize,
                  uint8_t* buf, uint32_t* resp) {
    ARG_UNUSED(resp);
    return sdio_cmd53(false, addr, fn, bcnt, bsize, buf);
}

int sdio_drv_write(uint32_t addr, uint32_t fn, uint32_t bcnt, uint32_t bsize,
                   uint8_t* buf, uint32_t* resp) {
    ARG_UNUSED(resp);
    return sdio_cmd53(true, addr, fn, bcnt, bsize, buf);
}

int sdio_drv_init(void (*cd_int)(int)) {
    ARG_UNUSED(cd_int);

    if (!device_is_ready(sdhc_dev)) {
        sdio_e("SDHC device not ready");
        return -WM_FAIL;
    }

    k_mutex_init(&sdio_lock);

    struct sdhc_io ios = {
        .clock = 25000000U,
        .bus_mode = SDHC_BUSMODE_PUSHPULL,
        .power_mode = SDHC_POWER_OFF,
        .bus_width = SDHC_BUS_WIDTH1BIT,
        .timing = SDHC_TIMING_LEGACY,
        .signal_voltage = SD_VOL_3_3_V,
    };
    (void)sdhc_set_io(sdhc_dev, &ios);
    k_msleep(5);

    if (sdhc_card_present(sdhc_dev) != 1) {
        sdio_e("SDIO card not detected");
        return -WM_FAIL;
    }

    ios.power_mode = SDHC_POWER_ON;
    if (sdhc_set_io(sdhc_dev, &ios) != 0) {
        return -WM_FAIL;
    }
    k_msleep(5);

    /* CMD5 probe OCR */
    struct sdhc_command cmd = {
        .opcode = SDIO_SEND_OP_COND,
        .arg = 0U,
        .response_type = SD_RSP_TYPE_R4,
        .timeout_ms = 500,
    };
    if (sdhc_request(sdhc_dev, &cmd, NULL) != 0) {
        sdio_e("CMD5 probe failed");
        return -WM_FAIL;
    }

    uint32_t ocr = cmd.response[0] & 0x00FF8000U;
    bool ready = false;
    for (int i = 0; i < 100; i++) {
        cmd.arg = ocr;
        if (sdhc_request(sdhc_dev, &cmd, NULL) != 0) {
            return -WM_FAIL;
        }
        if ((cmd.response[0] & BIT(31)) != 0U) {
            ready = true;
            break;
        }
        k_msleep(2);
    }
    if (!ready) {
        sdio_e("SDIO card init timeout");
        return -WM_FAIL;
    }

    /* CMD3 get RCA */
    cmd.opcode = SD_SEND_RELATIVE_ADDR;
    cmd.arg = 0U;
    cmd.response_type = SD_RSP_TYPE_R6;
    if (sdhc_request(sdhc_dev, &cmd, NULL) != 0) {
        return -WM_FAIL;
    }
    uint32_t rca = (cmd.response[0] >> 16U) & 0xFFFFU;

    /* CMD7 select card */
    cmd.opcode = SD_SELECT_CARD;
    cmd.arg = rca << 16U;
    cmd.response_type = SD_RSP_TYPE_R1b;
    if (sdhc_request(sdhc_dev, &cmd, NULL) != 0) {
        return -WM_FAIL;
    }

    /* Switch to 4-bit bus width (CCCR 0x07) */
    uint8_t bus_ctrl = 0U;
    if (sdio_cmd52(false, 0U, 0x07U, 0U, false, &bus_ctrl) == 0) {
        bus_ctrl = (bus_ctrl & ~0x03U) | 0x02U;
        if (sdio_cmd52(true, 0U, 0x07U, bus_ctrl, false, NULL) == 0) {
            ios.bus_width = SDHC_BUS_WIDTH4BIT;
            (void)sdhc_set_io(sdhc_dev, &ios);
        }
    }

    /* Enable High Speed if card supports SHS (CCCR 0x13 bit 0) */
    uint8_t hs = 0U;
    if (sdio_cmd52(false, 0U, 0x13U, 0U, false, &hs) == 0 &&
        (hs & 0x01U) != 0U) {
        if (sdio_cmd52(true, 0U, 0x13U, hs | 0x02U, false, NULL) == 0) {
            ios.clock = 50000000U;
            ios.timing = SDHC_TIMING_HS;
            (void)sdhc_set_io(sdhc_dev, &ios);
        }
    }

    /* Enable card interrupts (CCCR 0x04) and IO fn 1 (CCCR 0x02) */
    uint32_t resp = 0U;
    sdio_drv_creg_write(0x04, 0, 0x03U, &resp);
    sdio_drv_creg_write(0x02, 0, 0x02U, &resp);

    /* Configure 256-byte block size for functions 0, 1, 2 */
    (void)sdio_set_block_size(0U, 256U);
    (void)sdio_set_block_size(1U, 256U);
    (void)sdio_set_block_size(2U, 256U);

    sdio_host_ready = true;
    sdio_enable_interrupt();

    return WM_SUCCESS;
}
