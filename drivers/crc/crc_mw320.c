#define DT_DRV_COMPAT nxp_mw320_crc

#include <errno.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/crc.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/util.h>

/* CRC register offsets */
#define CRC_ISR_OFF 0x00U
#define CRC_IRSR_OFF 0x04U
#define CRC_ICR_OFF 0x08U
#define CRC_IMR_OFF 0x0CU
#define CRC_CTRL_OFF 0x10U
#define CRC_STREAM_LEN_M1_OFF 0x14U
#define CRC_STREAM_IN_OFF 0x18U
#define CRC_RESULT_OFF 0x1CU

#define CRC_CTRL_ENABLE BIT(0)
#define CRC_CTRL_MODE_SHIFT 1U
#define CRC_MODE_16_CCITT 0U
#define CRC_MODE_16_IBM 1U
#define CRC_MODE_32_IEEE 3U

struct crc_mw320_config {
    uintptr_t base;
};

struct crc_mw320_data {
    struct k_mutex lock;
    uint32_t hw_mode;
};

static int crc_mw320_map_mode(enum crc_type type, uint32_t* hw_mode) {
    switch (type) {
        case CRC16_CCITT:
            *hw_mode = CRC_MODE_16_CCITT;
            return 0;
        case CRC16_ANSI:
            *hw_mode = CRC_MODE_16_IBM;
            return 0;
        case CRC32_IEEE:
            *hw_mode = CRC_MODE_32_IEEE;
            return 0;
        default:
            return -ENOTSUP;
    }
}

static int crc_mw320_begin(const struct device* dev, struct crc_ctx* ctx) {
    struct crc_mw320_data* data = dev->data;

    if (ctx == NULL) {
        return -EINVAL;
    }

    uint32_t hw_mode = 0U;
    int rc = crc_mw320_map_mode(ctx->type, &hw_mode);
    if (rc != 0) {
        return rc;
    }

    k_mutex_lock(&data->lock, K_FOREVER);
    data->hw_mode = hw_mode;
    ctx->state = CRC_STATE_IN_PROGRESS;
    ctx->result = 0U;
    return 0;
}

static int crc_mw320_update(const struct device* dev, struct crc_ctx* ctx,
                            const void* buffer, size_t bufsize) {
    const struct crc_mw320_config* cfg = dev->config;
    struct crc_mw320_data* data = dev->data;

    if (ctx == NULL || ctx->state != CRC_STATE_IN_PROGRESS) {
        return -EINVAL;
    }

    if (bufsize == 0U) {
        return 0;
    }

    if (buffer == NULL) {
        return -EINVAL;
    }

    const uint8_t* bytes = (const uint8_t*)buffer;
    bool ieee32 = (ctx->type == CRC32_IEEE);

    sys_write32(1U, cfg->base + CRC_ICR_OFF);
    sys_write32((data->hw_mode << CRC_CTRL_MODE_SHIFT) | CRC_CTRL_ENABLE,
                cfg->base + CRC_CTRL_OFF);
    sys_write32((uint32_t)(bufsize - 1U), cfg->base + CRC_STREAM_LEN_M1_OFF);

    size_t words = bufsize / 4U;
    size_t tail = bufsize % 4U;

    /* MW320 CRC-32 uses init=0, xorout=0. To produce standard IEEE 802.3
     * (init=0xFFFFFFFF, xorout=0xFFFFFFFF), XOR the first min(4, len) input
     * bytes with 0xFF and apply the corresponding post-XOR to RESULT. */
    uint8_t b0 = (bufsize > 0U) ? (bytes[0] ^ (ieee32 ? 0xFFU : 0U)) : 0U;
    uint8_t b1 = (bufsize > 1U) ? (bytes[1] ^ (ieee32 ? 0xFFU : 0U)) : 0U;
    uint8_t b2 = (bufsize > 2U) ? (bytes[2] ^ (ieee32 ? 0xFFU : 0U)) : 0U;
    uint8_t b3 = (bufsize > 3U) ? (bytes[3] ^ (ieee32 ? 0xFFU : 0U)) : 0U;

    /* Hardware expects leading unaligned bytes packed at the MSB of word 0 */
    if (tail == 1U) {
        sys_write32(((uint32_t)b0) << 24U, cfg->base + CRC_STREAM_IN_OFF);
    } else if (tail == 2U) {
        sys_write32((((uint32_t)b0) << 16U) | (((uint32_t)b1) << 24U),
                    cfg->base + CRC_STREAM_IN_OFF);
    } else if (tail == 3U) {
        sys_write32((((uint32_t)b0) << 8U) | (((uint32_t)b1) << 16U) |
                        (((uint32_t)b2) << 24U),
                    cfg->base + CRC_STREAM_IN_OFF);
    }

    for (size_t i = 0U; i < words; i++) {
        size_t off = (4U * i) + tail;
        uint32_t w;
        if (i == 0U && ieee32) {
            uint8_t w0 = (off == 0U)   ? b0
                         : (off == 1U) ? b1
                         : (off == 2U) ? b2
                                       : b3;
            uint8_t w1 = (off + 1U < 4U) ? ((off + 1U == 1U)   ? b1
                                            : (off + 1U == 2U) ? b2
                                                               : b3)
                                         : bytes[off + 1U];
            uint8_t w2 = (off + 2U < 4U) ? ((off + 2U == 2U) ? b2 : b3)
                                         : bytes[off + 2U];
            uint8_t w3 = (off + 3U < 4U) ? b3 : bytes[off + 3U];
            w = (uint32_t)w0 | ((uint32_t)w1 << 8U) | ((uint32_t)w2 << 16U) |
                ((uint32_t)w3 << 24U);
        } else {
            w = (uint32_t)bytes[off] | ((uint32_t)bytes[off + 1U] << 8U) |
                ((uint32_t)bytes[off + 2U] << 16U) |
                ((uint32_t)bytes[off + 3U] << 24U);
        }
        sys_write32(w, cfg->base + CRC_STREAM_IN_OFF);
    }

    while ((sys_read32(cfg->base + CRC_IRSR_OFF) & 0x1U) == 0U) {
    }

    sys_write32(1U, cfg->base + CRC_ICR_OFF);
    uint32_t result = sys_read32(cfg->base + CRC_RESULT_OFF);
    if (ieee32) {
        if (bufsize < 4U) {
            result ^= (0xFFFFFFFFU >> (8U * bufsize));
        }
        result ^= 0xFFFFFFFFU;
    }
    ctx->result = result;
    return 0;
}

static int crc_mw320_finish(const struct device* dev, struct crc_ctx* ctx) {
    struct crc_mw320_data* data = dev->data;

    if (ctx == NULL || ctx->state != CRC_STATE_IN_PROGRESS) {
        return -EINVAL;
    }

    ctx->state = CRC_STATE_IDLE;
    k_mutex_unlock(&data->lock);
    return 0;
}

static int crc_mw320_pm_action(const struct device* dev,
                               enum pm_device_action action) {
    const struct crc_mw320_config* cfg = dev->config;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON:
            sys_write32(0U, cfg->base + CRC_CTRL_OFF);
            sys_write32(1U, cfg->base + CRC_IMR_OFF);
            sys_write32(1U, cfg->base + CRC_ICR_OFF);
            return 0;
        case PM_DEVICE_ACTION_RESUME:
        case PM_DEVICE_ACTION_SUSPEND:
        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;
        default:
            return -ENOTSUP;
    }
}

static int crc_mw320_init(const struct device* dev) {
    struct crc_mw320_data* data = dev->data;

    k_mutex_init(&data->lock);
    return pm_device_driver_init(dev, crc_mw320_pm_action);
}

static DEVICE_API(crc, crc_mw320_api) = {
    .begin = crc_mw320_begin,
    .update = crc_mw320_update,
    .finish = crc_mw320_finish,
};

static const struct crc_mw320_config crc_mw320_cfg = {
    .base = DT_INST_REG_ADDR(0),
};

static struct crc_mw320_data crc_mw320_drv_data;

PM_DEVICE_DT_INST_DEFINE(0, crc_mw320_pm_action);

DEVICE_DT_INST_DEFINE(0, crc_mw320_init, PM_DEVICE_DT_INST_GET(0),
                      &crc_mw320_drv_data, &crc_mw320_cfg, POST_KERNEL,
                      CONFIG_CRC_DRIVER_INIT_PRIORITY, &crc_mw320_api);
