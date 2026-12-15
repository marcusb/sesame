#define DT_DRV_COMPAT nxp_mw320_dma

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/util.h>

/* Global DMAC register offsets */
#define DMAC_MASK_BLOCKINT_OFF 0x00U
#define DMAC_STATUS_BLOCKINT_OFF 0x04U
#define DMAC_MASK_TFRINT_OFF 0x08U
#define DMAC_STATUS_TFRINT_OFF 0x0CU
#define DMAC_MASK_BUSERRINT_OFF 0x10U
#define DMAC_STATUS_BUSERRINT_OFF 0x14U
#define DMAC_MASK_ADDRERRINT_OFF 0x18U
#define DMAC_STATUS_ADDRERRINT_OFF 0x1CU
#define DMAC_ACK_DELAY_OFF 0x800U

/* Per-channel register block (base + 0x100 + ch * 0x30) */
#define DMAC_CH_BASE(base, ch) ((base) + 0x100UL + ((uintptr_t)(ch) * 0x30UL))
#define DMAC_CH_SADR_OFF 0x00U
#define DMAC_CH_TADR_OFF 0x04U
#define DMAC_CH_CTRLA_OFF 0x08U
#define DMAC_CH_CTRLB_OFF 0x0CU
#define DMAC_CH_EN_OFF 0x10U
#define DMAC_CH_STOP_OFF 0x14U

/* CTRLA fields */
#define DMAC_CTRLA_LEN_MASK 0x1FFFU
#define DMAC_CTRLA_WIDTH_SHIFT 13U
#define DMAC_CTRLA_TRAN_SIZE_SHIFT 15U
#define DMAC_CTRLA_TRAN_TYPE_SHIFT 17U
#define DMAC_CTRLA_INCTRGADDR BIT(29)
#define DMAC_CTRLA_INCSRCADDR BIT(30)

#define DMAC_CTRLB_PERNUM_MASK 0x3FU
#define DMAC_PERNUM_NONE 0x3FU
#define DMAC_CH_EN_BIT BIT(31)
#define DMAC_CH_STOP_BIT BIT(31)

#define DMAC_TRAN_TYPE_M2M 0U
#define DMAC_TRAN_TYPE_P2M 1U
#define DMAC_TRAN_TYPE_M2P 2U

#define DMAC_MAX_LEN 8191U
#define DMAC_NUM_CHANNELS 32U
#define DMAC_DEFAULT_ACK_DELAY 12U

struct dma_mw320_channel {
    dma_callback_t callback;
    void* user_data;
    uint32_t width_bytes;
    uint32_t sadr;
    uint32_t tadr;
    uint32_t ctrla;
    uint32_t ctrlb;
    enum dma_channel_direction dir;
    bool busy;
};

struct dma_mw320_config {
    uintptr_t base;
    const struct device* clock_dev;
    clock_control_subsys_t clock_id;
    void (*irq_config_func)(const struct device* dev);
};

struct dma_mw320_data {
    struct dma_context ctx;
    ATOMIC_DEFINE(channels_atomic, DMAC_NUM_CHANNELS);
    struct dma_mw320_channel channels[DMAC_NUM_CHANNELS];
};

static int dma_mw320_encode_width(uint32_t width_bytes, uint32_t* out_code) {
    switch (width_bytes) {
        case 1U:
            *out_code = 1U;
            return 0;
        case 2U:
            *out_code = 2U;
            return 0;
        case 4U:
            *out_code = 3U;
            return 0;
        default:
            return -EINVAL;
    }
}

static int dma_mw320_encode_burst(uint32_t burst_len, uint32_t* out_code) {
    switch (burst_len) {
        case 0U:
        case 1U:
            *out_code = 0U;
            return 0;
        case 4U:
            *out_code = 1U;
            return 0;
        case 8U:
            *out_code = 2U;
            return 0;
        case 16U:
            *out_code = 3U;
            return 0;
        default:
            return -EINVAL;
    }
}

static int dma_mw320_config(const struct device* dev, uint32_t channel,
                            struct dma_config* config) {
    const struct dma_mw320_config* cfg = dev->config;
    struct dma_mw320_data* data = dev->data;

    if (channel >= DMAC_NUM_CHANNELS || config == NULL ||
        config->head_block == NULL || config->block_count != 1U) {
        return -EINVAL;
    }

    struct dma_block_config* blk = config->head_block;
    uint32_t width_bytes = config->source_data_size;
    if (width_bytes != config->dest_data_size) {
        return -EINVAL;
    }

    uint32_t width_code;
    if (dma_mw320_encode_width(width_bytes, &width_code) != 0) {
        return -EINVAL;
    }

    uint32_t burst_code;
    if (dma_mw320_encode_burst(config->source_burst_length, &burst_code) != 0) {
        return -EINVAL;
    }

    if (blk->block_size == 0U || blk->block_size > DMAC_MAX_LEN ||
        (blk->block_size % width_bytes) != 0U) {
        return -EINVAL;
    }

    if ((blk->source_address & (width_bytes - 1U)) != 0U ||
        (blk->dest_address & (width_bytes - 1U)) != 0U) {
        return -EINVAL;
    }

    uint32_t tran_type;
    uint32_t pernum;
    switch (config->channel_direction) {
        case MEMORY_TO_MEMORY:
            tran_type = DMAC_TRAN_TYPE_M2M;
            pernum = DMAC_PERNUM_NONE;
            break;
        case PERIPHERAL_TO_MEMORY:
            tran_type = DMAC_TRAN_TYPE_P2M;
            pernum = config->dma_slot & DMAC_CTRLB_PERNUM_MASK;
            break;
        case MEMORY_TO_PERIPHERAL:
            tran_type = DMAC_TRAN_TYPE_M2P;
            pernum = config->dma_slot & DMAC_CTRLB_PERNUM_MASK;
            break;
        default:
            return -ENOTSUP;
    }

    if (blk->source_addr_adj == DMA_ADDR_ADJ_DECREMENT ||
        blk->dest_addr_adj == DMA_ADDR_ADJ_DECREMENT) {
        return -ENOTSUP;
    }

    uint32_t ctrla = (blk->block_size & DMAC_CTRLA_LEN_MASK) |
                     (width_code << DMAC_CTRLA_WIDTH_SHIFT) |
                     (burst_code << DMAC_CTRLA_TRAN_SIZE_SHIFT) |
                     (tran_type << DMAC_CTRLA_TRAN_TYPE_SHIFT);

    if (blk->source_addr_adj == DMA_ADDR_ADJ_INCREMENT) {
        ctrla |= DMAC_CTRLA_INCSRCADDR;
    }
    if (blk->dest_addr_adj == DMA_ADDR_ADJ_INCREMENT) {
        ctrla |= DMAC_CTRLA_INCTRGADDR;
    }

    unsigned int key = irq_lock();

    uintptr_t ch_base = DMAC_CH_BASE(cfg->base, channel);
    sys_write32((uint32_t)blk->source_address, ch_base + DMAC_CH_SADR_OFF);
    sys_write32((uint32_t)blk->dest_address, ch_base + DMAC_CH_TADR_OFF);
    sys_write32(ctrla, ch_base + DMAC_CH_CTRLA_OFF);
    sys_write32(pernum, ch_base + DMAC_CH_CTRLB_OFF);

    data->channels[channel].callback = config->dma_callback;
    data->channels[channel].user_data = config->user_data;
    data->channels[channel].width_bytes = width_bytes;
    data->channels[channel].sadr = (uint32_t)blk->source_address;
    data->channels[channel].tadr = (uint32_t)blk->dest_address;
    data->channels[channel].ctrla = ctrla;
    data->channels[channel].ctrlb = pernum;
    data->channels[channel].dir = config->channel_direction;

    uint32_t bit = BIT(channel);
    sys_write32(sys_read32(cfg->base + DMAC_MASK_TFRINT_OFF) | bit,
                cfg->base + DMAC_MASK_TFRINT_OFF);
    sys_write32(sys_read32(cfg->base + DMAC_MASK_BUSERRINT_OFF) | bit,
                cfg->base + DMAC_MASK_BUSERRINT_OFF);
    sys_write32(sys_read32(cfg->base + DMAC_MASK_ADDRERRINT_OFF) | bit,
                cfg->base + DMAC_MASK_ADDRERRINT_OFF);

    irq_unlock(key);
    return 0;
}

static int dma_mw320_reload(const struct device* dev, uint32_t channel,
                            uint32_t src, uint32_t dst, size_t size) {
    const struct dma_mw320_config* cfg = dev->config;
    struct dma_mw320_data* data = dev->data;

    if (channel >= DMAC_NUM_CHANNELS || size == 0U || size > DMAC_MAX_LEN) {
        return -EINVAL;
    }

    uint32_t width_bytes = data->channels[channel].width_bytes;
    if (width_bytes == 0U || (size % width_bytes) != 0U ||
        (src & (width_bytes - 1U)) != 0U || (dst & (width_bytes - 1U)) != 0U) {
        return -EINVAL;
    }

    unsigned int key = irq_lock();

    uintptr_t ch_base = DMAC_CH_BASE(cfg->base, channel);
    sys_write32(src, ch_base + DMAC_CH_SADR_OFF);
    sys_write32(dst, ch_base + DMAC_CH_TADR_OFF);
    uint32_t ctrla = sys_read32(ch_base + DMAC_CH_CTRLA_OFF);
    ctrla =
        (ctrla & ~DMAC_CTRLA_LEN_MASK) | ((uint32_t)size & DMAC_CTRLA_LEN_MASK);
    sys_write32(ctrla, ch_base + DMAC_CH_CTRLA_OFF);
    data->channels[channel].sadr = src;
    data->channels[channel].tadr = dst;
    data->channels[channel].ctrla = ctrla;

    irq_unlock(key);
    return 0;
}

static int dma_mw320_start(const struct device* dev, uint32_t channel) {
    const struct dma_mw320_config* cfg = dev->config;
    struct dma_mw320_data* data = dev->data;

    if (channel >= DMAC_NUM_CHANNELS) {
        return -EINVAL;
    }

    unsigned int key = irq_lock();

    uint32_t bit = BIT(channel);
    sys_write32(bit, cfg->base + DMAC_STATUS_TFRINT_OFF);
    sys_write32(bit, cfg->base + DMAC_STATUS_BLOCKINT_OFF);
    sys_write32(bit, cfg->base + DMAC_STATUS_BUSERRINT_OFF);
    sys_write32(bit, cfg->base + DMAC_STATUS_ADDRERRINT_OFF);

    data->channels[channel].busy = true;
    uintptr_t ch_base = DMAC_CH_BASE(cfg->base, channel);
    sys_write32(sys_read32(ch_base + DMAC_CH_EN_OFF) | DMAC_CH_EN_BIT,
                ch_base + DMAC_CH_EN_OFF);

    irq_unlock(key);
    return 0;
}

static int dma_mw320_stop(const struct device* dev, uint32_t channel) {
    const struct dma_mw320_config* cfg = dev->config;
    struct dma_mw320_data* data = dev->data;

    if (channel >= DMAC_NUM_CHANNELS) {
        return -EINVAL;
    }

    unsigned int key = irq_lock();

    uintptr_t ch_base = DMAC_CH_BASE(cfg->base, channel);
    sys_write32(sys_read32(ch_base + DMAC_CH_STOP_OFF) | DMAC_CH_STOP_BIT,
                ch_base + DMAC_CH_STOP_OFF);

    uint32_t bit = BIT(channel);
    sys_write32(sys_read32(cfg->base + DMAC_MASK_TFRINT_OFF) & ~bit,
                cfg->base + DMAC_MASK_TFRINT_OFF);
    sys_write32(sys_read32(cfg->base + DMAC_MASK_BUSERRINT_OFF) & ~bit,
                cfg->base + DMAC_MASK_BUSERRINT_OFF);
    sys_write32(sys_read32(cfg->base + DMAC_MASK_ADDRERRINT_OFF) & ~bit,
                cfg->base + DMAC_MASK_ADDRERRINT_OFF);

    data->channels[channel].busy = false;

    irq_unlock(key);
    return 0;
}

static int dma_mw320_get_status(const struct device* dev, uint32_t channel,
                                struct dma_status* stat) {
    struct dma_mw320_data* data = dev->data;

    if (channel >= DMAC_NUM_CHANNELS || stat == NULL) {
        return -EINVAL;
    }

    stat->busy = data->channels[channel].busy;
    stat->dir = data->channels[channel].dir;
    stat->pending_length = 0U;
    return 0;
}

static void dma_mw320_isr(const struct device* dev) {
    const struct dma_mw320_config* cfg = dev->config;
    struct dma_mw320_data* data = dev->data;

    uint32_t tfr = sys_read32(cfg->base + DMAC_STATUS_TFRINT_OFF);
    uint32_t blk = sys_read32(cfg->base + DMAC_STATUS_BLOCKINT_OFF);
    uint32_t bus_err = sys_read32(cfg->base + DMAC_STATUS_BUSERRINT_OFF);
    uint32_t addr_err = sys_read32(cfg->base + DMAC_STATUS_ADDRERRINT_OFF);

    /* Clear latched status bits (W1C) */
    if (tfr != 0U) {
        sys_write32(tfr, cfg->base + DMAC_STATUS_TFRINT_OFF);
    }
    if (blk != 0U) {
        sys_write32(blk, cfg->base + DMAC_STATUS_BLOCKINT_OFF);
    }
    if (bus_err != 0U) {
        sys_write32(bus_err, cfg->base + DMAC_STATUS_BUSERRINT_OFF);
    }
    if (addr_err != 0U) {
        sys_write32(addr_err, cfg->base + DMAC_STATUS_ADDRERRINT_OFF);
    }

    uint32_t tfr_masked = tfr & sys_read32(cfg->base + DMAC_MASK_TFRINT_OFF);
    uint32_t err_any = bus_err | addr_err;
    uint32_t active = tfr_masked | err_any;

    while (active != 0U) {
        uint32_t ch = (uint32_t)__builtin_ctz(active);
        active &= ~BIT(ch);

        struct dma_mw320_channel* ch_state = &data->channels[ch];
        ch_state->busy = false;

        if (ch_state->callback != NULL) {
            int status =
                ((err_any & BIT(ch)) != 0U) ? -EIO : DMA_STATUS_COMPLETE;
            ch_state->callback(dev, ch_state->user_data, ch, status);
        }
    }
}

static int dma_mw320_pm_action(const struct device* dev,
                               enum pm_device_action action) {
    const struct dma_mw320_config* cfg = dev->config;
    struct dma_mw320_data* data = dev->data;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON: {
            if (!device_is_ready(cfg->clock_dev)) {
                return -ENODEV;
            }
            int rc = clock_control_on(cfg->clock_dev, cfg->clock_id);
            if (rc != 0) {
                return rc;
            }

            uint32_t int_mask = 0U;
            sys_write32(0U, cfg->base + DMAC_MASK_BLOCKINT_OFF);
            sys_write32(0U, cfg->base + DMAC_MASK_TFRINT_OFF);
            sys_write32(0U, cfg->base + DMAC_MASK_BUSERRINT_OFF);
            sys_write32(0U, cfg->base + DMAC_MASK_ADDRERRINT_OFF);
            sys_write32(0xFFFFFFFFU, cfg->base + DMAC_STATUS_BLOCKINT_OFF);
            sys_write32(0xFFFFFFFFU, cfg->base + DMAC_STATUS_TFRINT_OFF);
            sys_write32(0xFFFFFFFFU, cfg->base + DMAC_STATUS_BUSERRINT_OFF);
            sys_write32(0xFFFFFFFFU, cfg->base + DMAC_STATUS_ADDRERRINT_OFF);
            sys_write32(DMAC_DEFAULT_ACK_DELAY, cfg->base + DMAC_ACK_DELAY_OFF);

            for (uint32_t ch = 0U; ch < DMAC_NUM_CHANNELS; ch++) {
                if (data->channels[ch].width_bytes != 0U) {
                    uintptr_t ch_base = DMAC_CH_BASE(cfg->base, ch);
                    sys_write32(data->channels[ch].sadr,
                                ch_base + DMAC_CH_SADR_OFF);
                    sys_write32(data->channels[ch].tadr,
                                ch_base + DMAC_CH_TADR_OFF);
                    sys_write32(data->channels[ch].ctrla,
                                ch_base + DMAC_CH_CTRLA_OFF);
                    sys_write32(data->channels[ch].ctrlb,
                                ch_base + DMAC_CH_CTRLB_OFF);
                    int_mask |= BIT(ch);
                }
            }

            if (int_mask != 0U) {
                sys_write32(int_mask, cfg->base + DMAC_MASK_TFRINT_OFF);
                sys_write32(int_mask, cfg->base + DMAC_MASK_BUSERRINT_OFF);
                sys_write32(int_mask, cfg->base + DMAC_MASK_ADDRERRINT_OFF);
            }
            return 0;
        }

        case PM_DEVICE_ACTION_RESUME:
            if (clock_control_get_status(cfg->clock_dev, cfg->clock_id) !=
                CLOCK_CONTROL_STATUS_ON) {
                return clock_control_on(cfg->clock_dev, cfg->clock_id);
            }
            return 0;

        case PM_DEVICE_ACTION_SUSPEND: {
            unsigned int key = irq_lock();
            for (uint32_t ch = 0U; ch < DMAC_NUM_CHANNELS; ch++) {
                if (data->channels[ch].busy) {
                    irq_unlock(key);
                    return -EBUSY;
                }
            }
            irq_unlock(key);
            if (clock_control_get_status(cfg->clock_dev, cfg->clock_id) ==
                CLOCK_CONTROL_STATUS_ON) {
                return clock_control_off(cfg->clock_dev, cfg->clock_id);
            }
            return 0;
        }

        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int dma_mw320_init(const struct device* dev) {
    const struct dma_mw320_config* cfg = dev->config;
    struct dma_mw320_data* data = dev->data;

    data->ctx.magic = DMA_MAGIC;
    data->ctx.atomic = data->channels_atomic;
    data->ctx.dma_channels = DMAC_NUM_CHANNELS;

    cfg->irq_config_func(dev);
    return pm_device_driver_init(dev, dma_mw320_pm_action);
}

static DEVICE_API(dma, dma_mw320_api) = {
    .config = dma_mw320_config,
    .reload = dma_mw320_reload,
    .start = dma_mw320_start,
    .stop = dma_mw320_stop,
    .get_status = dma_mw320_get_status,
};

static void dma_mw320_irq_config(const struct device* dev) {
    ARG_UNUSED(dev);
    IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), dma_mw320_isr,
                DEVICE_DT_INST_GET(0), 0);
    irq_enable(DT_INST_IRQN(0));
}

static const struct dma_mw320_config dma_mw320_cfg = {
    .base = DT_INST_REG_ADDR(0),
    .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(0)),
    .clock_id = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(0, id),
    .irq_config_func = dma_mw320_irq_config,
};

static struct dma_mw320_data dma_mw320_drv_data;

PM_DEVICE_DT_INST_DEFINE(0, dma_mw320_pm_action);

DEVICE_DT_INST_DEFINE(0, dma_mw320_init, PM_DEVICE_DT_INST_GET(0),
                      &dma_mw320_drv_data, &dma_mw320_cfg, POST_KERNEL,
                      CONFIG_DMA_INIT_PRIORITY, &dma_mw320_api);
