#define DT_DRV_COMPAT nxp_mw320_sdhc

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/policy.h>
#include <zephyr/sys/util.h>

/* SDIOC register offsets */
#define SDIOC_SYSADDR_OFF 0x00U
#define SDIOC_BLK_CNTL_OFF 0x04U
#define SDIOC_ARG_OFF 0x08U
#define SDIOC_CMD_XFRMD_OFF 0x0CU
#define SDIOC_RESP0_OFF 0x10U
#define SDIOC_RESP1_OFF 0x14U
#define SDIOC_RESP2_OFF 0x18U
#define SDIOC_RESP3_OFF 0x1CU
#define SDIOC_STATE_OFF 0x24U
#define SDIOC_CNTL1_OFF 0x28U
#define SDIOC_CNTL2_OFF 0x2CU
#define SDIOC_I_STAT_OFF 0x30U
#define SDIOC_I_STAT_EN_OFF 0x34U
#define SDIOC_I_SIG_EN_OFF 0x38U

/* MM4_BLK_CNTL fields */
#define SDIOC_BLK_SZ_MASK 0xFFFU
#define SDIOC_DMA_BUFSZ_512K (7U << 12U)
#define SDIOC_BLK_CNT_SHIFT 16U

/* MM4_CMD_XFRMD fields */
#define SDIOC_XFR_DMA_EN BIT(0)
#define SDIOC_XFR_BLKCNTEN BIT(1)
#define SDIOC_XFR_DXFRDIR_READ BIT(4)
#define SDIOC_XFR_MS_BLKSEL BIT(5)
#define SDIOC_XFR_RES_TYPE_SHIFT 16U
#define SDIOC_XFR_CRCCHKEN BIT(19)
#define SDIOC_XFR_IDXCHKEN BIT(20)
#define SDIOC_XFR_DPSEL BIT(21)
#define SDIOC_XFR_CMD_IDX_SHIFT 24U

/* MM4_STATE bits */
#define SDIOC_STATE_CCMDINHBT BIT(0)
#define SDIOC_STATE_DCMDINHBT BIT(1)
#define SDIOC_STATE_DATACTV BIT(2)
#define SDIOC_STATE_CDINSTD BIT(16)

/* MM4_CNTL1 bits */
#define SDIOC_CNTL1_4BITMD BIT(1)
#define SDIOC_CNTL1_HISPEED BIT(2)
#define SDIOC_CNTL1_BUSPWR BIT(8)
#define SDIOC_CNTL1_VLTGSEL_SHIFT 9U
#define SDIOC_CNTL1_VLTGSEL_MASK (0x7U << SDIOC_CNTL1_VLTGSEL_SHIFT)
#define SDIOC_VLTG_3V3 (7U << SDIOC_CNTL1_VLTGSEL_SHIFT)
#define SDIOC_VLTG_3V0 (6U << SDIOC_CNTL1_VLTGSEL_SHIFT)
#define SDIOC_VLTG_1V8 (5U << SDIOC_CNTL1_VLTGSEL_SHIFT)

/* MM4_CNTL2 bits */
#define SDIOC_CNTL2_INTCLKEN BIT(0)
#define SDIOC_CNTL2_MM4CLKEN BIT(2)
#define SDIOC_CNTL2_DTOCNTR_SHIFT 16U
#define SDIOC_CNTL2_DTOCNTR_MASK (0xFU << SDIOC_CNTL2_DTOCNTR_SHIFT)
#define SDIOC_CNTL2_MSWRST BIT(24)
#define SDIOC_CNTL2_CMDSWRST BIT(25)
#define SDIOC_CNTL2_DATSWRST BIT(26)

/* MM4_I_STAT / EN / SIG bits */
#define SDIOC_INT_CMDCOMP BIT(0)
#define SDIOC_INT_XFRCOMP BIT(1)
#define SDIOC_INT_DMAINT BIT(3)
#define SDIOC_INT_CDINS BIT(6)
#define SDIOC_INT_CDREM BIT(7)
#define SDIOC_INT_CDINT BIT(8)
#define SDIOC_INT_CTOERR BIT(16)
#define SDIOC_INT_CCRCERR BIT(17)
#define SDIOC_INT_CENDERR BIT(18)
#define SDIOC_INT_CIDXERR BIT(19)
#define SDIOC_INT_DTOERR BIT(20)
#define SDIOC_INT_DCRCERR BIT(21)
#define SDIOC_INT_DENDERR BIT(22)
#define SDIOC_INT_AC12ERR BIT(24)
#define SDIOC_INT_AHBTERR BIT(28)

#define SDIOC_INT_CMD_ERR                                       \
    (SDIOC_INT_CTOERR | SDIOC_INT_CCRCERR | SDIOC_INT_CENDERR | \
     SDIOC_INT_CIDXERR)
#define SDIOC_INT_CMD_ALL (SDIOC_INT_CMDCOMP | SDIOC_INT_CMD_ERR)

#define SDIOC_INT_DATA_ERR                                      \
    (SDIOC_INT_DTOERR | SDIOC_INT_DCRCERR | SDIOC_INT_DENDERR | \
     SDIOC_INT_AC12ERR | SDIOC_INT_DMAINT | SDIOC_INT_AHBTERR)
#define SDIOC_INT_DATA_ALL (SDIOC_INT_XFRCOMP | SDIOC_INT_DATA_ERR)

/* Internal event bits */
#define EVT_CMD_DONE BIT(0)
#define EVT_CMD_ERR BIT(1)
#define EVT_DATA_DONE BIT(2)
#define EVT_DATA_ERR BIT(3)

#define SDHC_MW320_MAX_FREQ 50000000U
#define SDHC_MW320_MIN_FREQ 400000U

struct sdhc_mw320_config {
    uintptr_t base;
    const struct device* clock_dev;
    clock_control_subsys_t clock_id;
    void (*irq_config_func)(const struct device* dev);
};

struct sdhc_mw320_data {
    struct k_mutex lock;
    struct k_event xfer_events;
    sdhc_interrupt_cb_t int_cb;
    void* int_user_data;
    int int_sources;
    uint32_t bus_clock;
    uint32_t saved_cntl1;
    bool has_data;
};

static void sdhc_mw320_error_recovery(uintptr_t base) {
    uint32_t state = sys_read32(base + SDIOC_STATE_OFF);
    if ((state & SDIOC_STATE_CCMDINHBT) != 0U) {
        sys_write32(sys_read32(base + SDIOC_CNTL2_OFF) | SDIOC_CNTL2_CMDSWRST,
                    base + SDIOC_CNTL2_OFF);
    }
    if ((state & SDIOC_STATE_DCMDINHBT) != 0U) {
        sys_write32(sys_read32(base + SDIOC_CNTL2_OFF) | SDIOC_CNTL2_DATSWRST,
                    base + SDIOC_CNTL2_OFF);
    }
}

static uint32_t sdhc_mw320_encode_rsp(uint32_t rsp_type) {
    switch (rsp_type & SDHC_NATIVE_RESPONSE_MASK) {
        case SD_RSP_TYPE_NONE:
            return 0U;
        case SD_RSP_TYPE_R2:
            return (1U << SDIOC_XFR_RES_TYPE_SHIFT) | SDIOC_XFR_CRCCHKEN;
        case SD_RSP_TYPE_R3:
        case SD_RSP_TYPE_R4:
            return (2U << SDIOC_XFR_RES_TYPE_SHIFT);
        case SD_RSP_TYPE_R1b:
        case SD_RSP_TYPE_R5b:
            return (3U << SDIOC_XFR_RES_TYPE_SHIFT) | SDIOC_XFR_CRCCHKEN |
                   SDIOC_XFR_IDXCHKEN;
        default:
            /* R1, R5, R6, R7 */
            return (2U << SDIOC_XFR_RES_TYPE_SHIFT) | SDIOC_XFR_CRCCHKEN |
                   SDIOC_XFR_IDXCHKEN;
    }
}

static bool sdhc_mw320_is_write_cmd(const struct sdhc_command* cmd) {
    if (cmd->opcode == SDIO_RW_EXTENDED) {
        return (cmd->arg & BIT(31)) != 0U;
    }
    return cmd->opcode == SD_WRITE_SINGLE_BLOCK ||
           cmd->opcode == SD_WRITE_MULTIPLE_BLOCK;
}

static int sdhc_mw320_reset(const struct device* dev) {
    const struct sdhc_mw320_config* cfg = dev->config;
    sys_write32(sys_read32(cfg->base + SDIOC_CNTL2_OFF) | SDIOC_CNTL2_CMDSWRST |
                    SDIOC_CNTL2_DATSWRST,
                cfg->base + SDIOC_CNTL2_OFF);
    return 0;
}

static int sdhc_mw320_request(const struct device* dev,
                              struct sdhc_command* cmd,
                              struct sdhc_data* xfer_data) {
    const struct sdhc_mw320_config* cfg = dev->config;
    struct sdhc_mw320_data* drv = dev->data;

    if (cmd == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&drv->lock, K_FOREVER);

#if defined(CONFIG_PM)
    pm_policy_state_lock_get(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
    pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
#endif

    uint32_t inhibit = SDIOC_STATE_CCMDINHBT |
                       ((xfer_data != NULL) ? SDIOC_STATE_DCMDINHBT : 0U);
    if ((sys_read32(cfg->base + SDIOC_STATE_OFF) & inhibit) != 0U) {
        sdhc_mw320_error_recovery(cfg->base);
#if defined(CONFIG_PM)
        pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
        pm_policy_state_lock_put(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
#endif
        k_mutex_unlock(&drv->lock);
        return -EBUSY;
    }

    uint32_t xfer_reg = sdhc_mw320_encode_rsp(cmd->response_type) |
                        ((cmd->opcode & 0x3FU) << SDIOC_XFR_CMD_IDX_SHIFT);
    uint32_t blk_reg = 0U;

    if (xfer_data != NULL) {
        bool is_write = sdhc_mw320_is_write_cmd(cmd);
        xfer_reg |= SDIOC_XFR_DPSEL | SDIOC_XFR_DMA_EN;
        if (!is_write) {
            xfer_reg |= SDIOC_XFR_DXFRDIR_READ;
        }
        if (xfer_data->blocks > 1U) {
            xfer_reg |= SDIOC_XFR_MS_BLKSEL | SDIOC_XFR_BLKCNTEN;
        }
        blk_reg = ((xfer_data->blocks & 0xFFFFU) << SDIOC_BLK_CNT_SHIFT) |
                  SDIOC_DMA_BUFSZ_512K |
                  (xfer_data->block_size & SDIOC_BLK_SZ_MASK);
        sys_write32((uint32_t)(uintptr_t)xfer_data->data,
                    cfg->base + SDIOC_SYSADDR_OFF);
    }

    drv->has_data = (xfer_data != NULL);
    k_event_set(&drv->xfer_events, 0U);

    uint32_t int_mask =
        SDIOC_INT_CMD_ALL | ((xfer_data != NULL) ? SDIOC_INT_DATA_ALL : 0U);

    unsigned int key = irq_lock();
    sys_write32(int_mask, cfg->base + SDIOC_I_STAT_OFF);
    sys_write32(sys_read32(cfg->base + SDIOC_I_STAT_EN_OFF) | int_mask,
                cfg->base + SDIOC_I_STAT_EN_OFF);
    sys_write32(sys_read32(cfg->base + SDIOC_I_SIG_EN_OFF) | int_mask,
                cfg->base + SDIOC_I_SIG_EN_OFF);
    irq_unlock(key);

    sys_write32(blk_reg, cfg->base + SDIOC_BLK_CNTL_OFF);
    sys_write32(cmd->arg, cfg->base + SDIOC_ARG_OFF);
    sys_write32(xfer_reg, cfg->base + SDIOC_CMD_XFRMD_OFF);

    k_timeout_t cmd_timeout =
        (cmd->timeout_ms > 0) ? K_MSEC(cmd->timeout_ms) : K_MSEC(2000);
    uint32_t evts = k_event_wait(&drv->xfer_events, EVT_CMD_DONE | EVT_CMD_ERR,
                                 false, cmd_timeout);

    int rc = 0;
    if ((evts & EVT_CMD_DONE) == 0U) {
        rc = ((evts & EVT_CMD_ERR) != 0U) ? -EIO : -ETIMEDOUT;
        sdhc_mw320_error_recovery(cfg->base);
        goto out;
    }

    /* Read response registers */
    uint32_t rsp_type = cmd->response_type & SDHC_NATIVE_RESPONSE_MASK;
    if (rsp_type != SD_RSP_TYPE_NONE) {
        uint32_t r0 = sys_read32(cfg->base + SDIOC_RESP0_OFF);
        if (rsp_type == SD_RSP_TYPE_R2) {
            uint32_t r1 = sys_read32(cfg->base + SDIOC_RESP1_OFF);
            uint32_t r2 = sys_read32(cfg->base + SDIOC_RESP2_OFF);
            uint32_t r3 = sys_read32(cfg->base + SDIOC_RESP3_OFF);
            cmd->response[0] = r0 << 8U;
            cmd->response[1] = (r1 << 8U) | (r0 >> 24U);
            cmd->response[2] = (r2 << 8U) | (r1 >> 24U);
            cmd->response[3] = (r3 << 8U) | (r2 >> 24U);
        } else {
            cmd->response[0] = r0;
        }
    }

    if (xfer_data != NULL) {
        k_timeout_t data_timeout = (xfer_data->timeout_ms > 0)
                                       ? K_MSEC(xfer_data->timeout_ms)
                                       : K_MSEC(2000);
        uint32_t devts =
            k_event_wait(&drv->xfer_events, EVT_DATA_DONE | EVT_DATA_ERR, false,
                         data_timeout);
        if ((devts & EVT_DATA_DONE) == 0U) {
            rc = ((devts & EVT_DATA_ERR) != 0U) ? -EIO : -ETIMEDOUT;
            sdhc_mw320_error_recovery(cfg->base);
        } else {
            xfer_data->bytes_xfered = xfer_data->block_size * xfer_data->blocks;
        }
    }

out:
    key = irq_lock();
    sys_write32(sys_read32(cfg->base + SDIOC_I_SIG_EN_OFF) &
                    ~(SDIOC_INT_CMD_ALL | SDIOC_INT_DATA_ALL),
                cfg->base + SDIOC_I_SIG_EN_OFF);
    irq_unlock(key);

#if defined(CONFIG_PM)
    pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
    pm_policy_state_lock_put(PM_STATE_STANDBY, PM_ALL_SUBSTATES);
#endif

    k_mutex_unlock(&drv->lock);
    return rc;
}

static int sdhc_mw320_set_io(const struct device* dev, struct sdhc_io* ios) {
    const struct sdhc_mw320_config* cfg = dev->config;
    struct sdhc_mw320_data* drv = dev->data;

    if (ios == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&drv->lock, K_FOREVER);

    uint32_t cntl1 = sys_read32(cfg->base + SDIOC_CNTL1_OFF);

    if (ios->power_mode == SDHC_POWER_ON) {
        cntl1 |= SDIOC_CNTL1_BUSPWR;
    } else if (ios->power_mode == SDHC_POWER_OFF) {
        cntl1 &= ~SDIOC_CNTL1_BUSPWR;
    }

    if (ios->signal_voltage == SD_VOL_3_3_V) {
        cntl1 = (cntl1 & ~SDIOC_CNTL1_VLTGSEL_MASK) | SDIOC_VLTG_3V3;
    } else if (ios->signal_voltage == SD_VOL_3_0_V) {
        cntl1 = (cntl1 & ~SDIOC_CNTL1_VLTGSEL_MASK) | SDIOC_VLTG_3V0;
    } else if (ios->signal_voltage == SD_VOL_1_8_V) {
        cntl1 = (cntl1 & ~SDIOC_CNTL1_VLTGSEL_MASK) | SDIOC_VLTG_1V8;
    }

    if (ios->bus_width == SDHC_BUS_WIDTH4BIT) {
        cntl1 |= SDIOC_CNTL1_4BITMD;
    } else if (ios->bus_width == SDHC_BUS_WIDTH1BIT) {
        cntl1 &= ~SDIOC_CNTL1_4BITMD;
    }

    if (ios->clock != 0U) {
        if (ios->clock > SDHC_MW320_MAX_FREQ) {
            k_mutex_unlock(&drv->lock);
            return -ENOTSUP;
        }
        if (ios->clock > 25000000U) {
            cntl1 |= SDIOC_CNTL1_HISPEED;
        } else {
            cntl1 &= ~SDIOC_CNTL1_HISPEED;
        }
        drv->bus_clock = ios->clock;
    }

    drv->saved_cntl1 = cntl1;
    sys_write32(cntl1, cfg->base + SDIOC_CNTL1_OFF);

    k_mutex_unlock(&drv->lock);
    return 0;
}

static int sdhc_mw320_get_card_present(const struct device* dev) {
    const struct sdhc_mw320_config* cfg = dev->config;
    return ((sys_read32(cfg->base + SDIOC_STATE_OFF) & SDIOC_STATE_CDINSTD) !=
            0U)
               ? 1
               : 0;
}

static int sdhc_mw320_card_busy(const struct device* dev) {
    const struct sdhc_mw320_config* cfg = dev->config;
    return ((sys_read32(cfg->base + SDIOC_STATE_OFF) & SDIOC_STATE_DATACTV) !=
            0U)
               ? 1
               : 0;
}

static int sdhc_mw320_get_host_props(const struct device* dev,
                                     struct sdhc_host_props* props) {
    ARG_UNUSED(dev);

    if (props == NULL) {
        return -EINVAL;
    }

    memset(props, 0, sizeof(*props));
    props->f_max = SDHC_MW320_MAX_FREQ;
    props->f_min = SDHC_MW320_MIN_FREQ;
    props->power_delay = 10U;
    props->bus_4_bit_support = true;
    props->host_caps.high_spd_support = 1U;
    props->host_caps.sdma_support = 1U;
    props->host_caps.vol_330_support = 1U;
    props->host_caps.vol_300_support = 1U;
    props->host_caps.vol_180_support = 1U;
    return 0;
}

static int sdhc_mw320_enable_interrupt(const struct device* dev,
                                       sdhc_interrupt_cb_t callback,
                                       int sources, void* user_data) {
    const struct sdhc_mw320_config* cfg = dev->config;
    struct sdhc_mw320_data* drv = dev->data;

    unsigned int key = irq_lock();
    drv->int_cb = callback;
    drv->int_user_data = user_data;
    drv->int_sources |= sources;

    if ((sources & SDHC_INT_SDIO) != 0) {
        sys_write32(
            sys_read32(cfg->base + SDIOC_I_STAT_EN_OFF) | SDIOC_INT_CDINT,
            cfg->base + SDIOC_I_STAT_EN_OFF);
        sys_write32(
            sys_read32(cfg->base + SDIOC_I_SIG_EN_OFF) | SDIOC_INT_CDINT,
            cfg->base + SDIOC_I_SIG_EN_OFF);
    }
    irq_unlock(key);
    return 0;
}

static int sdhc_mw320_disable_interrupt(const struct device* dev, int sources) {
    const struct sdhc_mw320_config* cfg = dev->config;
    struct sdhc_mw320_data* drv = dev->data;

    unsigned int key = irq_lock();
    drv->int_sources &= ~sources;

    if ((sources & SDHC_INT_SDIO) != 0) {
        sys_write32(
            sys_read32(cfg->base + SDIOC_I_SIG_EN_OFF) & ~SDIOC_INT_CDINT,
            cfg->base + SDIOC_I_SIG_EN_OFF);
        sys_write32(
            sys_read32(cfg->base + SDIOC_I_STAT_EN_OFF) & ~SDIOC_INT_CDINT,
            cfg->base + SDIOC_I_STAT_EN_OFF);
    }
    irq_unlock(key);
    return 0;
}

static void sdhc_mw320_isr(const struct device* dev) {
    const struct sdhc_mw320_config* cfg = dev->config;
    struct sdhc_mw320_data* drv = dev->data;

    uint32_t status = sys_read32(cfg->base + SDIOC_I_STAT_OFF) &
                      sys_read32(cfg->base + SDIOC_I_STAT_EN_OFF);
    sys_write32(status, cfg->base + SDIOC_I_STAT_OFF);

    if ((status & SDIOC_INT_CMD_ALL) != 0U) {
        sys_write32(
            sys_read32(cfg->base + SDIOC_I_SIG_EN_OFF) & ~SDIOC_INT_CMD_ALL,
            cfg->base + SDIOC_I_SIG_EN_OFF);
        if ((status & SDIOC_INT_CMD_ERR) != 0U) {
            k_event_post(&drv->xfer_events, EVT_CMD_ERR);
        } else {
            k_event_post(&drv->xfer_events, EVT_CMD_DONE);
        }
    }

    if ((status & SDIOC_INT_DATA_ALL) != 0U) {
        sys_write32(
            sys_read32(cfg->base + SDIOC_I_SIG_EN_OFF) & ~SDIOC_INT_DATA_ALL,
            cfg->base + SDIOC_I_SIG_EN_OFF);
        if ((status & SDIOC_INT_DATA_ERR) != 0U) {
            k_event_post(&drv->xfer_events, EVT_DATA_ERR);
        } else {
            k_event_post(&drv->xfer_events, EVT_DATA_DONE);
        }
    }

    if ((status & SDIOC_INT_CDINT) != 0U) {
        if (drv->int_cb != NULL && (drv->int_sources & SDHC_INT_SDIO) != 0) {
            drv->int_cb(dev, SDHC_INT_SDIO, drv->int_user_data);
        }
    }
}

static int sdhc_mw320_pm_action(const struct device* dev,
                                enum pm_device_action action) {
    const struct sdhc_mw320_config* cfg = dev->config;
    struct sdhc_mw320_data* drv = dev->data;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON: {
            if (!device_is_ready(cfg->clock_dev)) {
                return -ENODEV;
            }
            int rc = clock_control_on(cfg->clock_dev, cfg->clock_id);
            if (rc != 0) {
                return rc;
            }

            uint32_t cur_rate = 0U;
            if (clock_control_get_rate(cfg->clock_dev, cfg->clock_id,
                                       &cur_rate) == 0 &&
                cur_rate > SDHC_MW320_MAX_FREQ) {
                (void)clock_control_set_rate(
                    cfg->clock_dev, cfg->clock_id,
                    (clock_control_subsys_rate_t)SDHC_MW320_MAX_FREQ);
            }

            /* Reset command and data lines */
            sys_write32(sys_read32(cfg->base + SDIOC_CNTL2_OFF) |
                            SDIOC_CNTL2_CMDSWRST | SDIOC_CNTL2_DATSWRST,
                        cfg->base + SDIOC_CNTL2_OFF);

            /* Enable card clock and internal clock, max data timeout (14) */
            uint32_t cntl2 = sys_read32(cfg->base + SDIOC_CNTL2_OFF);
            cntl2 |= SDIOC_CNTL2_MM4CLKEN | SDIOC_CNTL2_INTCLKEN;
            cntl2 = (cntl2 & ~SDIOC_CNTL2_DTOCNTR_MASK) |
                    (14U << SDIOC_CNTL2_DTOCNTR_SHIFT);
            sys_write32(cntl2, cfg->base + SDIOC_CNTL2_OFF);

            uint32_t cntl1 = drv->saved_cntl1;
            if (cntl1 == 0U) {
                cntl1 = (sys_read32(cfg->base + SDIOC_CNTL1_OFF) &
                         ~SDIOC_CNTL1_VLTGSEL_MASK) |
                        SDIOC_VLTG_3V3;
                drv->saved_cntl1 = cntl1;
            }
            sys_write32(cntl1, cfg->base + SDIOC_CNTL1_OFF);

            /* Restore interrupt enables and clear stale status */
            sys_write32(0U, cfg->base + SDIOC_I_SIG_EN_OFF);
            sys_write32(0U, cfg->base + SDIOC_I_STAT_EN_OFF);
            sys_write32(0xFFFFFFFFU, cfg->base + SDIOC_I_STAT_OFF);
            if ((drv->int_sources & SDHC_INT_SDIO) != 0) {
                sys_write32(SDIOC_INT_CDINT, cfg->base + SDIOC_I_STAT_EN_OFF);
                sys_write32(SDIOC_INT_CDINT, cfg->base + SDIOC_I_SIG_EN_OFF);
            }
            return 0;
        }

        case PM_DEVICE_ACTION_RESUME:
            if (clock_control_get_status(cfg->clock_dev, cfg->clock_id) !=
                CLOCK_CONTROL_STATUS_ON) {
                return clock_control_on(cfg->clock_dev, cfg->clock_id);
            }
            return 0;

        case PM_DEVICE_ACTION_SUSPEND:
            if (clock_control_get_status(cfg->clock_dev, cfg->clock_id) ==
                CLOCK_CONTROL_STATUS_ON) {
                uint32_t busy_mask = SDIOC_STATE_CCMDINHBT |
                                     SDIOC_STATE_DCMDINHBT |
                                     SDIOC_STATE_DATACTV;
                if ((sys_read32(cfg->base + SDIOC_STATE_OFF) & busy_mask) !=
                    0U) {
                    return -EBUSY;
                }
                return clock_control_off(cfg->clock_dev, cfg->clock_id);
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int sdhc_mw320_init(const struct device* dev) {
    const struct sdhc_mw320_config* cfg = dev->config;
    struct sdhc_mw320_data* drv = dev->data;

    k_mutex_init(&drv->lock);
    k_event_init(&drv->xfer_events);

    cfg->irq_config_func(dev);
    return pm_device_driver_init(dev, sdhc_mw320_pm_action);
}

static DEVICE_API(sdhc, sdhc_mw320_api) = {
    .reset = sdhc_mw320_reset,
    .request = sdhc_mw320_request,
    .set_io = sdhc_mw320_set_io,
    .get_card_present = sdhc_mw320_get_card_present,
    .card_busy = sdhc_mw320_card_busy,
    .get_host_props = sdhc_mw320_get_host_props,
    .enable_interrupt = sdhc_mw320_enable_interrupt,
    .disable_interrupt = sdhc_mw320_disable_interrupt,
};

static void sdhc_mw320_irq_config(const struct device* dev) {
    ARG_UNUSED(dev);
    IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), sdhc_mw320_isr,
                DEVICE_DT_INST_GET(0), 0);
    irq_enable(DT_INST_IRQN(0));
}

static const struct sdhc_mw320_config sdhc_mw320_cfg = {
    .base = DT_INST_REG_ADDR(0),
    .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(0)),
    .clock_id = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(0, id),
    .irq_config_func = sdhc_mw320_irq_config,
};

static struct sdhc_mw320_data sdhc_mw320_drv_data;

PM_DEVICE_DT_INST_DEFINE(0, sdhc_mw320_pm_action);

DEVICE_DT_INST_DEFINE(0, sdhc_mw320_init, PM_DEVICE_DT_INST_GET(0),
                      &sdhc_mw320_drv_data, &sdhc_mw320_cfg, POST_KERNEL,
                      CONFIG_SDHC_INIT_PRIORITY, &sdhc_mw320_api);
