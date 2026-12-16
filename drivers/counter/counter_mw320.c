#define DT_DRV_COMPAT nxp_mw320_rtc

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/timer/system_timer_lpm.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "pmu_mw320.h"

LOG_MODULE_REGISTER(counter_mw320, CONFIG_COUNTER_LOG_LEVEL);

/* MW320 RTC register offsets */
#define RTC_CNT_EN_REG_OFF 0x00U
#define RTC_INT_RAW_REG_OFF 0x20U
#define RTC_INT_MSK_REG_OFF 0x28U
#define RTC_CNT_CNTL_REG_OFF 0x40U
#define RTC_CNT_VAL_REG_OFF 0x50U
#define RTC_CNT_UPP_VAL_REG_OFF 0x60U
#define RTC_CNT_ALARM_VAL_REG_OFF 0x70U
#define RTC_CLK_CNTL_REG_OFF 0x80U

/* CNT_EN_REG bits */
#define RTC_CNT_START BIT(0)
#define RTC_CNT_STOP BIT(1)
#define RTC_CNT_RESET BIT(2)
#define RTC_CNT_RUN BIT(16)
#define RTC_CNT_RST_DONE BIT(17)
#define RTC_STS_RESETN BIT(18)

/* INT_RAW_REG / INT_MSK_REG bits (1 = masked in INT_MSK_REG) */
#define RTC_INT_ALARM BIT(15)
#define RTC_INT_OVERFLOW BIT(16)
#define RTC_INT_ALL (RTC_INT_ALARM | RTC_INT_OVERFLOW)

/* CNT_CNTL_REG bits */
#define RTC_CNT_CNTL_AUTO_UPDATE (2U << 8)

/* CLK_CNTL_REG bits */
#define RTC_CLK_DIV_SHIFT 8U
#define RTC_CLK_DIV_MASK 0xF00U

struct counter_mw320_config {
    struct counter_config_info info;
    uintptr_t base;
    const struct device* clock_dev;
    clock_control_subsys_t clock_subsys;
    uint8_t clk_div;
    uint8_t irqn;
    void (*irq_config_func)(const struct device* dev);
};

struct counter_mw320_data {
    counter_alarm_callback_t alarm_callback;
    void* alarm_user_data;
    uint32_t user_alarm_tick;
    bool user_alarm_active;
    uint32_t lpm_enter_tick;
    uint32_t lpm_alarm_tick;
    bool lpm_alarm_active;
    counter_top_callback_t top_callback;
    void* top_user_data;
    uint32_t overflow_count;
};

static void rtc_enable_irqs(uintptr_t base, uint32_t mask) {
    uint32_t val = sys_read32(base + RTC_INT_MSK_REG_OFF);
    sys_write32(val & ~(mask & RTC_INT_ALL), base + RTC_INT_MSK_REG_OFF);
}

static void rtc_disable_irqs(uintptr_t base, uint32_t mask) {
    uint32_t val = sys_read32(base + RTC_INT_MSK_REG_OFF);
    sys_write32(val | (mask & RTC_INT_ALL), base + RTC_INT_MSK_REG_OFF);
}

static void rtc_start_hw(uintptr_t base) {
    if ((sys_read32(base + RTC_CNT_EN_REG_OFF) & RTC_CNT_RUN) == 0U) {
        sys_write32(RTC_CNT_START, base + RTC_CNT_EN_REG_OFF);
        while ((sys_read32(base + RTC_CNT_EN_REG_OFF) & RTC_CNT_RUN) == 0U) {
        }
    }
}

static void rtc_stop_hw(uintptr_t base) {
    if ((sys_read32(base + RTC_CNT_EN_REG_OFF) & RTC_CNT_RUN) != 0U) {
        sys_write32(RTC_CNT_STOP, base + RTC_CNT_EN_REG_OFF);
        while ((sys_read32(base + RTC_CNT_EN_REG_OFF) & RTC_CNT_RUN) != 0U) {
        }
    }
}

static void rtc_reset_hw(uintptr_t base) {
    do {
        sys_write32(RTC_CNT_RESET, base + RTC_CNT_EN_REG_OFF);
        for (uint32_t i = 0U;
             (i < 10000U) &&
             ((sys_read32(base + RTC_CNT_EN_REG_OFF) & RTC_CNT_RST_DONE) == 0U);
             i++) {
        }
    } while ((sys_read32(base + RTC_CNT_EN_REG_OFF) & RTC_CNT_RST_DONE) == 0U);
}

static void rtc_update_hw_alarm_locked(const struct counter_mw320_config* cfg,
                                       struct counter_mw320_data* data) {
    if (!data->user_alarm_active && !data->lpm_alarm_active) {
        rtc_disable_irqs(cfg->base, RTC_INT_ALARM);
        pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_RTC, false);
        return;
    }

    uint32_t target;
    if (data->user_alarm_active && data->lpm_alarm_active) {
        target = ((int32_t)(data->user_alarm_tick - data->lpm_alarm_tick) <= 0)
                     ? data->user_alarm_tick
                     : data->lpm_alarm_tick;
    } else if (data->user_alarm_active) {
        target = data->user_alarm_tick;
    } else {
        target = data->lpm_alarm_tick;
    }

    sys_write32(target, cfg->base + RTC_CNT_ALARM_VAL_REG_OFF);
    sys_write32(RTC_INT_ALARM, cfg->base + RTC_INT_RAW_REG_OFF);
    rtc_enable_irqs(cfg->base, RTC_INT_ALARM);

    if (data->lpm_alarm_active) {
        pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_RTC);
        pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_RTC, true);
    }

    uint32_t now = sys_read32(cfg->base + RTC_CNT_VAL_REG_OFF);
    if ((int32_t)(target - now) <= 0) {
        NVIC_SetPendingIRQ(cfg->irqn);
    }
}

static int counter_mw320_start(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;

    rtc_start_hw(config->base);
    rtc_enable_irqs(config->base, RTC_INT_OVERFLOW);
    return 0;
}

static int counter_mw320_stop(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;
    struct counter_mw320_data* data = dev->data;

    unsigned int key = irq_lock();
    data->user_alarm_active = false;
    data->alarm_callback = NULL;
    data->lpm_alarm_active = false;
    rtc_disable_irqs(config->base, RTC_INT_ALL);
    irq_unlock(key);

    rtc_stop_hw(config->base);
    return 0;
}

static int counter_mw320_get_value(const struct device* dev, uint32_t* ticks) {
    const struct counter_mw320_config* config = dev->config;

    *ticks = sys_read32(config->base + RTC_CNT_VAL_REG_OFF);
    return 0;
}

static int counter_mw320_set_channel_alarm(
    const struct device* dev, uint8_t chan_id,
    const struct counter_alarm_cfg* alarm_cfg) {
    const struct counter_mw320_config* config = dev->config;
    struct counter_mw320_data* data = dev->data;

    if (chan_id != 0U || alarm_cfg == NULL) {
        return -EINVAL;
    }

    unsigned int key = irq_lock();

    if (data->user_alarm_active) {
        irq_unlock(key);
        return -EBUSY;
    }

    uint32_t current = sys_read32(config->base + RTC_CNT_VAL_REG_OFF);
    uint32_t alarm_ticks;

    if ((alarm_cfg->flags & COUNTER_ALARM_CFG_ABSOLUTE) == 0U) {
        uint32_t delta = (alarm_cfg->ticks == 0U) ? 1U : alarm_cfg->ticks;
        alarm_ticks = current + delta;
    } else {
        alarm_ticks = alarm_cfg->ticks;
        if ((int32_t)(alarm_ticks - current) <= 0) {
            if ((alarm_cfg->flags & COUNTER_ALARM_CFG_EXPIRE_WHEN_LATE) != 0U) {
                alarm_ticks = current + 1U;
            } else {
                irq_unlock(key);
                return -ETIME;
            }
        }
    }

    data->alarm_callback = alarm_cfg->callback;
    data->alarm_user_data = alarm_cfg->user_data;
    data->user_alarm_tick = alarm_ticks;
    data->user_alarm_active = true;

    rtc_update_hw_alarm_locked(config, data);
    irq_unlock(key);

    return 0;
}

static int counter_mw320_cancel_alarm(const struct device* dev,
                                      uint8_t chan_id) {
    const struct counter_mw320_config* config = dev->config;
    struct counter_mw320_data* data = dev->data;

    if (chan_id != 0U) {
        return -EINVAL;
    }

    unsigned int key = irq_lock();
    data->user_alarm_active = false;
    data->alarm_callback = NULL;
    rtc_update_hw_alarm_locked(config, data);
    irq_unlock(key);

    return 0;
}

static int counter_mw320_set_top_value(const struct device* dev,
                                       const struct counter_top_cfg* cfg) {
    const struct counter_mw320_config* config = dev->config;
    struct counter_mw320_data* data = dev->data;

    if (cfg->ticks == 0U) {
        return -EINVAL;
    }

    sys_write32(cfg->ticks, config->base + RTC_CNT_UPP_VAL_REG_OFF);
    data->top_callback = cfg->callback;
    data->top_user_data = cfg->user_data;

    if ((cfg->flags & COUNTER_TOP_CFG_DONT_RESET) == 0U) {
        rtc_reset_hw(config->base);
    }

    return 0;
}

static uint32_t counter_mw320_get_pending_int(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;

    return ((sys_read32(config->base + RTC_INT_RAW_REG_OFF) & RTC_INT_ALARM) !=
            0U)
               ? 1U
               : 0U;
}

static uint32_t counter_mw320_get_top_value(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;

    return sys_read32(config->base + RTC_CNT_UPP_VAL_REG_OFF);
}

static uint32_t counter_mw320_get_freq(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;

    return config->info.freq;
}

static int counter_mw320_reset(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;

    rtc_reset_hw(config->base);
    return 0;
}

static void counter_mw320_isr(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;
    struct counter_mw320_data* data = dev->data;
    uint32_t status = sys_read32(config->base + RTC_INT_RAW_REG_OFF);
    uint32_t now = sys_read32(config->base + RTC_CNT_VAL_REG_OFF);

    bool user_expired = data->user_alarm_active &&
                        ((int32_t)(now - data->user_alarm_tick) >= 0);
    bool lpm_expired =
        data->lpm_alarm_active && ((int32_t)(now - data->lpm_alarm_tick) >= 0);

    if ((status & RTC_INT_ALARM) != 0U || user_expired || lpm_expired) {
        pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_RTC);
        sys_write32(RTC_INT_ALARM, config->base + RTC_INT_RAW_REG_OFF);

        if (lpm_expired) {
            data->lpm_alarm_active = false;
        }

        counter_alarm_callback_t cb = NULL;
        void* user_data = NULL;
        if (user_expired) {
            cb = data->alarm_callback;
            user_data = data->alarm_user_data;
            data->alarm_callback = NULL;
            data->user_alarm_active = false;
        }

        rtc_update_hw_alarm_locked(config, data);

        if (cb != NULL) {
            cb(dev, 0, now, user_data);
        }
    }

    if ((status & RTC_INT_OVERFLOW) != 0U) {
        sys_write32(RTC_INT_OVERFLOW, config->base + RTC_INT_RAW_REG_OFF);
        data->overflow_count++;

        if (data->top_callback != NULL) {
            data->top_callback(dev, data->top_user_data);
        }
    }
}

static int counter_mw320_pm_action(const struct device* dev,
                                   enum pm_device_action action) {
    const struct counter_mw320_config* config = dev->config;
    struct counter_mw320_data* data = dev->data;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON: {
            if (!device_is_ready(config->clock_dev)) {
                return -ENODEV;
            }
            int err = clock_control_on(config->clock_dev, config->clock_subsys);
            if (err < 0) {
                return err;
            }

            if ((sys_read32(config->base + RTC_CNT_EN_REG_OFF) & RTC_CNT_RUN) ==
                0U) {
                while ((sys_read32(config->base + RTC_CNT_EN_REG_OFF) &
                        RTC_STS_RESETN) == 0U) {
                }
                sys_write32(RTC_CNT_CNTL_AUTO_UPDATE,
                            config->base + RTC_CNT_CNTL_REG_OFF);
                sys_write32(((uint32_t)config->clk_div << RTC_CLK_DIV_SHIFT) &
                                RTC_CLK_DIV_MASK,
                            config->base + RTC_CLK_CNTL_REG_OFF);
                sys_write32(config->info.max_top_value,
                            config->base + RTC_CNT_UPP_VAL_REG_OFF);
                rtc_reset_hw(config->base);
            }

            counter_mw320_start(dev);
            return 0;
        }

        case PM_DEVICE_ACTION_SUSPEND:
            if (data->user_alarm_active || data->lpm_alarm_active ||
                pm_device_wakeup_is_enabled(dev)) {
                pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_RTC);
                pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_RTC, true);
            }
            return 0;

        case PM_DEVICE_ACTION_RESUME:
            if ((pmu_mw320_wakeup_get_status() & PMU_MW320_WAKEUP_RTC) != 0U) {
                pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_RTC);
            }
            if (!data->lpm_alarm_active) {
                pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_RTC, false);
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int counter_mw320_init(const struct device* dev) {
    const struct counter_mw320_config* config = dev->config;

    config->irq_config_func(dev);
    return pm_device_driver_init(dev, counter_mw320_pm_action);
}

static DEVICE_API(counter, counter_mw320_driver_api) = {
    .start = counter_mw320_start,
    .stop = counter_mw320_stop,
    .get_value = counter_mw320_get_value,
    .set_alarm = counter_mw320_set_channel_alarm,
    .cancel_alarm = counter_mw320_cancel_alarm,
    .set_top_value = counter_mw320_set_top_value,
    .get_pending_int = counter_mw320_get_pending_int,
    .get_top_value = counter_mw320_get_top_value,
    .get_freq = counter_mw320_get_freq,
    .reset = counter_mw320_reset,
};

#define COUNTER_MW320_INIT(n)                                                  \
    static void counter_mw320_irq_config_##n(const struct device* dev);        \
                                                                               \
    static const struct counter_mw320_config counter_mw320_config_##n = {      \
        .info =                                                                \
            {                                                                  \
                .max_top_value = UINT32_MAX,                                   \
                .freq =                                                        \
                    32768U / (1U << DT_INST_PROP_OR(n, clock_divider_exp, 5)), \
                .flags = COUNTER_CONFIG_INFO_COUNT_UP,                         \
                .channels = 1,                                                 \
            },                                                                 \
        .base = DT_INST_REG_ADDR(n),                                           \
        .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                    \
        .clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id),    \
        .clk_div = (uint8_t)DT_INST_PROP_OR(n, clock_divider_exp, 5),          \
        .irqn = (uint8_t)DT_INST_IRQN(n),                                      \
        .irq_config_func = counter_mw320_irq_config_##n,                       \
    };                                                                         \
                                                                               \
    static struct counter_mw320_data counter_mw320_data_##n;                   \
                                                                               \
    PM_DEVICE_DT_INST_DEFINE(n, counter_mw320_pm_action);                      \
    DEVICE_DT_INST_DEFINE(n, counter_mw320_init, PM_DEVICE_DT_INST_GET(n),     \
                          &counter_mw320_data_##n, &counter_mw320_config_##n,  \
                          POST_KERNEL, CONFIG_COUNTER_INIT_PRIORITY,           \
                          &counter_mw320_driver_api);                          \
                                                                               \
    static void counter_mw320_irq_config_##n(const struct device* dev) {       \
        ARG_UNUSED(dev);                                                       \
        IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority),                 \
                    counter_mw320_isr, DEVICE_DT_INST_GET(n), 0);              \
        irq_enable(DT_INST_IRQN(n));                                           \
    }

DT_INST_FOREACH_STATUS_OKAY(COUNTER_MW320_INIT)

#if defined(CONFIG_SYSTEM_TIMER_LPM_COMPANION_HOOKS) && \
    DT_HAS_COMPAT_STATUS_OKAY(nxp_mw320_rtc)
void z_sys_clock_lpm_enter(uint64_t max_lpm_time_us) {
    const struct device* dev = DEVICE_DT_INST_GET(0);
    const struct counter_mw320_config* cfg = dev->config;
    struct counter_mw320_data* data = dev->data;

    unsigned int key = irq_lock();
    uint32_t now = sys_read32(cfg->base + RTC_CNT_VAL_REG_OFF);
    uint64_t freq = (uint64_t)cfg->info.freq;
    uint64_t ticks64 = ((max_lpm_time_us * freq) + 999999ULL) / 1000000ULL;
    uint32_t delta = (uint32_t)CLAMP(ticks64, 2ULL, 0x7FFFFFFFULL);

    data->lpm_enter_tick = now;
    data->lpm_alarm_tick = now + delta;
    data->lpm_alarm_active = true;
    rtc_update_hw_alarm_locked(cfg, data);
    irq_unlock(key);
}

uint64_t z_sys_clock_lpm_exit(void) {
    const struct device* dev = DEVICE_DT_INST_GET(0);
    const struct counter_mw320_config* cfg = dev->config;
    struct counter_mw320_data* data = dev->data;

    unsigned int key = irq_lock();
    uint32_t now = sys_read32(cfg->base + RTC_CNT_VAL_REG_OFF);
    uint32_t elapsed_ticks = now - data->lpm_enter_tick;

    data->lpm_alarm_active = false;
    rtc_update_hw_alarm_locked(cfg, data);

    if (data->user_alarm_active &&
        ((int32_t)(now - data->user_alarm_tick) >= 0)) {
        NVIC_SetPendingIRQ(cfg->irqn);
    }
    irq_unlock(key);

    return ((uint64_t)elapsed_ticks * 1000000ULL) / (uint64_t)cfg->info.freq;
}
#endif
