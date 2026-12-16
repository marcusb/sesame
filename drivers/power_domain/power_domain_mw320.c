#define DT_DRV_COMPAT nxp_mw320_power_domain

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/pm/pm.h>
#include <zephyr/sys/util.h>

#include "pmu_mw320.h"
#include "pmu_mw320_regs.h"

/* ~25 us pad regulator stabilization spin at 200 MHz */
#define MW320_VDDIO_STABILIZE_NOPS 0x1400U
/* Table 675 wl_pd_del_cfg default is 30 ms */
#define MW320_WLAN_POR_DELAY_MS 35

/* Matches enum order in dts/bindings/power-domain/nxp,mw320-power-domain.yaml
 */
enum mw320_pd_id {
    MW320_PD_AON = 0,
    MW320_PD_MEM = 1,
    MW320_PD_MCU = 2,
    MW320_PD_VDDIO0 = 3,
    MW320_PD_VDDIO1 = 4,
    MW320_PD_VDDIO2 = 5,
    MW320_PD_VDDIO3 = 6,
    MW320_PD_WLAN = 7,
};

struct mw320_pd_config {
    enum mw320_pd_id domain;
    uint16_t vddio_mv;
};

static uint32_t mw320_apply_vddio_volt(uint32_t pad, uint32_t v25_bit,
                                       uint32_t v18_bit, uint16_t mv) {
    pad &= ~(v25_bit | v18_bit);
    if (mv == 1800U) {
        pad |= v18_bit;
    } else if (mv == 2500U) {
        pad |= v25_bit;
    }
    return pad;
}

static bool mw320_pd_pad_enable(const struct mw320_pd_config* cfg) {
    bool newly_enabled = false;
    k_spinlock_key_t key = pmu_mw320_lock();
    uint32_t pad = pmu_mw320_get_pad_pwr_cfg();

    if (cfg->domain == MW320_PD_AON) {
        newly_enabled = (pad & MW320_PMU_IO_PAD_GPIO_AON_PDB) == 0U;
        pad = mw320_apply_vddio_volt(pad, MW320_PMU_IO_PAD_GPIO_AON_V25,
                                     MW320_PMU_IO_PAD_GPIO_AON_V18,
                                     cfg->vddio_mv);
        pad |= MW320_PMU_IO_PAD_GPIO_AON_PDB;
        pmu_mw320_set_pad_pwr_cfg(pad);
    } else if (cfg->domain >= MW320_PD_VDDIO0 &&
               cfg->domain <= MW320_PD_VDDIO3) {
        uint32_t idx = (uint32_t)(cfg->domain - MW320_PD_VDDIO0);
        uint32_t pdb = MW320_PMU_IO_PAD_GPIO_PDB(idx);
        uint32_t low_vddb = MW320_PMU_IO_PAD_GPIO_LOW_VDDB(idx);

        newly_enabled = (pad & (pdb | low_vddb)) != (pdb | low_vddb);
        pad = mw320_apply_vddio_volt(pad, MW320_PMU_IO_PAD_GPIO_V25(idx),
                                     MW320_PMU_IO_PAD_GPIO_V18(idx),
                                     cfg->vddio_mv);
        pad |= pdb | low_vddb;
        pmu_mw320_set_pad_pwr_cfg(pad);
    }

    pmu_mw320_unlock(key);

    if (newly_enabled) {
        for (volatile uint32_t i = 0U; i < MW320_VDDIO_STABILIZE_NOPS; i++) {
            __NOP();
        }
    }
    return newly_enabled;
}

static void mw320_pd_pad_disable(const struct mw320_pd_config* cfg) {
    if (cfg->domain < MW320_PD_VDDIO0 || cfg->domain > MW320_PD_VDDIO3) {
        return;
    }

    uint32_t idx = (uint32_t)(cfg->domain - MW320_PD_VDDIO0);
    k_spinlock_key_t key = pmu_mw320_lock();
    uint32_t pad = pmu_mw320_get_pad_pwr_cfg();

    pad &=
        ~(MW320_PMU_IO_PAD_GPIO_PDB(idx) | MW320_PMU_IO_PAD_GPIO_LOW_VDDB(idx));
    pmu_mw320_set_pad_pwr_cfg(pad);
    pmu_mw320_unlock(key);
}

static bool mw320_pd_wlan_enable(void) {
    k_spinlock_key_t key = pmu_mw320_lock();
    uint32_t wlan = pmu_mw320_get_wlan_ctrl();
    bool newly_enabled = (wlan & MW320_PMU_WLAN_CTRL_PD) == 0U;

    wlan |= MW320_PMU_WLAN_CTRL_PD;
    pmu_mw320_set_wlan_ctrl(wlan);
    pmu_mw320_unlock(key);

    if (newly_enabled && !k_is_pre_kernel() && k_can_yield()) {
        k_msleep(MW320_WLAN_POR_DELAY_MS);
    }
    return newly_enabled;
}

static void mw320_pd_wlan_disable(void) {
    k_spinlock_key_t key = pmu_mw320_lock();
    uint32_t wlan = pmu_mw320_get_wlan_ctrl();

    wlan &= ~MW320_PMU_WLAN_CTRL_PD;
    pmu_mw320_set_wlan_ctrl(wlan);
    pmu_mw320_unlock(key);
}

#ifdef CONFIG_PM_DEVICE_POWER_DOMAIN
struct mw320_pd_visitor_ctx {
    const struct device* domain;
    enum pm_device_action action;
    bool auto_suspend_active;
};

static int mw320_pd_notify_visitor(const struct device* dev, void* context) {
    struct mw320_pd_visitor_ctx* ctx = context;

    if (dev->pm_base == NULL || dev->pm_base->domain != ctx->domain) {
        return 0;
    }

    if (ctx->action == PM_DEVICE_ACTION_TURN_OFF && ctx->auto_suspend_active &&
        dev->pm_base->state == PM_DEVICE_STATE_ACTIVE) {
        (void)pm_device_action_run(dev, PM_DEVICE_ACTION_SUSPEND);
        atomic_set_bit(&dev->pm_base->flags, PM_DEVICE_FLAG_PD_SUSPENDED);
    }

    (void)pm_device_action_run(dev, ctx->action);

    if (ctx->action == PM_DEVICE_ACTION_TURN_ON &&
        atomic_test_and_clear_bit(&dev->pm_base->flags,
                                  PM_DEVICE_FLAG_PD_SUSPENDED)) {
        if (!atomic_test_bit(&dev->pm_base->flags,
                             PM_DEVICE_FLAG_TURN_ON_FAILED)) {
            (void)pm_device_action_run(dev, PM_DEVICE_ACTION_RESUME);
        }
    }

    return 0;
}

static void mw320_pd_notify_children(const struct device* dev,
                                     enum pm_device_action action,
                                     bool auto_suspend_active) {
    struct mw320_pd_visitor_ctx ctx = {
        .domain = dev,
        .action = action,
        .auto_suspend_active = auto_suspend_active,
    };

    (void)device_supported_foreach(dev, mw320_pd_notify_visitor, &ctx);
}
#else
static void mw320_pd_notify_children(const struct device* dev,
                                     enum pm_device_action action,
                                     bool auto_suspend_active) {
    ARG_UNUSED(dev);
    ARG_UNUSED(action);
    ARG_UNUSED(auto_suspend_active);
}
#endif

static bool mw320_system_pm_active(void) {
#ifdef CONFIG_PM
    const struct pm_state_info* next = pm_state_next_get(_current_cpu->id);
    return (next != NULL) && (next->state != PM_STATE_ACTIVE);
#else
    return false;
#endif
}

static bool mw320_mcu_loses_power_on_suspend(void) {
#ifdef CONFIG_PM
    const struct pm_state_info* next = pm_state_next_get(_current_cpu->id);
    return (next != NULL) && (next->state == PM_STATE_SUSPEND_TO_RAM);
#else
    return false;
#endif
}

static bool mw320_wlan_loses_power_on_suspend(void) {
#ifdef CONFIG_PM
    const struct pm_state_info* next = pm_state_next_get(_current_cpu->id);
    if (next != NULL && next->state != PM_STATE_ACTIVE) {
        /*
         * MCI PM2/PM3 leave the WLAN domain in its current WPM1/WPM2 state so
         * WLAN can wake the MCU via WIFIWKUP; only PM4 forces WPM2.
         */
        return next->state == PM_STATE_SOFT_OFF;
    }
#endif
    return true;
}

static int mw320_pd_pm_action(const struct device* dev,
                              enum pm_device_action action) {
    const struct mw320_pd_config* cfg = dev->config;

    switch (action) {
        case PM_DEVICE_ACTION_RESUME:
            if (cfg->domain == MW320_PD_WLAN) {
                if (mw320_wlan_loses_power_on_suspend()) {
                    (void)mw320_pd_wlan_enable();
                    mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_ON,
                                             true);
                }
            } else if (cfg->domain == MW320_PD_MCU) {
                if (mw320_mcu_loses_power_on_suspend()) {
                    mw320_clock_restore_context();
                    mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_ON,
                                             true);
                }
            } else if (cfg->domain == MW320_PD_VDDIO2 &&
                       mw320_system_pm_active()) {
                /* VDDIO2 (QSPI flash pads) is sequenced inside RAM-resident
                 * pm_state_set() around QSPI 0xB9/0xAB.
                 */
            } else {
                (void)mw320_pd_pad_enable(cfg);
            }
            return 0;

        case PM_DEVICE_ACTION_SUSPEND:
            if (cfg->domain == MW320_PD_WLAN) {
                if (mw320_wlan_loses_power_on_suspend()) {
                    mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_OFF,
                                             true);
                    mw320_pd_wlan_disable();
                }
            } else if (cfg->domain == MW320_PD_MCU) {
                if (mw320_mcu_loses_power_on_suspend()) {
                    mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_OFF,
                                             true);
                    mw320_clock_save_context();
                }
            } else if (cfg->domain == MW320_PD_VDDIO2 &&
                       mw320_system_pm_active()) {
                /* Sequenced inside pm_state_set() after QSPI 0xB9 DPD. */
            } else {
                mw320_pd_pad_disable(cfg);
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_ON:
            if (cfg->domain == MW320_PD_MCU) {
                mw320_clock_restore_context();
                mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_ON, false);
            } else if (cfg->domain >= MW320_PD_VDDIO0 &&
                       cfg->domain <= MW320_PD_VDDIO3) {
                mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_ON, false);
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_OFF:
            if (cfg->domain == MW320_PD_MCU) {
                mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_OFF, false);
                mw320_clock_save_context();
            } else if (cfg->domain >= MW320_PD_VDDIO0 &&
                       cfg->domain <= MW320_PD_VDDIO3) {
                mw320_pd_notify_children(dev, PM_DEVICE_ACTION_TURN_OFF, false);
            }
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int mw320_pd_init(const struct device* dev) {
    return pm_device_driver_init(dev, mw320_pd_pm_action);
}

#define MW320_PD_PRIO(inst)                                    \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, power_domains),    \
                (CONFIG_POWER_DOMAIN_MW320_SUB_INIT_PRIORITY), \
                (CONFIG_POWER_DOMAIN_MW320_INIT_PRIORITY))

#define MW320_PD_INIT(inst)                                                 \
    static const struct mw320_pd_config mw320_pd_cfg_##inst = {             \
        .domain = (enum mw320_pd_id)DT_INST_ENUM_IDX(inst, domain),         \
        .vddio_mv = (uint16_t)DT_INST_PROP_OR(inst, vddio_mv, 3300),        \
    };                                                                      \
    PM_DEVICE_DT_INST_DEFINE(inst, mw320_pd_pm_action);                     \
    DEVICE_DT_INST_DEFINE(inst, mw320_pd_init, PM_DEVICE_DT_INST_GET(inst), \
                          NULL, &mw320_pd_cfg_##inst, PRE_KERNEL_1,         \
                          MW320_PD_PRIO(inst), NULL);

DT_INST_FOREACH_STATUS_OKAY(MW320_PD_INIT)
