#ifndef DRIVERS_POWER_DOMAIN_PMU_MW320_H_
#define DRIVERS_POWER_DOMAIN_PMU_MW320_H_

#include <stdint.h>
#include <zephyr/spinlock.h>

/* Shared PMU spinlock serializing all PMU register read-modify-writes. */
k_spinlock_key_t pmu_mw320_lock(void);
void pmu_mw320_unlock(k_spinlock_key_t key);

/* IO_PAD_PWR_CFG accessors (caller holds pmu_mw320_lock for RMW). */
uint32_t pmu_mw320_get_pad_pwr_cfg(void);
void pmu_mw320_set_pad_pwr_cfg(uint32_t val);

/* WLAN_CTRL accessors (caller holds pmu_mw320_lock for RMW). */
uint32_t pmu_mw320_get_wlan_ctrl(void);
void pmu_mw320_set_wlan_ctrl(uint32_t val);

/* Reset-cause accessors for hwinfo_mw320. */
uint32_t pmu_mw320_get_last_reset_cause(void);
void pmu_mw320_clear_last_reset_cause(uint32_t mask);

/* Low-level RC32M / SYS_CLK helpers shared by clock init, PM, and reboot. */
void pmu_mw320_enable_rc32m_locked(void);
void pmu_mw320_set_sys_clk_source_locked(uint32_t src);

/* Power-cycle the WLAN domain before system reboot. */
void pmu_mw320_reboot_wlan_reset(void);

#endif /* DRIVERS_POWER_DOMAIN_PMU_MW320_H_ */
