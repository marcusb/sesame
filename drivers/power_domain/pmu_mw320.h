#ifndef DRIVERS_POWER_DOMAIN_PMU_MW320_H_
#define DRIVERS_POWER_DOMAIN_PMU_MW320_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

enum pmu_mw320_wakeup_src {
    PMU_MW320_WAKEUP_PIN0 = BIT(0),
    PMU_MW320_WAKEUP_PIN1 = BIT(1),
    PMU_MW320_WAKEUP_WLAN = BIT(2),
    PMU_MW320_WAKEUP_RTC = BIT(3),
    PMU_MW320_WAKEUP_COMP = BIT(4),
};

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

/* Wakeup source control for RTC, GPIO22/23 (EXTPIN0/1), WLAN, and ULP_COMP. */
void pmu_mw320_wakeup_enable(uint32_t src_mask, bool enable);
void pmu_mw320_wakeup_pin_set_high(uint8_t pin_idx, bool active_high);
uint32_t pmu_mw320_wakeup_get_status(void);
void pmu_mw320_wakeup_clear(uint32_t src_mask);

/* Track configured pins (0..49) mapped to VDDIO0..3 (0..3) and AON (4). */
void pmu_mw320_pin_ref_set(uint32_t pin, bool active);
uint32_t pmu_mw320_vddio_active_pin_count(uint32_t bank_idx);

/* Clock divider context save/restore across VDD_MCU power-off (PM3). */
void mw320_clock_save_context(void);
void mw320_clock_restore_context(void);

/* RAM-resident QSPI NOR Deep Power-Down / XIP context helpers (flash_mw320). */
int mw320_flash_power_down(bool down);
void mw320_flash_save_context(void);
void mw320_flash_restore_context(void);

/* Low-level RC32M / SYS_CLK helpers shared by clock init, PM, and reboot. */
void pmu_mw320_enable_rc32m_locked(void);
void pmu_mw320_set_sys_clk_source_locked(uint32_t src);

/* Power-cycle the WLAN domain before system reboot. */
void pmu_mw320_reboot_wlan_reset(void);

/* Pulse PMU->WLAN_CTRL1.MCI_WL_WAKEUP to wake the SD8801 radio from WPM1. */
void pmu_mw320_wlan_wakeup_pulse(void);

/* Assembly PM3 CPU context save/restore entry (pm3_mw320.S). */
int mw320_pm3_sleep_cpu(void);

/* System PM capabilities and residency transition counters. */
bool pmu_mw320_pm3_is_supported(void);
uint32_t pmu_mw320_pm1_get_count(void);
uint32_t pmu_mw320_pm2_get_count(void);
uint32_t pmu_mw320_pm3_get_reset_count(void);
uint32_t pmu_mw320_pm3_get_fallthrough_count(void);
uint32_t pmu_mw320_get_last_wakeup_status(void);

#endif /* DRIVERS_POWER_DOMAIN_PMU_MW320_H_ */
