#include "pmu_mw320.h"

#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "pmu_mw320_regs.h"

static struct k_spinlock pmu_lock;

k_spinlock_key_t pmu_mw320_lock(void) { return k_spin_lock(&pmu_lock); }

void pmu_mw320_unlock(k_spinlock_key_t key) { k_spin_unlock(&pmu_lock, key); }

uint32_t pmu_mw320_get_pad_pwr_cfg(void) {
    return sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
}

void pmu_mw320_set_pad_pwr_cfg(uint32_t val) {
    sys_write32(val, MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
}

uint32_t pmu_mw320_get_wlan_ctrl(void) {
    return sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
}

void pmu_mw320_set_wlan_ctrl(uint32_t val) {
    sys_write32(val, MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
}

uint32_t pmu_mw320_get_last_reset_cause(void) {
    return sys_read32(MW320_PMU_BASE + MW320_PMU_LAST_RST_CAUSE_OFF) &
           MW320_RST_CAUSE_ALL_MASK;
}

void pmu_mw320_clear_last_reset_cause(uint32_t mask) {
    k_spinlock_key_t key = pmu_mw320_lock();
    sys_write32(mask & MW320_RST_CAUSE_ALL_MASK,
                MW320_PMU_BASE + MW320_PMU_LAST_RST_CLR_OFF);
    pmu_mw320_unlock(key);
}

void pmu_mw320_enable_rc32m_locked(void) {
    uint32_t peri3 = sys_read32(MW320_PMU_BASE + MW320_PMU_PERI3_CTRL_OFF);
    sys_write32(peri3 & ~MW320_PMU_PERI3_RC32M_GATE,
                MW320_PMU_BASE + MW320_PMU_PERI3_CTRL_OFF);

    uint32_t clk = sys_read32(MW320_RC32M_BASE + MW320_RC32_CLK_OFF);
    sys_write32(clk | MW320_RC32_CLK_REF_SEL,
                MW320_RC32M_BASE + MW320_RC32_CLK_OFF);

    uint32_t ctrl = sys_read32(MW320_RC32M_BASE + MW320_RC32_CTRL_OFF);
    ctrl = (ctrl & ~MW320_RC32_CTRL_PD) | MW320_RC32_CTRL_EN;
    sys_write32(ctrl, MW320_RC32M_BASE + MW320_RC32_CTRL_OFF);

    while ((sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_RDY_OFF) &
            MW320_PMU_CLK_RDY_RC32M) == 0U) {
        __NOP();
    }
}

void pmu_mw320_set_sys_clk_source_locked(uint32_t src) {
    uint32_t reg = sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_SRC_OFF);
    reg = (reg & ~MW320_PMU_CLK_SRC_SYS_SEL_MASK) |
          (src & MW320_PMU_CLK_SRC_SYS_SEL_MASK);
    sys_write32(reg, MW320_PMU_BASE + MW320_PMU_CLK_SRC_OFF);
}

void pmu_mw320_reboot_wlan_reset(void) {
    k_spinlock_key_t key = pmu_mw320_lock();

    /*
     * Switch system clock to RC32M before power-cycling WLAN and dropping
     * REFCLK_SYS_REQ so SFLL loss does not stall the CPU prior to reset.
     */
    pmu_mw320_enable_rc32m_locked();
    pmu_mw320_set_sys_clk_source_locked(MW320_PMU_SYS_CLK_RC32M_1);

    uint32_t wlan = pmu_mw320_get_wlan_ctrl();
    wlan &= ~(MW320_PMU_WLAN_CTRL_PD | MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ);
    pmu_mw320_set_wlan_ctrl(wlan);

    for (volatile int i = 0; i < 10000; i++) {
        __NOP();
    }

    wlan |= MW320_PMU_WLAN_CTRL_PD | MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ;
    pmu_mw320_set_wlan_ctrl(wlan);

    while ((pmu_mw320_get_wlan_ctrl() & MW320_PMU_WLAN_CTRL_REFCLK_SYS_RDY) ==
           0U) {
        __NOP();
    }

    pmu_mw320_unlock(key);
}
