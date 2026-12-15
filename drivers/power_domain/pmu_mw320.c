#include "pmu_mw320.h"

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "pmu_mw320_regs.h"

static struct k_spinlock pmu_lock;
static uint64_t active_pins_mask;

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

static uint32_t wakeup_src_to_mask_bits(uint32_t src_mask) {
    uint32_t mask = 0U;

    if ((src_mask & PMU_MW320_WAKEUP_PIN0) != 0U) {
        mask |= MW320_PMU_WAKEUP_MASK_PIN0;
    }
    if ((src_mask & PMU_MW320_WAKEUP_PIN1) != 0U) {
        mask |= MW320_PMU_WAKEUP_MASK_PIN1;
    }
    if ((src_mask & PMU_MW320_WAKEUP_RTC) != 0U) {
        mask |= MW320_PMU_WAKEUP_MASK_RTC;
    }
    if ((src_mask & PMU_MW320_WAKEUP_COMP) != 0U) {
        mask |= MW320_PMU_WAKEUP_MASK_COMP;
    }
    if ((src_mask & PMU_MW320_WAKEUP_WLAN) != 0U) {
        mask |= MW320_PMU_WAKEUP_MASK_WLAN;
    }
    return mask;
}

void pmu_mw320_wakeup_enable(uint32_t src_mask, bool enable) {
    uint32_t hw_bits = wakeup_src_to_mask_bits(src_mask);
    if (hw_bits == 0U) {
        return;
    }

    k_spinlock_key_t key = pmu_mw320_lock();
    uint32_t reg = sys_read32(MW320_PMU_BASE + MW320_PMU_WAKEUP_MASK_OFF);
    if (enable) {
        reg |= hw_bits;
    } else {
        reg &= ~hw_bits;
    }
    sys_write32(reg, MW320_PMU_BASE + MW320_PMU_WAKEUP_MASK_OFF);
    pmu_mw320_unlock(key);
}

void pmu_mw320_wakeup_pin_set_high(uint8_t pin_idx, bool active_high) {
    if (pin_idx > 1U) {
        return;
    }

    k_spinlock_key_t key = pmu_mw320_lock();
    uint32_t reg =
        sys_read32(MW320_PMU_BASE + MW320_PMU_WAKEUP_EDGE_DETECT_OFF);
    if (active_high) {
        reg |= BIT(pin_idx);
    } else {
        reg &= ~BIT(pin_idx);
    }
    sys_write32(reg, MW320_PMU_BASE + MW320_PMU_WAKEUP_EDGE_DETECT_OFF);
    pmu_mw320_unlock(key);
}

uint32_t pmu_mw320_wakeup_get_status(void) {
    return sys_read32(MW320_PMU_BASE + MW320_PMU_WAKEUP_STATUS_OFF) &
           MW320_PMU_WAKEUP_SRC_ALL_MASK;
}

void pmu_mw320_wakeup_clear(uint32_t src_mask) {
    k_spinlock_key_t key = pmu_mw320_lock();
    sys_write32(src_mask & MW320_PMU_WAKEUP_SRC_ALL_MASK,
                MW320_PMU_BASE + MW320_PMU_WAKE_SRC_CLR_OFF);
    pmu_mw320_unlock(key);
}

void pmu_mw320_pin_ref_set(uint32_t pin, bool active) {
    if (pin >= 50U) {
        return;
    }

    k_spinlock_key_t key = pmu_mw320_lock();
    if (active) {
        active_pins_mask |= BIT64(pin);
    } else {
        active_pins_mask &= ~BIT64(pin);
    }
    pmu_mw320_unlock(key);
}

/*
 * Datasheet Section 3.2.2 GPIO-to-VDDIO bank mapping:
 *   bank 0 (VDDIO0): GPIO 0..15
 *   bank 1 (VDDIO1): GPIO 16..21
 *   bank 2 (VDDIO2): GPIO 28..33
 *   bank 3 (VDDIO3): GPIO 27, 34..49
 *   bank 4 (AON):    GPIO 22..26
 */
uint32_t pmu_mw320_vddio_active_pin_count(uint32_t bank_idx) {
    uint64_t bank_mask = 0ULL;

    switch (bank_idx) {
        case 0U:
            bank_mask = 0xFFFFULL;
            break;
        case 1U:
            bank_mask = 0x3FULL << 16U;
            break;
        case 2U:
            bank_mask = 0x3FULL << 28U;
            break;
        case 3U:
            bank_mask = BIT64(27) | (0xFFFFULL << 34U);
            break;
        case 4U:
            bank_mask = 0x1FULL << 22U;
            break;
        default:
            return 0U;
    }

    k_spinlock_key_t key = pmu_mw320_lock();
    uint64_t active = active_pins_mask & bank_mask;
    pmu_mw320_unlock(key);

    return (uint32_t)__builtin_popcountll(active);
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
