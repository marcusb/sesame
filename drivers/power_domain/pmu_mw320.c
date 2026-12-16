#include "pmu_mw320.h"

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/pm/state.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

#include "pmu_mw320_regs.h"

/*
 * Datasheet Table 26 PM3 SRAM retention limits (192 KB physical, 182 KB
 * usable): SRAM0: 0x00100000 .. 0x00127FFF (160 KB) SRAM1: 0x20000000 ..
 * 0x20007FFF (32 KB retained, of which the Boot ROM uses 0x20000000 ..
 * 0x20002658 for its reset stack and scatter-init data before checking PM3
 * resume, leaving 0x20002800 .. 0x20007FFF = 22 KB)
 */
#define MW320_PM3_SRAM0_LIMIT 0x00128000UL
#define MW320_PM3_SRAM1_MIN_BASE 0x20002800UL
#define MW320_PM3_SRAM1_LIMIT 0x20008000UL
#define MW320_SRAM1_REGION_BASE DT_REG_ADDR(DT_NODELABEL(sram1))
#define MW320_BBRAM_PM3_ENTRY_ADDR 0x480C0000UL

/* ~25 us VDDIO pad regulator stabilization spin at 200 MHz */
#define MW320_PM_PAD_STABILIZE_NOPS 0x1400U
/* QSPI active-low clock gate bit in PMU_PERI_CLK_EN */
#define MW320_PMU_PERI_CLK_QSPI_GATE BIT(1)

/* AON wakeup NVIC lines (IRQ 0..3 in ISER[0], IRQ 62 in ISER[1]) */
#define MW320_AON_WAKE_ISER0_MASK (BIT(0) | BIT(1) | BIT(2) | BIT(3))
#define MW320_AON_WAKE_ISER1_MASK BIT(62 - 32)

extern char _end[];
extern char __SRAM1_end[];

static struct k_spinlock pmu_lock;
static uint64_t active_pins_mask;
static uint32_t s_pm1_count;
static uint32_t s_pm2_count;
static uint32_t s_pm3_reset_count;
static uint32_t s_pm3_fallthrough_count;
static uint32_t s_last_wakeup_status;

#ifdef CONFIG_PM
struct mw320_nvic_context {
    uint32_t iser[2];
    uint8_t ipr[64];
    uint32_t prio_group;
    uint32_t icsr;
    uint32_t vtor;
    uint32_t ccr;
    uint32_t shcsr;
    uint32_t cpacr;
    uint8_t shpr[12];
#if defined(CONFIG_ARM_MPU)
    uint32_t mpu_ctrl;
    uint32_t mpu_rbar[8];
    uint32_t mpu_rasr[8];
#endif
};

static struct mw320_nvic_context s_nvic_ctx;
#endif /* CONFIG_PM */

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

void pmu_mw320_wlan_wakeup_pulse(void) {
    k_spinlock_key_t key = pmu_mw320_lock();
    uint32_t ctrl1 = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL1_OFF);
    sys_write32(ctrl1 | MW320_PMU_WLAN_CTRL1_MCI_WL_WAKEUP,
                MW320_PMU_BASE + MW320_PMU_WLAN_CTRL1_OFF);
    for (volatile uint32_t i = 0U; i < 400U; i++) {
        __NOP();
    }
    sys_write32(ctrl1 & ~MW320_PMU_WLAN_CTRL1_MCI_WL_WAKEUP,
                MW320_PMU_BASE + MW320_PMU_WLAN_CTRL1_OFF);
    pmu_mw320_unlock(key);
}

bool pmu_mw320_pm3_is_supported(void) {
    if ((uintptr_t)_end > MW320_PM3_SRAM0_LIMIT) {
        return false;
    }

    uintptr_t sram1_end = (uintptr_t)__SRAM1_end;
    if (sram1_end == MW320_SRAM1_REGION_BASE) {
        return true;
    }

    return (MW320_SRAM1_REGION_BASE >= MW320_PM3_SRAM1_MIN_BASE) &&
           (sram1_end <= MW320_PM3_SRAM1_LIMIT);
}

uint32_t pmu_mw320_pm1_get_count(void) { return s_pm1_count; }

uint32_t pmu_mw320_pm2_get_count(void) { return s_pm2_count; }

uint32_t pmu_mw320_pm3_get_reset_count(void) { return s_pm3_reset_count; }

uint32_t pmu_mw320_pm3_get_fallthrough_count(void) {
    return s_pm3_fallthrough_count;
}

uint32_t pmu_mw320_get_last_wakeup_status(void) { return s_last_wakeup_status; }

#if defined(CONFIG_PM) || defined(CONFIG_POWEROFF)
static void pmu_mw320_enter_poweroff_noreturn(void) {
    __disable_irq();

    /* Ensure Boot ROM treats next wakeup as cold boot rather than PM3 resume */
    sys_write32(0U, MW320_BBRAM_PM3_ENTRY_ADDR);

    (void)mw320_flash_power_down(true);

    pmu_mw320_enable_rc32m_locked();
    pmu_mw320_set_sys_clk_source_locked(MW320_PMU_SYS_CLK_RC32M_1);

    uint32_t wlan = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    wlan &= ~(MW320_PMU_WLAN_CTRL_PD | MW320_PMU_WLAN_CTRL_REFCLK_REQ_MASK);
    sys_write32(wlan, MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);

    uint32_t aupll0 = sys_read32(MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL0_OFF);
    sys_write32(aupll0 & ~MW320_PMU_AUPLL_PU,
                MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL0_OFF);

    uint32_t sfll0 = sys_read32(MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);
    sys_write32(sfll0 & ~MW320_PMU_SFLL_PU,
                MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);

    uint32_t pad = sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    pad &= ~(MW320_PMU_IO_PAD_GPIO0_3_PDB_MASK |
             MW320_PMU_IO_PAD_GPIO0_3_LOW_VDDB_MASK);
    sys_write32(pad, MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);

    /* PWR_MODE = 3 corresponds to PM4 (Shutoff) */
    sys_write32(3U, MW320_PMU_BASE + MW320_PMU_PWR_MODE_OFF);
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __DSB();
    __ISB();

    for (;;) {
        __WFI();
    }
}
#endif /* CONFIG_PM || CONFIG_POWEROFF */

#ifdef CONFIG_PM
static void pmu_mw320_save_nvic_state(void) {
    s_nvic_ctx.prio_group = NVIC_GetPriorityGrouping();

    s_nvic_ctx.iser[0] = NVIC->ISER[0];
    s_nvic_ctx.iser[1] = NVIC->ISER[1];
    NVIC->ICER[0] = ~MW320_AON_WAKE_ISER0_MASK;
    NVIC->ICER[1] = ~MW320_AON_WAKE_ISER1_MASK;

    for (uint32_t i = 0U; i < ARRAY_SIZE(s_nvic_ctx.ipr); i++) {
        s_nvic_ctx.ipr[i] = NVIC->IPR[i];
    }

    s_nvic_ctx.icsr = SCB->ICSR;
    s_nvic_ctx.vtor = SCB->VTOR;
    s_nvic_ctx.ccr = SCB->CCR;
    s_nvic_ctx.shcsr = SCB->SHCSR;
    s_nvic_ctx.cpacr = SCB->CPACR;

    for (uint32_t i = 0U; i < ARRAY_SIZE(s_nvic_ctx.shpr); i++) {
        s_nvic_ctx.shpr[i] = SCB->SHPR[i];
    }

#if defined(CONFIG_ARM_MPU)
    s_nvic_ctx.mpu_ctrl = MPU->CTRL;
    for (uint32_t r = 0U; r < 8U; r++) {
        MPU->RNR = r;
        s_nvic_ctx.mpu_rbar[r] = MPU->RBAR;
        s_nvic_ctx.mpu_rasr[r] = MPU->RASR;
    }
#endif
}

static void pmu_mw320_restore_nvic_state(bool was_reset, uint32_t wake_status) {
#if defined(CONFIG_ARM_MPU)
    MPU->CTRL = 0U;
    for (uint32_t r = 0U; r < 8U; r++) {
        MPU->RNR = r;
        MPU->RBAR = s_nvic_ctx.mpu_rbar[r];
        MPU->RASR = s_nvic_ctx.mpu_rasr[r];
    }
    MPU->CTRL = s_nvic_ctx.mpu_ctrl;
    __DSB();
    __ISB();
#endif

    SCB->VTOR = s_nvic_ctx.vtor;
    SCB->CCR = s_nvic_ctx.ccr;
    SCB->SHCSR = s_nvic_ctx.shcsr;
    SCB->CPACR = s_nvic_ctx.cpacr;

    for (uint32_t i = 0U; i < ARRAY_SIZE(s_nvic_ctx.shpr); i++) {
        SCB->SHPR[i] = s_nvic_ctx.shpr[i];
    }

    NVIC_SetPriorityGrouping(s_nvic_ctx.prio_group);

    for (uint32_t i = 0U; i < ARRAY_SIZE(s_nvic_ctx.ipr); i++) {
        NVIC->IPR[i] = s_nvic_ctx.ipr[i];
    }

    if ((s_nvic_ctx.icsr & SCB_ICSR_PENDSVSET_Msk) != 0U) {
        SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
    }

    if (was_reset) {
        if ((wake_status & PMU_MW320_WAKEUP_PIN0) != 0U) {
            NVIC_SetPendingIRQ((IRQn_Type)0);
        }
        if ((wake_status & PMU_MW320_WAKEUP_PIN1) != 0U) {
            NVIC_SetPendingIRQ((IRQn_Type)1);
        }
        if ((wake_status & PMU_MW320_WAKEUP_RTC) != 0U) {
            NVIC_SetPendingIRQ((IRQn_Type)2);
        }
        if ((wake_status & PMU_MW320_WAKEUP_COMP) != 0U) {
            NVIC_SetPendingIRQ((IRQn_Type)3);
        }
        if ((wake_status & PMU_MW320_WAKEUP_WLAN) != 0U) {
            NVIC_SetPendingIRQ((IRQn_Type)62);
        }
    }

    NVIC->ISER[0] = s_nvic_ctx.iser[0];
    NVIC->ISER[1] = s_nvic_ctx.iser[1];
}

static void pmu_mw320_restore_plls(uint32_t saved_wlan, uint32_t saved_sfll0,
                                   uint32_t saved_sfll1, uint32_t saved_aupll0,
                                   uint32_t saved_aupll1,
                                   uint32_t saved_clk_src) {
    uint32_t ref_req = saved_wlan & MW320_PMU_WLAN_CTRL_REFCLK_REQ_MASK;
    uint32_t ref_rdy = ref_req << 3U;

    sys_write32(saved_wlan, MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    if (ref_rdy != 0U) {
        while ((sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF) &
                ref_rdy) != ref_rdy) {
            __NOP();
        }
    }

    sys_write32(saved_sfll1, MW320_PMU_BASE + MW320_PMU_SFLL_CTRL1_OFF);
    sys_write32(saved_sfll0, MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);
    if ((saved_sfll0 & MW320_PMU_SFLL_PU) != 0U) {
        while ((sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_RDY_OFF) &
                MW320_PMU_CLK_RDY_PLL_CLK) == 0U) {
            __NOP();
        }
    }

    sys_write32(saved_aupll1, MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL1_OFF);
    sys_write32(saved_aupll0, MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL0_OFF);
    if ((saved_aupll0 & MW320_PMU_AUPLL_PU) != 0U) {
        while ((sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_RDY_OFF) &
                MW320_PMU_CLK_RDY_PLL_AUDIO) == 0U) {
            __NOP();
        }
    }

    if ((saved_clk_src & MW320_PMU_CLK_SRC_SYS_SEL_MASK) ==
        MW320_PMU_SYS_CLK_MAINXTAL) {
        pmu_mw320_set_sys_clk_source_locked(MW320_PMU_SYS_CLK_RC32M_3);
    }
    sys_write32(saved_clk_src, MW320_PMU_BASE + MW320_PMU_CLK_SRC_OFF);
}

static void pmu_mw320_enter_pm2(void) {
    (void)mw320_flash_power_down(true);

    /*
     * Power off VDDIO2 (deferred past QSPI 0xB9 DPD) and GPIO0..3_LOW_VDDB,
     * preserving GPIO_AON_PDB and GPIO_AON_LOW_VDDB.
     */
    uint32_t saved_pad =
        sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    uint32_t sleep_pad = saved_pad & ~(MW320_PMU_IO_PAD_GPIO_PDB(2U) |
                                       MW320_PMU_IO_PAD_GPIO0_3_LOW_VDDB_MASK);
    sys_write32(sleep_pad, MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);

    pmu_mw320_enable_rc32m_locked();

    uint32_t saved_clk_src = sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_SRC_OFF);
    uint32_t saved_wlan = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    uint32_t saved_sfll0 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);
    uint32_t saved_sfll1 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_SFLL_CTRL1_OFF);
    uint32_t saved_aupll0 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL0_OFF);
    uint32_t saved_aupll1 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL1_OFF);
    uint32_t saved_ana0 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_ANA_GRP_CTRL0_OFF);

    pmu_mw320_set_sys_clk_source_locked(MW320_PMU_SYS_CLK_RC32M_1);

    sys_write32(saved_wlan & ~MW320_PMU_WLAN_CTRL_REFCLK_REQ_MASK,
                MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    sys_write32(saved_ana0 & ~MW320_PMU_ANA_GRP_PU,
                MW320_PMU_BASE + MW320_PMU_ANA_GRP_CTRL0_OFF);
    sys_write32(saved_aupll0 & ~MW320_PMU_AUPLL_PU,
                MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL0_OFF);
    sys_write32(saved_sfll0 & ~MW320_PMU_SFLL_PU,
                MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);

    /* PWR_MODE = 1 corresponds to PM2 (Standby) */
    sys_write32(1U, MW320_PMU_BASE + MW320_PMU_PWR_MODE_OFF);
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

    for (volatile uint32_t i = 0U; i < 16U; i++) {
        __NOP();
    }
    __DSB();
    __WFI();
    __ISB();

    sys_write32(0U, MW320_PMU_BASE + MW320_PMU_PWR_MODE_OFF);
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;

    s_last_wakeup_status = pmu_mw320_wakeup_get_status();

    sys_write32(saved_ana0, MW320_PMU_BASE + MW320_PMU_ANA_GRP_CTRL0_OFF);
    sys_write32(saved_pad, MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    for (volatile uint32_t i = 0U; i < MW320_PM_PAD_STABILIZE_NOPS; i++) {
        __NOP();
    }

    pmu_mw320_restore_plls(saved_wlan, saved_sfll0, saved_sfll1, saved_aupll0,
                           saved_aupll1, saved_clk_src);

    (void)mw320_flash_power_down(false);
    s_pm2_count++;
}

static void pmu_mw320_enter_pm3(void) {
    if (!pmu_mw320_pm3_is_supported()) {
        pmu_mw320_enter_pm2();
        return;
    }

    mw320_flash_save_context();
    (void)mw320_flash_power_down(true);

    uint32_t low_pwr = sys_read32(MW320_PMU_BASE + MW320_PMU_LOW_PWR_CTRL_OFF);
    sys_write32(low_pwr & ~MW320_PMU_CACHE_LINE_FLUSH,
                MW320_PMU_BASE + MW320_PMU_LOW_PWR_CTRL_OFF);

    /*
     * Never clear GPIO_AON_PDB (BIT(19)) when entering PM3: clearing it breaks
     * PM3 wakeup on 88MW320 silicon.
     */
    uint32_t saved_pad =
        sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    uint32_t sleep_pad = saved_pad & ~(MW320_PMU_IO_PAD_GPIO_PDB(2U) |
                                       MW320_PMU_IO_PAD_GPIO0_3_LOW_VDDB_MASK);
    sys_write32(sleep_pad, MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);

    uint32_t saved_peri_clk_en =
        sys_read32(MW320_PMU_BASE + MW320_PMU_PERI_CLK_EN_OFF);
    uint32_t saved_peri1_div =
        sys_read32(MW320_PMU_BASE + MW320_PMU_PERI1_CLK_DIV_OFF);

    pmu_mw320_save_nvic_state();

    pmu_mw320_enable_rc32m_locked();

    uint32_t saved_clk_src = sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_SRC_OFF);
    uint32_t saved_wlan = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    uint32_t saved_sfll0 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);
    uint32_t saved_sfll1 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_SFLL_CTRL1_OFF);
    uint32_t saved_aupll0 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL0_OFF);
    uint32_t saved_aupll1 =
        sys_read32(MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL1_OFF);

    pmu_mw320_set_sys_clk_source_locked(MW320_PMU_SYS_CLK_RC32M_1);

    sys_write32(saved_wlan & ~MW320_PMU_WLAN_CTRL_REFCLK_REQ_MASK,
                MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    sys_write32(saved_aupll0 & ~MW320_PMU_AUPLL_PU,
                MW320_PMU_BASE + MW320_PMU_AUPLL_CTRL0_OFF);
    sys_write32(saved_sfll0 & ~MW320_PMU_SFLL_PU,
                MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);

    /* PWR_MODE = 2 corresponds to PM3 (Sleep / VDD_MCU off) */
    sys_write32(2U, MW320_PMU_BASE + MW320_PMU_PWR_MODE_OFF);
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

    for (volatile uint32_t i = 0U; i < 16U; i++) {
        __NOP();
    }

    int was_reset = mw320_pm3_sleep_cpu();

    sys_write32(0U, MW320_PMU_BASE + MW320_PMU_PWR_MODE_OFF);
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;

    s_last_wakeup_status = pmu_mw320_wakeup_get_status();

    sys_write32(saved_pad, MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    for (volatile uint32_t i = 0U; i < MW320_PM_PAD_STABILIZE_NOPS; i++) {
        __NOP();
    }

    /* Restore QSPI clock divider/gate in RAM before waking XIP flash */
    sys_write32(saved_peri1_div, MW320_PMU_BASE + MW320_PMU_PERI1_CLK_DIV_OFF);
    sys_write32(saved_peri_clk_en & ~MW320_PMU_PERI_CLK_QSPI_GATE,
                MW320_PMU_BASE + MW320_PMU_PERI_CLK_EN_OFF);

    pmu_mw320_restore_plls(saved_wlan, saved_sfll0, saved_sfll1, saved_aupll0,
                           saved_aupll1, saved_clk_src);

    mw320_flash_restore_context();
    low_pwr = sys_read32(MW320_PMU_BASE + MW320_PMU_LOW_PWR_CTRL_OFF);
    sys_write32(low_pwr | MW320_PMU_CACHE_LINE_FLUSH,
                MW320_PMU_BASE + MW320_PMU_LOW_PWR_CTRL_OFF);
    (void)mw320_flash_power_down(false);

    sys_write32(saved_peri_clk_en, MW320_PMU_BASE + MW320_PMU_PERI_CLK_EN_OFF);
    pmu_mw320_restore_nvic_state(was_reset != 0, s_last_wakeup_status);

    if (was_reset != 0) {
        s_pm3_reset_count++;
    } else {
        s_pm3_fallthrough_count++;
    }
}

void pm_state_set(enum pm_state state, uint8_t substate_id) {
    ARG_UNUSED(substate_id);

    /*
     * On ARMv7-M, Zephyr locks IRQs via BASEPRI rather than PRIMASK, but
     * BASEPRI masks WFI wakeup events. Switch to PRIMASK=1, BASEPRI=0 across
     * WFI so PM1/PM2/PM3 observe wakeup IRQs without dispatching handlers
     * until pm_system_resume() finishes and idle() restores BASEPRI.
     */
    uint32_t saved_basepri = __get_BASEPRI();
    __disable_irq();
    __set_BASEPRI(0U);
    __DSB();
    __ISB();

    switch (state) {
        case PM_STATE_RUNTIME_IDLE:
            sys_write32(0U, MW320_PMU_BASE + MW320_PMU_PWR_MODE_OFF);
            SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
            __DSB();
            __WFI();
            __ISB();
            s_pm1_count++;
            break;

        case PM_STATE_STANDBY:
            pmu_mw320_enter_pm2();
            break;

        case PM_STATE_SUSPEND_TO_RAM:
            pmu_mw320_enter_pm3();
            break;

        case PM_STATE_SOFT_OFF:
            pmu_mw320_enter_poweroff_noreturn();
            break;

        default:
            break;
    }

    __set_BASEPRI(saved_basepri);
    __enable_irq();
    __ISB();
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id) {
    ARG_UNUSED(state);
    ARG_UNUSED(substate_id);
}

static int pmu_mw320_pm_policy_init(void) {
    if (!pmu_mw320_pm3_is_supported()) {
        pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
    }
    return 0;
}

SYS_INIT(pmu_mw320_pm_policy_init, POST_KERNEL,
         CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
#endif /* CONFIG_PM */

#ifdef CONFIG_POWEROFF
FUNC_NORETURN void z_sys_poweroff(void) {
    pmu_mw320_enter_poweroff_noreturn();
    CODE_UNREACHABLE;
}
#endif /* CONFIG_POWEROFF */
