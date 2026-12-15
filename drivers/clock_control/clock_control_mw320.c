#define DT_DRV_COMPAT nxp_mw320_clock

#include <dt-bindings/clock/mw320-clock.h>
#include <errno.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "mw320_soc_regs.h"
#include "pmu_mw320.h"
#include "pmu_mw320_regs.h"

LOG_MODULE_REGISTER(clock_control_mw320, CONFIG_CLOCK_CONTROL_LOG_LEVEL);

#define MW320_RC32M_FREQ_HZ 32000000U
#define MW320_XTAL32K_FREQ_HZ 32768U
#define MW320_RC32K_FREQ_HZ 32000U

/* UART fractional divider register fields */
#define UART_DIV_DENOM_MASK 0x7FFU
#define UART_DIV_NOM_SHIFT 11U
#define UART_DIV_NOM_MASK 0xFFF800U

/* WDT divider bitfields in PMU_PERI2_CLK_DIV */
#define WDT_DIV_5_3_SHIFT 4U
#define WDT_DIV_5_3_MASK 0x70U
#define WDT_DIV_1_0_SHIFT 24U
#define WDT_DIV_1_0_MASK 0x3000000U
#define WDT_DIV_2_2_SHIFT 28U
#define WDT_DIV_2_2_MASK 0x10000000U

struct mw320_clk_gate {
    uint16_t reg_off;
    uint8_t bit;
    bool active_low;
    bool valid;
};

struct mw320_clock_config {
    uintptr_t base;
    uint32_t xtal_hz;
};

static const struct mw320_clk_gate mw320_clock_gates[MW320_CLK_MAX] = {
    [MW320_CLK_UART0] = {MW320_PMU_PERI_CLK_EN_OFF, 5U, true, true},
    [MW320_CLK_UART1] = {MW320_PMU_PERI_CLK_EN_OFF, 6U, true, true},
    [MW320_CLK_UART2] = {MW320_PMU_PERI_CLK_EN_OFF, 15U, true, true},
    [MW320_CLK_GPIO] = {MW320_PMU_PERI_CLK_EN_OFF, 4U, true, true},
    [MW320_CLK_WDT] = {MW320_PMU_PERI_CLK_EN_OFF, 23U, true, true},
    [MW320_CLK_RTC] = {MW320_PMU_AON_CLK_CTRL_OFF, 4U, true, true},
    [MW320_CLK_QSPI] = {MW320_PMU_PERI_CLK_EN_OFF, 1U, true, true},
    [MW320_CLK_I2C0] = {MW320_PMU_PERI_CLK_EN_OFF, 7U, true, true},
    [MW320_CLK_I2C1] = {MW320_PMU_PERI_CLK_EN_OFF, 19U, true, true},
    [MW320_CLK_I2C2] = {MW320_PMU_PERI_CLK_EN_OFF, 20U, true, true},
    [MW320_CLK_SSP0] = {MW320_PMU_PERI_CLK_EN_OFF, 8U, true, true},
    [MW320_CLK_SSP1] = {MW320_PMU_PERI_CLK_EN_OFF, 9U, true, true},
    [MW320_CLK_SSP2] = {MW320_PMU_PERI_CLK_EN_OFF, 17U, true, true},
    [MW320_CLK_GPT0] = {MW320_PMU_PERI_CLK_EN_OFF, 10U, true, true},
    [MW320_CLK_GPT1] = {MW320_PMU_PERI_CLK_EN_OFF, 11U, true, true},
    [MW320_CLK_GPT2] = {MW320_PMU_PERI_CLK_EN_OFF, 21U, true, true},
    [MW320_CLK_GPT3] = {MW320_PMU_PERI_CLK_EN_OFF, 22U, true, true},
    [MW320_CLK_DMA] = {MW320_PMU_AON_CLK_CTRL_OFF, 6U, true, true},
    [MW320_CLK_SDIO] = {MW320_PMU_PERI_CLK_EN_OFF, 25U, true, true},
    [MW320_CLK_APB0] = {0U, 0U, false, false},
    [MW320_CLK_APB1] = {0U, 0U, false, false},
    [MW320_CLK_CORE] = {0U, 0U, false, false},
};

#ifndef CONFIG_XIP
static void mw320_clk_init_flashc(void) {
    uintptr_t fccr = MW320_FLASHC_BASE + MW320_FLASHC_FCCR_OFF;
    uint32_t reg = sys_read32(fccr);

    reg |= MW320_FLASHC_FCCR_FLASHC_PAD_EN;
    sys_write32(reg, fccr);

    reg = (reg & ~MW320_FLASHC_FCCR_CMD_TYPE_MASK) |
          MW320_FLASHC_FCCR_CMD_TYPE(0x6U);
    sys_write32(reg, fccr);
    reg |= MW320_FLASHC_FCCR_CACHE_EN;
    sys_write32(reg, fccr);
}

static void mw320_clk_calibrate_rc32m_auto_locked(uintptr_t pmu_base) {
    uintptr_t rst_reg = MW320_RC32M_BASE + MW320_RC32_RST_OFF;
    uintptr_t ctrl_reg = MW320_RC32M_BASE + MW320_RC32_CTRL_OFF;
    uintptr_t status_reg = MW320_RC32M_BASE + MW320_RC32_STATUS_OFF;

    sys_write32(sys_read32(rst_reg) | MW320_RC32_RST_SOFT_RST, rst_reg);
    for (volatile uint32_t i = 0U; i < 10U; i++) {
        __NOP();
    }
    sys_write32(sys_read32(rst_reg) & ~MW320_RC32_RST_SOFT_RST, rst_reg);

    uint32_t ctrl =
        (sys_read32(ctrl_reg) & ~MW320_RC32_CTRL_PD) | MW320_RC32_CTRL_EN;
    sys_write32(ctrl, ctrl_reg);
    for (uint32_t i = 0U; i < 5000000U; i++) {
        if ((sys_read32(pmu_base + MW320_PMU_CLK_RDY_OFF) &
             MW320_PMU_CLK_RDY_RC32M) != 0U) {
            break;
        }
    }

    sys_write32(sys_read32(ctrl_reg) & ~MW320_RC32_CTRL_EXT_CODE_EN, ctrl_reg);
    sys_write32(sys_read32(pmu_base + MW320_PMU_RC32M_CTRL_OFF) |
                    MW320_PMU_RC32M_CAL_ALLOW,
                pmu_base + MW320_PMU_RC32M_CTRL_OFF);
    sys_write32(sys_read32(ctrl_reg) | MW320_RC32_CTRL_CAL_EN, ctrl_reg);

    for (uint32_t i = 0U; i < 5000000U; i++) {
        if ((sys_read32(status_reg) & MW320_RC32_STATUS_CAL_DONE) != 0U) {
            break;
        }
    }

    sys_write32(sys_read32(pmu_base + MW320_PMU_RC32M_CTRL_OFF) &
                    ~MW320_PMU_RC32M_CAL_ALLOW,
                pmu_base + MW320_PMU_RC32M_CTRL_OFF);
    sys_write32(sys_read32(ctrl_reg) & ~MW320_RC32_CTRL_CAL_EN, ctrl_reg);
}

static void mw320_clk_set_pmu_div_locked(uintptr_t pmu_base, uint32_t div) {
    uint32_t aon = sys_read32(pmu_base + MW320_PMU_AON_CLK_CTRL_OFF);
    aon = (aon & ~MW320_PMU_AON_PMU_DIV_MASK) |
          (div & MW320_PMU_AON_PMU_DIV_MASK);
    sys_write32(aon, pmu_base + MW320_PMU_AON_CLK_CTRL_OFF);
}

static void mw320_clock_init_ram_boot(uintptr_t pmu_base) {
    k_spinlock_key_t key = pmu_mw320_lock();

    /* Switch to RC32M before reconfiguring SFLL */
    pmu_mw320_enable_rc32m_locked();
    pmu_mw320_set_sys_clk_source_locked(MW320_PMU_SYS_CLK_RC32M_1);
    mw320_clk_set_pmu_div_locked(pmu_base, 1U);

    /* Request REFCLK_SYS (38.4 MHz main XTAL) */
    uint32_t wlan = sys_read32(pmu_base + MW320_PMU_WLAN_CTRL_OFF);
    sys_write32(wlan | MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ,
                pmu_base + MW320_PMU_WLAN_CTRL_OFF);
    while ((sys_read32(pmu_base + MW320_PMU_WLAN_CTRL_OFF) &
            MW320_PMU_WLAN_CTRL_REFCLK_SYS_RDY) == 0U) {
        __NOP();
    }

    /* Configure SFLL to 200 MHz (refDiv=0x60, fbDiv=0xFA, kvco=1, postDiv=0) */
    uint32_t sfll0 = sys_read32(pmu_base + MW320_PMU_SFLL_CTRL0_OFF);
    sfll0 &= ~(MW320_PMU_SFLL_FBDIV_MASK | MW320_PMU_SFLL_KVCO_MASK |
               MW320_PMU_SFLL_REFCLK_SEL_MASK);
    sfll0 |= (0xFAU << MW320_PMU_SFLL_FBDIV_SHIFT) |
             (0x1U << MW320_PMU_SFLL_KVCO_SHIFT) |
             MW320_PMU_SFLL_REFCLK_SEL_MASK;
    sys_write32(sfll0, pmu_base + MW320_PMU_SFLL_CTRL0_OFF);

    uint32_t sfll1 = sys_read32(pmu_base + MW320_PMU_SFLL_CTRL1_OFF);
    sfll1 &= ~(MW320_PMU_SFLL_REFDIV_MASK | MW320_PMU_SFLL_DIV_SEL_MASK);
    sfll1 |= (0x60U << MW320_PMU_SFLL_REFDIV_SHIFT);
    sys_write32(sfll1, pmu_base + MW320_PMU_SFLL_CTRL1_OFF);

    sys_write32(sfll0 | MW320_PMU_SFLL_PU, pmu_base + MW320_PMU_SFLL_CTRL0_OFF);
    while ((sys_read32(pmu_base + MW320_PMU_CLK_RDY_OFF) &
            MW320_PMU_CLK_RDY_PLL_CLK) == 0U) {
        __NOP();
    }

    /* Set APB0/APB1 dividers to 2 (200 MHz >> 2 = 50 MHz) and PMU div to 4 */
    uint32_t aon = sys_read32(pmu_base + MW320_PMU_AON_CLK_CTRL_OFF);
    aon &=
        ~((0x3U << MW320_PMU_AON_APB0_DIV_SHIFT) |
          (0x3U << MW320_PMU_AON_APB1_DIV_SHIFT) | MW320_PMU_AON_PMU_DIV_MASK);
    aon |= (2U << MW320_PMU_AON_APB0_DIV_SHIFT) |
           (2U << MW320_PMU_AON_APB1_DIV_SHIFT) | 4U;
    sys_write32(aon, pmu_base + MW320_PMU_AON_CLK_CTRL_OFF);

    /* Switch system clock to SFLL and set QSPI divider to 4 */
    pmu_mw320_set_sys_clk_source_locked(MW320_PMU_SYS_CLK_SFLL);

    uint32_t peri1 = sys_read32(pmu_base + MW320_PMU_PERI1_CLK_DIV_OFF);
    peri1 = (peri1 & ~(0x7U << 8U)) | (4U << 8U);
    sys_write32(peri1, pmu_base + MW320_PMU_PERI1_CLK_DIV_OFF);

    /* Calibrate RC32M and gate its controller clock */
    mw320_clk_calibrate_rc32m_auto_locked(pmu_base);
    uint32_t peri3 = sys_read32(pmu_base + MW320_PMU_PERI3_CTRL_OFF);
    sys_write32(peri3 | MW320_PMU_PERI3_RC32M_GATE,
                pmu_base + MW320_PMU_PERI3_CTRL_OFF);

    mw320_clk_set_pmu_div_locked(pmu_base, 1U);
    pmu_mw320_unlock(key);

    mw320_clk_init_flashc();
}
#endif /* !CONFIG_XIP */

static inline void pmu_set_gate(uintptr_t base, uint16_t reg_off, uint8_t bit,
                                bool active_low, bool enable) {
    uint32_t val = sys_read32(base + reg_off);
    bool set_high = active_low ? !enable : enable;
    if (set_high) {
        val |= BIT(bit);
    } else {
        val &= ~BIT(bit);
    }
    sys_write32(val, base + reg_off);
}

static uint32_t mw320_get_rc32m_freq(void) {
    uint32_t clk = sys_read32(MW320_RC32M_BASE + MW320_RC32_CLK_OFF);
    return ((clk & MW320_RC32_CLK_REF_SEL) != 0U) ? MW320_RC32M_FREQ_HZ
                                                  : (MW320_RC32M_FREQ_HZ / 2U);
}

static uint32_t mw320_get_sfll_freq(const struct mw320_clock_config* cfg) {
    if ((sys_read32(cfg->base + MW320_PMU_CLK_RDY_OFF) &
         MW320_PMU_CLK_RDY_PLL_CLK) == 0U) {
        return 0U;
    }

    uint32_t ctrl0 = sys_read32(cfg->base + MW320_PMU_SFLL_CTRL0_OFF);
    uint32_t ctrl1 = sys_read32(cfg->base + MW320_PMU_SFLL_CTRL1_OFF);

    uint32_t src_freq = ((ctrl0 & MW320_PMU_SFLL_REFCLK_SEL_MASK) == 0U)
                            ? mw320_get_rc32m_freq()
                            : cfg->xtal_hz;
    uint32_t fbdiv =
        (ctrl0 & MW320_PMU_SFLL_FBDIV_MASK) >> MW320_PMU_SFLL_FBDIV_SHIFT;
    uint32_t refdiv =
        (ctrl1 & MW320_PMU_SFLL_REFDIV_MASK) >> MW320_PMU_SFLL_REFDIV_SHIFT;
    uint32_t postdiv =
        (ctrl1 & MW320_PMU_SFLL_DIV_SEL_MASK) >> MW320_PMU_SFLL_DIV_SEL_SHIFT;

    if (refdiv == 0U) {
        return 0U;
    }

    uint64_t freq = (uint64_t)src_freq * (uint64_t)fbdiv * 2ULL;
    freq >>= postdiv;
    freq /= refdiv;
    return (uint32_t)freq;
}

static uint32_t mw320_get_sys_clk_freq(const struct mw320_clock_config* cfg) {
    uint32_t src = sys_read32(cfg->base + MW320_PMU_CLK_SRC_OFF) &
                   MW320_PMU_CLK_SRC_SYS_SEL_MASK;

    switch (src) {
        case MW320_PMU_SYS_CLK_SFLL:
            return mw320_get_sfll_freq(cfg);
        case MW320_PMU_SYS_CLK_RC32M_1:
        case MW320_PMU_SYS_CLK_RC32M_3:
            return mw320_get_rc32m_freq();
        case MW320_PMU_SYS_CLK_MAINXTAL:
            return cfg->xtal_hz;
        default:
            return 0U;
    }
}

static uint32_t mw320_get_core_freq(const struct mw320_clock_config* cfg) {
    uint32_t freq = mw320_get_sys_clk_freq(cfg);
    uint32_t div = sys_read32(cfg->base + MW320_PMU_CORE_CLK_DIV_OFF) & 0x3FU;
    if (div == 0U) {
        div = 1U;
    }
    return freq / div;
}

static uint32_t mw320_get_apb_freq(const struct mw320_clock_config* cfg,
                                   uint32_t inst) {
    uint32_t freq = mw320_get_sys_clk_freq(cfg);
    uint32_t aon = sys_read32(cfg->base + MW320_PMU_AON_CLK_CTRL_OFF);
    uint32_t shift = (inst == 0U) ? MW320_PMU_AON_APB0_DIV_SHIFT
                                  : MW320_PMU_AON_APB1_DIV_SHIFT;
    uint32_t div = (aon >> shift) & 0x3U;
    return freq >> div;
}

static uint32_t mw320_get_uart_freq(const struct mw320_clock_config* cfg,
                                    uint32_t inst) {
    uint32_t freq = mw320_get_sys_clk_freq(cfg);
    uint32_t sel = sys_read32(cfg->base + MW320_PMU_UART_CLK_SEL_OFF);
    uint32_t div_reg =
        ((sel & BIT(inst)) == 0U)
            ? sys_read32(cfg->base + MW320_PMU_UART_SLOW_DIV_OFF)
            : sys_read32(cfg->base + MW320_PMU_UART_FAST_DIV_OFF);
    uint32_t nom = (div_reg & UART_DIV_NOM_MASK) >> UART_DIV_NOM_SHIFT;
    uint32_t denom = div_reg & UART_DIV_DENOM_MASK;

    if (nom == 0U) {
        return 0U;
    }

    return (uint32_t)(((uint64_t)freq * (uint64_t)denom) / (uint64_t)nom);
}

static uint32_t mw320_get_wdt_freq(const struct mw320_clock_config* cfg) {
    uint32_t freq = mw320_get_apb_freq(cfg, 1U);
    uint32_t reg = sys_read32(cfg->base + MW320_PMU_PERI2_CLK_DIV_OFF);
    uint32_t div53 = (reg & WDT_DIV_5_3_MASK) >> WDT_DIV_5_3_SHIFT;
    uint32_t div22 = (reg & WDT_DIV_2_2_MASK) >> WDT_DIV_2_2_SHIFT;
    uint32_t div10 = (reg & WDT_DIV_1_0_MASK) >> WDT_DIV_1_0_SHIFT;
    uint32_t div = (div53 << 3U) | (div22 << 2U) | div10;
    return freq >> div;
}

static uint32_t mw320_get_rtc_freq(const struct mw320_clock_config* cfg) {
    uint32_t aon = sys_read32(cfg->base + MW320_PMU_AON_CLK_CTRL_OFF);
    return ((aon & MW320_PMU_AON_RTC_XTAL32K_SEL) != 0U) ? MW320_XTAL32K_FREQ_HZ
                                                         : MW320_RC32K_FREQ_HZ;
}

static uint32_t mw320_get_qspi_freq(const struct mw320_clock_config* cfg) {
    uint32_t freq = mw320_get_sys_clk_freq(cfg);
    uint32_t div =
        (sys_read32(cfg->base + MW320_PMU_PERI1_CLK_DIV_OFF) >> 8U) & 0x7U;
    if (div == 0U) {
        div = 1U;
    }
    return freq / div;
}

static uint32_t mw320_get_i2c_freq(const struct mw320_clock_config* cfg) {
    uint32_t freq = mw320_get_sys_clk_freq(cfg);
    uint32_t div =
        (sys_read32(cfg->base + MW320_PMU_PERI2_CLK_DIV_OFF) >> 20U) & 0x3U;
    if (div == 0U) {
        div = 1U;
    }
    return freq / div;
}

static uint32_t mw320_get_sdio_freq(const struct mw320_clock_config* cfg) {
    uint32_t freq = mw320_get_sys_clk_freq(cfg);
    uint32_t div =
        (sys_read32(cfg->base + MW320_PMU_PERI0_CLK_DIV_OFF) >> 16U) & 0xFU;
    if (div == 0U) {
        div = 1U;
    }
    return freq / div;
}

static uint32_t mw320_get_ssp_freq(const struct mw320_clock_config* cfg,
                                   uint32_t inst) {
    uint32_t freq = mw320_get_sys_clk_freq(cfg);
    uint32_t div =
        (sys_read32(cfg->base + MW320_PMU_PERI0_CLK_DIV_OFF) >> (5U * inst)) &
        0x1FU;
    if (div == 0U) {
        div = 1U;
    }
    return freq / div;
}

static uint32_t mw320_get_gpt_freq(const struct mw320_clock_config* cfg,
                                   uint32_t inst) {
    uint32_t reg_off = MW320_PMU_GPT0_CTRL_OFF + (inst * 4U);
    uint32_t reg = sys_read32(cfg->base + reg_off);
    uint32_t div;

    if (inst < 3U) {
        div = reg & 0x3FU;
    } else {
        uint32_t peri2 = sys_read32(cfg->base + MW320_PMU_PERI2_CLK_DIV_OFF);
        div = (((peri2 >> 11U) & 0x7U) << 3U) | ((peri2 >> 8U) & 0x7U);
    }
    if (div == 0U) {
        div = 1U;
    }

    uint32_t sel = (reg >> 7U) & 0xFU;
    switch (sel) {
        case 0x0U:
            return mw320_get_sys_clk_freq(cfg) / div;
        case 0x2U:
            return MW320_RC32K_FREQ_HZ;
        case 0x3U:
            return MW320_XTAL32K_FREQ_HZ;
        case 0x8U:
            return mw320_get_rc32m_freq() / div;
        case 0xCU:
            return cfg->xtal_hz / div;
        default:
            return 0U;
    }
}

static int clock_control_mw320_on(const struct device* dev,
                                  clock_control_subsys_t sys) {
    const struct mw320_clock_config* cfg = dev->config;
    uintptr_t id = (uintptr_t)sys;
    k_spinlock_key_t key;

    if (id >= MW320_CLK_MAX) {
        return -EINVAL;
    }

    if (id == MW320_CLK_RTC) {
        key = pmu_mw320_lock();
        uint32_t x32 = sys_read32(cfg->base + MW320_PMU_XTAL32K_CTRL_OFF);
        x32 = (x32 & ~MW320_PMU_XTAL32K_EXT_OSC_EN) | MW320_PMU_XTAL32K_EN;
        sys_write32(x32, cfg->base + MW320_PMU_XTAL32K_CTRL_OFF);
        pmu_mw320_unlock(key);

        while ((sys_read32(cfg->base + MW320_PMU_CLK_RDY_OFF) &
                MW320_PMU_CLK_RDY_X32K) == 0U) {
            __NOP();
        }

        key = pmu_mw320_lock();
        uint32_t aon = sys_read32(cfg->base + MW320_PMU_AON_CLK_CTRL_OFF);
        aon = (aon | MW320_PMU_AON_RTC_XTAL32K_SEL) & ~MW320_PMU_AON_RTC_GATE;
        sys_write32(aon, cfg->base + MW320_PMU_AON_CLK_CTRL_OFF);
        pmu_mw320_unlock(key);
        return 0;
    }

    key = pmu_mw320_lock();

    switch (id) {
        case MW320_CLK_UART0:
            pmu_set_gate(cfg->base, MW320_PMU_PERI_CLK_EN_OFF, 5U, true, true);
            sys_write32((2U << UART_DIV_NOM_SHIFT) | 1U,
                        cfg->base + MW320_PMU_UART_FAST_DIV_OFF);
            sys_write32(
                sys_read32(cfg->base + MW320_PMU_UART_CLK_SEL_OFF) | BIT(0),
                cfg->base + MW320_PMU_UART_CLK_SEL_OFF);
            break;
        case MW320_CLK_UART1:
            pmu_set_gate(cfg->base, MW320_PMU_PERI_CLK_EN_OFF, 6U, true, true);
            sys_write32((2U << UART_DIV_NOM_SHIFT) | 1U,
                        cfg->base + MW320_PMU_UART_SLOW_DIV_OFF);
            sys_write32(
                sys_read32(cfg->base + MW320_PMU_UART_CLK_SEL_OFF) & ~BIT(1),
                cfg->base + MW320_PMU_UART_CLK_SEL_OFF);
            pmu_mw320_unlock(key);
            /* Delay for slow UART1 clock stabilization */
            for (volatile int i = 0; i < 50000; i++) {
                __NOP();
            }
            return 0;
        case MW320_CLK_UART2:
            pmu_set_gate(cfg->base, MW320_PMU_PERI_CLK_EN_OFF, 15U, true, true);
            sys_write32((2U << UART_DIV_NOM_SHIFT) | 1U,
                        cfg->base + MW320_PMU_UART_SLOW_DIV_OFF);
            sys_write32(
                sys_read32(cfg->base + MW320_PMU_UART_CLK_SEL_OFF) & ~BIT(2),
                cfg->base + MW320_PMU_UART_CLK_SEL_OFF);
            break;
        case MW320_CLK_SDIO:
            pmu_set_gate(cfg->base, MW320_PMU_PERI_CLK_EN_OFF, 31U, true, true);
            pmu_set_gate(cfg->base, MW320_PMU_PERI_CLK_EN_OFF, 25U, true, true);
            break;
        case MW320_CLK_APB0:
        case MW320_CLK_APB1:
        case MW320_CLK_CORE:
            break;
        default: {
            const struct mw320_clk_gate* gate = &mw320_clock_gates[id];
            pmu_set_gate(cfg->base, gate->reg_off, gate->bit, gate->active_low,
                         true);
            break;
        }
    }

    pmu_mw320_unlock(key);
    return 0;
}

static int clock_control_mw320_off(const struct device* dev,
                                   clock_control_subsys_t sys) {
    const struct mw320_clock_config* cfg = dev->config;
    uintptr_t id = (uintptr_t)sys;

    if (id >= MW320_CLK_MAX) {
        return -EINVAL;
    }

    if (!mw320_clock_gates[id].valid) {
        return -ENOTSUP;
    }

    k_spinlock_key_t key = pmu_mw320_lock();

    if (id == MW320_CLK_SDIO) {
        pmu_set_gate(cfg->base, MW320_PMU_PERI_CLK_EN_OFF, 25U, true, false);
        pmu_set_gate(cfg->base, MW320_PMU_PERI_CLK_EN_OFF, 31U, true, false);
    } else {
        const struct mw320_clk_gate* gate = &mw320_clock_gates[id];
        pmu_set_gate(cfg->base, gate->reg_off, gate->bit, gate->active_low,
                     false);
    }

    pmu_mw320_unlock(key);
    return 0;
}

static enum clock_control_status clock_control_mw320_get_status(
    const struct device* dev, clock_control_subsys_t sys) {
    const struct mw320_clock_config* cfg = dev->config;
    uintptr_t id = (uintptr_t)sys;

    if (id >= MW320_CLK_MAX) {
        return CLOCK_CONTROL_STATUS_UNKNOWN;
    }

    const struct mw320_clk_gate* gate = &mw320_clock_gates[id];
    if (!gate->valid) {
        return CLOCK_CONTROL_STATUS_ON;
    }

    uint32_t reg = sys_read32(cfg->base + gate->reg_off);
    bool bit_set = (reg & BIT(gate->bit)) != 0U;
    bool enabled = gate->active_low ? !bit_set : bit_set;
    return enabled ? CLOCK_CONTROL_STATUS_ON : CLOCK_CONTROL_STATUS_OFF;
}

static int clock_control_mw320_get_rate(const struct device* dev,
                                        clock_control_subsys_t sys,
                                        uint32_t* rate) {
    const struct mw320_clock_config* cfg = dev->config;
    uintptr_t id = (uintptr_t)sys;

    if (rate == NULL) {
        return -EINVAL;
    }

    switch (id) {
        case MW320_CLK_UART0:
            *rate = mw320_get_uart_freq(cfg, 0U);
            return 0;
        case MW320_CLK_UART1:
            *rate = mw320_get_uart_freq(cfg, 1U);
            return 0;
        case MW320_CLK_UART2:
            *rate = mw320_get_uart_freq(cfg, 2U);
            return 0;
        case MW320_CLK_GPIO:
        case MW320_CLK_APB0:
            *rate = mw320_get_apb_freq(cfg, 0U);
            return 0;
        case MW320_CLK_APB1:
            *rate = mw320_get_apb_freq(cfg, 1U);
            return 0;
        case MW320_CLK_WDT:
            *rate = mw320_get_wdt_freq(cfg);
            return 0;
        case MW320_CLK_RTC:
            *rate = mw320_get_rtc_freq(cfg);
            return 0;
        case MW320_CLK_QSPI:
            *rate = mw320_get_qspi_freq(cfg);
            return 0;
        case MW320_CLK_I2C0:
        case MW320_CLK_I2C1:
        case MW320_CLK_I2C2:
            *rate = mw320_get_i2c_freq(cfg);
            return 0;
        case MW320_CLK_SSP0:
            *rate = mw320_get_ssp_freq(cfg, 0U);
            return 0;
        case MW320_CLK_SSP1:
            *rate = mw320_get_ssp_freq(cfg, 1U);
            return 0;
        case MW320_CLK_SSP2:
            *rate = mw320_get_ssp_freq(cfg, 2U);
            return 0;
        case MW320_CLK_GPT0:
            *rate = mw320_get_gpt_freq(cfg, 0U);
            return 0;
        case MW320_CLK_GPT1:
            *rate = mw320_get_gpt_freq(cfg, 1U);
            return 0;
        case MW320_CLK_GPT2:
            *rate = mw320_get_gpt_freq(cfg, 2U);
            return 0;
        case MW320_CLK_GPT3:
            *rate = mw320_get_gpt_freq(cfg, 3U);
            return 0;
        case MW320_CLK_DMA:
        case MW320_CLK_CORE:
            *rate = mw320_get_core_freq(cfg);
            return 0;
        case MW320_CLK_SDIO:
            *rate = mw320_get_sdio_freq(cfg);
            return 0;
        default:
            return -EINVAL;
    }
}

static int clock_control_mw320_set_rate(const struct device* dev,
                                        clock_control_subsys_t sys,
                                        clock_control_subsys_rate_t rate) {
    const struct mw320_clock_config* cfg = dev->config;
    uintptr_t id = (uintptr_t)sys;
    uint32_t target_hz = (uint32_t)(uintptr_t)rate;

    if (id == MW320_CLK_WDT) {
        if (target_hz == 0U) {
            return -EINVAL;
        }

        uint32_t apb_freq = mw320_get_apb_freq(cfg, 1U);
        if (apb_freq == 0U) {
            return -EIO;
        }

        uint32_t clk_div = 0U;
        while ((clk_div < 0x3FU) && ((apb_freq >> clk_div) > target_hz)) {
            clk_div++;
        }

        k_spinlock_key_t key = pmu_mw320_lock();
        uint32_t reg = sys_read32(cfg->base + MW320_PMU_PERI2_CLK_DIV_OFF);
        reg &= ~(WDT_DIV_5_3_MASK | WDT_DIV_2_2_MASK | WDT_DIV_1_0_MASK);
        reg |=
            (((clk_div >> 3U) << WDT_DIV_5_3_SHIFT) & WDT_DIV_5_3_MASK) |
            ((((clk_div >> 2U) & 1U) << WDT_DIV_2_2_SHIFT) & WDT_DIV_2_2_MASK) |
            (((clk_div & 3U) << WDT_DIV_1_0_SHIFT) & WDT_DIV_1_0_MASK);
        sys_write32(reg, cfg->base + MW320_PMU_PERI2_CLK_DIV_OFF);
        pmu_mw320_unlock(key);
        return 0;
    }

    if (id == MW320_CLK_SDIO) {
        if (target_hz == 0U) {
            return -EINVAL;
        }

        uint32_t sys_freq = mw320_get_sys_clk_freq(cfg);
        if (sys_freq == 0U) {
            return -EIO;
        }

        uint32_t div = (sys_freq + target_hz - 1U) / target_hz;
        if (div < 1U) {
            div = 1U;
        } else if (div > 0xFU) {
            div = 0xFU;
        }

        k_spinlock_key_t key = pmu_mw320_lock();
        uint32_t reg = sys_read32(cfg->base + MW320_PMU_PERI0_CLK_DIV_OFF);
        reg = (reg & ~(0xFUL << 16U)) | ((div & 0xFU) << 16U);
        sys_write32(reg, cfg->base + MW320_PMU_PERI0_CLK_DIV_OFF);
        pmu_mw320_unlock(key);
        return 0;
    }

    return -ENOTSUP;
}

struct mw320_clock_context {
    uint32_t peri_clk_en;
    uint32_t uart_fast_div;
    uint32_t uart_slow_div;
    uint32_t uart_clk_sel;
    uint32_t core_clk_div;
    uint32_t peri0_clk_div;
    uint32_t peri1_clk_div;
    uint32_t peri2_clk_div;
    uint32_t peri_clk_src;
    uint32_t gpt_ctrl[4];
    uint32_t aon_clk_ctrl;
    uint32_t peri3_ctrl;
    bool valid;
};

static struct mw320_clock_context s_clk_ctx;

void mw320_clock_save_context(void) {
    k_spinlock_key_t key = pmu_mw320_lock();
    uintptr_t base = MW320_PMU_BASE;

    s_clk_ctx.peri_clk_en = sys_read32(base + MW320_PMU_PERI_CLK_EN_OFF);
    s_clk_ctx.uart_fast_div = sys_read32(base + MW320_PMU_UART_FAST_DIV_OFF);
    s_clk_ctx.uart_slow_div = sys_read32(base + MW320_PMU_UART_SLOW_DIV_OFF);
    s_clk_ctx.uart_clk_sel = sys_read32(base + MW320_PMU_UART_CLK_SEL_OFF);
    s_clk_ctx.core_clk_div = sys_read32(base + MW320_PMU_CORE_CLK_DIV_OFF);
    s_clk_ctx.peri0_clk_div = sys_read32(base + MW320_PMU_PERI0_CLK_DIV_OFF);
    s_clk_ctx.peri1_clk_div = sys_read32(base + MW320_PMU_PERI1_CLK_DIV_OFF);
    s_clk_ctx.peri2_clk_div = sys_read32(base + MW320_PMU_PERI2_CLK_DIV_OFF);
    s_clk_ctx.peri_clk_src = sys_read32(base + MW320_PMU_PERI_CLK_SRC_OFF);
    for (uint32_t i = 0U; i < 4U; i++) {
        s_clk_ctx.gpt_ctrl[i] =
            sys_read32(base + MW320_PMU_GPT0_CTRL_OFF + (i * 4U));
    }
    s_clk_ctx.aon_clk_ctrl = sys_read32(base + MW320_PMU_AON_CLK_CTRL_OFF);
    s_clk_ctx.peri3_ctrl = sys_read32(base + MW320_PMU_PERI3_CTRL_OFF);
    s_clk_ctx.valid = true;

    pmu_mw320_unlock(key);
}

void mw320_clock_restore_context(void) {
    k_spinlock_key_t key = pmu_mw320_lock();

    if (!s_clk_ctx.valid) {
        pmu_mw320_unlock(key);
        return;
    }

    uintptr_t base = MW320_PMU_BASE;
    sys_write32(s_clk_ctx.uart_fast_div, base + MW320_PMU_UART_FAST_DIV_OFF);
    sys_write32(s_clk_ctx.uart_slow_div, base + MW320_PMU_UART_SLOW_DIV_OFF);
    sys_write32(s_clk_ctx.uart_clk_sel, base + MW320_PMU_UART_CLK_SEL_OFF);
    sys_write32(s_clk_ctx.core_clk_div, base + MW320_PMU_CORE_CLK_DIV_OFF);
    sys_write32(s_clk_ctx.peri0_clk_div, base + MW320_PMU_PERI0_CLK_DIV_OFF);
    sys_write32(s_clk_ctx.peri1_clk_div, base + MW320_PMU_PERI1_CLK_DIV_OFF);
    sys_write32(s_clk_ctx.peri2_clk_div, base + MW320_PMU_PERI2_CLK_DIV_OFF);
    sys_write32(s_clk_ctx.peri_clk_src, base + MW320_PMU_PERI_CLK_SRC_OFF);
    for (uint32_t i = 0U; i < 4U; i++) {
        sys_write32(s_clk_ctx.gpt_ctrl[i],
                    base + MW320_PMU_GPT0_CTRL_OFF + (i * 4U));
    }
    sys_write32(s_clk_ctx.aon_clk_ctrl, base + MW320_PMU_AON_CLK_CTRL_OFF);
    sys_write32(s_clk_ctx.peri3_ctrl, base + MW320_PMU_PERI3_CTRL_OFF);
    sys_write32(s_clk_ctx.peri_clk_en, base + MW320_PMU_PERI_CLK_EN_OFF);

    pmu_mw320_unlock(key);
}

static int clock_control_mw320_pm_action(const struct device* dev,
                                         enum pm_device_action action) {
    ARG_UNUSED(dev);

    switch (action) {
        case PM_DEVICE_ACTION_RESUME:
        case PM_DEVICE_ACTION_SUSPEND:
        case PM_DEVICE_ACTION_TURN_ON:
        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;
        default:
            return -ENOTSUP;
    }
}

static int clock_control_mw320_init(const struct device* dev) {
#ifndef CONFIG_XIP
    const struct mw320_clock_config* cfg = dev->config;
    mw320_clock_init_ram_boot(cfg->base);
#endif
    return pm_device_driver_init(dev, clock_control_mw320_pm_action);
}

static DEVICE_API(clock_control, clock_control_mw320_api) = {
    .on = clock_control_mw320_on,
    .off = clock_control_mw320_off,
    .get_rate = clock_control_mw320_get_rate,
    .get_status = clock_control_mw320_get_status,
    .set_rate = clock_control_mw320_set_rate,
};

#define MW320_CLOCK_BASE(inst)                                              \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, reg), (DT_INST_REG_ADDR(inst)), \
                (DT_REG_ADDR(DT_INST_PARENT(inst))))

#define MW320_CLOCK_INIT(inst)                                             \
    static const struct mw320_clock_config mw320_clock_cfg_##inst = {      \
        .base = MW320_CLOCK_BASE(inst),                                    \
        .xtal_hz = DT_INST_PROP_OR(inst, clock_frequency, 38400000),       \
    };                                                                     \
    PM_DEVICE_DT_INST_DEFINE(inst, clock_control_mw320_pm_action);         \
    DEVICE_DT_INST_DEFINE(                                                 \
        inst, clock_control_mw320_init, PM_DEVICE_DT_INST_GET(inst), NULL, \
        &mw320_clock_cfg_##inst, PRE_KERNEL_1,                             \
        CONFIG_CLOCK_CONTROL_INIT_PRIORITY, &clock_control_mw320_api);

DT_INST_FOREACH_STATUS_OKAY(MW320_CLOCK_INIT)
