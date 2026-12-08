#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/init.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "mw320_soc_regs.h"

#ifndef CONFIG_XIP
#define IS_RAM_BUILD 1
#else
#define IS_RAM_BUILD 0
#endif

#define MW320_CORE_CLOCK_HZ 200000000U

/* Referenced by CMSIS/Wi-Fi timing macros */
uint32_t SystemCoreClock = MW320_CORE_CLOCK_HZ;

/* Temporary bridge for fsl_clock.c while sdmmc_config.c still calls
 * CLOCK_GetSdioClkFreq() prior to Phase 12. */
extern volatile uint32_t g_mainXtalFreq;

uint32_t mw320_xip_active_offset(void) {
    if ((sys_read32(MW320_FLASHC_BASE + MW320_FLASHC_FCACR_OFF) &
         MW320_FLASHC_FCACR_OFFSET_EN) == 0U) {
        return 0U;
    }
    return sys_read32(MW320_FLASHC_BASE + MW320_FLASHC_FAOFFR_OFF);
}

const void* mw320_xip_phys_to_virt(uint32_t phys_addr) {
    uint32_t offset = mw320_xip_active_offset();
    return (const void*)(uintptr_t)(MW320_XIP_BASE + phys_addr - offset);
}

static void soc_enable_rc32m(void) {
    /* Ungate RC32M controller clock */
    uint32_t peri3 = sys_read32(MW320_PMU_BASE + MW320_PMU_PERI3_CTRL_OFF);
    sys_write32(peri3 & ~MW320_PMU_PERI3_RC32M_GATE,
                MW320_PMU_BASE + MW320_PMU_PERI3_CTRL_OFF);

    /* Select full 32 MHz output (halfDiv = false) and power on */
    uint32_t clk = sys_read32(MW320_RC32M_BASE + MW320_RC32_CLK_OFF);
    sys_write32(clk | MW320_RC32_CLK_REF_SEL,
                MW320_RC32M_BASE + MW320_RC32_CLK_OFF);

    uint32_t ctrl = sys_read32(MW320_RC32M_BASE + MW320_RC32_CTRL_OFF);
    ctrl = (ctrl & ~MW320_RC32_CTRL_PD) | MW320_RC32_CTRL_EN;
    sys_write32(ctrl, MW320_RC32M_BASE + MW320_RC32_CTRL_OFF);

    while ((sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_RDY_OFF) &
            MW320_PMU_CLK_RDY_RC32M) == 0U) {
    }
}

static void soc_set_sys_clk_source(uint32_t src) {
    uint32_t reg = sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_SRC_OFF);
    reg = (reg & ~MW320_PMU_CLK_SRC_SYS_SEL_MASK) |
          (src & MW320_PMU_CLK_SRC_SYS_SEL_MASK);
    sys_write32(reg, MW320_PMU_BASE + MW320_PMU_CLK_SRC_OFF);
}

#if IS_RAM_BUILD
static void init_flashc(void) {
    uintptr_t fccr = MW320_FLASHC_BASE + MW320_FLASHC_FCCR_OFF;
    uint32_t reg = sys_read32(fccr);

    /* Set pad mux to FLASHC */
    reg |= MW320_FLASHC_FCCR_FLASHC_PAD_EN;
    sys_write32(reg, fccr);

    /* Set CMD_TYPE to continuous read mode (0x6) and enable cache */
    reg = (reg & ~MW320_FLASHC_FCCR_CMD_TYPE_MASK) |
          MW320_FLASHC_FCCR_CMD_TYPE(0x6U);
    sys_write32(reg, fccr);
    reg |= MW320_FLASHC_FCCR_CACHE_EN;
    sys_write32(reg, fccr);
}

static void soc_calibrate_rc32m_auto(void) {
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
        if ((sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_RDY_OFF) &
             MW320_PMU_CLK_RDY_RC32M) != 0U) {
            break;
        }
    }

    sys_write32(sys_read32(ctrl_reg) & ~MW320_RC32_CTRL_EXT_CODE_EN, ctrl_reg);
    sys_write32(sys_read32(MW320_PMU_BASE + MW320_PMU_RC32M_CTRL_OFF) |
                    MW320_PMU_RC32M_CAL_ALLOW,
                MW320_PMU_BASE + MW320_PMU_RC32M_CTRL_OFF);
    sys_write32(sys_read32(ctrl_reg) | MW320_RC32_CTRL_CAL_EN, ctrl_reg);

    for (uint32_t i = 0U; i < 5000000U; i++) {
        if ((sys_read32(status_reg) & MW320_RC32_STATUS_CAL_DONE) != 0U) {
            break;
        }
    }

    sys_write32(sys_read32(MW320_PMU_BASE + MW320_PMU_RC32M_CTRL_OFF) &
                    ~MW320_PMU_RC32M_CAL_ALLOW,
                MW320_PMU_BASE + MW320_PMU_RC32M_CTRL_OFF);
    sys_write32(sys_read32(ctrl_reg) & ~MW320_RC32_CTRL_CAL_EN, ctrl_reg);
}

static void soc_set_pmu_div(uint32_t div) {
    uint32_t aon = sys_read32(MW320_PMU_BASE + MW320_PMU_AON_CLK_CTRL_OFF);
    aon = (aon & ~MW320_PMU_AON_PMU_DIV_MASK) |
          (div & MW320_PMU_AON_PMU_DIV_MASK);
    sys_write32(aon, MW320_PMU_BASE + MW320_PMU_AON_CLK_CTRL_OFF);
}
#endif

static void init_boot_clocks(void) {
    /* Power on VDDIO pads (AON + GPIO domains 0..3) */
    uint32_t pad_pwr =
        sys_read32(MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);
    pad_pwr |= MW320_PMU_IO_PAD_GPIO_AON_PDB |
               MW320_PMU_IO_PAD_GPIO0_3_PDB_MASK |
               MW320_PMU_IO_PAD_GPIO0_3_LOW_VDDB_MASK;
    sys_write32(pad_pwr, MW320_PMU_BASE + MW320_PMU_IO_PAD_PWR_CFG_OFF);

    /* Wait for VDDIO to be ready */
    for (volatile uint32_t loop = 0U; loop < 0x2000U; loop++) {
        __NOP();
    }

    /* Ungate GPIO and UART0 clocks (active-low gate bits 4 and 5) */
    uint32_t peri_en = sys_read32(MW320_PMU_BASE + MW320_PMU_PERI_CLK_EN_OFF);
    sys_write32(peri_en & ~(BIT(4) | BIT(5)),
                MW320_PMU_BASE + MW320_PMU_PERI_CLK_EN_OFF);

    g_mainXtalFreq = 38400000U;

#if IS_RAM_BUILD
    /* Switch to RC32M before reconfiguring SFLL */
    soc_enable_rc32m();
    soc_set_sys_clk_source(MW320_PMU_SYS_CLK_RC32M_1);
    soc_set_pmu_div(1U);

    /* Request REFCLK_SYS (38.4 MHz main XTAL) */
    uint32_t wlan = sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    sys_write32(wlan | MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ,
                MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);
    while ((sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF) &
            MW320_PMU_WLAN_CTRL_REFCLK_SYS_RDY) == 0U) {
    }

    /* Configure SFLL to 200 MHz (refDiv=0x60, fbDiv=0xFA, kvco=1, postDiv=0,
     * src=MainXtal) */
    uint32_t sfll0 = sys_read32(MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);
    sfll0 &= ~(MW320_PMU_SFLL_FBDIV_MASK | MW320_PMU_SFLL_KVCO_MASK |
               MW320_PMU_SFLL_REFCLK_SEL_MASK);
    sfll0 |= (0xFAU << MW320_PMU_SFLL_FBDIV_SHIFT) |
             (0x1U << MW320_PMU_SFLL_KVCO_SHIFT) |
             MW320_PMU_SFLL_REFCLK_SEL_MASK;
    sys_write32(sfll0, MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);

    uint32_t sfll1 = sys_read32(MW320_PMU_BASE + MW320_PMU_SFLL_CTRL1_OFF);
    sfll1 &= ~(MW320_PMU_SFLL_REFDIV_MASK | MW320_PMU_SFLL_DIV_SEL_MASK);
    sfll1 |= (0x60U << MW320_PMU_SFLL_REFDIV_SHIFT);
    sys_write32(sfll1, MW320_PMU_BASE + MW320_PMU_SFLL_CTRL1_OFF);

    sys_write32(sfll0 | MW320_PMU_SFLL_PU,
                MW320_PMU_BASE + MW320_PMU_SFLL_CTRL0_OFF);
    while ((sys_read32(MW320_PMU_BASE + MW320_PMU_CLK_RDY_OFF) &
            MW320_PMU_CLK_RDY_PLL_CLK) == 0U) {
    }

    /* Set APB0/APB1 dividers to 2 (200 MHz >> 2 = 50 MHz) and PMU div to 4 */
    uint32_t aon = sys_read32(MW320_PMU_BASE + MW320_PMU_AON_CLK_CTRL_OFF);
    aon &= ~((0x3U << MW320_PMU_AON_APB0_DIV_SHIFT) |
             (0x3U << MW320_PMU_AON_APB1_DIV_SHIFT) |
             MW320_PMU_AON_PMU_DIV_MASK);
    aon |= (2U << MW320_PMU_AON_APB0_DIV_SHIFT) |
           (2U << MW320_PMU_AON_APB1_DIV_SHIFT) | 4U;
    sys_write32(aon, MW320_PMU_BASE + MW320_PMU_AON_CLK_CTRL_OFF);

    /* Switch system clock to SFLL and set QSPI divider to 4 */
    soc_set_sys_clk_source(MW320_PMU_SYS_CLK_SFLL);

    uint32_t peri1 = sys_read32(MW320_PMU_BASE + MW320_PMU_PERI1_CLK_DIV_OFF);
    peri1 = (peri1 & ~(0x7U << 8U)) | (4U << 8U);
    sys_write32(peri1, MW320_PMU_BASE + MW320_PMU_PERI1_CLK_DIV_OFF);

    /* Calibrate RC32M and gate its controller clock */
    soc_calibrate_rc32m_auto();
    uint32_t peri3 = sys_read32(MW320_PMU_BASE + MW320_PMU_PERI3_CTRL_OFF);
    sys_write32(peri3 | MW320_PMU_PERI3_RC32M_GATE,
                MW320_PMU_BASE + MW320_PMU_PERI3_CTRL_OFF);

    soc_set_pmu_div(1U);

    /* Restart flash controller for XIP/flash reads */
    init_flashc();
#endif

    SystemCoreClock = MW320_CORE_CLOCK_HZ;
}

static int nxp_88mw320_init(void) {
    init_boot_clocks();
    return 0;
}

SYS_INIT(nxp_88mw320_init, PRE_KERNEL_1, 0);

void sys_arch_reboot(int type) {
    ARG_UNUSED(type);

    __disable_irq();

    /* Switch system clock to RC32M before power-cycling WLAN.
     * MAINXTAL is inside the WLAN power domain, so powering off WLAN
     * kills the SFLL input clock. */
    soc_enable_rc32m();
    soc_set_sys_clk_source(MW320_PMU_SYS_CLK_RC32M_1);

    /* Assert WLAN power down to reset radio state machine */
    sys_write32(0U, MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);

    for (volatile int i = 0; i < 10000; i++) {
        __NOP();
    }

    /* Power WLAN back on and request REFCLK_SYS */
    sys_write32(MW320_PMU_WLAN_CTRL_PD | MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ,
                MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF);

    while ((sys_read32(MW320_PMU_BASE + MW320_PMU_WLAN_CTRL_OFF) &
            MW320_PMU_WLAN_CTRL_REFCLK_SYS_RDY) == 0U) {
        __NOP();
    }

    NVIC_SystemReset();
}
