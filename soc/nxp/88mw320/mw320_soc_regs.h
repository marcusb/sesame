#ifndef ZEPHYR_SOC_NXP_88MW320_MW320_SOC_REGS_H_
#define ZEPHYR_SOC_NXP_88MW320_MW320_SOC_REGS_H_

#include <stdint.h>
#include <zephyr/sys/util.h>

/* Base addresses */
#define MW320_FLASHC_BASE 0x44003000UL
#define MW320_RC32M_BASE  0x460A0000UL
#define MW320_PMU_BASE    0x480A0000UL
#define MW320_XIP_BASE    0x1F000000UL

/* FLASHC registers (shared by soc.c, flash_mw320.c, ota.c) */
#define MW320_FLASHC_FCCR_OFF   0x00U
#define MW320_FLASHC_FCSR_OFF   0x04U
#define MW320_FLASHC_FCACR_OFF  0x18U
#define MW320_FLASHC_FAOFFR_OFF 0x20U

#define MW320_FLASHC_FCCR_FLASHC_PAD_EN BIT(0)
#define MW320_FLASHC_FCCR_CACHE_EN      BIT(1)
#define MW320_FLASHC_FCCR_CMD_TYPE_MASK (0xFUL << 8)
#define MW320_FLASHC_FCCR_CMD_TYPE(x)   (((uint32_t)(x) & 0xFUL) << 8)

#define MW320_FLASHC_FCSR_CONT_RD_EXIT_DONE BIT(0)
#define MW320_FLASHC_FCACR_OFFSET_EN        BIT(1)

/* PMU registers (shared by soc.c and clock_control_mw320.c) */
#define MW320_PMU_CLK_SRC_OFF          0x68U
#define MW320_PMU_CLK_RDY_OFF          0x6CU
#define MW320_PMU_PERI_CLK_EN_OFF      0x7CU
#define MW320_PMU_UART_FAST_DIV_OFF    0x80U
#define MW320_PMU_UART_SLOW_DIV_OFF    0x84U
#define MW320_PMU_UART_CLK_SEL_OFF     0x88U
#define MW320_PMU_CORE_CLK_DIV_OFF     0x8CU
#define MW320_PMU_PERI0_CLK_DIV_OFF    0x90U
#define MW320_PMU_PERI1_CLK_DIV_OFF    0x94U
#define MW320_PMU_PERI2_CLK_DIV_OFF    0x98U
#define MW320_PMU_PERI3_CTRL_OFF       0x9CU
#define MW320_PMU_XTAL32K_CTRL_OFF     0xACU
#define MW320_PMU_PERI_CLK_SRC_OFF     0xDCU
#define MW320_PMU_GPT0_CTRL_OFF        0xE4U
#define MW320_PMU_GPT1_CTRL_OFF        0xE8U
#define MW320_PMU_GPT2_CTRL_OFF        0xECU
#define MW320_PMU_GPT3_CTRL_OFF        0xF0U
#define MW320_PMU_AON_CLK_CTRL_OFF     0xF8U
#define MW320_PMU_PERI_CTRL_OFF        0xFCU
#define MW320_PMU_WLAN_CTRL_OFF        0x118U
#define MW320_PMU_IO_PAD_PWR_CFG_OFF   0x120U
#define MW320_PMU_SFLL_CTRL0_OFF       0x128U
#define MW320_PMU_SFLL_CTRL1_OFF       0x12CU

/* PMU_WLAN_CTRL bits */
#define MW320_PMU_WLAN_CTRL_PD             BIT(0)
#define MW320_PMU_WLAN_CTRL_REFCLK_SYS_REQ BIT(1)
#define MW320_PMU_WLAN_CTRL_REFCLK_SYS_RDY BIT(4)

/* XIP address translation helpers (implemented in soc.c) */
uint32_t mw320_xip_active_offset(void);
const void* mw320_xip_phys_to_virt(uint32_t phys_addr);

#endif /* ZEPHYR_SOC_NXP_88MW320_MW320_SOC_REGS_H_ */
