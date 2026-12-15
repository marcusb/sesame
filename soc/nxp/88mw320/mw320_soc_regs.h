#ifndef ZEPHYR_SOC_NXP_88MW320_MW320_SOC_REGS_H_
#define ZEPHYR_SOC_NXP_88MW320_MW320_SOC_REGS_H_

#include <stdint.h>
#include <zephyr/sys/util.h>

/* Base addresses */
#define MW320_FLASHC_BASE 0x44003000UL
#define MW320_XIP_BASE 0x1F000000UL

/* FLASHC registers (shared by soc.c, flash_mw320.c, ota.c) */
#define MW320_FLASHC_FCCR_OFF 0x00U
#define MW320_FLASHC_FCTR_OFF 0x04U
#define MW320_FLASHC_FCSR_OFF 0x08U
#define MW320_FLASHC_FCACR_OFF 0x0CU
#define MW320_FLASHC_FAOFFR_OFF 0x18U

#define MW320_FLASHC_FCCR_CMD_TYPE_MASK 0xFU
#define MW320_FLASHC_FCCR_CMD_TYPE(x) ((uint32_t)(x) & 0xFU)
#define MW320_FLASHC_FCCR_CACHE_FLUSH BIT(29)
#define MW320_FLASHC_FCCR_CACHE_EN BIT(30)
#define MW320_FLASHC_FCCR_FLASHC_PAD_EN BIT(31)

#define MW320_FLASHC_FCSR_CONT_RD_EXIT_DONE BIT(0)
#define MW320_FLASHC_FCACR_OFFSET_EN BIT(3)

/* XIP address translation helpers (implemented in soc.c) */
uint32_t mw320_xip_active_offset(void);
const void* mw320_xip_phys_to_virt(uint32_t phys_addr);

#endif /* ZEPHYR_SOC_NXP_88MW320_MW320_SOC_REGS_H_ */
