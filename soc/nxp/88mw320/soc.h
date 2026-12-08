#ifndef ZEPHYR_SOC_NXP_88MW320_SOC_H_
#define ZEPHYR_SOC_NXP_88MW320_SOC_H_

#ifndef _ASMLANGUAGE
#include <cmsis_core_m_defaults.h>
#include <core_cm4.h>

/* Minimal FLASHC FAOFFR view for MCUboot Direct-XIP jump (arch/arm.c) */
typedef struct {
    volatile uint32_t RESERVED0[6];
    volatile uint32_t FAOFFR;
} mw320_flashc_faoffr_t;

#define FLASHC ((mw320_flashc_faoffr_t*)0x44003000UL)
#define FLASHC_FAOFFR_OFFSET_VAL(x) ((uint32_t)(x))
#endif

#endif /* ZEPHYR_SOC_NXP_88MW320_SOC_H_ */
