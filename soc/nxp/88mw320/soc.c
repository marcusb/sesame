#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "mw320_soc_regs.h"
#include "pmu_mw320.h"

#define MW320_CORE_CLOCK_HZ 200000000U

/* Referenced by CMSIS/Wi-Fi timing macros */
uint32_t SystemCoreClock = MW320_CORE_CLOCK_HZ;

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

void sys_arch_reboot(int type) {
    ARG_UNUSED(type);

    __disable_irq();
    pmu_mw320_reboot_wlan_reset();
    NVIC_SystemReset();
}
