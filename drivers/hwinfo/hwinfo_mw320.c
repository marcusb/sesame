#include <errno.h>
#include <stdint.h>
#include <zephyr/drivers/hwinfo.h>

#include "pmu_mw320.h"
#include "pmu_mw320_regs.h"

int z_impl_hwinfo_get_reset_cause(uint32_t* cause) {
    if (cause == NULL) {
        return -EINVAL;
    }

    uint32_t raw = pmu_mw320_get_last_reset_cause();
    uint32_t flags = 0U;

    if ((raw & MW320_RST_CAUSE_BROWNOUT_MASK) != 0U) {
        flags |= RESET_BROWNOUT;
    }
    if ((raw & MW320_RST_CAUSE_SYSRESETREQ) != 0U) {
        flags |= RESET_SOFTWARE;
    }
    if ((raw & MW320_RST_CAUSE_LOCKUP) != 0U) {
        flags |= RESET_CPU_LOCKUP;
    }
    if ((raw & MW320_RST_CAUSE_WDT) != 0U) {
        flags |= RESET_WATCHDOG;
    }
    if (flags == 0U) {
        flags = RESET_POR;
    }

    *cause = flags;
    return 0;
}

int z_impl_hwinfo_clear_reset_cause(void) {
    pmu_mw320_clear_last_reset_cause(MW320_RST_CAUSE_ALL_MASK);
    return 0;
}

int z_impl_hwinfo_get_supported_reset_cause(uint32_t* supported) {
    if (supported == NULL) {
        return -EINVAL;
    }

    *supported = RESET_POR | RESET_BROWNOUT | RESET_SOFTWARE |
                 RESET_CPU_LOCKUP | RESET_WATCHDOG;
    return 0;
}
