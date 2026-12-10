#include <errno.h>
#include <stdint.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#if DT_NODE_EXISTS(DT_NODELABEL(pmu))
#define MW320_PMU_REG_BASE DT_REG_ADDR(DT_NODELABEL(pmu))
#else
#define MW320_PMU_REG_BASE DT_REG_ADDR(DT_NODELABEL(ccu))
#endif

#define MW320_PMU_LAST_RST_CAUSE_OFF 0x008U
#define MW320_PMU_LAST_RST_CLR_OFF 0x00CU

#define MW320_RST_CAUSE_BROWNOUT_VBAT BIT(0)
#define MW320_RST_CAUSE_BROWNOUT_V12 BIT(1)
#define MW320_RST_CAUSE_BROWNOUT_AV18 BIT(2)
#define MW320_RST_CAUSE_BROWNOUT_MASK                               \
    (MW320_RST_CAUSE_BROWNOUT_VBAT | MW320_RST_CAUSE_BROWNOUT_V12 | \
     MW320_RST_CAUSE_BROWNOUT_AV18)
#define MW320_RST_CAUSE_SYSRESETREQ BIT(3)
#define MW320_RST_CAUSE_LOCKUP BIT(4)
#define MW320_RST_CAUSE_WDT BIT(5)
#define MW320_RST_CAUSE_ALL_MASK 0x3FU

int z_impl_hwinfo_get_reset_cause(uint32_t* cause) {
    if (cause == NULL) {
        return -EINVAL;
    }

    uint32_t raw =
        sys_read32(MW320_PMU_REG_BASE + MW320_PMU_LAST_RST_CAUSE_OFF) &
        MW320_RST_CAUSE_ALL_MASK;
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
    sys_write32(MW320_RST_CAUSE_ALL_MASK,
                MW320_PMU_REG_BASE + MW320_PMU_LAST_RST_CLR_OFF);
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
