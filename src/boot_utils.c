#include "boot_utils.h"

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_BBRAM) && DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(bbram))
#include <zephyr/drivers/bbram.h>
#define USE_BBRAM_DRIVER 1
#endif

#if defined(CONFIG_RETAINED_MEM) && \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(retainedmem))
#include <zephyr/drivers/retained_mem.h>
#define USE_RETAINED_MEM_DRIVER 1
#endif

#if defined(CONFIG_SOC_88MW320)
#define BOOT_FLAGS_BBRAM_OFFSET 0x24U
#define BOOT_FLAGS_REG ((volatile uint32_t*)0x480C0024UL)
#endif

static struct mcuboot_info s_cached_info;

uint32_t boot_get_flags(void) {
#if defined(USE_BBRAM_DRIVER)
    const struct device* bbram_dev = DEVICE_DT_GET(DT_NODELABEL(bbram));
    uint32_t flags = 0U;
    if (device_is_ready(bbram_dev) &&
        bbram_read(bbram_dev, BOOT_FLAGS_BBRAM_OFFSET, sizeof(flags),
                   (uint8_t*)&flags) == 0) {
        return flags;
    }
    return *BOOT_FLAGS_REG;
#elif defined(CONFIG_SOC_88MW320)
    return *BOOT_FLAGS_REG;
#else
    return 0U;
#endif
}

uint32_t boot_get_slot(void) {
#if defined(CONFIG_SOC_88MW320)
    return boot_get_flags() & 0x03U;
#else
    return s_cached_info.slot;
#endif
}

void boot_info_write(const char* version_str, uint32_t slot, uint32_t gen_level,
                     uint32_t confirmed) {
    struct mcuboot_info info;
    memset(&info, 0, sizeof(info));
    info.magic = MCUBOOT_INFO_MAGIC;
    if (version_str != NULL) {
        strncpy(info.version_str, version_str, sizeof(info.version_str) - 1U);
    }
    info.slot = slot;
    info.gen_level = gen_level;
    info.confirmed = confirmed;

#if defined(USE_RETAINED_MEM_DRIVER)
    const struct device* rmem = DEVICE_DT_GET(DT_NODELABEL(retainedmem));
    if (device_is_ready(rmem)) {
        (void)retained_mem_write(rmem, 0, (const uint8_t*)&info, sizeof(info));
        return;
    }
#endif

#if defined(CONFIG_SOC_88MW320)
    memcpy((void*)MCUBOOT_INFO_ADDR, &info, sizeof(info));
#else
    s_cached_info = info;
#endif
}

const struct mcuboot_info* boot_info_read(void) {
#if defined(USE_RETAINED_MEM_DRIVER)
    const struct device* rmem = DEVICE_DT_GET(DT_NODELABEL(retainedmem));
    if (device_is_ready(rmem)) {
        if (retained_mem_read(rmem, 0, (uint8_t*)&s_cached_info,
                              sizeof(s_cached_info)) == 0 &&
            s_cached_info.magic == MCUBOOT_INFO_MAGIC) {
            return &s_cached_info;
        }
        return NULL;
    }
#endif

#if defined(CONFIG_SOC_88MW320)
    const struct mcuboot_info* info =
        (const struct mcuboot_info*)MCUBOOT_INFO_ADDR;
    if (info->magic == MCUBOOT_INFO_MAGIC) {
        return info;
    }
    return NULL;
#else
    if (s_cached_info.magic == MCUBOOT_INFO_MAGIC) {
        return &s_cached_info;
    }
    return NULL;
#endif
}
