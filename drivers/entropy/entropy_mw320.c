#define DT_DRV_COMPAT marvell_mw320_entropy

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/entropy.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/spinlock.h>

#define SRAM1_BGN DT_REG_ADDR(DT_NODELABEL(sram1))
#define SRAM1_LEN DT_REG_SIZE(DT_NODELABEL(sram1))

static uint8_t s_entropy_pool[32];
static size_t s_entropy_idx = 0;
static struct k_spinlock s_entropy_lock;

static void mix_pool(uint32_t counter) {
    uint32_t hash = 2166136261u ^ counter;
    for (size_t i = 0U; i < sizeof(s_entropy_pool); i++) {
        hash ^= s_entropy_pool[i];
        hash *= 16777619u;
        s_entropy_pool[i] = (uint8_t)(hash & 0xFFU);
        hash >>= 3;
    }
}

static int entropy_mw320_get_entropy(const struct device* dev, uint8_t* buffer,
                                     uint16_t length) {
    ARG_UNUSED(dev);

    k_spinlock_key_t key = k_spin_lock(&s_entropy_lock);
    while (length > 0U) {
        size_t to_copy = MIN(length, sizeof(s_entropy_pool) - s_entropy_idx);
        if (to_copy == 0U) {
            static uint32_t counter = 0U;
            mix_pool(counter++);
            s_entropy_idx = 0U;
            to_copy = MIN(length, sizeof(s_entropy_pool));
        }
        memcpy(buffer, &s_entropy_pool[s_entropy_idx], to_copy);
        s_entropy_idx += to_copy;
        buffer += to_copy;
        length -= to_copy;
    }
    k_spin_unlock(&s_entropy_lock, key);
    return 0;
}

static int entropy_mw320_get_entropy_isr(const struct device* dev,
                                         uint8_t* buffer, uint16_t length,
                                         uint32_t flags) {
    ARG_UNUSED(flags);
    return entropy_mw320_get_entropy(dev, buffer, length);
}

static DEVICE_API(entropy, entropy_mw320_api) = {
    .get_entropy = entropy_mw320_get_entropy,
    .get_entropy_isr = entropy_mw320_get_entropy_isr,
};

static int entropy_mw320_pm_action(const struct device* dev,
                                   enum pm_device_action action) {
    ARG_UNUSED(dev);

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON: {
            k_spinlock_key_t key = k_spin_lock(&s_entropy_lock);
            const uint8_t* sram = (const uint8_t*)SRAM1_BGN;
            uint32_t sram1_len = SRAM1_LEN;
            for (uint32_t i = 0U; i < sram1_len; i++) {
                s_entropy_pool[i % sizeof(s_entropy_pool)] ^= sram[i];
            }
            mix_pool(0x1337U);
            k_spin_unlock(&s_entropy_lock, key);
            return 0;
        }
        case PM_DEVICE_ACTION_RESUME:
        case PM_DEVICE_ACTION_SUSPEND:
        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;
        default:
            return -ENOTSUP;
    }
}

static int entropy_mw320_init(const struct device* dev) {
    return pm_device_driver_init(dev, entropy_mw320_pm_action);
}

PM_DEVICE_DT_INST_DEFINE(0, entropy_mw320_pm_action);

DEVICE_DT_INST_DEFINE(0, entropy_mw320_init, PM_DEVICE_DT_INST_GET(0), NULL,
                      NULL, PRE_KERNEL_1, CONFIG_ENTROPY_INIT_PRIORITY,
                      &entropy_mw320_api);
