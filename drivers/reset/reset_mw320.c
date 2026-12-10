#define DT_DRV_COMPAT nxp_mw320_reset

#include <errno.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/*
 * Valid active-low reset bits in SYS_CTL->PERI_SW_RST (Datasheet Table 687):
 * 0 (WDT), 1 (USB), 4..7 (GPT3..0), 8..10 (SSP2..0), 12..15 (I2C1..0,
 * UART3..2), 17 (UART0), 18 (FLASH_QSPI), 20 (QSPI0), 26 (GAU).
 */
#define MW320_PERI_SW_RST_VALID_MASK 0x0416F7F3U

/* Bits 31:27 and bit 25 must always be written as 0 per Table 687. */
#define MW320_PERI_SW_RST_RSVD_ZERO_MASK 0xFA000000U

/*
 * Per Datasheet Section 2.3, PERI_SW_RST resets the peripheral functional
 * clock domain; hold assert for ~1.3 us at 200 MHz so divided functional
 * clocks sample the reset pulse cleanly.
 */
#define MW320_RESET_PULSE_NOPS 256U

struct reset_mw320_config {
    uintptr_t reg;
};

struct reset_mw320_data {
    struct k_spinlock lock;
};

static bool reset_mw320_id_valid(uint32_t id) {
    if (id >= 32U) {
        return false;
    }
    return (MW320_PERI_SW_RST_VALID_MASK & BIT(id)) != 0U;
}

static int reset_mw320_status(const struct device* dev, uint32_t id,
                              uint8_t* status) {
    const struct reset_mw320_config* config = dev->config;

    if (status == NULL || !reset_mw320_id_valid(id)) {
        return -EINVAL;
    }

    /* Active-low: bit == 0 means reset is asserted (status = 1). */
    uint32_t val = sys_read32(config->reg);
    *status = ((val & BIT(id)) == 0U) ? 1U : 0U;
    return 0;
}

static int reset_mw320_set_asserted(const struct device* dev, uint32_t id,
                                    bool asserted) {
    const struct reset_mw320_config* config = dev->config;
    struct reset_mw320_data* data = dev->data;

    if (!reset_mw320_id_valid(id)) {
        return -EINVAL;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    uint32_t val = sys_read32(config->reg) & ~MW320_PERI_SW_RST_RSVD_ZERO_MASK;
    if (asserted) {
        val &= ~BIT(id);
    } else {
        val |= BIT(id);
    }
    sys_write32(val, config->reg);
    k_spin_unlock(&data->lock, key);

    return 0;
}

static int reset_mw320_line_assert(const struct device* dev, uint32_t id) {
    return reset_mw320_set_asserted(dev, id, true);
}

static int reset_mw320_line_deassert(const struct device* dev, uint32_t id) {
    return reset_mw320_set_asserted(dev, id, false);
}

static int reset_mw320_line_toggle(const struct device* dev, uint32_t id) {
    const struct reset_mw320_config* config = dev->config;
    struct reset_mw320_data* data = dev->data;

    if (!reset_mw320_id_valid(id)) {
        return -EINVAL;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    uint32_t val = sys_read32(config->reg) & ~MW320_PERI_SW_RST_RSVD_ZERO_MASK;
    sys_write32(val & ~BIT(id), config->reg);
    for (volatile uint32_t i = 0U; i < MW320_RESET_PULSE_NOPS; i++) {
        __NOP();
    }
    sys_write32(val | BIT(id), config->reg);
    k_spin_unlock(&data->lock, key);

    return 0;
}

static DEVICE_API(reset, reset_mw320_driver_api) = {
    .status = reset_mw320_status,
    .line_assert = reset_mw320_line_assert,
    .line_deassert = reset_mw320_line_deassert,
    .line_toggle = reset_mw320_line_toggle,
};

#define RESET_MW320_INIT(n)                                            \
    static const struct reset_mw320_config reset_mw320_config_##n = {  \
        .reg = DT_INST_REG_ADDR(n),                                    \
    };                                                                 \
    static struct reset_mw320_data reset_mw320_data_##n;               \
    DEVICE_DT_INST_DEFINE(                                             \
        n, NULL, NULL, &reset_mw320_data_##n, &reset_mw320_config_##n, \
        PRE_KERNEL_1, CONFIG_RESET_INIT_PRIORITY, &reset_mw320_driver_api);

DT_INST_FOREACH_STATUS_OKAY(RESET_MW320_INIT)
