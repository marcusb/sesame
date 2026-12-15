#define DT_DRV_COMPAT nxp_mw320_gpio

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "pmu_mw320.h"

/* MW320 GPIO register bank offsets (3 x 32-bit port words per bank, stride 4)
 */
#define GPIO_GPLR_OFF 0x00U
#define GPIO_GPDR_OFF 0x0CU
#define GPIO_GPSR_OFF 0x18U
#define GPIO_GPCR_OFF 0x24U
#define GPIO_GRER_OFF 0x30U
#define GPIO_GFER_OFF 0x3CU
#define GPIO_GEDR_OFF 0x48U
#define GPIO_GSDR_OFF 0x54U
#define GPIO_GCDR_OFF 0x60U
#define GPIO_GSRER_OFF 0x6CU
#define GPIO_GCRER_OFF 0x78U
#define GPIO_GSFER_OFF 0x84U
#define GPIO_GCFER_OFF 0x90U
#define GPIO_APMASK_OFF 0x9CU

/* AON external pin wakeup IRQs (GPIO_22 -> EXTPIN0, GPIO_23 -> EXTPIN1) */
#define MW320_EXTPIN0_IRQN 0U
#define MW320_EXTPIN1_IRQN 1U
#define MW320_WAKEUP0_PIN 22U
#define MW320_WAKEUP1_PIN 23U

struct gpio_mw320_config {
    struct gpio_driver_config common;
    uintptr_t base;
    uint32_t port;
    const struct device* clock_dev;
    clock_control_subsys_t clock_subsys;
    const struct pinctrl_dev_config* pincfg;
};

struct gpio_mw320_data {
    struct gpio_driver_data common;
    sys_slist_t callbacks;
    uint32_t dir_out_mask;
    uint32_t out_high_mask;
    uint32_t rising_mask;
    uint32_t falling_mask;
    uint32_t apmask;
    bool pincfg_applied;
};

static atomic_t s_gpio_clk_users;

static inline uintptr_t gpio_reg(const struct gpio_mw320_config* config,
                                 uint32_t bank_off) {
    return config->base + bank_off + (config->port * 4U);
}

static int gpio_mw320_configure(const struct device* dev, gpio_pin_t pin,
                                gpio_flags_t flags) {
    const struct gpio_mw320_config* config = dev->config;
    struct gpio_mw320_data* data = dev->data;
    uint32_t mask = BIT(pin);
    uint32_t global_pin = (config->port * 32U) + (uint32_t)pin;

    if ((flags & GPIO_OUTPUT) != 0U) {
        if ((flags & GPIO_OUTPUT_INIT_HIGH) != 0U) {
            data->out_high_mask |= mask;
            sys_write32(mask, gpio_reg(config, GPIO_GPSR_OFF));
        } else {
            data->out_high_mask &= ~mask;
            sys_write32(mask, gpio_reg(config, GPIO_GPCR_OFF));
        }
        data->dir_out_mask |= mask;
        sys_write32(mask, gpio_reg(config, GPIO_GSDR_OFF));
        pmu_mw320_pin_ref_set(global_pin, true);
    } else if ((flags & GPIO_INPUT) != 0U) {
        data->dir_out_mask &= ~mask;
        sys_write32(mask, gpio_reg(config, GPIO_GCDR_OFF));
        pmu_mw320_pin_ref_set(global_pin, true);
    } else if (flags == GPIO_DISCONNECTED) {
        data->dir_out_mask &= ~mask;
        sys_write32(mask, gpio_reg(config, GPIO_GCDR_OFF));
        pmu_mw320_pin_ref_set(global_pin, false);
    } else {
        return -ENOTSUP;
    }

    return 0;
}

static int gpio_mw320_port_get_raw(const struct device* dev, uint32_t* value) {
    const struct gpio_mw320_config* config = dev->config;

    *value = sys_read32(gpio_reg(config, GPIO_GPLR_OFF));
    return 0;
}

static int gpio_mw320_port_set_masked_raw(const struct device* dev,
                                          uint32_t mask, uint32_t value) {
    const struct gpio_mw320_config* config = dev->config;
    struct gpio_mw320_data* data = dev->data;

    data->out_high_mask = (data->out_high_mask & ~mask) | (value & mask);
    sys_write32(value & mask, gpio_reg(config, GPIO_GPSR_OFF));
    sys_write32((~value) & mask, gpio_reg(config, GPIO_GPCR_OFF));
    return 0;
}

static int gpio_mw320_port_set_bits_raw(const struct device* dev,
                                        uint32_t mask) {
    const struct gpio_mw320_config* config = dev->config;
    struct gpio_mw320_data* data = dev->data;

    data->out_high_mask |= mask;
    sys_write32(mask, gpio_reg(config, GPIO_GPSR_OFF));
    return 0;
}

static int gpio_mw320_port_clear_bits_raw(const struct device* dev,
                                          uint32_t mask) {
    const struct gpio_mw320_config* config = dev->config;
    struct gpio_mw320_data* data = dev->data;

    data->out_high_mask &= ~mask;
    sys_write32(mask, gpio_reg(config, GPIO_GPCR_OFF));
    return 0;
}

static int gpio_mw320_port_toggle_bits(const struct device* dev,
                                       uint32_t mask) {
    const struct gpio_mw320_config* config = dev->config;
    struct gpio_mw320_data* data = dev->data;
    uint32_t val = sys_read32(gpio_reg(config, GPIO_GPLR_OFF));

    data->out_high_mask = (data->out_high_mask & ~mask) | ((~val) & mask);
    sys_write32((~val) & mask, gpio_reg(config, GPIO_GPSR_OFF));
    sys_write32(val & mask, gpio_reg(config, GPIO_GPCR_OFF));
    return 0;
}

static int gpio_mw320_pin_interrupt_configure(const struct device* dev,
                                              gpio_pin_t pin,
                                              enum gpio_int_mode mode,
                                              enum gpio_int_trig trig) {
    const struct gpio_mw320_config* config = dev->config;
    struct gpio_mw320_data* data = dev->data;
    uint32_t mask = BIT(pin);
    uintptr_t apmask_reg = gpio_reg(config, GPIO_APMASK_OFF);

    if (mode == GPIO_INT_MODE_DISABLED) {
        data->rising_mask &= ~mask;
        data->falling_mask &= ~mask;
        data->apmask &= ~mask;
        sys_write32(mask, gpio_reg(config, GPIO_GCRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GCFER_OFF));
        sys_write32(sys_read32(apmask_reg) & ~mask, apmask_reg);
        return 0;
    }

    if (mode != GPIO_INT_MODE_EDGE) {
        return -ENOTSUP;
    }

    if (trig == GPIO_INT_TRIG_BOTH) {
        data->rising_mask |= mask;
        data->falling_mask |= mask;
        sys_write32(mask, gpio_reg(config, GPIO_GSRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GSFER_OFF));
    } else if (trig == GPIO_INT_TRIG_HIGH) {
        data->rising_mask |= mask;
        data->falling_mask &= ~mask;
        sys_write32(mask, gpio_reg(config, GPIO_GSRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GCFER_OFF));
    } else if (trig == GPIO_INT_TRIG_LOW) {
        data->rising_mask &= ~mask;
        data->falling_mask |= mask;
        sys_write32(mask, gpio_reg(config, GPIO_GCRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GSFER_OFF));
    } else {
        return -ENOTSUP;
    }

    data->apmask |= mask;
    sys_write32(sys_read32(apmask_reg) | mask, apmask_reg);
    return 0;
}

static int gpio_mw320_manage_callback(const struct device* dev,
                                      struct gpio_callback* callback,
                                      bool set) {
    struct gpio_mw320_data* data = dev->data;

    return gpio_manage_callback(&data->callbacks, callback, set);
}

static DEVICE_API(gpio, gpio_mw320_driver_api) = {
    .pin_configure = gpio_mw320_configure,
    .port_get_raw = gpio_mw320_port_get_raw,
    .port_set_masked_raw = gpio_mw320_port_set_masked_raw,
    .port_set_bits_raw = gpio_mw320_port_set_bits_raw,
    .port_clear_bits_raw = gpio_mw320_port_clear_bits_raw,
    .port_toggle_bits = gpio_mw320_port_toggle_bits,
    .pin_interrupt_configure = gpio_mw320_pin_interrupt_configure,
    .manage_callback = gpio_mw320_manage_callback,
};

#define GPIO_MW320_GET_DEV(n) DEVICE_DT_INST_GET(n),
static const struct device* const gpio_mw320_devs[] = {
    DT_INST_FOREACH_STATUS_OKAY(GPIO_MW320_GET_DEV)};

static void gpio_mw320_isr(const void* arg) {
    ARG_UNUSED(arg);

    for (size_t i = 0U; i < ARRAY_SIZE(gpio_mw320_devs); i++) {
        const struct device* dev = gpio_mw320_devs[i];
        const struct gpio_mw320_config* config = dev->config;
        struct gpio_mw320_data* data = dev->data;

        uint32_t int_flags = sys_read32(gpio_reg(config, GPIO_GEDR_OFF));
        if (int_flags != 0U) {
            sys_write32(int_flags, gpio_reg(config, GPIO_GEDR_OFF));
            gpio_fire_callbacks(&data->callbacks, dev, int_flags);
        }
    }
}

static const struct device* gpio_mw320_find_port0(void) {
    for (size_t i = 0U; i < ARRAY_SIZE(gpio_mw320_devs); i++) {
        const struct gpio_mw320_config* cfg = gpio_mw320_devs[i]->config;
        if (cfg->port == 0U) {
            return gpio_mw320_devs[i];
        }
    }
    return NULL;
}

static void gpio_mw320_extpin0_isr(const void* arg) {
    ARG_UNUSED(arg);
    pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_PIN0);
    irq_disable(MW320_EXTPIN0_IRQN);

    const struct device* port0 = gpio_mw320_find_port0();
    if (port0 != NULL) {
        struct gpio_mw320_data* data = port0->data;
        gpio_fire_callbacks(&data->callbacks, port0, BIT(MW320_WAKEUP0_PIN));
    }
}

static void gpio_mw320_extpin1_isr(const void* arg) {
    ARG_UNUSED(arg);
    pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_PIN1);
    irq_disable(MW320_EXTPIN1_IRQN);

    const struct device* port0 = gpio_mw320_find_port0();
    if (port0 != NULL) {
        struct gpio_mw320_data* data = port0->data;
        gpio_fire_callbacks(&data->callbacks, port0, BIT(MW320_WAKEUP1_PIN));
    }
}

static void gpio_mw320_arm_aon_wakeups(const struct gpio_mw320_config* config,
                                       const struct gpio_mw320_data* data) {
    if (config->port != 0U) {
        return;
    }

    if ((data->apmask & BIT(MW320_WAKEUP0_PIN)) != 0U) {
        bool active_high = (data->falling_mask & BIT(MW320_WAKEUP0_PIN)) == 0U;
        pmu_mw320_wakeup_pin_set_high(0U, active_high);
        pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_PIN0);
        NVIC_ClearPendingIRQ(MW320_EXTPIN0_IRQN);
        irq_enable(MW320_EXTPIN0_IRQN);
        pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_PIN0, true);
    }

    if ((data->apmask & BIT(MW320_WAKEUP1_PIN)) != 0U) {
        bool active_high = (data->falling_mask & BIT(MW320_WAKEUP1_PIN)) == 0U;
        pmu_mw320_wakeup_pin_set_high(1U, active_high);
        pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_PIN1);
        NVIC_ClearPendingIRQ(MW320_EXTPIN1_IRQN);
        irq_enable(MW320_EXTPIN1_IRQN);
        pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_PIN1, true);
    }
}

static void gpio_mw320_disarm_aon_wakeups(
    const struct device* dev, const struct gpio_mw320_config* config,
    struct gpio_mw320_data* data) {
    if (config->port != 0U) {
        return;
    }

    uint32_t wake_status = pmu_mw320_wakeup_get_status();

    if ((data->apmask & BIT(MW320_WAKEUP0_PIN)) != 0U) {
        irq_disable(MW320_EXTPIN0_IRQN);
        pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_PIN0, false);
        if ((wake_status & PMU_MW320_WAKEUP_PIN0) != 0U) {
            pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_PIN0);
            gpio_fire_callbacks(&data->callbacks, dev, BIT(MW320_WAKEUP0_PIN));
        }
    }

    if ((data->apmask & BIT(MW320_WAKEUP1_PIN)) != 0U) {
        irq_disable(MW320_EXTPIN1_IRQN);
        pmu_mw320_wakeup_enable(PMU_MW320_WAKEUP_PIN1, false);
        if ((wake_status & PMU_MW320_WAKEUP_PIN1) != 0U) {
            pmu_mw320_wakeup_clear(PMU_MW320_WAKEUP_PIN1);
            gpio_fire_callbacks(&data->callbacks, dev, BIT(MW320_WAKEUP1_PIN));
        }
    }
}

static int gpio_mw320_pm_action(const struct device* dev,
                                enum pm_device_action action) {
    const struct gpio_mw320_config* config = dev->config;
    struct gpio_mw320_data* data = dev->data;
    uint32_t port_mask = config->common.port_pin_mask;
    int err;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON:
            if (!device_is_ready(config->clock_dev)) {
                return -ENODEV;
            }
            err = clock_control_on(config->clock_dev, config->clock_subsys);
            if (err < 0) {
                return err;
            }

            if (!data->pincfg_applied) {
                if (config->pincfg != NULL) {
                    (void)pinctrl_apply_state(config->pincfg,
                                              PINCTRL_STATE_DEFAULT);
                }
                data->pincfg_applied = true;
            } else {
                sys_write32(data->out_high_mask & port_mask,
                            gpio_reg(config, GPIO_GPSR_OFF));
                sys_write32(
                    (~data->out_high_mask) & data->dir_out_mask & port_mask,
                    gpio_reg(config, GPIO_GPCR_OFF));
                sys_write32(data->dir_out_mask & port_mask,
                            gpio_reg(config, GPIO_GSDR_OFF));
                sys_write32((~data->dir_out_mask) & port_mask,
                            gpio_reg(config, GPIO_GCDR_OFF));

                sys_write32(port_mask, gpio_reg(config, GPIO_GCRER_OFF));
                sys_write32(port_mask, gpio_reg(config, GPIO_GCFER_OFF));
                if (data->rising_mask != 0U) {
                    sys_write32(data->rising_mask,
                                gpio_reg(config, GPIO_GSRER_OFF));
                }
                if (data->falling_mask != 0U) {
                    sys_write32(data->falling_mask,
                                gpio_reg(config, GPIO_GSFER_OFF));
                }
                sys_write32(data->apmask, gpio_reg(config, GPIO_APMASK_OFF));
            }
            return 0;

        case PM_DEVICE_ACTION_RESUME:
            if (atomic_inc(&s_gpio_clk_users) == 0) {
                if (clock_control_get_status(config->clock_dev,
                                             config->clock_subsys) !=
                    CLOCK_CONTROL_STATUS_ON) {
                    err = clock_control_on(config->clock_dev,
                                           config->clock_subsys);
                    if (err < 0) {
                        atomic_dec(&s_gpio_clk_users);
                        return err;
                    }
                }
            }
            gpio_mw320_disarm_aon_wakeups(dev, config, data);
            return 0;

        case PM_DEVICE_ACTION_SUSPEND:
            gpio_mw320_arm_aon_wakeups(config, data);
            if (atomic_dec(&s_gpio_clk_users) == 1) {
                (void)clock_control_off(config->clock_dev,
                                        config->clock_subsys);
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int gpio_mw320_init(const struct device* dev) {
    static bool irq_connected = false;
    if (!irq_connected) {
        irq_connected = true;
        IRQ_CONNECT(DT_IRQN(DT_NODELABEL(gpio_ctrl)), 2, gpio_mw320_isr, NULL,
                    0);
        irq_enable(DT_IRQN(DT_NODELABEL(gpio_ctrl)));

        IRQ_CONNECT(MW320_EXTPIN0_IRQN, 2, gpio_mw320_extpin0_isr, NULL, 0);
        IRQ_CONNECT(MW320_EXTPIN1_IRQN, 2, gpio_mw320_extpin1_isr, NULL, 0);
    }

    return pm_device_driver_init(dev, gpio_mw320_pm_action);
}

#define GPIO_MW320_INIT(n)                                                 \
    PINCTRL_DT_INST_DEFINE(n);                                             \
    static const struct gpio_mw320_config gpio_mw320_config_##n = {        \
        .common =                                                          \
            {                                                              \
                .port_pin_mask = GPIO_PORT_PIN_MASK_FROM_DT_INST(n),       \
            },                                                             \
        .base = DT_REG_ADDR(DT_INST_PARENT(n)),                            \
        .port = DT_INST_REG_ADDR(n),                                       \
        .clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR(DT_INST_PARENT(n))),     \
        .clock_subsys =                                                    \
            (clock_control_subsys_t)DT_CLOCKS_CELL(DT_INST_PARENT(n), id), \
        .pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                       \
    };                                                                     \
    static struct gpio_mw320_data gpio_mw320_data_##n;                     \
    PM_DEVICE_DT_INST_DEFINE(n, gpio_mw320_pm_action);                     \
    DEVICE_DT_INST_DEFINE(n, gpio_mw320_init, PM_DEVICE_DT_INST_GET(n),    \
                          &gpio_mw320_data_##n, &gpio_mw320_config_##n,    \
                          PRE_KERNEL_1, CONFIG_GPIO_INIT_PRIORITY,         \
                          &gpio_mw320_driver_api);

DT_INST_FOREACH_STATUS_OKAY(GPIO_MW320_INIT)
