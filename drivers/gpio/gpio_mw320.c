#define DT_DRV_COMPAT nxp_mw320_gpio

#include <errno.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/* MW320 GPIO register bank offsets (3 x 32-bit port words per bank, stride 4) */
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
};

static inline uintptr_t gpio_reg(const struct gpio_mw320_config* config,
                                 uint32_t bank_off) {
    return config->base + bank_off + (config->port * 4U);
}

static int gpio_mw320_configure(const struct device* dev, gpio_pin_t pin,
                                gpio_flags_t flags) {
    const struct gpio_mw320_config* config = dev->config;
    uint32_t mask = BIT(pin);

    if ((flags & GPIO_OUTPUT) != 0U) {
        if ((flags & GPIO_OUTPUT_INIT_HIGH) != 0U) {
            sys_write32(mask, gpio_reg(config, GPIO_GPSR_OFF));
        } else {
            sys_write32(mask, gpio_reg(config, GPIO_GPCR_OFF));
        }
        sys_write32(mask, gpio_reg(config, GPIO_GSDR_OFF));
    } else if ((flags & GPIO_INPUT) != 0U) {
        sys_write32(mask, gpio_reg(config, GPIO_GCDR_OFF));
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

    sys_write32(value & mask, gpio_reg(config, GPIO_GPSR_OFF));
    sys_write32((~value) & mask, gpio_reg(config, GPIO_GPCR_OFF));
    return 0;
}

static int gpio_mw320_port_set_bits_raw(const struct device* dev,
                                        uint32_t mask) {
    const struct gpio_mw320_config* config = dev->config;

    sys_write32(mask, gpio_reg(config, GPIO_GPSR_OFF));
    return 0;
}

static int gpio_mw320_port_clear_bits_raw(const struct device* dev,
                                          uint32_t mask) {
    const struct gpio_mw320_config* config = dev->config;

    sys_write32(mask, gpio_reg(config, GPIO_GPCR_OFF));
    return 0;
}

static int gpio_mw320_port_toggle_bits(const struct device* dev,
                                       uint32_t mask) {
    const struct gpio_mw320_config* config = dev->config;
    uint32_t val = sys_read32(gpio_reg(config, GPIO_GPLR_OFF));

    sys_write32((~val) & mask, gpio_reg(config, GPIO_GPSR_OFF));
    sys_write32(val & mask, gpio_reg(config, GPIO_GPCR_OFF));
    return 0;
}

static int gpio_mw320_pin_interrupt_configure(const struct device* dev,
                                              gpio_pin_t pin,
                                              enum gpio_int_mode mode,
                                              enum gpio_int_trig trig) {
    const struct gpio_mw320_config* config = dev->config;
    uint32_t mask = BIT(pin);
    uintptr_t apmask_reg = gpio_reg(config, GPIO_APMASK_OFF);

    if (mode == GPIO_INT_MODE_DISABLED) {
        sys_write32(mask, gpio_reg(config, GPIO_GCRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GCFER_OFF));
        sys_write32(sys_read32(apmask_reg) & ~mask, apmask_reg);
        return 0;
    }

    if (mode != GPIO_INT_MODE_EDGE) {
        return -ENOTSUP;
    }

    if (trig == GPIO_INT_TRIG_BOTH) {
        sys_write32(mask, gpio_reg(config, GPIO_GSRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GSFER_OFF));
    } else if (trig == GPIO_INT_TRIG_HIGH) {
        sys_write32(mask, gpio_reg(config, GPIO_GSRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GCFER_OFF));
    } else if (trig == GPIO_INT_TRIG_LOW) {
        sys_write32(mask, gpio_reg(config, GPIO_GCRER_OFF));
        sys_write32(mask, gpio_reg(config, GPIO_GSFER_OFF));
    } else {
        return -ENOTSUP;
    }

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

static int gpio_mw320_init(const struct device* dev) {
    const struct gpio_mw320_config* config = dev->config;
    int err;

    if (!device_is_ready(config->clock_dev)) {
        return -ENODEV;
    }

    err = clock_control_on(config->clock_dev, config->clock_subsys);
    if (err < 0) {
        return err;
    }

    if (config->pincfg != NULL) {
        pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
    }

    static bool irq_connected = false;
    if (!irq_connected) {
        irq_connected = true;
        IRQ_CONNECT(DT_IRQN(DT_NODELABEL(gpio_ctrl)), 2, gpio_mw320_isr, NULL,
                    0);
        irq_enable(DT_IRQN(DT_NODELABEL(gpio_ctrl)));
    }

    return 0;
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
    static struct gpio_mw320_data gpio_mw320_data_##n;                      \
                                                                           \
    DEVICE_DT_INST_DEFINE(n, gpio_mw320_init, NULL, &gpio_mw320_data_##n,  \
                          &gpio_mw320_config_##n, PRE_KERNEL_1,            \
                          CONFIG_GPIO_INIT_PRIORITY,                       \
                          &gpio_mw320_driver_api);

DT_INST_FOREACH_STATUS_OKAY(GPIO_MW320_INIT)
