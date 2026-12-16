#define DT_DRV_COMPAT nxp_mw320_uart

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/irq.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

/* MW320 XScale/16550A-compatible UART register offsets */
#define UART_RBR_OFF 0x00U
#define UART_THR_OFF 0x00U
#define UART_DLL_OFF 0x00U
#define UART_IER_OFF 0x04U
#define UART_DLH_OFF 0x04U
#define UART_IIR_OFF 0x08U
#define UART_FCR_OFF 0x08U
#define UART_LCR_OFF 0x0CU
#define UART_MCR_OFF 0x10U
#define UART_LSR_OFF 0x14U
#define UART_SCR_OFF 0x1CU
#define UART_ISR_OFF 0x20U
#define UART_ABR_OFF 0x28U

/* IER bits */
#define UART_IER_RAVIE BIT(0)
#define UART_IER_TIE BIT(1)
#define UART_IER_UUE BIT(6)

/* FCR bits */
#define UART_FCR_FIFO_EN BIT(0)
#define UART_FCR_RESET_RX BIT(1)
#define UART_FCR_RESET_TX BIT(2)

/* LCR bits */
#define UART_LCR_WLS_5 0x0U
#define UART_LCR_WLS_6 0x1U
#define UART_LCR_WLS_7 0x2U
#define UART_LCR_WLS_8 0x3U
#define UART_LCR_STB_2 BIT(2)
#define UART_LCR_PEN BIT(3)
#define UART_LCR_EPS BIT(4)
#define UART_LCR_DLAB BIT(7)

/* MCR bits */
#define UART_MCR_OUT2 BIT(3)

/* LSR bits */
#define UART_LSR_DR BIT(0)
#define UART_LSR_TDRQ BIT(5)
#define UART_LSR_TEMT BIT(6)

#define UART_TX_DRAIN_MAX_POLLS 2000000U

struct uart_mw320_config {
    uintptr_t base;
    uint32_t baudrate;
    const struct device* clock_dev;
    clock_control_subsys_t clock_subsys;
    const struct pinctrl_dev_config* pincfg;
#ifdef CONFIG_RESET
    struct reset_dt_spec reset;
#endif
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
    uart_irq_config_func_t irq_config_func;
#endif
};

struct uart_mw320_data {
    struct uart_config current_cfg;
    uint32_t lcr;
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
    uart_irq_callback_user_data_t cb;
    void* cb_data;
    uint32_t ier_mask;
#endif
};

static int uart_mw320_set_baudrate(uintptr_t base, uint32_t baudrate,
                                   uint32_t src_clk_hz) {
    if ((baudrate == 0U) || (src_clk_hz == 0U)) {
        return -EINVAL;
    }

    uint32_t div =
        (uint32_t)(((uint64_t)src_clk_hz + ((uint64_t)baudrate * 8ULL)) /
                   ((uint64_t)baudrate * 16ULL));
    if ((div == 0U) || (div > 0xFFFFU)) {
        return -EINVAL;
    }

    uint32_t actual_baud = src_clk_hz / (div * 16U);
    uint32_t diff = (actual_baud > baudrate) ? (actual_baud - baudrate)
                                             : (baudrate - actual_baud);
    if (diff > ((baudrate * 3U) / 100U)) {
        return -EINVAL;
    }

    uint32_t lcr = sys_read32(base + UART_LCR_OFF);
    sys_write32(lcr | UART_LCR_DLAB, base + UART_LCR_OFF);
    sys_write32((div >> 8U) & 0xFFU, base + UART_DLH_OFF);
    sys_write32(div & 0xFFU, base + UART_DLL_OFF);
    sys_write32(lcr & ~UART_LCR_DLAB, base + UART_LCR_OFF);
    return 0;
}

static int uart_mw320_hw_init(uintptr_t base, uint32_t src_clk_hz,
                              uint32_t baudrate, uint32_t lcr_fmt,
                              bool reset_fifos) {
    sys_write32(0U, base + UART_IER_OFF);
    sys_write32(0U, base + UART_FCR_OFF);
    sys_write32(0U, base + UART_LCR_OFF);
    sys_write32(0U, base + UART_MCR_OFF);
    sys_write32(0U, base + UART_SCR_OFF);
    sys_write32(0U, base + UART_ISR_OFF);
    sys_write32(0U, base + UART_ABR_OFF);

    int err = uart_mw320_set_baudrate(base, baudrate, src_clk_hz);
    if (err < 0) {
        return err;
    }

    sys_write32(lcr_fmt, base + UART_LCR_OFF);

    uint32_t fcr = UART_FCR_FIFO_EN;
    if (reset_fifos) {
        fcr |= UART_FCR_RESET_RX | UART_FCR_RESET_TX;
    }
    sys_write32(fcr, base + UART_FCR_OFF);

    sys_write32(UART_IER_UUE, base + UART_IER_OFF);
    return 0;
}

static int uart_mw320_poll_in(const struct device* dev, unsigned char* c) {
    const struct uart_mw320_config* config = dev->config;

    if ((sys_read32(config->base + UART_LSR_OFF) & UART_LSR_DR) == 0U) {
        return -1;
    }

    *c = (unsigned char)(sys_read32(config->base + UART_RBR_OFF) & 0xFFU);
    return 0;
}

static void uart_mw320_poll_out(const struct device* dev, unsigned char c) {
    const struct uart_mw320_config* config = dev->config;

    while ((sys_read32(config->base + UART_LSR_OFF) & UART_LSR_TDRQ) == 0U) {
    }
    sys_write32((uint32_t)c, config->base + UART_THR_OFF);
}

static int uart_mw320_err_check(const struct device* dev) {
    ARG_UNUSED(dev);
    return 0;
}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
static void uart_mw320_enable_irqs(uintptr_t base, uint32_t mask) {
    sys_write32(sys_read32(base + UART_MCR_OFF) | UART_MCR_OUT2,
                base + UART_MCR_OFF);
    sys_write32(sys_read32(base + UART_IER_OFF) | mask, base + UART_IER_OFF);
}

static void uart_mw320_disable_irqs(uintptr_t base, uint32_t mask) {
    sys_write32(sys_read32(base + UART_IER_OFF) & ~mask, base + UART_IER_OFF);
}

static int uart_mw320_fifo_fill(const struct device* dev,
                                const uint8_t* tx_data, int size) {
    const struct uart_mw320_config* config = dev->config;
    int num_tx = 0;

    while ((size - num_tx > 0) &&
           ((sys_read32(config->base + UART_LSR_OFF) & UART_LSR_TDRQ) != 0U)) {
        sys_write32((uint32_t)tx_data[num_tx++], config->base + UART_THR_OFF);
    }
    return num_tx;
}

static int uart_mw320_fifo_read(const struct device* dev, uint8_t* rx_data,
                                const int size) {
    const struct uart_mw320_config* config = dev->config;
    int num_rx = 0;

    while ((size - num_rx > 0) &&
           ((sys_read32(config->base + UART_LSR_OFF) & UART_LSR_DR) != 0U)) {
        rx_data[num_rx++] =
            (uint8_t)(sys_read32(config->base + UART_RBR_OFF) & 0xFFU);
    }
    return num_rx;
}

static void uart_mw320_irq_tx_enable(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;

    uart_mw320_enable_irqs(config->base, UART_IER_TIE);
}

static void uart_mw320_irq_tx_disable(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;

    uart_mw320_disable_irqs(config->base, UART_IER_TIE);
}

static int uart_mw320_irq_tx_ready(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;

    return (sys_read32(config->base + UART_LSR_OFF) & UART_LSR_TDRQ) != 0U;
}

static void uart_mw320_irq_rx_enable(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;
    struct uart_mw320_data* data = dev->data;

    data->ier_mask |= UART_IER_RAVIE;
    uart_mw320_enable_irqs(config->base, UART_IER_RAVIE);
}

static void uart_mw320_irq_rx_disable(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;
    struct uart_mw320_data* data = dev->data;

    data->ier_mask &= ~UART_IER_RAVIE;
    uart_mw320_disable_irqs(config->base, UART_IER_RAVIE);
}

static int uart_mw320_irq_tx_complete(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;

    return (sys_read32(config->base + UART_LSR_OFF) & UART_LSR_TEMT) != 0U;
}

static int uart_mw320_irq_rx_ready(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;

    return (sys_read32(config->base + UART_LSR_OFF) & UART_LSR_DR) != 0U;
}

static void uart_mw320_irq_err_enable(const struct device* dev) {
    ARG_UNUSED(dev);
}

static void uart_mw320_irq_err_disable(const struct device* dev) {
    ARG_UNUSED(dev);
}

static int uart_mw320_irq_is_pending(const struct device* dev) {
    return uart_mw320_irq_tx_ready(dev) || uart_mw320_irq_rx_ready(dev);
}

static void uart_mw320_irq_update(const struct device* dev) { ARG_UNUSED(dev); }

static void uart_mw320_irq_callback_set(const struct device* dev,
                                        uart_irq_callback_user_data_t cb,
                                        void* cb_data) {
    struct uart_mw320_data* data = dev->data;

    data->cb = cb;
    data->cb_data = cb_data;
}

static void uart_mw320_isr(const struct device* dev) {
    struct uart_mw320_data* data = dev->data;

    if (data->cb != NULL) {
        data->cb(dev, data->cb_data);
    } else {
        const struct uart_mw320_config* config = dev->config;
        uart_mw320_disable_irqs(config->base, UART_IER_RAVIE | UART_IER_TIE);
    }
}
#endif

static int uart_mw320_configure(const struct device* dev,
                                const struct uart_config* cfg) {
    const struct uart_mw320_config* config = dev->config;
    struct uart_mw320_data* data = dev->data;
    uint32_t uart_freq = 0U;
    uint32_t lcr = 0U;
    int err;

    if (cfg == NULL) {
        return -EINVAL;
    }

    if (!device_is_ready(config->clock_dev)) {
        return -ENODEV;
    }

    err = clock_control_get_rate(config->clock_dev, config->clock_subsys,
                                 &uart_freq);
    if (err < 0) {
        return err;
    }

    if (cfg->parity == UART_CFG_PARITY_NONE) {
        /* no parity bits */
    } else if (cfg->parity == UART_CFG_PARITY_ODD) {
        lcr |= UART_LCR_PEN;
    } else if (cfg->parity == UART_CFG_PARITY_EVEN) {
        lcr |= UART_LCR_PEN | UART_LCR_EPS;
    } else {
        return -ENOTSUP;
    }

    if (cfg->stop_bits == UART_CFG_STOP_BITS_1) {
        /* 1 stop bit */
    } else if (cfg->stop_bits == UART_CFG_STOP_BITS_2) {
        lcr |= UART_LCR_STB_2;
    } else {
        return -ENOTSUP;
    }

    if (cfg->data_bits == UART_CFG_DATA_BITS_5) {
        lcr |= UART_LCR_WLS_5;
    } else if (cfg->data_bits == UART_CFG_DATA_BITS_6) {
        lcr |= UART_LCR_WLS_6;
    } else if (cfg->data_bits == UART_CFG_DATA_BITS_7) {
        lcr |= UART_LCR_WLS_7;
    } else if (cfg->data_bits == UART_CFG_DATA_BITS_8) {
        lcr |= UART_LCR_WLS_8;
    } else {
        return -ENOTSUP;
    }

    if (cfg->flow_ctrl != UART_CFG_FLOW_CTRL_NONE) {
        return -ENOTSUP;
    }

    err =
        uart_mw320_hw_init(config->base, uart_freq, cfg->baudrate, lcr, false);
    if (err < 0) {
        return err;
    }

    data->current_cfg = *cfg;
    data->lcr = lcr;

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
    if (data->cb != NULL || data->ier_mask != 0U) {
        data->ier_mask |= UART_IER_RAVIE;
        uart_mw320_enable_irqs(config->base, data->ier_mask);
    }
#endif
    return 0;
}

static int uart_mw320_config_get(const struct device* dev,
                                 struct uart_config* cfg) {
    struct uart_mw320_data* data = dev->data;

    if (cfg == NULL) {
        return -EINVAL;
    }

    *cfg = data->current_cfg;
    return 0;
}

static DEVICE_API(uart, uart_mw320_driver_api) = {
    .poll_in = uart_mw320_poll_in,
    .poll_out = uart_mw320_poll_out,
    .err_check = uart_mw320_err_check,
    .configure = uart_mw320_configure,
    .config_get = uart_mw320_config_get,
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
    .fifo_fill = uart_mw320_fifo_fill,
    .fifo_read = uart_mw320_fifo_read,
    .irq_tx_enable = uart_mw320_irq_tx_enable,
    .irq_tx_disable = uart_mw320_irq_tx_disable,
    .irq_tx_ready = uart_mw320_irq_tx_ready,
    .irq_rx_enable = uart_mw320_irq_rx_enable,
    .irq_rx_disable = uart_mw320_irq_rx_disable,
    .irq_tx_complete = uart_mw320_irq_tx_complete,
    .irq_rx_ready = uart_mw320_irq_rx_ready,
    .irq_err_enable = uart_mw320_irq_err_enable,
    .irq_err_disable = uart_mw320_irq_err_disable,
    .irq_is_pending = uart_mw320_irq_is_pending,
    .irq_update = uart_mw320_irq_update,
    .irq_callback_set = uart_mw320_irq_callback_set,
#endif
};

static int uart_mw320_pm_action(const struct device* dev,
                                enum pm_device_action action) {
    const struct uart_mw320_config* config = dev->config;
    struct uart_mw320_data* data = dev->data;
    uint32_t uart_freq = 0U;
    int err;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON:
            err = pinctrl_apply_state(config->pincfg, PINCTRL_STATE_DEFAULT);
            if (err < 0) {
                return err;
            }

            if (!device_is_ready(config->clock_dev)) {
                return -ENODEV;
            }

            err = clock_control_on(config->clock_dev, config->clock_subsys);
            if (err < 0) {
                return err;
            }

#ifdef CONFIG_RESET
            if (config->reset.dev != NULL) {
                if (!device_is_ready(config->reset.dev)) {
                    return -ENODEV;
                }
                err = reset_line_toggle_dt(&config->reset);
                if (err < 0) {
                    return err;
                }
            }
#endif

            err = clock_control_get_rate(config->clock_dev,
                                         config->clock_subsys, &uart_freq);
            if (err < 0) {
                return err;
            }

            err =
                uart_mw320_hw_init(config->base, uart_freq,
                                   data->current_cfg.baudrate, data->lcr, true);
            if (err < 0) {
                return err;
            }

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
            if (data->ier_mask != 0U) {
                uart_mw320_enable_irqs(config->base, data->ier_mask);
            }
#endif
            return 0;

        case PM_DEVICE_ACTION_RESUME:
            if (clock_control_get_status(config->clock_dev,
                                         config->clock_subsys) !=
                CLOCK_CONTROL_STATUS_ON) {
                return clock_control_on(config->clock_dev,
                                        config->clock_subsys);
            }
            return 0;

        case PM_DEVICE_ACTION_SUSPEND:
            if (clock_control_get_status(config->clock_dev,
                                         config->clock_subsys) ==
                CLOCK_CONTROL_STATUS_ON) {
                for (uint32_t i = 0U; i < UART_TX_DRAIN_MAX_POLLS; i++) {
                    if ((sys_read32(config->base + UART_LSR_OFF) &
                         UART_LSR_TEMT) != 0U) {
                        break;
                    }
                }
                return clock_control_off(config->clock_dev,
                                         config->clock_subsys);
            }
            return 0;

        case PM_DEVICE_ACTION_TURN_OFF:
            return 0;

        default:
            return -ENOTSUP;
    }
}

static int uart_mw320_init(const struct device* dev) {
    const struct uart_mw320_config* config = dev->config;
    struct uart_mw320_data* data = dev->data;

    data->current_cfg.baudrate = config->baudrate;
    data->current_cfg.parity = UART_CFG_PARITY_NONE;
    data->current_cfg.stop_bits = UART_CFG_STOP_BITS_1;
    data->current_cfg.data_bits = UART_CFG_DATA_BITS_8;
    data->current_cfg.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
    data->lcr = UART_LCR_WLS_8;

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
    config->irq_config_func(dev);
#endif

    return pm_device_driver_init(dev, uart_mw320_pm_action);
}

#define UART_MW320_INIT(n)                                                  \
    PINCTRL_DT_INST_DEFINE(n);                                              \
    static void uart_mw320_irq_config_##n(const struct device* dev);        \
    static const struct uart_mw320_config uart_mw320_config_##n = {         \
        .base = DT_INST_REG_ADDR(n),                                        \
        .baudrate = DT_INST_PROP_OR(n, current_speed, 115200),              \
        .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                 \
        .clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, id), \
        .pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                        \
        IF_ENABLED(CONFIG_RESET,                                            \
                   (.reset = RESET_DT_SPEC_INST_GET_OR(n, {0}), ))          \
            IF_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN,                        \
                       (.irq_config_func = uart_mw320_irq_config_##n, ))};  \
    static struct uart_mw320_data uart_mw320_data_##n;                      \
    PM_DEVICE_DT_INST_DEFINE(n, uart_mw320_pm_action);                      \
    DEVICE_DT_INST_DEFINE(n, uart_mw320_init, PM_DEVICE_DT_INST_GET(n),     \
                          &uart_mw320_data_##n, &uart_mw320_config_##n,     \
                          PRE_KERNEL_1, CONFIG_SERIAL_INIT_PRIORITY,        \
                          &uart_mw320_driver_api);                          \
                                                                            \
    static void __maybe_unused uart_mw320_irq_config_##n(                   \
        const struct device* dev) {                                         \
        ARG_UNUSED(dev);                                                    \
        IF_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN,                            \
                   (IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority),  \
                                uart_mw320_isr, DEVICE_DT_INST_GET(n), 0);  \
                    irq_enable(DT_INST_IRQN(n));))                          \
    }

DT_INST_FOREACH_STATUS_OKAY(UART_MW320_INIT)
