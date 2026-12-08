#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/ztest.h>

static const struct device* const uart0_dev =
    DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct device* const uart1_dev =
    DEVICE_DT_GET(DT_NODELABEL(uart1));

ZTEST_SUITE(mw320_uart, NULL, NULL, NULL, NULL, NULL);

ZTEST(mw320_uart, test_devices_ready) {
    zassert_true(device_is_ready(uart0_dev), "uart0 not ready");
    zassert_true(device_is_ready(uart1_dev), "uart1 not ready");
}

ZTEST(mw320_uart, test_configure_uart1) {
    struct uart_config cfg = {
        .baudrate = 115200U,
        .parity = UART_CFG_PARITY_NONE,
        .stop_bits = UART_CFG_STOP_BITS_1,
        .data_bits = UART_CFG_DATA_BITS_8,
        .flow_ctrl = UART_CFG_FLOW_CTRL_NONE,
    };

    zassert_ok(uart_configure(uart1_dev, &cfg));

    cfg.baudrate = 9600U;
    cfg.parity = UART_CFG_PARITY_EVEN;
    cfg.stop_bits = UART_CFG_STOP_BITS_2;
    zassert_ok(uart_configure(uart1_dev, &cfg));

    /* Unsupported flow control must be rejected */
    cfg.flow_ctrl = UART_CFG_FLOW_CTRL_RTS_CTS;
    zassert_equal(uart_configure(uart1_dev, &cfg), -ENOTSUP);

    /* Restore default 115200 8N1 */
    cfg.baudrate = 115200U;
    cfg.parity = UART_CFG_PARITY_NONE;
    cfg.stop_bits = UART_CFG_STOP_BITS_1;
    cfg.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
    zassert_ok(uart_configure(uart1_dev, &cfg));
}

ZTEST(mw320_uart, test_irq_tx_ready) {
    zassert_true(uart_irq_tx_ready(uart1_dev) != 0,
                 "Expected uart1 TX ready when idle");
}
