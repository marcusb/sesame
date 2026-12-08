#define DT_DRV_COMPAT nxp_mw320_clock

#include <dt-bindings/clock/mw320-clock.h>
#include <errno.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "fsl_clock.h"

LOG_MODULE_REGISTER(clock_control_mw320, CONFIG_CLOCK_CONTROL_LOG_LEVEL);

struct mw320_clock_config {
    uintptr_t base;
    uint32_t xtal_hz;
};

static const clock_ip_name_t mw320_clock_gates[MW320_CLK_MAX] = {
    [MW320_CLK_UART0] = kCLOCK_Uart0,
    [MW320_CLK_UART1] = kCLOCK_Uart1,
    [MW320_CLK_UART2] = kCLOCK_Uart2,
    [MW320_CLK_GPIO] = kCLOCK_Gpio,
    [MW320_CLK_WDT] = kCLOCK_Wdt,
    [MW320_CLK_RTC] = kCLOCK_Rtc,
    [MW320_CLK_QSPI] = kCLOCK_Qspi,
    [MW320_CLK_I2C0] = kCLOCK_I2c0,
    [MW320_CLK_I2C1] = kCLOCK_I2c1,
    [MW320_CLK_I2C2] = kCLOCK_I2c2,
    [MW320_CLK_SSP0] = kCLOCK_Ssp0,
    [MW320_CLK_SSP1] = kCLOCK_Ssp1,
    [MW320_CLK_SSP2] = kCLOCK_Ssp2,
    [MW320_CLK_GPT0] = kCLOCK_Gpt0,
    [MW320_CLK_GPT1] = kCLOCK_Gpt1,
    [MW320_CLK_GPT2] = kCLOCK_Gpt2,
    [MW320_CLK_GPT3] = kCLOCK_Gpt3,
    [MW320_CLK_DMA] = kCLOCK_Dma,
    [MW320_CLK_SDIO] = kCLOCK_Sdio,
    [MW320_CLK_APB0] = kCLOCK_IpInvalid,
    [MW320_CLK_APB1] = kCLOCK_IpInvalid,
    [MW320_CLK_CORE] = kCLOCK_IpInvalid,
};

static int clock_control_mw320_on(const struct device* dev,
                                  clock_control_subsys_t sys) {
    ARG_UNUSED(dev);
    uintptr_t id = (uintptr_t)sys;
    unsigned int key;

    if (id >= MW320_CLK_MAX) {
        return -EINVAL;
    }

    if (id == MW320_CLK_RTC) {
        CLOCK_EnableXtal32K(kCLOCK_Osc32k_Internal);
        key = irq_lock();
        CLOCK_AttachClk(kXTAL32K_to_RTC);
        CLOCK_EnableClock(kCLOCK_Rtc);
        irq_unlock(key);
        return 0;
    }

    key = irq_lock();

    switch (id) {
        case MW320_CLK_UART0:
            CLOCK_EnableClock(kCLOCK_Uart0);
            CLOCK_SetUartClkDiv(kCLOCK_DivUartFast, 2U, 1U);
            CLOCK_AttachClk(kSYS_CLK_to_FAST_UART0);
            break;
        case MW320_CLK_UART1:
            CLOCK_EnableClock(kCLOCK_Uart1);
            CLOCK_SetUartClkDiv(kCLOCK_DivUartSlow, 2U, 1U);
            CLOCK_AttachClk(kSYS_CLK_to_SLOW_UART1);
            irq_unlock(key);
            /* Delay for slow UART1 clock stabilization */
            for (volatile int i = 0; i < 50000; i++) {
            }
            return 0;
        case MW320_CLK_UART2:
            CLOCK_EnableClock(kCLOCK_Uart2);
            CLOCK_SetUartClkDiv(kCLOCK_DivUartSlow, 2U, 1U);
            CLOCK_AttachClk(kSYS_CLK_to_SLOW_UART2);
            break;
        case MW320_CLK_SDIO:
            CLOCK_EnableClock(kCLOCK_SdioAhb);
            CLOCK_EnableClock(kCLOCK_Sdio);
            break;
        case MW320_CLK_APB0:
        case MW320_CLK_APB1:
        case MW320_CLK_CORE:
            break;
        default:
            CLOCK_EnableClock(mw320_clock_gates[id]);
            break;
    }

    irq_unlock(key);
    return 0;
}

static int clock_control_mw320_off(const struct device* dev,
                                   clock_control_subsys_t sys) {
    ARG_UNUSED(dev);
    uintptr_t id = (uintptr_t)sys;
    unsigned int key;

    if (id >= MW320_CLK_MAX) {
        return -EINVAL;
    }

    if ((id == MW320_CLK_APB0) || (id == MW320_CLK_APB1) ||
        (id == MW320_CLK_CORE)) {
        return -ENOTSUP;
    }

    key = irq_lock();

    if (id == MW320_CLK_SDIO) {
        CLOCK_DisableClock(kCLOCK_Sdio);
        CLOCK_DisableClock(kCLOCK_SdioAhb);
    } else {
        CLOCK_DisableClock(mw320_clock_gates[id]);
    }

    irq_unlock(key);
    return 0;
}

static enum clock_control_status clock_control_mw320_get_status(
    const struct device* dev, clock_control_subsys_t sys) {
    ARG_UNUSED(dev);
    uintptr_t id = (uintptr_t)sys;
    clock_ip_name_t ip;

    if (id >= MW320_CLK_MAX) {
        return CLOCK_CONTROL_STATUS_UNKNOWN;
    }

    ip = mw320_clock_gates[id];
    if (ip == kCLOCK_IpInvalid) {
        return CLOCK_CONTROL_STATUS_ON;
    }

    uint32_t pos = CLK_OP_POS(ip);
    uint32_t mask = CLK_OP_MASK(ip);
    uint32_t enabled_val = CLK_OP_VALUE(ip);
    uint32_t cur = (CLK_OP_REG(ip) >> pos) & mask;

    return (cur == enabled_val) ? CLOCK_CONTROL_STATUS_ON
                                : CLOCK_CONTROL_STATUS_OFF;
}

static int clock_control_mw320_get_rate(const struct device* dev,
                                        clock_control_subsys_t sys,
                                        uint32_t* rate) {
    ARG_UNUSED(dev);
    uintptr_t id = (uintptr_t)sys;

    if (rate == NULL) {
        return -EINVAL;
    }

    switch (id) {
        case MW320_CLK_UART0:
            *rate = CLOCK_GetUartClkFreq(0U);
            return 0;
        case MW320_CLK_UART1:
            *rate = CLOCK_GetUartClkFreq(1U);
            return 0;
        case MW320_CLK_UART2:
            *rate = CLOCK_GetUartClkFreq(2U);
            return 0;
        case MW320_CLK_GPIO:
        case MW320_CLK_APB0:
            *rate = CLOCK_GetApbFreq(0U);
            return 0;
        case MW320_CLK_APB1:
            *rate = CLOCK_GetApbFreq(1U);
            return 0;
        case MW320_CLK_WDT:
            *rate = CLOCK_GetWdtClkFreq();
            return 0;
        case MW320_CLK_RTC:
            *rate = CLOCK_GetRtcClkFreq();
            return 0;
        case MW320_CLK_QSPI:
            *rate = CLOCK_GetQspiClkFreq();
            return 0;
        case MW320_CLK_I2C0:
        case MW320_CLK_I2C1:
        case MW320_CLK_I2C2:
            *rate = CLOCK_GetI2cClkFreq();
            return 0;
        case MW320_CLK_SSP0:
            *rate = CLOCK_GetSspClkFreq(0U);
            return 0;
        case MW320_CLK_SSP1:
            *rate = CLOCK_GetSspClkFreq(1U);
            return 0;
        case MW320_CLK_SSP2:
            *rate = CLOCK_GetSspClkFreq(2U);
            return 0;
        case MW320_CLK_GPT0:
            *rate = CLOCK_GetGptClkFreq(0U);
            return 0;
        case MW320_CLK_GPT1:
            *rate = CLOCK_GetGptClkFreq(1U);
            return 0;
        case MW320_CLK_GPT2:
            *rate = CLOCK_GetGptClkFreq(2U);
            return 0;
        case MW320_CLK_GPT3:
            *rate = CLOCK_GetGptClkFreq(3U);
            return 0;
        case MW320_CLK_DMA:
        case MW320_CLK_CORE:
            *rate = CLOCK_GetCoreBusFreq();
            return 0;
        case MW320_CLK_SDIO:
            *rate = CLOCK_GetSdioClkFreq();
            return 0;
        default:
            return -EINVAL;
    }
}

static int clock_control_mw320_set_rate(const struct device* dev,
                                        clock_control_subsys_t sys,
                                        clock_control_subsys_rate_t rate) {
    ARG_UNUSED(dev);
    uintptr_t id = (uintptr_t)sys;
    uint32_t target_hz = (uint32_t)(uintptr_t)rate;

    if (id == MW320_CLK_WDT) {
        if (target_hz == 0U) {
            return -EINVAL;
        }

        uint32_t apb_freq = CLOCK_GetApbFreq(1U);
        if (apb_freq == 0U) {
            return -EIO;
        }

        uint32_t clk_div = 0U;
        while ((clk_div < 0x3FU) && ((apb_freq >> clk_div) > target_hz)) {
            clk_div++;
        }

        unsigned int key = irq_lock();
        CLOCK_SetClkDiv(kCLOCK_DivWdt, clk_div);
        irq_unlock(key);
        return 0;
    }

    return -ENOTSUP;
}

static int clock_control_mw320_init(const struct device* dev) {
    const struct mw320_clock_config* cfg = dev->config;

    CLOCK_SetMainXtalFreq(cfg->xtal_hz);
    return 0;
}

static DEVICE_API(clock_control, clock_control_mw320_api) = {
    .on = clock_control_mw320_on,
    .off = clock_control_mw320_off,
    .get_rate = clock_control_mw320_get_rate,
    .get_status = clock_control_mw320_get_status,
    .set_rate = clock_control_mw320_set_rate,
};

#define MW320_CLOCK_INIT(inst)                                                \
    static const struct mw320_clock_config mw320_clock_cfg_##inst = {         \
        .base = DT_INST_REG_ADDR(inst),                                       \
        .xtal_hz = DT_INST_PROP_OR(inst, clock_frequency, 38400000),          \
    };                                                                        \
    DEVICE_DT_INST_DEFINE(inst, clock_control_mw320_init, NULL, NULL,         \
                          &mw320_clock_cfg_##inst, PRE_KERNEL_1,              \
                          CONFIG_CLOCK_CONTROL_INIT_PRIORITY,                 \
                          &clock_control_mw320_api);

DT_INST_FOREACH_STATUS_OKAY(MW320_CLOCK_INIT)
