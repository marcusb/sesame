#define DT_DRV_COMPAT nxp_mw320_flash_controller

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/pm.h>
#include <zephyr/sys/util.h>

#include "mw320_soc_regs.h"
#include "pmu_mw320.h"

/* QSPI register offsets */
#define QSPI_CNTL_OFF 0x00U
#define QSPI_CONF_OFF 0x04U
#define QSPI_DOUT_OFF 0x08U
#define QSPI_DIN_OFF 0x0CU
#define QSPI_INSTR_OFF 0x10U
#define QSPI_ADDR_OFF 0x14U
#define QSPI_RDMODE_OFF 0x18U
#define QSPI_HDRCNT_OFF 0x1CU
#define QSPI_DINCNT_OFF 0x20U
#define QSPI_TIMING_OFF 0x24U
#define QSPI_IMR_OFF 0x30U

/* QSPI_CNTL bits */
#define QSPI_CNTL_SS_EN BIT(0)
#define QSPI_CNTL_XFER_RDY BIT(1)
#define QSPI_CNTL_RFIFO_EMPTY BIT(4)
#define QSPI_CNTL_WFIFO_EMPTY BIT(6)
#define QSPI_CNTL_WFIFO_FULL BIT(7)

/* QSPI_CONF bits */
#define QSPI_CONF_CLK_PRESCALE_DIV1 0x01U
#define QSPI_CONF_BYTE_LEN_MASK BIT(5)
#define QSPI_CONF_FIFO_FLUSH BIT(9)
#define QSPI_CONF_DATA_PIN_SHIFT 10U
#define QSPI_CONF_DATA_PIN_MASK (0x3U << QSPI_CONF_DATA_PIN_SHIFT)
#define QSPI_CONF_DATA_PIN_SINGLE (0x0U << QSPI_CONF_DATA_PIN_SHIFT)
#define QSPI_CONF_DATA_PIN_QUAD (0x2U << QSPI_CONF_DATA_PIN_SHIFT)
#define QSPI_CONF_ADDR_PIN_AS_DATA BIT(12)
#define QSPI_CONF_RW_WRITE BIT(13)
#define QSPI_CONF_XFER_STOP BIT(14)
#define QSPI_CONF_XFER_START BIT(15)

/* QSPI_HDRCNT field builders */
#define QSPI_HDRCNT(instr, addr, rm, dummy)                           \
    (((uint32_t)(instr) & 0x3U) | (((uint32_t)(addr) & 0x7U) << 4U) | \
     (((uint32_t)(rm) & 0x3U) << 8U) | (((uint32_t)(dummy) & 0x3U) << 12U))

/* FLASHC hardware command types */
#define FLASHC_CMD_DUAL_OUT 2U
#define FLASHC_CMD_QUAD_OUT 3U
#define FLASHC_CMD_DUAL_IO 4U
#define FLASHC_CMD_DUAL_IO_CONT 5U
#define FLASHC_CMD_QUAD_IO 6U
#define FLASHC_CMD_QUAD_IO_CONT 7U
#define FLASHC_CMD_WORD_QUAD_IO 8U
#define FLASHC_CMD_WORD_QUAD_IO_CONT 9U
#define FLASHC_CMD_OCTAL_QUAD_IO 10U
#define FLASHC_CMD_OCTAL_QUAD_IO_CONT 11U
#define FLASHC_CMD_EXIT_DUAL 12U
#define FLASHC_CMD_EXIT_QUAD 13U

/* SPI NOR flash opcodes */
#define FLASH_OP_WSR1 0x01U
#define FLASH_OP_RSR1 0x05U
#define FLASH_OP_WREN 0x06U
#define FLASH_OP_SE_4K 0x20U
#define FLASH_OP_WSR2 0x31U
#define FLASH_OP_QPP 0x32U
#define FLASH_OP_RSR2 0x35U
#define FLASH_OP_QPP_MX 0x38U
#define FLASH_OP_WE_VSR 0x50U
#define FLASH_OP_BE_32K 0x52U
#define FLASH_OP_JEDEC_ID 0x9FU
#define FLASH_OP_RDP 0xABU
#define FLASH_OP_DPD 0xB9U
#define FLASH_OP_BE_64K 0xD8U
#define FLASH_OP_FRQIO 0xEBU
#define FLASH_OP_FQRST 0xFFU

/* >= 30 us Release from Deep Power-Down (tRES1) spin at 200 MHz */
#define FLASH_TRES1_DELAY_NOPS 0x2000U

#define FLASH_SR1_WIP BIT(0)
#define FLASH_SR1_WEL BIT(1)
#define FLASH_SR1_QE_MX BIT(6)
#define FLASH_SR2_QE BIT(1)

#define FLASH_MFR_MACRONIX 0xC2U
#define FLASH_JEDEC_GD25Q32C 0xC84016U
#define FLASH_JEDEC_GD25Q127C 0xC84018U

#define FLASH_PAGE_SIZE 256U
#define FLASH_SECTOR_SIZE 4096U
#define FLASH_32K_SIZE 32768U
#define FLASH_64K_SIZE 65536U

struct flash_mw320_config {
    uintptr_t flashc_base;
    uintptr_t qspi_base;
    const struct device* clock_dev;
    clock_control_subsys_t clock_id;
};

struct flash_mw320_data {
    uint32_t xip_offset;
    uint32_t jedec_id;
    uint32_t chip_size;
    uint32_t saved_fccr;
    uint32_t saved_fctr;
    uint32_t saved_fcacr;
    uint32_t saved_faoffr;
    uint32_t saved_qspi_conf;
    uint32_t saved_qspi_timing;
    bool ctx_saved;
    bool deep_power_down;
    bool initialized;
};

static int flashc_flush_cache(uintptr_t flashc_base) {
    uintptr_t fccr = flashc_base + MW320_FLASHC_FCCR_OFF;
    sys_write32(sys_read32(fccr) | MW320_FLASHC_FCCR_CACHE_FLUSH, fccr);

    for (uint32_t i = 0U; i < 0x200000U; i++) {
        if ((sys_read32(fccr) & MW320_FLASHC_FCCR_CACHE_FLUSH) == 0U) {
            return 0;
        }
    }
    return -ETIMEDOUT;
}

static int flashc_exit_cont_read(uintptr_t flashc_base, uint32_t exit_cmd) {
    uintptr_t fccr = flashc_base + MW320_FLASHC_FCCR_OFF;
    uintptr_t fcsr = flashc_base + MW320_FLASHC_FCSR_OFF;

    uint32_t saved_cache = sys_read32(fccr) & MW320_FLASHC_FCCR_CACHE_EN;
    sys_write32(sys_read32(fccr) & ~MW320_FLASHC_FCCR_CACHE_EN, fccr);
    sys_write32(MW320_FLASHC_FCSR_CONT_RD_EXIT_DONE, fcsr);

    uint32_t reg = sys_read32(fccr);
    reg = (reg & ~MW320_FLASHC_FCCR_CMD_TYPE_MASK) |
          MW320_FLASHC_FCCR_CMD_TYPE(exit_cmd);
    sys_write32(reg, fccr);

    int rc = -ETIMEDOUT;
    for (uint32_t i = 0U; i < 0x200000U; i++) {
        if ((sys_read32(fcsr) & MW320_FLASHC_FCSR_CONT_RD_EXIT_DONE) != 0U) {
            sys_write32(MW320_FLASHC_FCSR_CONT_RD_EXIT_DONE, fcsr);
            rc = 0;
            break;
        }
    }

    if (saved_cache != 0U) {
        sys_write32(sys_read32(fccr) | MW320_FLASHC_FCCR_CACHE_EN, fccr);
    }
    return rc;
}

static int flashc_enter_qspi_mode(uintptr_t flashc_base) {
    int rc = flashc_flush_cache(flashc_base);
    if (rc != 0) {
        return rc;
    }

    uintptr_t fccr = flashc_base + MW320_FLASHC_FCCR_OFF;
    uint32_t mode = sys_read32(fccr) & MW320_FLASHC_FCCR_CMD_TYPE_MASK;

    if (mode == FLASHC_CMD_DUAL_OUT || mode == FLASHC_CMD_DUAL_IO ||
        mode == FLASHC_CMD_DUAL_IO_CONT) {
        rc = flashc_exit_cont_read(flashc_base, FLASHC_CMD_EXIT_DUAL);
    } else if (mode >= FLASHC_CMD_QUAD_OUT &&
               mode <= FLASHC_CMD_OCTAL_QUAD_IO_CONT) {
        rc = flashc_exit_cont_read(flashc_base, FLASHC_CMD_EXIT_QUAD);
    }

    if (rc == 0) {
        sys_write32(sys_read32(fccr) & ~MW320_FLASHC_FCCR_FLASHC_PAD_EN, fccr);
    }
    return rc;
}

static void flashc_enter_xip_mode(uintptr_t flashc_base) {
    uintptr_t fccr = flashc_base + MW320_FLASHC_FCCR_OFF;
    uint32_t reg = sys_read32(fccr) | MW320_FLASHC_FCCR_FLASHC_PAD_EN;
    reg = (reg & ~MW320_FLASHC_FCCR_CMD_TYPE_MASK) |
          MW320_FLASHC_FCCR_CMD_TYPE(FLASHC_CMD_QUAD_IO);
    sys_write32(reg, fccr);
}

static void qspi_flush_fifo(uintptr_t qspi_base) {
    uintptr_t conf = qspi_base + QSPI_CONF_OFF;
    sys_write32(sys_read32(conf) | QSPI_CONF_FIFO_FLUSH, conf);
    for (uint32_t i = 0U; i < 0x100000U; i++) {
        if ((sys_read32(conf) & QSPI_CONF_FIFO_FLUSH) == 0U) {
            break;
        }
    }
}

static void qspi_set_pins(uintptr_t qspi_base, uint32_t data_pin,
                          bool addr_as_data) {
    uintptr_t conf = qspi_base + QSPI_CONF_OFF;
    uint32_t reg = sys_read32(conf);
    reg &= ~(QSPI_CONF_DATA_PIN_MASK | QSPI_CONF_ADDR_PIN_AS_DATA |
             QSPI_CONF_BYTE_LEN_MASK);
    reg |= data_pin;
    if (addr_as_data) {
        reg |= QSPI_CONF_ADDR_PIN_AS_DATA;
    }
    sys_write32(reg, conf);
}

static void qspi_start(uintptr_t qspi_base, bool is_write) {
    uintptr_t cntl = qspi_base + QSPI_CNTL_OFF;
    uintptr_t conf = qspi_base + QSPI_CONF_OFF;

    sys_write32(sys_read32(cntl) | QSPI_CNTL_SS_EN, cntl);
    while ((sys_read32(cntl) & QSPI_CNTL_XFER_RDY) == 0U) {
    }

    uint32_t reg = sys_read32(conf);
    if (is_write) {
        reg |= QSPI_CONF_RW_WRITE;
    } else {
        reg &= ~QSPI_CONF_RW_WRITE;
    }
    sys_write32(reg, conf);
    sys_write32(reg | QSPI_CONF_XFER_START, conf);
}

static void qspi_stop_write(uintptr_t qspi_base) {
    uintptr_t cntl = qspi_base + QSPI_CNTL_OFF;
    uintptr_t conf = qspi_base + QSPI_CONF_OFF;

    while ((sys_read32(cntl) & QSPI_CNTL_XFER_RDY) == 0U) {
    }
    while ((sys_read32(cntl) & QSPI_CNTL_WFIFO_EMPTY) == 0U) {
    }

    sys_write32(sys_read32(conf) | QSPI_CONF_XFER_STOP, conf);
    while ((sys_read32(conf) & QSPI_CONF_XFER_START) != 0U) {
    }

    sys_write32(sys_read32(cntl) & ~QSPI_CNTL_SS_EN, cntl);
    while ((sys_read32(cntl) & QSPI_CNTL_XFER_RDY) == 0U) {
    }
}

static void qspi_stop_read(uintptr_t qspi_base) {
    uintptr_t cntl = qspi_base + QSPI_CNTL_OFF;
    sys_write32(sys_read32(cntl) & ~QSPI_CNTL_SS_EN, cntl);
    while ((sys_read32(cntl) & QSPI_CNTL_XFER_RDY) == 0U) {
    }
}

static void qspi_write_byte(uintptr_t qspi_base, uint8_t b) {
    uintptr_t cntl = qspi_base + QSPI_CNTL_OFF;
    while ((sys_read32(cntl) & QSPI_CNTL_WFIFO_FULL) != 0U) {
    }
    sys_write32(b, qspi_base + QSPI_DOUT_OFF);
}

static uint8_t qspi_read_byte(uintptr_t qspi_base) {
    uintptr_t cntl = qspi_base + QSPI_CNTL_OFF;
    while ((sys_read32(cntl) & QSPI_CNTL_RFIFO_EMPTY) != 0U) {
    }
    return (uint8_t)(sys_read32(qspi_base + QSPI_DIN_OFF) & 0xFFU);
}

static void qspi_simple_cmd(uintptr_t qspi_base, uint8_t opcode) {
    qspi_flush_fifo(qspi_base);
    sys_write32(QSPI_HDRCNT(1U, 0U, 0U, 0U), qspi_base + QSPI_HDRCNT_OFF);
    sys_write32(0U, qspi_base + QSPI_DINCNT_OFF);
    sys_write32(opcode, qspi_base + QSPI_INSTR_OFF);
    qspi_start(qspi_base, true);
    qspi_stop_write(qspi_base);
}

static uint8_t qspi_read_sr(uintptr_t qspi_base, uint8_t opcode) {
    qspi_flush_fifo(qspi_base);
    sys_write32(QSPI_HDRCNT(1U, 0U, 0U, 0U), qspi_base + QSPI_HDRCNT_OFF);
    sys_write32(1U, qspi_base + QSPI_DINCNT_OFF);
    qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
    sys_write32(opcode, qspi_base + QSPI_INSTR_OFF);
    qspi_start(qspi_base, false);
    uint8_t val = qspi_read_byte(qspi_base);
    qspi_stop_read(qspi_base);
    return val;
}

static int qspi_wait_ready(uintptr_t qspi_base, uint32_t max_polls) {
    for (uint32_t i = 0U; i < max_polls; i++) {
        if ((qspi_read_sr(qspi_base, FLASH_OP_RSR1) & FLASH_SR1_WIP) == 0U) {
            return 0;
        }
    }
    return -ETIMEDOUT;
}

static int qspi_ensure_quad_enabled(uintptr_t qspi_base, uint32_t jedec_id) {
    uint8_t mfr = (uint8_t)((jedec_id >> 16U) & 0xFFU);
    uint8_t sr1 = qspi_read_sr(qspi_base, FLASH_OP_RSR1);

    if (mfr == FLASH_MFR_MACRONIX) {
        if ((sr1 & FLASH_SR1_QE_MX) != 0U) {
            return 0;
        }
        qspi_simple_cmd(qspi_base, FLASH_OP_WREN);
        qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
        sys_write32(FLASH_OP_WSR1, qspi_base + QSPI_INSTR_OFF);
        qspi_start(qspi_base, true);
        qspi_write_byte(qspi_base, sr1 | FLASH_SR1_QE_MX);
        qspi_stop_write(qspi_base);
        return qspi_wait_ready(qspi_base, 100000U);
    }

    uint8_t sr2 = qspi_read_sr(qspi_base, FLASH_OP_RSR2);
    if ((sr2 & FLASH_SR2_QE) != 0U) {
        return 0;
    }

    qspi_simple_cmd(qspi_base, FLASH_OP_WE_VSR);
    qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
    if (jedec_id == FLASH_JEDEC_GD25Q32C || jedec_id == FLASH_JEDEC_GD25Q127C) {
        sys_write32(FLASH_OP_WSR2, qspi_base + QSPI_INSTR_OFF);
        qspi_start(qspi_base, true);
        qspi_write_byte(qspi_base, sr2 | FLASH_SR2_QE);
        qspi_stop_write(qspi_base);
    } else {
        sys_write32(FLASH_OP_WSR1, qspi_base + QSPI_INSTR_OFF);
        qspi_start(qspi_base, true);
        qspi_write_byte(qspi_base, sr1);
        qspi_write_byte(qspi_base, sr2 | FLASH_SR2_QE);
        qspi_stop_write(qspi_base);
    }

    return qspi_wait_ready(qspi_base, 100000U);
}

static void qspi_reset_quad_cont_read(uintptr_t qspi_base) {
    qspi_flush_fifo(qspi_base);
    qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_QUAD, false);
    sys_write32(QSPI_HDRCNT(1U, 0U, 1U, 0U), qspi_base + QSPI_HDRCNT_OFF);
    sys_write32(0U, qspi_base + QSPI_RDMODE_OFF);
    sys_write32(0U, qspi_base + QSPI_DINCNT_OFF);
    sys_write32(FLASH_OP_FQRST, qspi_base + QSPI_INSTR_OFF);
    qspi_start(qspi_base, true);
    qspi_stop_write(qspi_base);
}

static uint32_t qspi_read_jedec_id(uintptr_t qspi_base) {
    qspi_flush_fifo(qspi_base);
    sys_write32(QSPI_HDRCNT(1U, 0U, 0U, 0U), qspi_base + QSPI_HDRCNT_OFF);
    sys_write32(3U, qspi_base + QSPI_DINCNT_OFF);
    qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
    sys_write32(FLASH_OP_JEDEC_ID, qspi_base + QSPI_INSTR_OFF);
    qspi_start(qspi_base, false);

    uint32_t id = ((uint32_t)qspi_read_byte(qspi_base)) << 16U;
    id |= ((uint32_t)qspi_read_byte(qspi_base)) << 8U;
    id |= (uint32_t)qspi_read_byte(qspi_base);

    qspi_stop_read(qspi_base);
    return id;
}

static int qspi_read_quad_io(uintptr_t qspi_base, uint32_t jedec_id,
                             uint32_t addr, uint8_t* buf, size_t len) {
    int rc = qspi_ensure_quad_enabled(qspi_base, jedec_id);
    if (rc != 0) {
        return rc;
    }

    qspi_flush_fifo(qspi_base);
    sys_write32(QSPI_HDRCNT(1U, 3U, 1U, 2U), qspi_base + QSPI_HDRCNT_OFF);
    sys_write32(0U, qspi_base + QSPI_RDMODE_OFF);
    sys_write32((uint32_t)len, qspi_base + QSPI_DINCNT_OFF);
    sys_write32(addr, qspi_base + QSPI_ADDR_OFF);
    qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_QUAD, true);
    sys_write32(FLASH_OP_FRQIO, qspi_base + QSPI_INSTR_OFF);
    qspi_start(qspi_base, false);

    for (size_t i = 0U; i < len; i++) {
        buf[i] = qspi_read_byte(qspi_base);
    }

    qspi_stop_read(qspi_base);
    return 0;
}

static int qspi_page_program(uintptr_t qspi_base, uint32_t jedec_id,
                             uint32_t addr, const uint8_t* buf, size_t len) {
    int rc = qspi_ensure_quad_enabled(qspi_base, jedec_id);
    if (rc != 0) {
        return rc;
    }

    qspi_simple_cmd(qspi_base, FLASH_OP_WREN);

    sys_write32(QSPI_HDRCNT(1U, 3U, 0U, 0U), qspi_base + QSPI_HDRCNT_OFF);
    sys_write32(addr, qspi_base + QSPI_ADDR_OFF);

    if (((jedec_id >> 16U) & 0xFFU) == FLASH_MFR_MACRONIX) {
        qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_QUAD, true);
        sys_write32(FLASH_OP_QPP_MX, qspi_base + QSPI_INSTR_OFF);
    } else {
        qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_QUAD, false);
        sys_write32(FLASH_OP_QPP, qspi_base + QSPI_INSTR_OFF);
    }

    qspi_start(qspi_base, true);
    for (size_t i = 0U; i < len; i++) {
        qspi_write_byte(qspi_base, buf[i]);
    }
    qspi_stop_write(qspi_base);

    rc = qspi_wait_ready(qspi_base, 1000000U);
    if (rc != 0) {
        return rc;
    }

    if ((qspi_read_sr(qspi_base, FLASH_OP_RSR1) & FLASH_SR1_WEL) != 0U) {
        return -EIO;
    }
    return 0;
}

static int qspi_erase_block(uintptr_t qspi_base, uint8_t opcode, uint32_t addr,
                            uint32_t max_polls) {
    qspi_simple_cmd(qspi_base, FLASH_OP_WREN);

    sys_write32(QSPI_HDRCNT(1U, 3U, 0U, 0U), qspi_base + QSPI_HDRCNT_OFF);
    qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
    sys_write32(addr, qspi_base + QSPI_ADDR_OFF);
    sys_write32(opcode, qspi_base + QSPI_INSTR_OFF);
    qspi_start(qspi_base, true);
    qspi_stop_write(qspi_base);

    int rc = qspi_wait_ready(qspi_base, max_polls);
    if (rc != 0) {
        return rc;
    }

    if ((qspi_read_sr(qspi_base, FLASH_OP_RSR1) & FLASH_SR1_WEL) != 0U) {
        return -EIO;
    }
    return 0;
}

static int flash_mw320_read(const struct device* dev, off_t offset, void* data,
                            size_t len) {
    const struct flash_mw320_config* cfg = dev->config;
    struct flash_mw320_data* drv = dev->data;

    if (len == 0U) {
        return 0;
    }

    if (drv->deep_power_down) {
        return -EBUSY;
    }

    if (offset < 0 || ((uint32_t)offset + len) > drv->chip_size) {
        return -EINVAL;
    }

    /* Fast path: read directly from XIP window when above active FAOFFR */
    if ((uint32_t)offset > drv->xip_offset) {
        const void* src =
            (const void*)(MW320_XIP_BASE + (uint32_t)offset - drv->xip_offset);
        memcpy(data, src, len);
        return 0;
    }

    unsigned int key = irq_lock();
    int rc = flashc_enter_qspi_mode(cfg->flashc_base);
    if (rc == 0) {
        rc = qspi_read_quad_io(cfg->qspi_base, drv->jedec_id, (uint32_t)offset,
                               (uint8_t*)data, len);
    }
    flashc_enter_xip_mode(cfg->flashc_base);
    irq_unlock(key);

    return (rc == 0) ? 0 : -EIO;
}

static int flash_mw320_write_sram(const struct device* dev, uint32_t addr,
                                  const uint8_t* src, size_t len) {
    const struct flash_mw320_config* cfg = dev->config;
    struct flash_mw320_data* drv = dev->data;

    unsigned int key = irq_lock();
    int rc = flashc_enter_qspi_mode(cfg->flashc_base);

    while (rc == 0 && len > 0U) {
        size_t page_off = addr & (FLASH_PAGE_SIZE - 1U);
        size_t chunk = FLASH_PAGE_SIZE - page_off;
        if (chunk > len) {
            chunk = len;
        }
        rc = qspi_page_program(cfg->qspi_base, drv->jedec_id, addr, src, chunk);
        addr += chunk;
        src += chunk;
        len -= chunk;
    }

    flashc_enter_xip_mode(cfg->flashc_base);
    irq_unlock(key);

    return (rc == 0) ? 0 : -EIO;
}

static int flash_mw320_write(const struct device* dev, off_t offset,
                             const void* data, size_t len) {
    struct flash_mw320_data* drv = dev->data;

    if (len == 0U) {
        return 0;
    }

    if (drv->deep_power_down) {
        return -EBUSY;
    }

    if (offset < 0 || ((uint32_t)offset + len) > drv->chip_size) {
        return -EINVAL;
    }

    /* Bounce data residing in flash XIP space through SRAM */
    if (((uintptr_t)data & 0x1F000000U) == 0x1F000000U) {
        uint8_t temp_buf[64];
        const uint8_t* src = (const uint8_t*)data;
        uint32_t addr = (uint32_t)offset;
        size_t remaining = len;

        while (remaining > 0U) {
            size_t chunk =
                (remaining > sizeof(temp_buf)) ? sizeof(temp_buf) : remaining;
            memcpy(temp_buf, src, chunk);
            int rc = flash_mw320_write_sram(dev, addr, temp_buf, chunk);
            if (rc != 0) {
                return rc;
            }
            src += chunk;
            addr += chunk;
            remaining -= chunk;
        }
        return 0;
    }

    return flash_mw320_write_sram(dev, (uint32_t)offset, (const uint8_t*)data,
                                  len);
}

static int flash_mw320_erase(const struct device* dev, off_t offset,
                             size_t size) {
    const struct flash_mw320_config* cfg = dev->config;
    struct flash_mw320_data* drv = dev->data;

    if (size == 0U) {
        return 0;
    }

    if (drv->deep_power_down) {
        return -EBUSY;
    }

    if (offset < 0 || ((uint32_t)offset + size) > drv->chip_size) {
        return -EINVAL;
    }

    uint32_t addr = (uint32_t)offset;
    size_t remaining = size;

    unsigned int key = irq_lock();
    int rc = flashc_enter_qspi_mode(cfg->flashc_base);

    while (rc == 0 && remaining > 0U) {
        uint32_t step;
        if ((addr & (FLASH_64K_SIZE - 1U)) == 0U &&
            remaining > (FLASH_64K_SIZE - FLASH_SECTOR_SIZE)) {
            rc = qspi_erase_block(cfg->qspi_base, FLASH_OP_BE_64K, addr,
                                  2000000U);
            step = FLASH_64K_SIZE;
        } else if ((addr & (FLASH_32K_SIZE - 1U)) == 0U &&
                   remaining > (FLASH_32K_SIZE - FLASH_SECTOR_SIZE)) {
            rc = qspi_erase_block(cfg->qspi_base, FLASH_OP_BE_32K, addr,
                                  2000000U);
            step = FLASH_32K_SIZE;
        } else {
            uint32_t aligned = addr & ~(FLASH_SECTOR_SIZE - 1U);
            rc = qspi_erase_block(cfg->qspi_base, FLASH_OP_SE_4K, aligned,
                                  1000000U);
            step = (aligned + FLASH_SECTOR_SIZE) - addr;
        }

        if (remaining <= step) {
            remaining = 0U;
        } else {
            remaining -= step;
        }
        addr += step;
    }

    flashc_enter_xip_mode(cfg->flashc_base);
    irq_unlock(key);

    return (rc == 0) ? 0 : -EIO;
}

static const struct flash_parameters* flash_mw320_get_parameters(
    const struct device* dev) {
    ARG_UNUSED(dev);

    static const struct flash_parameters flash_params = {
        .write_block_size = 4U,
        .erase_value = 0xFFU,
    };
    return &flash_params;
}

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
static void flash_mw320_pages_layout(const struct device* dev,
                                     const struct flash_pages_layout** layout,
                                     size_t* layout_size) {
    ARG_UNUSED(dev);

    static const struct flash_pages_layout flash_layout = {
        .pages_count = 8192U,
        .pages_size = FLASH_SECTOR_SIZE,
    };
    *layout = &flash_layout;
    *layout_size = 1U;
}
#endif

static DEVICE_API(flash, flash_mw320_api) = {
    .read = flash_mw320_read,
    .write = flash_mw320_write,
    .erase = flash_mw320_erase,
    .get_parameters = flash_mw320_get_parameters,
#if defined(CONFIG_FLASH_PAGE_LAYOUT)
    .page_layout = flash_mw320_pages_layout,
#endif
};

static const struct flash_mw320_config flash_mw320_cfg = {
    .flashc_base = DT_INST_REG_ADDR_BY_NAME(0, flashc),
    .qspi_base = DT_INST_REG_ADDR_BY_NAME(0, qspi),
    .clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(0)),
    .clock_id = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(0, id),
};

static struct flash_mw320_data flash_mw320_drv_data;

int mw320_flash_power_down(bool down) {
    uintptr_t flashc_base = flash_mw320_cfg.flashc_base;
    uintptr_t qspi_base = flash_mw320_cfg.qspi_base;

    if (down) {
        if (flash_mw320_drv_data.deep_power_down) {
            return 0;
        }
        int rc = flashc_enter_qspi_mode(flashc_base);
        if (rc != 0) {
            return rc;
        }
        qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
        qspi_simple_cmd(qspi_base, FLASH_OP_DPD);
        flash_mw320_drv_data.deep_power_down = true;
        return 0;
    }

    if (!flash_mw320_drv_data.deep_power_down) {
        return 0;
    }

    (void)flashc_enter_qspi_mode(flashc_base);
    qspi_set_pins(qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
    qspi_simple_cmd(qspi_base, FLASH_OP_RDP);
    for (volatile uint32_t i = 0U; i < FLASH_TRES1_DELAY_NOPS; i++) {
        __NOP();
    }
    flashc_enter_xip_mode(flashc_base);
    flash_mw320_drv_data.deep_power_down = false;
    return 0;
}

void mw320_flash_save_context(void) {
    uintptr_t flashc_base = flash_mw320_cfg.flashc_base;
    uintptr_t qspi_base = flash_mw320_cfg.qspi_base;

    flash_mw320_drv_data.saved_fccr =
        sys_read32(flashc_base + MW320_FLASHC_FCCR_OFF);
    flash_mw320_drv_data.saved_fctr =
        sys_read32(flashc_base + MW320_FLASHC_FCTR_OFF);
    flash_mw320_drv_data.saved_fcacr =
        sys_read32(flashc_base + MW320_FLASHC_FCACR_OFF);
    flash_mw320_drv_data.saved_faoffr =
        sys_read32(flashc_base + MW320_FLASHC_FAOFFR_OFF);
    flash_mw320_drv_data.saved_qspi_conf =
        sys_read32(qspi_base + QSPI_CONF_OFF);
    flash_mw320_drv_data.saved_qspi_timing =
        sys_read32(qspi_base + QSPI_TIMING_OFF);
    flash_mw320_drv_data.ctx_saved = true;
}

void mw320_flash_restore_context(void) {
    if (!flash_mw320_drv_data.ctx_saved) {
        return;
    }

    uintptr_t flashc_base = flash_mw320_cfg.flashc_base;
    uintptr_t qspi_base = flash_mw320_cfg.qspi_base;

    sys_write32(flash_mw320_drv_data.saved_fctr,
                flashc_base + MW320_FLASHC_FCTR_OFF);
    sys_write32(flash_mw320_drv_data.saved_fcacr,
                flashc_base + MW320_FLASHC_FCACR_OFF);
    sys_write32(flash_mw320_drv_data.saved_faoffr,
                flashc_base + MW320_FLASHC_FAOFFR_OFF);
    sys_write32(flash_mw320_drv_data.saved_qspi_conf,
                qspi_base + QSPI_CONF_OFF);
    sys_write32(flash_mw320_drv_data.saved_qspi_timing,
                qspi_base + QSPI_TIMING_OFF);
    sys_write32(flash_mw320_drv_data.saved_fccr,
                flashc_base + MW320_FLASHC_FCCR_OFF);
}

static int flash_mw320_hw_probe(const struct device* dev) {
    const struct flash_mw320_config* cfg = dev->config;
    struct flash_mw320_data* drv = dev->data;

    if (!device_is_ready(cfg->clock_dev)) {
        return -ENODEV;
    }

    int rc = clock_control_on(cfg->clock_dev, cfg->clock_id);
    if (rc != 0) {
        return rc;
    }

    /* QSPI flash uses GPIO 28..33 in VDDIO2 */
    for (uint32_t pin = 28U; pin <= 33U; pin++) {
        pmu_mw320_pin_ref_set(pin, true);
    }

    drv->xip_offset = mw320_xip_active_offset();

    unsigned int key = irq_lock();

    rc = flashc_enter_qspi_mode(cfg->flashc_base);
    if (rc == 0) {
        /* Default QSPI config: div 1, 1-byte, CPOL=0, CPHA=0, single pin */
        sys_write32(QSPI_CONF_CLK_PRESCALE_DIV1,
                    cfg->qspi_base + QSPI_CONF_OFF);
        sys_write32(0U, cfg->qspi_base + QSPI_HDRCNT_OFF);
        sys_write32(0U, cfg->qspi_base + QSPI_IMR_OFF);

        qspi_reset_quad_cont_read(cfg->qspi_base);
        /* Wake NOR flash in case a reset occurred during 0xB9 Deep Power-Down
         */
        qspi_set_pins(cfg->qspi_base, QSPI_CONF_DATA_PIN_SINGLE, false);
        qspi_simple_cmd(cfg->qspi_base, FLASH_OP_RDP);
        for (volatile uint32_t i = 0U; i < FLASH_TRES1_DELAY_NOPS; i++) {
            __NOP();
        }
        drv->jedec_id = qspi_read_jedec_id(cfg->qspi_base);

        uint8_t cap = (uint8_t)(drv->jedec_id & 0xFFU);
        if (cap >= 0x10U && cap <= 0x1AU) {
            drv->chip_size = 1UL << cap;
            drv->initialized = true;
        } else {
            drv->chip_size = 4U * 1024U * 1024U;
            rc = -EIO;
        }
    }

    flashc_enter_xip_mode(cfg->flashc_base);
    irq_unlock(key);

    return rc;
}

static int flash_mw320_pm_action(const struct device* dev,
                                 enum pm_device_action action) {
    const struct flash_mw320_config* cfg = dev->config;
    struct flash_mw320_data* drv = dev->data;

    switch (action) {
        case PM_DEVICE_ACTION_TURN_ON: {
            if (!drv->initialized) {
                return flash_mw320_hw_probe(dev);
            }
            int rc = clock_control_on(cfg->clock_dev, cfg->clock_id);
            if (rc != 0) {
                return rc;
            }
            unsigned int key = irq_lock();
            mw320_flash_restore_context();
            irq_unlock(key);
            return 0;
        }

        case PM_DEVICE_ACTION_TURN_OFF: {
            unsigned int key = irq_lock();
            mw320_flash_save_context();
            irq_unlock(key);
            return 0;
        }

        case PM_DEVICE_ACTION_SUSPEND: {
            bool sys_pm = false;
#ifdef CONFIG_PM
            const struct pm_state_info* next =
                pm_state_next_get(_current_cpu->id);
            sys_pm = (next != NULL) && (next->state != PM_STATE_ACTIVE);
#endif
            if (!IS_ENABLED(CONFIG_XIP) && !sys_pm) {
                unsigned int key = irq_lock();
                int rc = mw320_flash_power_down(true);
                irq_unlock(key);
                return rc;
            }
            return 0;
        }

        case PM_DEVICE_ACTION_RESUME: {
            if (clock_control_get_status(cfg->clock_dev, cfg->clock_id) !=
                CLOCK_CONTROL_STATUS_ON) {
                int rc = clock_control_on(cfg->clock_dev, cfg->clock_id);
                if (rc != 0) {
                    return rc;
                }
            }
            if (drv->deep_power_down) {
                unsigned int key = irq_lock();
                int rc = mw320_flash_power_down(false);
                irq_unlock(key);
                return rc;
            }
            return 0;
        }

        default:
            return -ENOTSUP;
    }
}

static int flash_mw320_init(const struct device* dev) {
    return pm_device_driver_init(dev, flash_mw320_pm_action);
}

PM_DEVICE_DT_INST_DEFINE(0, flash_mw320_pm_action);

DEVICE_DT_INST_DEFINE(0, flash_mw320_init, PM_DEVICE_DT_INST_GET(0),
                      &flash_mw320_drv_data, &flash_mw320_cfg, POST_KERNEL,
                      CONFIG_FLASH_INIT_PRIORITY, &flash_mw320_api);
