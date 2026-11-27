/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file lp_core/main.c
 * @brief ESP32-S31 LP Core low-power NFC card monitor during HP deep sleep.
 *
 * FSV9512 / PN512 has no standalone hardware LPCD state machine for passive tags.
 * While the HP CPU and AMOLED display stay in deep sleep, the LP Core wakes
 * periodically via LP_TIMER, briefly wakes FSV9512 over LP_I2C (GPIO0/GPIO1),
 * issues a single 7-bit WUPA, and puts FSV9512 back into Soft Power-down (~20 uA)
 * if no tag responds. When a valid 2-byte ATQA is received, the LP Core enables
 * CommIEnReg.RxIEn so FSV9512 drives its hardware IRQ pin (GPIO4/GPIO5) HIGH,
 * waking the HP CPU via ESP32-S31 EXT1 external interrupt.
 */

#include <stdint.h>
#include <stdbool.h>
#include "hal/pmu_ll.h"
#include "soc/pmu_struct.h"
#include "ulp_lp_core_i2c.h"
#include "ulp_lp_core_utils.h"

/* FSV9512 / WS1850S registers used for low-power WUPA & IRQ generation */
#define REG_COMMAND      0x01U
#define REG_COM_IEN      0x02U
#define REG_DIV_IEN      0x03U
#define REG_COM_IRQ      0x04U
#define REG_DIV_IRQ      0x05U
#define REG_ERROR        0x06U
#define REG_FIFO_DATA    0x09U
#define REG_FIFO_LEVEL   0x0AU
#define REG_CONTROL      0x0CU
#define REG_BIT_FRAMING  0x0DU
#define REG_TX_CONTROL   0x14U
#define REG_RF_CFG       0x26U
#define REG_VERSION      0x37U

#define CMD_IDLE         0x00U
#define CMD_TRANSCEIVE   0x0CU
#define CMD_POWER_DOWN   0x10U

#define IRQ_TIMER        0x01U
#define IRQ_IDLE         0x10U
#define IRQ_RX           0x20U

#define DIV_IEN_SLEEP    0x80U /* IRQPushPull=1 (CMOS push-pull), all Div IRQs masked (avoid self-RF RFOnIRq) */

#define ERR_FATAL_MASK   0x1BU /* BufferOvfl | Coll | Parity | Protocol */
#define TX_CTRL_ANTENNA  0x03U
#define PICC_CMD_WUPA    0x52U

#define LP_I2C_TIMEOUT_CYCLES 80000

/* Shared variables exported to HP CPU (accessed as ulp_lp_nfc_*) */
volatile uint32_t lp_nfc_i2c_addr = 0x28U;
volatile uint32_t lp_nfc_poll_count = 0;
volatile uint32_t lp_nfc_irq_fired = 0; /* 0: none, 1: passive tag RxIRq */
volatile uint32_t lp_nfc_i2c_errors = 0;
volatile uint32_t lp_nfc_version = 0;
volatile uint32_t lp_nfc_power_lost = 0;
volatile uint32_t lp_nfc_last_atqa = 0;

static bool nfc_write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t frame[2] = {reg, val};
    return lp_core_i2c_master_write_to_device(LP_I2C_NUM_0, (uint16_t)lp_nfc_i2c_addr,
                                              frame, sizeof(frame),
                                              LP_I2C_TIMEOUT_CYCLES) == ESP_OK;
}

static bool nfc_read_reg(uint8_t reg, uint8_t *out_val)
{
    return lp_core_i2c_master_write_read_device(LP_I2C_NUM_0, (uint16_t)lp_nfc_i2c_addr,
                                                &reg, 1, out_val, 1,
                                                LP_I2C_TIMEOUT_CYCLES) == ESP_OK;
}

static void enter_soft_power_down(uint8_t tx_ctrl)
{
    (void)nfc_write_reg(REG_COM_IEN, 0x00U);
    (void)nfc_write_reg(REG_DIV_IEN, DIV_IEN_SLEEP);
    (void)nfc_write_reg(REG_TX_CONTROL, (uint8_t)(tx_ctrl & ~TX_CTRL_ANTENNA));
    (void)nfc_write_reg(REG_COM_IRQ, 0x7FU);
    (void)nfc_write_reg(REG_DIV_IRQ, 0x7FU);
    (void)nfc_write_reg(REG_COMMAND, CMD_POWER_DOWN);
}

int main(void)
{
    /* ESP32-S31 deep-sleep PMU config defaults to lp_pad_hold_all=1, which freezes
     * GPIO0..7 (LP_I2C SDA/SCL and NFC_IRQ GPIO4/5) once HP enters sleep. Release
     * LP pad hold immediately while leaving HP pad hold (GPIO60 VCC_3V3) untouched. */
    pmu_ll_hp_set_hold_all_lp_pad(&PMU, PMU_MODE_HP_SLEEP, false);
    pmu_ll_imm_set_lp_pad_hold_all(&PMU, false);

    /* Once IRQ is asserted, leave it latched HIGH until HP CPU wakes up and stops LP Core. */
    if (lp_nfc_irq_fired != 0U) {
        return 0;
    }

    ++lp_nfc_poll_count;

    /* 1. Wake FSV9512 from Soft Power-down and wait for 27.12 MHz crystal lock. */
    if (!nfc_write_reg(REG_COMMAND, CMD_IDLE)) {
        ++lp_nfc_i2c_errors;
        return 0;
    }

    uint8_t cmd = CMD_POWER_DOWN;
    for (unsigned i = 0; i < 20U; ++i) {
        if (nfc_read_reg(REG_COMMAND, &cmd) && (cmd & CMD_POWER_DOWN) == 0U) {
            break;
        }
        ulp_lp_core_delay_us(250);
    }
    if ((cmd & CMD_POWER_DOWN) != 0U) {
        ++lp_nfc_i2c_errors;
        return 0;
    }

    /* Diagnostic check: verify VCC_3V3 stayed up (VersionReg readable & RFCfg retained). */
    uint8_t ver = 0;
    uint8_t rf_cfg = 0;
    if (nfc_read_reg(REG_VERSION, &ver)) {
        lp_nfc_version = ver;
    }
    if (nfc_read_reg(REG_RF_CFG, &rf_cfg) && rf_cfg != 0x68U) {
        ++lp_nfc_power_lost;
    }

    /* 2. Briefly enable RF field (with all IRQs masked), settle tag supply, and issue one 7-bit WUPA. */
    uint8_t tx_ctrl = 0x80U;
    if (!nfc_read_reg(REG_TX_CONTROL, &tx_ctrl)) {
        ++lp_nfc_i2c_errors;
        return 0;
    }
    if (!nfc_write_reg(REG_TX_CONTROL, (uint8_t)(tx_ctrl | TX_CTRL_ANTENNA))) {
        ++lp_nfc_i2c_errors;
        return 0;
    }
    ulp_lp_core_delay_us(3000);

    /* Mask CommIEn during transceive so random RF glitches cannot spuriously pulse IRQ. */
    bool ok = nfc_write_reg(REG_COMMAND, CMD_IDLE) &&
              nfc_write_reg(REG_COM_IEN, 0x00U) &&
              nfc_write_reg(REG_COM_IRQ, 0x7FU) &&
              nfc_write_reg(REG_FIFO_LEVEL, 0x80U) &&
              nfc_write_reg(REG_FIFO_DATA, PICC_CMD_WUPA) &&
              nfc_write_reg(REG_BIT_FRAMING, 0x07U) &&
              nfc_write_reg(REG_COMMAND, CMD_TRANSCEIVE) &&
              nfc_write_reg(REG_BIT_FRAMING, 0x87U);
    if (!ok) {
        ++lp_nfc_i2c_errors;
        enter_soft_power_down(tx_ctrl);
        return 0;
    }

    uint8_t com_irq = 0;
    for (unsigned i = 0; i < 24U; ++i) {
        ulp_lp_core_delay_us(500);
        if (!nfc_read_reg(REG_COM_IRQ, &com_irq)) {
            ++lp_nfc_i2c_errors;
            enter_soft_power_down(tx_ctrl);
            return 0;
        }
        if ((com_irq & (IRQ_RX | IRQ_IDLE | IRQ_TIMER)) != 0U) {
            break;
        }
    }

    (void)nfc_write_reg(REG_BIT_FRAMING, 0x07U);
    (void)nfc_write_reg(REG_COMMAND, CMD_IDLE);

    /* 4. Validate a clean 2-byte ATQA before asserting hardware IRQ (GPIO4/GPIO5 HIGH). */
    if ((com_irq & IRQ_RX) != 0U) {
        uint8_t err = 0xFFU;
        uint8_t fifo = 0;
        uint8_t ctrl = 0;
        if (nfc_read_reg(REG_ERROR, &err) &&
            nfc_read_reg(REG_FIFO_LEVEL, &fifo) &&
            nfc_read_reg(REG_CONTROL, &ctrl)) {
            if ((err & ERR_FATAL_MASK) == 0U && (fifo & 0x7FU) == 2U && (ctrl & 0x07U) == 0U) {
                uint8_t atqa0 = 0;
                uint8_t atqa1 = 0;
                if (nfc_read_reg(REG_FIFO_DATA, &atqa0) && nfc_read_reg(REG_FIFO_DATA, &atqa1)) {
                    lp_nfc_last_atqa = ((uint32_t)atqa0 << 8) | atqa1;
                }
                /* Route latched RxIRq onto push-pull active-high IRQ pin to wake HP CPU via EXT1,
                 * wait briefly for PMU to latch EXT1 wakeup, then stop LP Core cleanly. */
                (void)nfc_write_reg(REG_DIV_IEN, DIV_IEN_SLEEP);
                (void)nfc_write_reg(REG_COM_IEN, IRQ_RX);
                lp_nfc_irq_fired = 1U;
                ulp_lp_core_delay_us(1000);
                ulp_lp_core_stop_lp_core();
                return 0;
            }
        }
    }

    /* 5. No valid card detected -> drop back into Soft Power-down (~20 uA) until next LP_TIMER tick. */
    enter_soft_power_down(tx_ctrl);
    return 0;
}
