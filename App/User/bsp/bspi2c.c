/************************************************************************************
* @file     : bspi2c.c
* @brief    : Interrupt-driven I2C1 master (PA15 SCL, PB9 SDA).
* @details  : The board has no I2C pull-ups: the module must bring its own (4.7 kOhm). The
*             internal ones (about 40 kOhm) are on only to keep an unplugged bus idle high.
*             PA15 is JTDI after reset, free because the board is debugged over SWD.
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bspi2c.h"

#include <stdbool.h>
#include <stddef.h>

#include "stm32g4xx.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_i2c.h"
#include "stm32g4xx_ll_rcc.h"

#include "bsptick.h"

/* Main loop writes these only while gBspI2cBusy is false, then the interrupt owns them */
static uint8_t gBspI2cTx[BSPI2C_BUFFER_BYTES];
static uint8_t gBspI2cRx[BSPI2C_BUFFER_BYTES];
static uint32_t gBspI2cAddress;         /* Left-aligned, as CR2.SADD wants it */
static uint32_t gBspI2cTxIndex;
static uint32_t gBspI2cRxIndex;
static uint32_t gBspI2cRxLength;
static uint32_t gBspI2cReadCycles;
static bool gBspI2cNack;
static pfBspI2cDone gBspI2cDone = NULL;
static uint32_t gBspI2cStartMs;         /* Main loop only */
static volatile bool gBspI2cBusy = false;

/**
* @brief  : Busy-wait on the DWT cycle counter.
* @param  : us Duration in us.
* @return : None
* @note   : Bounded; only used by the bus recovery.
**/
static void bspI2cDelayUs(uint32_t us) {
    const uint32_t lStart = bspTickGetCycles();

    while (bspTickCyclesToUs((uint32_t)(bspTickGetCycles() - lStart)) < us) {
    }
}

/**
* @brief  : Hand PA15 and PB9 to the GPIO (recovery) or to I2C1.
* @param  : mode LL_GPIO_MODE_OUTPUT or LL_GPIO_MODE_ALTERNATE.
* @return : None
**/
static void bspI2cSetPinMode(uint32_t mode) {
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_15, mode);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_9, mode);
}

/**
* @brief  : Free a slave that was cut off in the middle of a byte (MCU reset, timeout).
* @param  : None
* @return : BSPI2C_OK, or BSPI2C_ERR_STUCK if a line stays low.
* @note   : Takes about 0.1 ms when SDA is held low, about 10 us otherwise.
**/
static int8_t bspI2cRecoverBus(void) {
    uint32_t lClock;

    LL_GPIO_SetOutputPin(GPIOA, LL_GPIO_PIN_15);
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_9);
    bspI2cSetPinMode(LL_GPIO_MODE_OUTPUT);
    bspI2cDelayUs(BSPI2C_RECOVER_HALF_PERIOD_US);

    for (lClock = 0U; (lClock < BSPI2C_RECOVER_CLOCKS) && (LL_GPIO_IsInputPinSet(GPIOB, LL_GPIO_PIN_9) == 0U); lClock++) {
        LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_15);
        bspI2cDelayUs(BSPI2C_RECOVER_HALF_PERIOD_US);
        LL_GPIO_SetOutputPin(GPIOA, LL_GPIO_PIN_15);
        bspI2cDelayUs(BSPI2C_RECOVER_HALF_PERIOD_US);
    }
    if (lClock != 0U) {
        /* STOP: SDA rises while SCL is high */
        LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_15);
        bspI2cDelayUs(BSPI2C_RECOVER_HALF_PERIOD_US);
        LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_9);
        bspI2cDelayUs(BSPI2C_RECOVER_HALF_PERIOD_US);
        LL_GPIO_SetOutputPin(GPIOA, LL_GPIO_PIN_15);
        bspI2cDelayUs(BSPI2C_RECOVER_HALF_PERIOD_US);
        LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_9);
        bspI2cDelayUs(BSPI2C_RECOVER_HALF_PERIOD_US);
    }
    if ((LL_GPIO_IsInputPinSet(GPIOA, LL_GPIO_PIN_15) == 0U) || (LL_GPIO_IsInputPinSet(GPIOB, LL_GPIO_PIN_9) == 0U)) {
        return BSPI2C_ERR_STUCK;
    }
    return BSPI2C_OK;
}

/**
* @brief  : Configure pins, timing and interrupts; also the way out of a hung bus.
* @param  : None
* @return : BSPI2C_OK, or BSPI2C_ERR_STUCK (I2C1 then stays off).
* @note   : Main-loop context, after bspTickInit() at the final clock. An unfinished
*           transfer is dropped without calling its handler.
**/
int8_t bspI2cInit(void) {
    int8_t lRet;

    NVIC_DisableIRQ(I2C1_EV_IRQn);
    NVIC_DisableIRQ(I2C1_ER_IRQn);
    gBspI2cBusy = false;

    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB);
    LL_RCC_SetI2CClockSource(LL_RCC_I2C1_CLKSOURCE_PCLK1);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_I2C1);
    /* Reset clears every flag and register, whatever state the peripheral was in */
    LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_I2C1);
    LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_I2C1);

    LL_GPIO_SetPinOutputType(GPIOA, LL_GPIO_PIN_15, LL_GPIO_OUTPUT_OPENDRAIN);
    LL_GPIO_SetPinOutputType(GPIOB, LL_GPIO_PIN_9, LL_GPIO_OUTPUT_OPENDRAIN);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_15, LL_GPIO_PULL_UP);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_9, LL_GPIO_PULL_UP);
    LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_15, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetPinSpeed(GPIOB, LL_GPIO_PIN_9, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetAFPin_8_15(GPIOA, LL_GPIO_PIN_15, LL_GPIO_AF_4);
    LL_GPIO_SetAFPin_8_15(GPIOB, LL_GPIO_PIN_9, LL_GPIO_AF_4);

    lRet = bspI2cRecoverBus();
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    bspI2cSetPinMode(LL_GPIO_MODE_ALTERNATE);

    LL_I2C_SetTiming(I2C1, __LL_I2C_CONVERT_TIMINGS(BSPI2C_TIMING_PRESC, BSPI2C_TIMING_SCLDEL, BSPI2C_TIMING_SDADEL,
                                                    BSPI2C_TIMING_SCLH, BSPI2C_TIMING_SCLL));
    LL_I2C_EnableIT_TX(I2C1);
    LL_I2C_EnableIT_RX(I2C1);
    LL_I2C_EnableIT_TC(I2C1);
    LL_I2C_EnableIT_NACK(I2C1);
    LL_I2C_EnableIT_STOP(I2C1);
    LL_I2C_EnableIT_ERR(I2C1);
    LL_I2C_Enable(I2C1);

    NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    NVIC_SetPriority(I2C1_EV_IRQn, BSPI2C_IRQ_PRIORITY);
    NVIC_SetPriority(I2C1_ER_IRQn, BSPI2C_IRQ_PRIORITY);
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
    return BSPI2C_OK;
}

/**
* @brief  : Start one transfer and return without waiting.
* @param  : address  7-bit device address.
* @param  : tx       Bytes to write, copied before return.
* @param  : txLength 1 to BSPI2C_BUFFER_BYTES.
* @param  : rxLength Bytes to read after a repeated START, 0 for a plain write.
* @param  : done     Completion handler, see pfBspI2cDone.
* @return : BSPI2C_OK when started, BSPI2C_ERR_PARAM or BSPI2C_ERR_BUSY.
* @note   : Main-loop context, after bspI2cInit() returned BSPI2C_OK. Keep calling
*           bspI2cPoll(), it ends a transfer that hangs.
**/
int8_t bspI2cStart(uint8_t address, const uint8_t *tx, uint32_t txLength, uint32_t rxLength, pfBspI2cDone done) {
    uint32_t lIndex;

    if ((address > BSPI2C_ADDRESS_MAX) || (tx == NULL) || (done == NULL) || (txLength == 0U) ||
        (txLength > BSPI2C_BUFFER_BYTES) || (rxLength > BSPI2C_BUFFER_BYTES)) {
        return BSPI2C_ERR_PARAM;
    }
    if (gBspI2cBusy) {
        return BSPI2C_ERR_BUSY;
    }

    for (lIndex = 0U; lIndex < txLength; lIndex++) {
        gBspI2cTx[lIndex] = tx[lIndex];
    }
    gBspI2cAddress = (uint32_t)address << 1U;
    gBspI2cTxIndex = 0U;
    gBspI2cRxIndex = 0U;
    gBspI2cRxLength = rxLength;
    gBspI2cReadCycles = 0U;
    gBspI2cNack = false;
    gBspI2cDone = done;
    gBspI2cStartMs = bspTickGetMs();
    gBspI2cBusy = true;
    /* The interrupt must see the fields above before the START can raise it */
    __DMB();
    /* With a read to follow, stop at TC so that the interrupt can send the repeated START */
    LL_I2C_HandleTransfer(I2C1, gBspI2cAddress, LL_I2C_ADDRSLAVE_7BIT, txLength,
                          (rxLength != 0U) ? LL_I2C_MODE_SOFTEND : LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_WRITE);
    return BSPI2C_OK;
}

/**
* @brief  : Check the running transfer and end it if it hangs.
* @param  : None
* @return : BSPI2C_OK when idle, BSPI2C_ERR_BUSY while running, BSPI2C_ERR_TIMEOUT
*           when a hung transfer was just ended (its handler has been called).
* @note   : Main-loop context, never blocks longer than one bus recovery (0.1 ms).
**/
int8_t bspI2cPoll(void) {
    if (!gBspI2cBusy) {
        return BSPI2C_OK;
    }
    if ((uint32_t)(bspTickGetMs() - gBspI2cStartMs) < BSPI2C_TRANSFER_TIMEOUT_MS) {
        return BSPI2C_ERR_BUSY;
    }
    NVIC_DisableIRQ(I2C1_EV_IRQn);
    NVIC_DisableIRQ(I2C1_ER_IRQn);
    if (!gBspI2cBusy) {     /* Finished between the two checks */
        NVIC_EnableIRQ(I2C1_EV_IRQn);
        NVIC_EnableIRQ(I2C1_ER_IRQn);
        return BSPI2C_OK;
    }
    /* A stuck bus shows up again as a timeout or in the owner's next bspI2cInit() */
    (void)bspI2cInit();
    gBspI2cDone(BSPI2C_ERR_TIMEOUT, gBspI2cRx, gBspI2cReadCycles);
    return BSPI2C_ERR_TIMEOUT;
}

/**
* @brief  : Release the driver and report the result.
* @param  : status BSPI2C_OK or the failure.
* @return : None
* @note   : I2C1 interrupt only.
**/
static void bspI2cFinish(int8_t status) {
    if (!gBspI2cBusy) {
        return;
    }
    gBspI2cBusy = false;
    gBspI2cDone(status, gBspI2cRx, gBspI2cReadCycles);
}

/**
* @brief  : I2C1 event interrupt: moves bytes, sends the repeated START, ends on STOP.
* @param  : None
* @return : None
**/
void I2C1_EV_IRQHandler(void) {
    if (LL_I2C_IsActiveFlag_NACK(I2C1) != 0U) {
        /* The hardware sends the STOP by itself, the transfer ends there */
        LL_I2C_ClearFlag_NACK(I2C1);
        gBspI2cNack = true;
    }
    if (LL_I2C_IsActiveFlag_RXNE(I2C1) != 0U) {
        const uint8_t lByte = LL_I2C_ReceiveData8(I2C1);

        if (gBspI2cRxIndex < BSPI2C_BUFFER_BYTES) {
            gBspI2cRx[gBspI2cRxIndex] = lByte;
            gBspI2cRxIndex++;
        }
    }
    if (LL_I2C_IsActiveFlag_TXIS(I2C1) != 0U) {
        /* TXIS comes exactly txLength times, so the index stays inside the buffer */
        LL_I2C_TransmitData8(I2C1, gBspI2cTx[gBspI2cTxIndex]);
        gBspI2cTxIndex++;
    }
    if (LL_I2C_IsActiveFlag_TC(I2C1) != 0U) {
        gBspI2cReadCycles = bspTickGetCycles();
        LL_I2C_HandleTransfer(I2C1, gBspI2cAddress, LL_I2C_ADDRSLAVE_7BIT, gBspI2cRxLength,
                              LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_READ);
    }
    if (LL_I2C_IsActiveFlag_STOP(I2C1) != 0U) {
        LL_I2C_ClearFlag_STOP(I2C1);
        /* A byte left in TXDR after a NACK would go out first in the next transfer */
        LL_I2C_ClearFlag_TXE(I2C1);
        bspI2cFinish(gBspI2cNack ? BSPI2C_ERR_NACK : BSPI2C_OK);
    }
}

/**
* @brief  : I2C1 error interrupt: bus error, arbitration lost, overrun.
* @param  : None
* @return : None
* @note   : Toggling PE returns the peripheral to idle (RM0440 I2C software reset).
**/
void I2C1_ER_IRQHandler(void) {
    LL_I2C_ClearFlag_BERR(I2C1);
    LL_I2C_ClearFlag_ARLO(I2C1);
    LL_I2C_ClearFlag_OVR(I2C1);
    LL_I2C_Disable(I2C1);
    /* PE must read back 0 and stay low for 3 APB cycles; the two reads take longer */
    (void)LL_I2C_IsEnabled(I2C1);
    (void)LL_I2C_IsEnabled(I2C1);
    LL_I2C_Enable(I2C1);
    bspI2cFinish(BSPI2C_ERR_BUS);
}

/**************************End of file********************************/
