/************************************************************************************
* @file     : as5600.c
* @brief    : AS5600 magnetic angle sensor over I2C.
* @details  : as5600Run() starts one angle read per call; the I2C interrupt publishes the
*             result into the slot readers do not use, then switches the index.
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "as5600.h"

#include <stddef.h>

#include "stm32g4xx.h"

#include "bspi2c.h"
#include "bsptick.h"

static stAs5600Sample gAs5600Slots[2];
static volatile uint32_t gAs5600Slot = 0U;              /* Slot the readers use */
static volatile uint32_t gAs5600Sequence = 0U;          /* I2C interrupt writes */
static volatile bool gAs5600Valid = false;
static volatile uint32_t gAs5600FailedReads = 0U;
static volatile uint32_t gAs5600ErrorRun = 0U;          /* Failed reads since the last good one */
static volatile int8_t gAs5600LastError = AS5600_OK;

static bool gAs5600Online = false;                      /* Main loop only, down to gAs5600Connects */
static bool gAs5600Tried = false;
static uint32_t gAs5600RetryMs = 0U;
static uint32_t gAs5600Connects = 0U;

static uint8_t gAs5600BlockingRx[BSPI2C_BUFFER_BYTES];  /* Interrupt writes before the flag */
static volatile int8_t gAs5600BlockingStatus = BSPI2C_ERR_BUSY;

/**
* @brief  : Publish one angle read.
* @param  : status     BSPI2C_OK or the failure.
* @param  : rx         RAW ANGLE, high byte first.
* @param  : readCycles DWT count at the start of the read.
* @return : None
* @note   : I2C interrupt, or the main loop after a timeout.
**/
static void as5600AngleDone(int8_t status, const uint8_t *rx, uint32_t readCycles) {
    const uint32_t lNext = gAs5600Slot ^ 1U;

    if (status != BSPI2C_OK) {
        gAs5600LastError = status;
        gAs5600FailedReads++;
        gAs5600ErrorRun++;
        return;
    }
    gAs5600Sequence++;
    gAs5600Slots[lNext].raw = (uint16_t)((((uint32_t)rx[0] << 8U) | rx[1]) & AS5600_ANGLE_MASK);
    gAs5600Slots[lNext].cycles = readCycles;
    gAs5600Slots[lNext].sequence = gAs5600Sequence;
    __DMB();    /* Fill the slot before showing it */
    gAs5600Slot = lNext;
    gAs5600ErrorRun = 0U;
    gAs5600Valid = true;
}

/**
* @brief  : Keep the result of a blocking transfer.
* @param  : status     BSPI2C_OK or the failure.
* @param  : rx         Received bytes.
* @param  : readCycles Not used.
* @return : None
* @note   : I2C interrupt, or the main loop after a timeout.
**/
static void as5600BlockingDone(int8_t status, const uint8_t *rx, uint32_t readCycles) {
    uint32_t lIndex;

    (void)readCycles;
    for (lIndex = 0U; lIndex < BSPI2C_BUFFER_BYTES; lIndex++) {
        gAs5600BlockingRx[lIndex] = rx[lIndex];
    }
    __DMB();    /* Data before the status flag */
    gAs5600BlockingStatus = status;
}

/**
* @brief  : One transfer, waiting for the result.
* @param  : tx       Register number, then data to write.
* @param  : txLength Bytes in tx.
* @param  : rxLength Bytes to read into gAs5600BlockingRx.
* @return : BSPI2C_OK or the failure.
* @note   : Main loop. Bounded: bspI2cPoll() ends any transfer after
*           BSPI2C_TRANSFER_TIMEOUT_MS. Normally 0.1 to 0.2 ms.
**/
static int8_t as5600Transfer(const uint8_t *tx, uint32_t txLength, uint32_t rxLength) {
    int8_t lRet;

    while (bspI2cPoll() == BSPI2C_ERR_BUSY) {       /* Let a running angle read finish */
    }
    gAs5600BlockingStatus = BSPI2C_ERR_BUSY;
    lRet = bspI2cStart(AS5600_ADDRESS, tx, txLength, rxLength, as5600BlockingDone);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    while (bspI2cPoll() == BSPI2C_ERR_BUSY) {
    }
    return gAs5600BlockingStatus;
}

/**
* @brief  : Read CONF.
* @param  : conf Result.
* @return : BSPI2C_OK or the failure.
* @note   : Main loop, blocking.
**/
static int8_t as5600ReadConf(uint16_t *conf) {
    const uint8_t lReg = AS5600_REG_CONF;
    const int8_t lRet = as5600Transfer(&lReg, 1U, 2U);

    if (lRet == BSPI2C_OK) {
        *conf = (uint16_t)(((uint32_t)gAs5600BlockingRx[0] << 8U) | gAs5600BlockingRx[1]);
    }
    return lRet;
}

/**
* @brief  : Reset the bus, then write and check the filter setup.
* @param  : None
* @return : AS5600_OK, AS5600_ERR_CONFIG or a BSPI2C_ERR_* code.
* @note   : Main loop, about 0.5 ms with the chip present, 0.05 ms without. CONF is
*           not burned, so it is lost whenever the chip loses power.
**/
static int8_t as5600Connect(void) {
    uint16_t lConf;
    uint8_t lTx[3];
    int8_t lRet = bspI2cInit();

    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    lRet = as5600ReadConf(&lConf);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    lConf = (uint16_t)((lConf & ~AS5600_CONF_MASK) | AS5600_CONF_VALUE);
    lTx[0] = AS5600_REG_CONF;
    lTx[1] = (uint8_t)(lConf >> 8U);
    lTx[2] = (uint8_t)(lConf & 0xFFU);
    lRet = as5600Transfer(lTx, sizeof(lTx), 0U);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    lRet = as5600ReadConf(&lConf);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    return ((lConf & AS5600_CONF_MASK) == AS5600_CONF_VALUE) ? AS5600_OK : AS5600_ERR_CONFIG;
}

/**
* @brief  : Start the next angle read, or try to connect while offline.
* @param  : None
* @return : None
* @note   : Main loop, once per sample period (1 ms). Does not wait for the read; the
*           sample appears about 0.12 ms later in as5600GetSample().
**/
void as5600Run(void) {
    const uint8_t lReg = AS5600_REG_RAW_ANGLE;
    int8_t lRet;

    if (gAs5600Online) {
        const int8_t lPoll = bspI2cPoll();

        if (gAs5600ErrorRun >= AS5600_OFFLINE_ERRORS) {
            gAs5600Online = false;
            gAs5600Valid = false;
            gAs5600RetryMs = bspTickGetMs();
            return;
        }
        if (lPoll != BSPI2C_ERR_BUSY) {
            (void)bspI2cStart(AS5600_ADDRESS, &lReg, 1U, 2U, as5600AngleDone);
        }
        return;
    }

    if (gAs5600Tried && ((uint32_t)(bspTickGetMs() - gAs5600RetryMs) < AS5600_RETRY_MS)) {
        return;
    }
    gAs5600Tried = true;
    gAs5600RetryMs = bspTickGetMs();
    lRet = as5600Connect();
    if (lRet != AS5600_OK) {
        gAs5600LastError = lRet;
        return;
    }
    gAs5600ErrorRun = 0U;
    gAs5600Connects++;
    gAs5600Online = true;
}

/**
* @brief  : Latest angle sample.
* @param  : sample Result, untouched on failure.
* @return : AS5600_OK, AS5600_ERR_PARAM or AS5600_ERR_NO_SAMPLE.
* @note   : Main loop, or an interrupt above BSPI2C_IRQ_PRIORITY. Up to one read
*           period old: use sample->cycles to find its age.
**/
int8_t as5600GetSample(stAs5600Sample *sample) {
    if (sample == NULL) {
        return AS5600_ERR_PARAM;
    }
    if (!gAs5600Valid) {
        return AS5600_ERR_NO_SAMPLE;
    }
    *sample = gAs5600Slots[gAs5600Slot];
    return AS5600_OK;
}

/**
* @brief  : Read magnet status, gain, magnitude and CONF.
* @param  : diag Result, untouched on failure.
* @return : AS5600_OK, AS5600_ERR_PARAM, AS5600_ERR_NO_SAMPLE while offline, or a
*           BSPI2C_ERR_* code.
* @note   : Main loop, blocks about 0.5 ms. Not for periodic use.
**/
int8_t as5600ReadDiag(stAs5600Diag *diag) {
    stAs5600Diag lDiag;
    uint8_t lReg = AS5600_REG_STATUS;
    int8_t lRet;

    if (diag == NULL) {
        return AS5600_ERR_PARAM;
    }
    if (!gAs5600Online) {
        return AS5600_ERR_NO_SAMPLE;
    }
    lRet = as5600Transfer(&lReg, 1U, 1U);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    lDiag.status = gAs5600BlockingRx[0];
    lReg = AS5600_REG_AGC;
    lRet = as5600Transfer(&lReg, 1U, 1U);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    lDiag.agc = gAs5600BlockingRx[0];
    /* On its own: the chip treats the address pointer specially at this register */
    lReg = AS5600_REG_MAGNITUDE;
    lRet = as5600Transfer(&lReg, 1U, 2U);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    lDiag.magnitude = (uint16_t)((((uint32_t)gAs5600BlockingRx[0] << 8U) | gAs5600BlockingRx[1]) & AS5600_ANGLE_MASK);
    lRet = as5600ReadConf(&lDiag.conf);
    if (lRet != BSPI2C_OK) {
        return lRet;
    }
    *diag = lDiag;
    return AS5600_OK;
}

/**
* @brief  : Copy the link counters.
* @param  : stats Result.
* @return : None
* @note   : Main loop.
**/
void as5600GetStats(stAs5600Stats *stats) {
    if (stats == NULL) {
        return;
    }
    stats->online = gAs5600Online;
    stats->goodReads = gAs5600Sequence;
    stats->failedReads = gAs5600FailedReads;
    stats->connects = gAs5600Connects;
    stats->lastError = gAs5600LastError;
}

/**************************End of file********************************/
