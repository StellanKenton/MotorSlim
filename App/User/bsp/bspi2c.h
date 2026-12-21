/************************************************************************************
* @file     : bspi2c.h
* @brief    : Interrupt-driven I2C1 master (PA15 SCL, PB9 SDA).
* @details  : One transfer at a time: write 1-4 byte, then optionally read 1-4 byte after a
*             repeated START. bspI2cStart() returns at once, the interrupt moves the bytes and
*             calls the done handler.
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPI2C_H
#define BSPI2C_H

#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif

#define BSPI2C_OK                       1
#define BSPI2C_ERR_PARAM                (-1)
#define BSPI2C_ERR_BUSY                 (-2)    /* Transfer in progress */
#define BSPI2C_ERR_NACK                 (-3)    /* No device at the address, or byte refused */
#define BSPI2C_ERR_BUS                  (-4)    /* Bus error or arbitration lost */
#define BSPI2C_ERR_TIMEOUT              (-5)    /* Not finished in BSPI2C_TRANSFER_TIMEOUT_MS */
#define BSPI2C_ERR_STUCK                (-6)    /* SDA or SCL held low with the bus released */

#define BSPI2C_IRQ_PRIORITY             3U      /* Below the ADC (0) and TIM6 (1); RTT may mask it */
#define BSPI2C_TRANSFER_TIMEOUT_MS      2U      /* A 1 + 2 byte read takes about 0.12 ms */
#define BSPI2C_BUFFER_BYTES             4U
#define BSPI2C_ADDRESS_MAX              0x7FU

/* 400 kHz from PCLK1 = 170 MHz, 29.4 ns per count: tLOW 1.41 us, tHIGH 0.74 us plus
   about 0.3 us for edges and filter. SCLDEL 441 ns covers the 300 ns rise time limit
   plus 100 ns setup; slower edges (weak pull-ups) only lower the clock rate. */
#define BSPI2C_TIMING_PRESC             4U
#define BSPI2C_TIMING_SCLDEL            14U
#define BSPI2C_TIMING_SDADEL            8U
#define BSPI2C_TIMING_SCLH              24U
#define BSPI2C_TIMING_SCLL              47U

/* Bus recovery: 9 clocks let a slave finish the byte it was sending */
#define BSPI2C_RECOVER_CLOCKS           9U
#define BSPI2C_RECOVER_HALF_PERIOD_US   5U

/* Called from the I2C1 interrupt, or from bspI2cPoll() after a timeout. rx is valid
   only during the call. readCycles is the DWT count of the repeated START. */
typedef void (*pfBspI2cDone)(int8_t status, const uint8_t *rx, uint32_t readCycles);

int8_t bspI2cInit(void);
int8_t bspI2cStart(uint8_t address, const uint8_t *tx, uint32_t txLength, uint32_t rxLength, pfBspI2cDone done);
int8_t bspI2cPoll(void);
void I2C1_EV_IRQHandler(void);
void I2C1_ER_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPI2C_H */
/**************************End of file********************************/
