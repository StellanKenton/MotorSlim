/************************************************************************************
* @file     : as5600.h
* @brief    : AS5600 magnetic angle sensor over I2C.
* @details  : Non-blocking RAW ANGLE reads with a timestamp, filter setup at every connect,
*             automatic reconnect. Register numbers from the data sheet v1-06. See as5600.md.
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef AS5600_H
#define AS5600_H

#include <stdbool.h>
#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif

#define AS5600_OK                       1
#define AS5600_ERR_PARAM                (-30)
#define AS5600_ERR_NO_SAMPLE            (-31)   /* Offline, or no angle read yet */
#define AS5600_ERR_CONFIG               (-32)   /* CONF reads back different */
/* BSPI2C_ERR_* codes are passed through */

#define AS5600_ADDRESS                  0x36U
#define AS5600_COUNTS_PER_REV           4096U
#define AS5600_ANGLE_MASK               0x0FFFU

#define AS5600_REG_CONF                 0x07U   /* 2 byte, high first */
#define AS5600_REG_STATUS               0x0BU
#define AS5600_REG_RAW_ANGLE            0x0CU   /* 2 byte; no hysteresis at 0/360, unlike ANGLE */
#define AS5600_REG_AGC                  0x1AU
#define AS5600_REG_MAGNITUDE            0x1BU   /* 2 byte */
/* Register 0xFF (BURN) writes one-time memory: this driver never touches it */

/* CONF: only these bits are changed. Power mode, hysteresis, watchdog = 0;
   SF = 3: 0.286 ms settling, 0.043 deg rms noise; FTH = 0: slow filter only. */
#define AS5600_CONF_MASK                0x3FFFU /* Bits 15:14 are not used by the chip */
#define AS5600_CONF_SF_POS              8U
#define AS5600_CONF_SF                  3U
#define AS5600_CONF_VALUE               (AS5600_CONF_SF << AS5600_CONF_SF_POS)

#define AS5600_STATUS_MH                0x08U   /* Magnet too strong */
#define AS5600_STATUS_ML                0x10U   /* Magnet too weak */
#define AS5600_STATUS_MD                0x20U   /* Magnet detected */

#define AS5600_RETRY_MS                 100U    /* Reconnect interval while offline */
/* Failed reads in a row before going offline. At 1 kHz this is shorter than the 10 ms
   power-up time of the chip, so a chip that lost power always gets CONF again. */
#define AS5600_OFFLINE_ERRORS           5U

typedef struct {
    uint16_t raw;           /* 0 to 4095, not offset, not direction-corrected */
    uint32_t cycles;        /* DWT count when the read of the angle began */
    uint32_t sequence;      /* +1 per good read: unchanged means no new sample */
} stAs5600Sample;

typedef struct {
    uint8_t status;         /* AS5600_STATUS_* */
    uint8_t agc;            /* 0 to 128 at 3.3 V, best near the middle */
    uint16_t magnitude;
    uint16_t conf;
} stAs5600Diag;

typedef struct {
    bool online;
    uint32_t goodReads;
    uint32_t failedReads;
    uint32_t connects;      /* Successful configurations since boot */
    int8_t lastError;       /* AS5600_OK if none */
} stAs5600Stats;

/* Main loop only */
void as5600Run(void);
int8_t as5600ReadDiag(stAs5600Diag *diag);
void as5600GetStats(stAs5600Stats *stats);
/* Main loop, or an interrupt above BSPI2C_IRQ_PRIORITY */
int8_t as5600GetSample(stAs5600Sample *sample);

#ifdef __cplusplus
}
#endif

#endif /* AS5600_H */
/**************************End of file********************************/
