/************************************************************************************
* @file     : scope.c
* @brief    : Real-time variable stream for the host scope (core).
* @details  : See scope.h. Frames are built in one static buffer and written as a
*             whole by the port, so a full link drops whole frames only; seq keeps
*             counting so the host sees the gap.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#include "scope.h"

#include <stddef.h>
#include <string.h>

#include "portscope.h"

/* CRC-16/CCITT-FALSE, polynomial 0x1021, MSB first */
static const uint16_t gScopeCrcTable[SCOPE_CRC_TABLE_SIZE] = {
    0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
    0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU,
    0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
    0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU,
    0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64E6U, 0x74C7U, 0x44A4U, 0x5485U,
    0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
    0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U,
    0xB75BU, 0xA77AU, 0x9719U, 0x8738U, 0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU,
    0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
    0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU,
    0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U, 0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U,
    0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
    0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U,
    0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU, 0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U,
    0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
    0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U,
    0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU, 0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU,
    0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
    0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU,
    0x02B1U, 0x1290U, 0x22F3U, 0x32D2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
    0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
    0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
    0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U, 0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU,
    0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
    0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU,
    0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18C0U, 0x08E1U, 0x3882U, 0x28A3U,
    0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
    0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U,
    0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU, 0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U,
    0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
    0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U,
    0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U, 0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U,
};

static uint8_t gScopeFrame[SCOPE_FRAME_MAX_BYTES];
static char gScopeNames[SCOPE_NAMES_MAX_LENGTH];
static uint8_t gScopeNamesLength = 0U;
static uint8_t gScopeReady = 0U;
static uint8_t gScopeCount = 0U;        /* 0 = not configured */
static uint32_t gScopePeriodUs = 0U;
static uint32_t gScopeSeq = 0U;
static uint32_t gScopeSinceMeta = 0U;
/* Written by the producer, read from the main loop: 32-bit access is atomic on Cortex-M */
static volatile uint32_t gScopeDropCount = 0U;

/**
* @brief  : CRC-16/CCITT-FALSE.
* @param  : data Bytes to check.
* @param  : len  Length in byte.
* @return : CRC value.
**/
static uint16_t scopeCrc16(const uint8_t *data, uint32_t len) {
    uint16_t lCrc = (uint16_t)SCOPE_CRC_INIT;
    uint32_t lIndex;

    for (lIndex = 0U; lIndex < len; lIndex++) {
        lCrc = (uint16_t)((uint16_t)(lCrc << 8) ^ gScopeCrcTable[((uint32_t)(lCrc >> 8) ^ data[lIndex]) & 0xFFU]);
    }
    return lCrc;
}

/**
* @brief  : Store a uint32 little-endian.
* @param  : dst   Destination, 4 bytes.
* @param  : value Value to store.
* @return : None
**/
static void scopePutU32(uint8_t *dst, uint32_t value) {
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24) & 0xFFU);
}

/**
* @brief  : Add header and CRC around the payload in gScopeFrame and send it.
* @param  : type       SCOPE_TYPE_DATA or SCOPE_TYPE_META.
* @param  : payloadLen Payload length in byte, already at gScopeFrame[4].
* @return : The port status.
**/
static int8_t scopeWriteFrame(uint8_t type, uint8_t payloadLen) {
    uint32_t lCrcLen = SCOPE_TYPE_LEN_BYTES + (uint32_t)payloadLen;
    uint16_t lCrc;

    gScopeFrame[0] = SCOPE_SYNC0;
    gScopeFrame[1] = SCOPE_SYNC1;
    gScopeFrame[SCOPE_TYPE_OFFSET] = type;
    gScopeFrame[SCOPE_TYPE_OFFSET + 1U] = payloadLen;
    lCrc = scopeCrc16(&gScopeFrame[SCOPE_TYPE_OFFSET], lCrcLen);
    /* CRC is little-endian like every other field */
    gScopeFrame[SCOPE_TYPE_OFFSET + lCrcLen] = (uint8_t)(lCrc & 0xFFU);
    gScopeFrame[SCOPE_TYPE_OFFSET + lCrcLen + 1U] = (uint8_t)(lCrc >> 8);
    return portScopeWrite(gScopeFrame, SCOPE_HEADER_BYTES + (uint32_t)payloadLen + SCOPE_CRC_BYTES);
}

/**
* @brief  : Send the META frame: period, channel count and names.
* @param  : None
* @return : The port status.
**/
static int8_t scopeSendMeta(void) {
    uint8_t *lPayload = &gScopeFrame[SCOPE_HEADER_BYTES];

    scopePutU32(lPayload, gScopePeriodUs);
    lPayload[4] = gScopeCount;
    memcpy(&lPayload[SCOPE_META_FIXED_BYTES], gScopeNames, gScopeNamesLength);
    return scopeWriteFrame(SCOPE_TYPE_META, (uint8_t)(SCOPE_META_FIXED_BYTES + gScopeNamesLength));
}

/**
* @brief  : Initialize the scope port.
* @param  : None
* @return : SCOPE_OK on success, the port status on failure.
* @note   : Main-loop context, once at boot, after logInit().
**/
int8_t scopeInit(void) {
    int8_t lRet = portScopeInit();

    gScopeReady = (lRet == PORTSCOPE_OK) ? 1U : 0U;
    return (lRet == PORTSCOPE_OK) ? SCOPE_OK : lRet;
}

/**
* @brief  : Set the channel names and sample period; restarts seq at 0.
* @param  : names    Channel names separated by ',', for example "theta,da,db,dc".
* @param  : count    Number of names, 1..SCOPE_MAX_CHANNELS.
* @param  : periodUs Time between two scopeSend() calls (us), > 0.
* @return : SCOPE_OK, or SCOPE_ERR_PARAM if a value is out of range or the names
*             do not match count.
* @note   : Same context as scopeSend(); the next scopeSend() sends META first.
**/
int8_t scopeConfig(const char *names, uint8_t count, uint32_t periodUs) {
    uint32_t lLength = 0U;
    uint32_t lSeparators = 0U;

    if ((names == NULL) || (count == 0U) || (count > SCOPE_MAX_CHANNELS) || (periodUs == 0U)) {
        return SCOPE_ERR_PARAM;
    }
    while ((lLength < SCOPE_NAMES_MAX_LENGTH) && (names[lLength] != '\0')) {
        if (names[lLength] == SCOPE_NAME_SEPARATOR) {
            lSeparators++;
        }
        lLength++;
    }
    if ((lLength == 0U) || (names[lLength] != '\0') || ((lSeparators + 1U) != (uint32_t)count)) {
        return SCOPE_ERR_PARAM;
    }

    memcpy(gScopeNames, names, lLength);
    gScopeNamesLength = (uint8_t)lLength;
    gScopeCount = count;
    gScopePeriodUs = periodUs;
    gScopeSeq = 0U;
    gScopeSinceMeta = SCOPE_META_INTERVAL;
    return SCOPE_OK;
}

/**
* @brief  : Send one sample of every configured channel.
* @param  : values Channel values, in the order of the configured names.
* @param  : count  Number of values, must equal the configured count.
* @return : SCOPE_OK when sent, SCOPE_ERR_PARAM / SCOPE_ERR_NOT_READY, or the
*             port status when the frame was dropped (seq still advances).
* @note   : Task or ISR context, always the same one; never concurrent with scopeConfig().
**/
int8_t scopeSend(const float *values, uint8_t count) {
    uint8_t *lPayload = &gScopeFrame[SCOPE_HEADER_BYTES];
    uint32_t lValueBytes;
    int8_t lRet;

    if ((gScopeReady == 0U) || (gScopeCount == 0U)) {
        return SCOPE_ERR_NOT_READY;
    }
    if ((values == NULL) || (count != gScopeCount)) {
        return SCOPE_ERR_PARAM;
    }
    /* A META that does not fit is retried with the next sample */
    if ((gScopeSinceMeta >= SCOPE_META_INTERVAL) && (scopeSendMeta() == PORTSCOPE_OK)) {
        gScopeSinceMeta = 0U;
    }

    lValueBytes = (uint32_t)count * SCOPE_VALUE_BYTES;
    scopePutU32(lPayload, gScopeSeq);
    /* float32 is stored in native little-endian order */
    memcpy(&lPayload[SCOPE_SEQ_BYTES], values, lValueBytes);
    lRet = scopeWriteFrame(SCOPE_TYPE_DATA, (uint8_t)(SCOPE_SEQ_BYTES + lValueBytes));

    gScopeSeq++;
    gScopeSinceMeta++;
    if (lRet != PORTSCOPE_OK) {
        gScopeDropCount++;
        return lRet;
    }
    return SCOPE_OK;
}

/**
* @brief  : Frames dropped by the port since boot.
* @param  : None
* @return : Drop count.
* @note   : Any context.
**/
uint32_t scopeGetDropCount(void) {
    return gScopeDropCount;
}

/**************************End of file********************************/
