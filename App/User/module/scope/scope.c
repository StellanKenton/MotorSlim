/************************************************************************************
* @file     : scope.c
* @brief    : Real-time variable stream for the host scope (core).
* @details  : See scope.h. Frames are built in one static buffer and written as a
*             whole by the port, so a full link drops whole frames only; seq keeps
*             counting so the host sees the gap.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "scope.h"

#include <stddef.h>
#include <string.h>

#include "stm32g4xx.h"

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

/* Stream queue: the producer ISR advances head, scopeRun() advances tail */
static float gScopeQueue[SCOPE_QUEUE_DEPTH][SCOPE_MAX_CHANNELS];
static volatile uint32_t gScopeQueueHead = 0U;
static volatile uint32_t gScopeQueueTail = 0U;
static volatile uint32_t gScopeQueueOverflow = 0U;

/* Capture configuration: main loop only, while idle */
static int16_t gScopeCapBuffer[SCOPE_CAPTURE_BUFFER_BYTES / SCOPE_CAP_VALUE_BYTES];
static char gScopeCapNames[SCOPE_NAMES_MAX_LENGTH];
static uint8_t gScopeCapNamesLength = 0U;
static uint8_t gScopeCapCount = 0U;     /* 0 = not configured */
static uint32_t gScopeCapPeriodUs = 0U;
static float gScopeCapScales[SCOPE_MAX_CHANNELS];
static float gScopeCapInvScales[SCOPE_MAX_CHANNELS];
static uint16_t gScopeCapSamples = 0U;
static volatile uint16_t gScopeCapPre = 0U;
/* Owner: the ISR while ARMED / TRIGGERED, the main loop otherwise */
static volatile eScopeCaptureState gScopeCapState = eSCOPE_CAPTURE_IDLE;
static volatile uint16_t gScopeCapWrite = 0U;
static volatile uint16_t gScopeCapFilled = 0U;
static volatile uint16_t gScopeCapPost = 0U;
/* Upload progress: main loop only */
static uint16_t gScopeCapNext = 0U;
static uint8_t gScopeCapMetaSent = 0U;
static uint32_t gScopeCapStartMs = 0U;
static uint32_t gScopeCapProgressMs = 0U;
static uint32_t gScopeCapBytes = 0U;
static stScopeCaptureInfo gScopeCapInfo = {0U, 0U, 0U, 0U, 0U, 0U};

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
* @brief  : Store a uint16 little-endian.
* @param  : dst   Destination, 2 bytes.
* @param  : value Value to store.
* @return : None
**/
static void scopePutU16(uint8_t *dst, uint16_t value) {
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)(value >> 8);
}

/**
* @brief  : Check a name list against its channel count.
* @param  : names     Names separated by ','.
* @param  : count     Expected number of names.
* @param  : maxLength Longest accepted list in byte.
* @param  : length    Length of the list in byte.
* @return : SCOPE_OK, or SCOPE_ERR_PARAM.
**/
static int8_t scopeCheckNames(const char *names, uint8_t count, uint32_t maxLength, uint32_t *length) {
    uint32_t lLength = 0U;
    uint32_t lSeparators = 0U;

    if ((names == NULL) || (count == 0U) || (count > SCOPE_MAX_CHANNELS)) {
        return SCOPE_ERR_PARAM;
    }
    while ((lLength < maxLength) && (names[lLength] != '\0')) {
        if (names[lLength] == SCOPE_NAME_SEPARATOR) {
            lSeparators++;
        }
        lLength++;
    }
    if ((lLength == 0U) || (names[lLength] != '\0') || ((lSeparators + 1U) != (uint32_t)count)) {
        return SCOPE_ERR_PARAM;
    }
    *length = lLength;
    return SCOPE_OK;
}

/**
* @brief  : Bytes of a whole frame around a payload.
* @param  : payloadLen Payload length in byte.
* @return : Frame length in byte.
**/
static uint32_t scopeFrameBytes(uint32_t payloadLen) {
    return SCOPE_HEADER_BYTES + payloadLen + SCOPE_CRC_BYTES;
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
* @note   : Main loop, before any producer runs; the next scopeSend() sends META first.
**/
int8_t scopeConfig(const char *names, uint8_t count, uint32_t periodUs) {
    uint32_t lLength = 0U;

    if ((periodUs == 0U) || (scopeCheckNames(names, count, SCOPE_NAMES_MAX_LENGTH, &lLength) != SCOPE_OK)) {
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
* @note   : One task context, the same as scopeRun(); never concurrent with scopeConfig().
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
* @brief  : Queue one sample of every configured channel for scopeRun().
* @param  : values Channel values, as many as configured.
* @return : SCOPE_OK, SCOPE_ERR_NOT_READY, or SCOPE_ERR_FULL when the queue is full.
* @note   : One ISR (or task) context only. Never calls the port.
**/
int8_t scopeQueuePush(const float *values) {
    uint32_t lHead = gScopeQueueHead;
    uint32_t lNext = (lHead + 1U) % SCOPE_QUEUE_DEPTH;

    if ((gScopeCount == 0U) || (values == NULL)) {
        return SCOPE_ERR_NOT_READY;
    }
    if (lNext == gScopeQueueTail) {
        gScopeQueueOverflow++;
        return SCOPE_ERR_FULL;
    }
    memcpy(gScopeQueue[lHead], values, (uint32_t)gScopeCount * SCOPE_VALUE_BYTES);
    /* The entry must be complete before the reader can see the new head */
    __DMB();
    gScopeQueueHead = lNext;
    return SCOPE_OK;
}

/**
* @brief  : Send one capture frame if the port has room for it plus the stream reserve.
* @param  : type       SCOPE_TYPE_CAP_META or SCOPE_TYPE_CAP_DATA.
* @param  : payloadLen Payload length in byte, already at gScopeFrame[4].
* @param  : nowMs      Current time (ms).
* @return : 1 when sent, 0 when it does not fit yet.
**/
static uint8_t scopeCaptureWrite(uint8_t type, uint32_t payloadLen, uint32_t nowMs) {
    uint32_t lBytes = scopeFrameBytes(payloadLen);

    if (portScopeGetFree() < (lBytes + SCOPE_CAPTURE_RESERVE_BYTES)) {
        return 0U;
    }
    if (scopeWriteFrame(type, (uint8_t)payloadLen) != PORTSCOPE_OK) {
        return 0U;
    }
    gScopeCapBytes += lBytes;
    gScopeCapProgressMs = nowMs;
    return 1U;
}

/**
* @brief  : Build the CAP_META payload in gScopeFrame.
* @param  : None
* @return : Payload length in byte.
**/
static uint32_t scopeCaptureBuildMeta(void) {
    uint8_t *lPayload = &gScopeFrame[SCOPE_HEADER_BYTES];
    uint32_t lScaleBytes = (uint32_t)gScopeCapCount * SCOPE_CAP_SCALE_BYTES;

    scopePutU16(&lPayload[0], gScopeCapInfo.id);
    scopePutU32(&lPayload[2], gScopeCapPeriodUs);
    scopePutU16(&lPayload[6], gScopeCapSamples);
    scopePutU16(&lPayload[8], gScopeCapPre);
    lPayload[10] = gScopeCapCount;
    memcpy(&lPayload[SCOPE_CAP_META_FIXED_BYTES], gScopeCapScales, lScaleBytes);
    memcpy(&lPayload[SCOPE_CAP_META_FIXED_BYTES + lScaleBytes], gScopeCapNames, gScopeCapNamesLength);
    return SCOPE_CAP_META_FIXED_BYTES + lScaleBytes + gScopeCapNamesLength;
}

/**
* @brief  : Build one CAP_DATA payload with up to `samples` samples from gScopeCapNext.
* @param  : samples Samples to put in this frame.
* @return : Payload length in byte.
* @note   : The ring is full when the capture is done, so the oldest sample sits at
*             the write index.
**/
static uint32_t scopeCaptureBuildData(uint32_t samples) {
    uint8_t *lPayload = &gScopeFrame[SCOPE_HEADER_BYTES];
    uint32_t lSampleBytes = (uint32_t)gScopeCapCount * SCOPE_CAP_VALUE_BYTES;
    uint32_t lIndex = ((uint32_t)gScopeCapWrite + gScopeCapNext) % gScopeCapSamples;
    uint32_t lDone;

    scopePutU16(&lPayload[0], gScopeCapInfo.id);
    scopePutU16(&lPayload[2], gScopeCapNext);
    for (lDone = 0U; lDone < samples; lDone++) {
        memcpy(&lPayload[SCOPE_CAP_DATA_FIXED_BYTES + (lDone * lSampleBytes)],
               &gScopeCapBuffer[lIndex * gScopeCapCount], lSampleBytes);
        lIndex = (lIndex + 1U) % gScopeCapSamples;
    }
    return SCOPE_CAP_DATA_FIXED_BYTES + (samples * lSampleBytes);
}

/**
* @brief  : Send as much of the finished capture as fits; give up after a stall.
* @param  : nowMs Current time (ms).
* @return : None
**/
static void scopeCaptureUpload(uint32_t nowMs) {
    uint32_t lPerFrame = (SCOPE_PAYLOAD_MAX_BYTES - SCOPE_CAP_DATA_FIXED_BYTES) /
                         ((uint32_t)gScopeCapCount * SCOPE_CAP_VALUE_BYTES);
    uint32_t lSamples;
    uint32_t lPayloadLen;

    if (gScopeCapMetaSent == 0U) {
        lPayloadLen = scopeCaptureBuildMeta();
        gScopeCapMetaSent = scopeCaptureWrite(SCOPE_TYPE_CAP_META, lPayloadLen, nowMs);
    }
    while ((gScopeCapMetaSent != 0U) && (gScopeCapNext < gScopeCapSamples)) {
        lSamples = (uint32_t)gScopeCapSamples - gScopeCapNext;
        if (lSamples > lPerFrame) {
            lSamples = lPerFrame;
        }
        lPayloadLen = scopeCaptureBuildData(lSamples);
        if (scopeCaptureWrite(SCOPE_TYPE_CAP_DATA, lPayloadLen, nowMs) == 0U) {
            break;
        }
        gScopeCapNext = (uint16_t)(gScopeCapNext + lSamples);
    }

    if (gScopeCapNext >= gScopeCapSamples) {
        gScopeCapInfo.uploads++;
        gScopeCapInfo.lastUploadMs = nowMs - gScopeCapStartMs;
        gScopeCapInfo.lastUploadBytes = gScopeCapBytes;
        gScopeCapState = eSCOPE_CAPTURE_IDLE;
    } else if ((uint32_t)(nowMs - gScopeCapProgressMs) >= SCOPE_CAPTURE_STALL_MS) {
        gScopeCapInfo.aborts++;
        gScopeCapState = eSCOPE_CAPTURE_IDLE;
    }
}

/**
* @brief  : Drain the stream queue and upload a finished capture.
* @param  : nowMs Current time (ms), for upload timing and the stall timeout.
* @return : None
* @note   : One task context, the same as scopeSend(). Call every few ms.
**/
void scopeRun(uint32_t nowMs) {
    uint32_t lTail = gScopeQueueTail;

    while (lTail != gScopeQueueHead) {
        /* Read the entry only after seeing the head that published it */
        __DMB();
        (void)scopeSend(gScopeQueue[lTail], gScopeCount);
        lTail = (lTail + 1U) % SCOPE_QUEUE_DEPTH;
        gScopeQueueTail = lTail;
    }

    if (gScopeCapState == eSCOPE_CAPTURE_DONE) {
        __DMB();
        gScopeCapNext = 0U;
        gScopeCapMetaSent = 0U;
        gScopeCapBytes = 0U;
        gScopeCapStartMs = nowMs;
        gScopeCapProgressMs = nowMs;
        gScopeCapState = eSCOPE_CAPTURE_UPLOADING;
    }
    if (gScopeCapState == eSCOPE_CAPTURE_UPLOADING) {
        scopeCaptureUpload(nowMs);
    }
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

/**
* @brief  : Stream samples lost because the queue was full.
* @param  : None
* @return : Overflow count since boot.
* @note   : Any context.
**/
uint32_t scopeGetQueueOverflowCount(void) {
    return gScopeQueueOverflow;
}

/**
* @brief  : Bytes the port can take right now.
* @param  : None
* @return : Free port space in byte, 0 before scopeInit().
* @note   : Same context as scopeSend().
**/
uint32_t scopeGetFreeBytes(void) {
    return (gScopeReady != 0U) ? portScopeGetFree() : 0U;
}

/**
* @brief  : Set the capture channels; the ring holds as many samples as fit.
* @param  : names    Channel names separated by ','.
* @param  : count    Number of names, 1..SCOPE_MAX_CHANNELS.
* @param  : periodUs Time between two scopeCaptureSample() calls (us), > 0.
* @param  : scales   Value of one int16 step per channel, > 0 (value = raw x scale).
* @return : SCOPE_OK, SCOPE_ERR_PARAM, or SCOPE_ERR_BUSY if a capture is running.
* @note   : Main loop, while the capture is idle.
**/
int8_t scopeCaptureConfig(const char *names, uint8_t count, uint32_t periodUs, const float *scales) {
    uint32_t lLength = 0U;
    uint32_t lMaxNames;
    uint32_t lSamples;
    uint32_t lIndex;

    if (gScopeCapState != eSCOPE_CAPTURE_IDLE) {
        return SCOPE_ERR_BUSY;
    }
    if ((count == 0U) || (count > SCOPE_MAX_CHANNELS) || (periodUs == 0U) || (scales == NULL)) {
        return SCOPE_ERR_PARAM;
    }
    lMaxNames = SCOPE_PAYLOAD_MAX_BYTES - SCOPE_CAP_META_FIXED_BYTES - ((uint32_t)count * SCOPE_CAP_SCALE_BYTES);
    if (scopeCheckNames(names, count, lMaxNames, &lLength) != SCOPE_OK) {
        return SCOPE_ERR_PARAM;
    }
    for (lIndex = 0U; lIndex < count; lIndex++) {
        if (!(scales[lIndex] > 0.0f)) {
            return SCOPE_ERR_PARAM;
        }
    }

    memcpy(gScopeCapNames, names, lLength);
    gScopeCapNamesLength = (uint8_t)lLength;
    for (lIndex = 0U; lIndex < count; lIndex++) {
        gScopeCapScales[lIndex] = scales[lIndex];
        gScopeCapInvScales[lIndex] = 1.0f / scales[lIndex];
    }
    lSamples = (SCOPE_CAPTURE_BUFFER_BYTES / SCOPE_CAP_VALUE_BYTES) / count;
    gScopeCapSamples = (uint16_t)((lSamples > SCOPE_CAPTURE_MAX_SAMPLES) ? SCOPE_CAPTURE_MAX_SAMPLES : lSamples);
    gScopeCapCount = count;
    gScopeCapPeriodUs = periodUs;
    gScopeCapInfo.samples = gScopeCapSamples;
    return SCOPE_OK;
}

/**
* @brief  : Start filling the ring; the trigger is accepted once preSamples are in.
* @param  : preSamples Samples kept before the trigger, < samples per capture.
* @return : SCOPE_OK, SCOPE_ERR_NOT_READY, SCOPE_ERR_PARAM or SCOPE_ERR_BUSY.
* @note   : Main loop.
**/
int8_t scopeCaptureArm(uint16_t preSamples) {
    if ((gScopeReady == 0U) || (gScopeCapCount == 0U)) {
        return SCOPE_ERR_NOT_READY;
    }
    if (preSamples >= gScopeCapSamples) {
        return SCOPE_ERR_PARAM;
    }
    if (gScopeCapState != eSCOPE_CAPTURE_IDLE) {
        return SCOPE_ERR_BUSY;
    }
    gScopeCapPre = preSamples;
    gScopeCapWrite = 0U;
    gScopeCapFilled = 0U;
    gScopeCapPost = 0U;
    gScopeCapInfo.id++;
    /* The ISR may start writing as soon as it sees ARMED */
    __DMB();
    gScopeCapState = eSCOPE_CAPTURE_ARMED;
    return SCOPE_OK;
}

/**
* @brief  : Drop an armed or triggered capture that has not finished.
* @param  : None
* @return : None
* @note   : Main loop. A capture that is already done or uploading is kept.
**/
void scopeCaptureCancel(void) {
    __disable_irq();
    if ((gScopeCapState == eSCOPE_CAPTURE_ARMED) || (gScopeCapState == eSCOPE_CAPTURE_TRIGGERED)) {
        gScopeCapState = eSCOPE_CAPTURE_IDLE;
    }
    __enable_irq();
}

/**
* @brief  : Whether a trigger would be accepted now.
* @param  : None
* @return : 1 when armed with the pre-trigger samples in, else 0.
* @note   : Same context as scopeCaptureSample().
**/
uint8_t scopeCaptureIsReady(void) {
    return ((gScopeCapState == eSCOPE_CAPTURE_ARMED) && (gScopeCapFilled >= gScopeCapPre)) ? 1U : 0U;
}

/**
* @brief  : Trigger: the next scopeCaptureSample() is sample number `preSamples`.
* @param  : None
* @return : SCOPE_OK, or SCOPE_ERR_NOT_READY if not armed or still filling.
* @note   : Same context as scopeCaptureSample(), called before it in the same period.
**/
int8_t scopeCaptureTrigger(void) {
    if (scopeCaptureIsReady() == 0U) {
        return SCOPE_ERR_NOT_READY;
    }
    gScopeCapPost = (uint16_t)(gScopeCapSamples - gScopeCapPre);
    gScopeCapState = eSCOPE_CAPTURE_TRIGGERED;
    return SCOPE_OK;
}

/**
* @brief  : Trigger on this exact sample even if the ring is still warming up.
* @param  : None
* @return : As for scopeCaptureTrigger(). A busy capture is left untouched.
* @note   : Producer ISR only. CAP_META reports the actual history length.
**/
int8_t scopeCaptureTriggerNow(void) {
    if ((gScopeCapState == eSCOPE_CAPTURE_ARMED) && (gScopeCapFilled < gScopeCapPre)) {
        gScopeCapPre = gScopeCapFilled;
    }
    return scopeCaptureTrigger();
}

/**
* @brief  : Store one sample of every capture channel while armed or triggered.
* @param  : values Channel values, as many as configured.
* @return : None
* @note   : One ISR context only. Values beyond the int16 range saturate.
**/
void scopeCaptureSample(const float *values) {
    eScopeCaptureState lState = gScopeCapState;
    int16_t *lDst;
    uint32_t lChannel;
    float lRaw;
    uint16_t lWrite;

    if (((lState != eSCOPE_CAPTURE_ARMED) && (lState != eSCOPE_CAPTURE_TRIGGERED)) || (values == NULL)) {
        return;
    }
    lWrite = gScopeCapWrite;
    lDst = &gScopeCapBuffer[(uint32_t)lWrite * gScopeCapCount];
    for (lChannel = 0U; lChannel < gScopeCapCount; lChannel++) {
        lRaw = values[lChannel] * gScopeCapInvScales[lChannel];
        if (lRaw > SCOPE_INT16_LIMIT) {
            lRaw = SCOPE_INT16_LIMIT;
        } else if (lRaw < -SCOPE_INT16_LIMIT) {
            lRaw = -SCOPE_INT16_LIMIT;
        }
        lDst[lChannel] = (int16_t)((lRaw >= 0.0f) ? (lRaw + SCOPE_ROUND_HALF) : (lRaw - SCOPE_ROUND_HALF));
    }
    lWrite++;
    gScopeCapWrite = (lWrite >= gScopeCapSamples) ? 0U : lWrite;
    if (gScopeCapFilled < gScopeCapSamples) {
        gScopeCapFilled++;
    }
    if (lState == eSCOPE_CAPTURE_TRIGGERED) {
        gScopeCapPost--;
        if (gScopeCapPost == 0U) {
            /* Every sample must be in RAM before the main loop sees DONE */
            __DMB();
            gScopeCapState = eSCOPE_CAPTURE_DONE;
        }
    }
}

/**
* @brief  : Current capture state.
* @param  : None
* @return : State.
* @note   : Any context.
**/
eScopeCaptureState scopeCaptureGetState(void) {
    return gScopeCapState;
}

/**
* @brief  : Capture counters and the timing of the last upload.
* @param  : info Filled on return.
* @return : None
* @note   : Main loop.
**/
void scopeCaptureGetInfo(stScopeCaptureInfo *info) {
    if (info != NULL) {
        *info = gScopeCapInfo;
    }
}

/**************************End of file********************************/
