/************************************************************************************
* @file     : scope.h
* @brief    : Real-time variable stream for the host scope (core).
* @details  : Packs channels into the frames defined in Shared/Docum/scope.md and
*             hands them to portscope.*. Two paths:
*             - Stream: scopeSend() from one task, or scopeQueuePush() from one
*               ISR with scopeRun() draining the queue in a task.
*             - Capture: scopeCaptureSample() / scopeCaptureTrigger() from one ISR
*               store int16 samples in RAM; scopeRun() uploads a finished capture
*               only when it fits in the port buffer, so nothing is lost.
*             Configuration runs in the main loop before the producers start.
*             Frames are little-endian (Cortex-M native order).
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef SCOPE_H
#define SCOPE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SCOPE_OK                        1
#define SCOPE_ERR_PARAM                 (-1)
#define SCOPE_ERR_NOT_READY             (-2)    /* scopeInit() failed or no scopeConfig() yet */
#define SCOPE_ERR_BUSY                  (-3)    /* capture not idle */
#define SCOPE_ERR_FULL                  (-4)    /* queue full, sample dropped */

/* Frame layout, see Shared/Docum/scope.md */
#define SCOPE_SYNC0                     0xA5U
#define SCOPE_SYNC1                     0x5AU
#define SCOPE_TYPE_DATA                 0x01U
#define SCOPE_TYPE_META                 0x02U
#define SCOPE_TYPE_CAP_META             0x03U
#define SCOPE_TYPE_CAP_DATA             0x04U
#define SCOPE_HEADER_BYTES              4U      /* sync0, sync1, type, len */
#define SCOPE_TYPE_OFFSET               2U      /* CRC covers from here */
#define SCOPE_TYPE_LEN_BYTES            2U      /* type + len */
#define SCOPE_CRC_BYTES                 2U
#define SCOPE_PAYLOAD_MAX_BYTES         250U
#define SCOPE_FRAME_MAX_BYTES           (SCOPE_HEADER_BYTES + SCOPE_PAYLOAD_MAX_BYTES + SCOPE_CRC_BYTES)
#define SCOPE_SEQ_BYTES                 4U
#define SCOPE_VALUE_BYTES               4U      /* float32 */
#define SCOPE_META_FIXED_BYTES          5U      /* periodUs (4) + count (1) */
#define SCOPE_NAMES_MAX_LENGTH          (SCOPE_PAYLOAD_MAX_BYTES - SCOPE_META_FIXED_BYTES)
#define SCOPE_MAX_CHANNELS              8U
#define SCOPE_NAME_SEPARATOR            ','
#define SCOPE_U16_BYTES                 2U

/* Capture frames */
#define SCOPE_CAP_META_FIXED_BYTES      11U     /* id 2, periodUs 4, samples 2, trigger 2, count 1 */
#define SCOPE_CAP_DATA_FIXED_BYTES      4U      /* id 2, first sample 2 */
#define SCOPE_CAP_VALUE_BYTES           2U      /* int16 */
#define SCOPE_CAP_SCALE_BYTES           4U      /* float32 per channel in CAP_META */
#define SCOPE_INT16_LIMIT               32767.0f
#define SCOPE_ROUND_HALF                0.5f

/* CRC-16/CCITT-FALSE over type, len and payload */
#define SCOPE_CRC_INIT                  0xFFFFU
#define SCOPE_CRC_TABLE_SIZE            256U

/* META is repeated every SCOPE_META_INTERVAL DATA frames so the host can join at any time */
#define SCOPE_META_INTERVAL             100U

/* ISR -> task queue of the stream: covers SCOPE_QUEUE_DEPTH stream periods of main-loop stall */
#define SCOPE_QUEUE_DEPTH               64U

/* Capture RAM: 6 channels x 1024 or 8 channels x 768 samples of int16 */
#define SCOPE_CAPTURE_BUFFER_BYTES      12288U
#define SCOPE_CAPTURE_MAX_SAMPLES       0xFFFFU
#define SCOPE_CAPTURE_RESERVE_BYTES     2048U   /* port space kept for the stream during upload: ~60 ms at 1 kHz x 6 ch, covers J-Link read pauses */
#define SCOPE_CAPTURE_STALL_MS          2000U   /* upload given up after this long without progress */

typedef enum {
    eSCOPE_CAPTURE_IDLE = 0,
    eSCOPE_CAPTURE_ARMED,           /* ISR fills the ring, waits for the trigger */
    eSCOPE_CAPTURE_TRIGGERED,       /* ISR records the samples after the trigger */
    eSCOPE_CAPTURE_DONE,            /* ring frozen, waits for scopeRun() */
    eSCOPE_CAPTURE_UPLOADING,       /* scopeRun() is sending it */
} eScopeCaptureState;

typedef struct {
    uint16_t id;                    /* Id of the last armed capture */
    uint16_t samples;               /* Samples per channel of one capture */
    uint32_t uploads;               /* Captures sent completely */
    uint32_t aborts;                /* Uploads given up because the host did not read */
    uint32_t lastUploadMs;          /* Duration of the last complete upload */
    uint32_t lastUploadBytes;       /* Frame bytes of the last complete upload */
} stScopeCaptureInfo;

int8_t scopeInit(void);
int8_t scopeConfig(const char *names, uint8_t count, uint32_t periodUs);
int8_t scopeSend(const float *values, uint8_t count);
int8_t scopeQueuePush(const float *values);
void scopeRun(uint32_t nowMs);
uint32_t scopeGetDropCount(void);
uint32_t scopeGetQueueOverflowCount(void);
uint32_t scopeGetFreeBytes(void);

int8_t scopeCaptureConfig(const char *names, uint8_t count, uint32_t periodUs, const float *scales);
int8_t scopeCaptureArm(uint16_t preSamples);
void scopeCaptureCancel(void);
uint8_t scopeCaptureIsReady(void);
int8_t scopeCaptureTrigger(void);
int8_t scopeCaptureTriggerNow(void);
void scopeCaptureSample(const float *values);
eScopeCaptureState scopeCaptureGetState(void);
void scopeCaptureGetInfo(stScopeCaptureInfo *info);

#ifdef __cplusplus
}
#endif

#endif /* SCOPE_H */
/**************************End of file********************************/
