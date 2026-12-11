/************************************************************************************
* @file     : scope.h
* @brief    : Real-time variable stream for the host scope (core).
* @details  : Packs float channels into the frames defined in
*             Shared/Docum/scope.md and hands them to portscope.*. One producer
*             context only: scopeConfig() and scopeSend() must never run
*             concurrently. Frames are little-endian (Cortex-M native order).
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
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

/* Frame layout, see Shared/Docum/scope.md */
#define SCOPE_SYNC0                     0xA5U
#define SCOPE_SYNC1                     0x5AU
#define SCOPE_TYPE_DATA                 0x01U
#define SCOPE_TYPE_META                 0x02U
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

/* CRC-16/CCITT-FALSE over type, len and payload */
#define SCOPE_CRC_INIT                  0xFFFFU
#define SCOPE_CRC_TABLE_SIZE            256U

/* META is repeated every SCOPE_META_INTERVAL DATA frames so the host can join at any time */
#define SCOPE_META_INTERVAL             100U

int8_t scopeInit(void);
int8_t scopeConfig(const char *names, uint8_t count, uint32_t periodUs);
int8_t scopeSend(const float *values, uint8_t count);
uint32_t scopeGetDropCount(void);

#ifdef __cplusplus
}
#endif

#endif /* SCOPE_H */
/**************************End of file********************************/
