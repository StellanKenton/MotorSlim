/************************************************************************************
* @file     : motorreport.h
* @brief    : Log what the motor control did: state, trips and replies of JEOS.
* @details  : Main loop only. JEOS cannot log, so it counts its replies; this module compares
*             the counts with the ones it has already logged. Upper/mlinker/motorcmd.py parses
*             these lines: change both together.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORREPORT_H
#define MOTORREPORT_H

#include <stdint.h>

/* Counts already logged. */
typedef struct {
    uint32_t trips;
    uint32_t clears;
    uint32_t preps;
    uint32_t aligns;
    uint32_t captureMisses;
} stMotorReportSeen;

#ifdef __cplusplus
extern "C" {
#endif

void motorReportRun(void);      /* Periodic: log the new replies */
void motorReportState(void);    /* State, running loop, electrical zero and the last trip */

#ifdef __cplusplus
}
#endif

#endif /* MOTORREPORT_H */
/**************************End of file********************************/
