/************************************************************************************
* @file     : motorrequest.h
* @brief    : The motor commands: check, convert units, hand over to JEOS.
* @details  : Main loop only. Every function returns MOTORCTRL_OK or a MOTORCTRL_ERR_* or
*             MOTORSCOPE_ERR_* code, and a refused command changes nothing. OK means accepted:
*             JEOS starts on the next beat, and motorreport.* logs what became of it.
*             Ranges and defaults are in motorctrlcfg.h.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORREQUEST_H
#define MOTORREQUEST_H

#include <stdbool.h>
#include <stdint.h>

#include "motorctrl.h"


#ifdef __cplusplus
extern "C" {
#endif

/* Runs. Each goes through CALIB and CHARGE and starts from IDLE only. */
int8_t motorRequestOffset(void);
int8_t motorRequestZero(void);
int8_t motorRequestAlign(void);
int8_t motorRequestHold(float thetaRad, int32_t udMilliVolt);
int8_t motorRequestVoltageStep(int32_t fromMilliVolt, int32_t toMilliVolt);
int8_t motorRequestSpin(int32_t targetMilliHz, int32_t milliVoltPerHz);         /* Signed electrical frequency */
int8_t motorRequestCurrentStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz);
int8_t motorRequestAntiWindupTest(bool antiWindup);
int8_t motorRequestIqStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz);
int8_t motorRequestTorque(int32_t milliAmp, int32_t bandwidthHz);
int8_t motorRequestCurrentSpin(int32_t targetMilliHz, int32_t milliAmp);        /* Signed electrical frequency */
/* Also change the target of a running loop of the same kind. */
int8_t motorRequestSpeed(int32_t rpm, int32_t bandwidthHz);
int8_t motorRequestPosition(int32_t degrees);
/* Settings for the next runs, in IDLE only. */
int8_t motorRequestSpeedLimit(int32_t milliAmp, int32_t rampRpmPerS);
int8_t motorRequestFeedForward(bool enable);
int8_t motorRequestAngleLead(bool enable);
int8_t motorRequestRawStream(bool enable);      /* Raw angle, age and VBUS instead of ia, ib, theta */
/* At any time. */
int8_t motorRequestClear(void);
int8_t motorRequestCapture(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORREQUEST_H */
/**************************End of file********************************/
