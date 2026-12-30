/************************************************************************************
* @file     : motorfoc.h
* @brief    : Between the current samples and the duties: one FOC beat.
* @details  : Measures id and iq, runs the current loop and writes the voltage vector. The modes
*             decide which angle and which references it gets. The algorithms themselves are in
*             focmath.*, focpi.*; this file only connects them to the hardware and checks them.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORFOC_H
#define MOTORFOC_H

#include <stdbool.h>
#include <stdint.h>

#include "focpi.h"
#include "motorctrl.h"

typedef struct {
    stFocPiDq pi;           /* Both integrators are cleared at every RUN entry */
    float limitV;           /* Voltage vector limit of the current loop */
    float frameTheta;       /* d axis of the coming sample in the command-angle modes */
    bool commandFrame;      /* Measure id and iq at frameTheta, not at the rotor angle */
} stMotorFoc;

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only, in IDLE with no request pending, so one run has one setting. */
void motorFocSetFeedForward(bool enable);
void motorFocSetAngleLead(bool enable);
bool motorFocIsFeedForwardOn(void);
bool motorFocIsAngleLeadOn(void);
/* JEOS only. The uint32_t functions return MOTORCTRL_BEAT_OK or MOTORCTRL_FAULT_FOC. */
void motorFocConfigure(const stMotorCtrlCurrentArgs *current, bool commandFrame);
void motorFocStart(float theta);
void motorFocSetFrame(float theta);
void motorFocMeasure(stMotorCtrlSample *sample);
uint32_t motorFocApply(stMotorCtrlSample *sample, float theta, float ud, float uq);
uint32_t motorFocRegulate(stMotorCtrlSample *sample, float theta, float omegaE, const stFocMathDq *ref);
uint32_t motorFocRegulateWindup(stMotorCtrlSample *sample, float theta, const stFocMathDq *ref);

#ifdef __cplusplus
}
#endif

#endif /* MOTORFOC_H */
/**************************End of file********************************/
