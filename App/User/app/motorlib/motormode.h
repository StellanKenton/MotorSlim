/************************************************************************************
* @file     : motormode.h
* @brief    : What RUN does: one row per mode.
* @details  : Life of a run, all called by the state machine in motorctrl.c:
*             - Configure: once, when the start request is taken in IDLE.
*             - Prepare: every beat of CALIB and CHARGE, outputs off or at zero voltage.
*             - Start: once, at RUN entry.
*             - Run: every beat of RUN, until it returns something other than
*               MOTORCTRL_BEAT_OK or the state machine ends it.
*             A new mode is an entry in eMotorCtrlMode, a row in gMotorModeTable, its beat
*             function here (listed in stm32g431cb.ld if it runs for long), a
*             request in motorrequest.c and a command in motordebug.c.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORMODE_H
#define MOTORMODE_H

#include <stdbool.h>
#include <stdint.h>

#include "motorctrl.h"

/* One beat of one mode, returns MOTORCTRL_BEAT_* or the fault bits to trip with. */
typedef uint32_t (*pfMotorModeBeat)(stMotorCtrlSample *sample);

typedef struct {
    pfMotorModeBeat prepare;    /* NULL = nothing to do before RUN */
    pfMotorModeBeat run;        /* NULL = never reaches RUN */
    bool commandFrame;          /* Measure id and iq at the commanded angle, not at the rotor angle */
} stMotorMode;

typedef struct {
    stMotorMode mode;       /* Row of this run, in RAM: no flash access in the interrupt */
    stMotorCtrlArgs args;
    uint32_t ticks;         /* Completed writes; CURRENT_SPIN stops counting when the ramp starts */
    uint32_t lostTicks;     /* CURRENT_SPIN: beats in a row with the rotor out of step */
    float theta;            /* CURRENT_SPIN: command angle of this beat */
    int32_t spinStep;       /* Present frequency, counts per beat */
    int32_t spinPhase;      /* Present angle, counts */
} stMotorModeRun;

#ifdef __cplusplus
extern "C" {
#endif

/* JEOS only. */
void motorModeConfigure(const volatile stMotorCtrlArgs *args);
bool motorModeHasRun(void);
uint32_t motorModePrepare(stMotorCtrlSample *sample);
void motorModeStart(void);
uint32_t motorModeRun(stMotorCtrlSample *sample);
/* Main loop. */
uint32_t motorModeGetCaptureMisses(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORMODE_H */
/**************************End of file********************************/
