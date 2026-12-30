/************************************************************************************
* @file     : motorservo.h
* @brief    : Speed and position loop around the q-axis current loop.
* @details  : The outer loops run once per new AS5600 angle, about every millisecond, with their
*             own speed estimate; the current loop runs on every beat. Units are mechanical rad
*             and rad/s, positive the way a positive iq turns the rotor. The algorithms
*             are in focspeed.* and focpos.*.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORSERVO_H
#define MOTORSERVO_H

#include <stdbool.h>
#include <stdint.h>

#include "focpos.h"
#include "focspeed.h"
#include "motorctrl.h"
#include "rotorspeed.h"

typedef struct {
    bool position;          /* POSITION, else SPEED */
    bool started;           /* The loops have seen the first angle of this run */
    uint32_t sequence;      /* Last AS5600 sequence consumed */
    int32_t zeroCounts;     /* Sensor counts at angle 0 */
    stRotorSpeed rotor;     /* The sensor task has its own */
    stFocSpeed speed;       /* accelGain set at init */
    stFocPos pos;           /* Limits and kPos set at init */
} stMotorServo;

/* Limits of the next run, for both directions. */
typedef struct {
    int32_t milliAmp;       /* Of the iq reference */
    int32_t rampRpmPerS;    /* Of the speed command; POSITION has its own */
} stMotorServoLimit;

typedef struct {
    float target;           /* rad/s for SPEED, rad for POSITION */
    float command;          /* Output of the ramp, rad/s */
    float speed;            /* Measured, rad/s */
    float iqRef;            /* A, kept until the next angle */
    float plan;             /* POSITION: planned angle, rad from the angle where RUN started */
    float angle;            /* POSITION: measured angle, same zero */
} stMotorServoStatus;

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only. */
void motorServoInit(void);
void motorServoSetTarget(float target);                     /* Any time: before a start or while it runs */
void motorServoSetLimit(const stMotorServoLimit *limit);    /* In IDLE with no request pending */
stMotorServoLimit motorServoGetLimit(void);
void motorServoGetStatus(stMotorServoStatus *status);
/* JEOS only. The uint32_t functions return MOTORCTRL_BEAT_OK or fault bits. */
void motorServoConfigure(const stMotorCtrlServoArgs *args, bool position);
void motorServoStart(void);
uint32_t motorServoPrepare(stMotorCtrlSample *sample);
uint32_t motorServoRun(stMotorCtrlSample *sample);

#ifdef __cplusplus
}
#endif

#endif /* MOTORSERVO_H */
/**************************End of file********************************/
