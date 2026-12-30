/************************************************************************************
* @file     : motorctrl.h
* @brief    : Motor control core.
* @details  : ADC JEOS handler (20 kHz, priority 0) with the protected
*             IDLE / CALIB / CHARGE / RUN / FAULT state machine, and the posts that hand
*             work to it. The types, error codes and fault bits all of motorlib shares
*             live here, the tunable values in motorctrlcfg.h.
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORCTRL_H
#define MOTORCTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "bspadc.h"
#include "focmath.h"
#include "motorctrlcfg.h"

#define MOTORCTRL_OK                  1
#define MOTORCTRL_ERR_STATE           (-10)     /* Not IDLE or another request pending */
#define MOTORCTRL_ERR_ADC_START       (-11)
#define MOTORCTRL_ERR_ADC_OFF         (-12)
#define MOTORCTRL_ERR_FAULT           (-13)     /* FAULT latched: STOP or ADC off refused */
#define MOTORCTRL_ERR_CLEAR           (-16)     /* Not in FAULT or another request pending */
#define MOTORCTRL_ERR_FREQUENCY       (-17)     /* Zero or outside the sampled frequency range */
#define MOTORCTRL_ERR_ADC_STOP        (-18)     /* ADC stop bit did not clear in time */
#define MOTORCTRL_ERR_VOLTAGE         (-19)     /* Above MOTORCTRL_HOLD_UD_MAX_MV, not positive, or a step that does not rise */
#define MOTORCTRL_ERR_ENCODER         (-23)     /* AS5600 offline or stale */
#define MOTORCTRL_ERR_ALIGN_TIMEOUT   (-24)     /* No stable window before the deadline */
#define MOTORCTRL_ERR_ALIGN_MOVE      (-26)     /* Rotor did not follow the vector from +90 to 0 degrees */
#define MOTORCTRL_ERR_CURRENT         (-27)     /* Outside the range of cur, iq, torque or if, see MOTORCTRL_*_MAX_MA */
#define MOTORCTRL_ERR_BANDWIDTH       (-28)     /* Outside MOTORCTRL_CURRENT_BW_* or MOTORCTRL_SPEED_BW_* */
#define MOTORCTRL_ERR_SPEED           (-29)     /* Beyond +-MOTORCTRL_SPEED_MAX_RPM */
#define MOTORCTRL_ERR_RAMP            (-30)     /* Outside MOTORCTRL_SPEED_RAMP_MIN_RPM_S to _MAX_RPM_S */
#define MOTORCTRL_ERR_POSITION        (-31)     /* Beyond +-MOTORCTRL_POS_MAX_DEG */

/* For code that does not run on every beat: the release build would inline it into the
   interrupt and fill the CCM code area with it. */
#define MOTORCTRL_FLASH_CODE          __attribute__((noinline))

/* Fault bits: the limits of motorprotect, and what the modes find out themselves. */
#define MOTORCTRL_FAULT_OC_U          (1U << 0U)
#define MOTORCTRL_FAULT_OC_V          (1U << 1U)
#define MOTORCTRL_FAULT_OC_W          (1U << 2U)
#define MOTORCTRL_FAULT_UV            (1U << 3U)
#define MOTORCTRL_FAULT_OV            (1U << 4U)
#define MOTORCTRL_FAULT_STATE         (1U << 5U)    /* Invalid control state */
#define MOTORCTRL_FAULT_FOC           (1U << 6U)    /* Voltage command calculation failed */
#define MOTORCTRL_FAULT_ENCODER       (1U << 7U)    /* No valid rotor angle while the loop needs it */
#define MOTORCTRL_FAULT_OVERSPEED     (1U << 8U)    /* Rotor faster than MOTORPROTECT_OVERSPEED_HZ */
#define MOTORCTRL_FAULT_SYNC          (1U << 9U)    /* I/F: the rotor no longer follows the commanded angle */
#define MOTORCTRL_FAULT_OC_MASK       (MOTORCTRL_FAULT_OC_U | MOTORCTRL_FAULT_OC_V | MOTORCTRL_FAULT_OC_W)

/* Outcome of one beat of a mode: go on, back to IDLE, or the fault bits to trip with.
   Only motorctrl.c changes the state, everything below it returns one of these. */
#define MOTORCTRL_BEAT_OK             0U
#define MOTORCTRL_BEAT_DONE           (1U << 31U)

typedef enum {
    eMOTORCTRL_IDLE = 0,
    eMOTORCTRL_CALIB,
    eMOTORCTRL_CHARGE,
    eMOTORCTRL_RUN,
    eMOTORCTRL_FAULT
} eMotorCtrlState;

/* What the main loop asks JEOS for. */
typedef enum {
    eMOTORCTRL_REQUEST_NONE = 0,
    eMOTORCTRL_REQUEST_START,           /* Run the mode in stMotorCtrlArgs */
    eMOTORCTRL_REQUEST_STOP,
    eMOTORCTRL_REQUEST_CLEAR
} eMotorCtrlRequest;

/* What a start does after CALIB. motormode.h lists what a new mode needs. */
typedef enum {
    eMOTORCTRL_MODE_OFFSET = 0,         /* Back to IDLE after CALIB, the outputs stay off */
    eMOTORCTRL_MODE_ZERO,               /* Zero duty, all low sides on */
    eMOTORCTRL_MODE_HOLD,
    eMOTORCTRL_MODE_VOLTAGE_STEP,
    eMOTORCTRL_MODE_SPIN,               /* V/F */
    eMOTORCTRL_MODE_ALIGN,
    eMOTORCTRL_MODE_CURRENT_STEP,       /* id step at theta = 0 */
    eMOTORCTRL_MODE_IQ_STEP,            /* iq step at the rotor angle */
    eMOTORCTRL_MODE_TORQUE,             /* Constant iq at the rotor angle */
    eMOTORCTRL_MODE_CURRENT_SPIN,       /* I/F: constant id at a commanded turning angle */
    eMOTORCTRL_MODE_SPEED,              /* Speed loop, iq at the rotor angle */
    eMOTORCTRL_MODE_POSITION,           /* Position loop around the speed loop */
    eMOTORCTRL_MODE_COUNT
} eMotorCtrlMode;

/* One PWM period. */
typedef struct {
    stBspAdcRaw raw;
    stFocMathAbc current;   /* Phase U/V/W in A, zero before the first offset */
    float vbus;             /* Bus voltage in V */
    float theta;            /* Command angle in rad on this beat */
    float ud;               /* Command d-axis voltage in V on this beat */
    float uq;               /* Command q-axis voltage in V, in the frame of theta like ud */
    stFocMathDq currentDq;  /* id and iq in A, see motorFocMeasure() for the frame */
    float thetaE;           /* Rotor electrical angle in [0, 2*pi), rad */
    float omegaE;           /* Signed electrical speed in rad/s, zero if stale or offline */
    bool thetaEValid;       /* Fresh encoder sample */
    bool currentValid;      /* Currents use the published offset */
} stMotorCtrlSample;

/* Current loop of one run. CURRENT_STEP and CURRENT_SPIN set id, IQ_STEP and TORQUE set iq;
   the other axis is kept at zero. TORQUE and CURRENT_SPIN use only fromA. SPEED and POSITION
   use neither reference, their speed loop sets iq. The gains apply to both axes and use the
   L measured on the d axis. The q steps fit a larger L (0.9 to 1.1 mH, not measured
   directly), overshoot stays below 3 %. */
typedef struct {
    float fromA;            /* First reference in A */
    float toA;              /* Second reference in A */
    float kp;               /* V/A */
    float kiTs;             /* V/A per beat */
    float limitV;           /* Voltage vector limit: MOTORCTRL_CURRENT_LIMIT_V, or less in the anti-windup test */
    bool noAntiWindup;      /* Anti-windup test only: integrate on d although the voltage is limited */
} stMotorCtrlCurrentArgs;

/* Speed loop of one run, SPEED and POSITION. */
typedef struct {
    float kp;               /* A/(rad/s) */
    float kiTs;             /* A/(rad/s) per angle read */
} stMotorCtrlServoArgs;

/* SPIN and CURRENT_SPIN count the commanded angle in integers. With Fs beats/s, one turn is
   Fs^2 counts and a step of Fs counts per beat is 1 Hz, so adding 5 to the step on each beat
   gives exactly 5 Hz/s. */
#define MOTORCTRL_SPIN_TURN           ((int32_t)(BSPPWM_PERIOD_HZ * BSPPWM_PERIOD_HZ))
#define MOTORCTRL_SPIN_STEP_PER_MILLIHZ ((int32_t)(BSPPWM_PERIOD_HZ / MOTORCTRL_MILLIHZ_PER_HZ))

/* Arguments of one run. Each mode uses the fields named for it, the others stay zero. Settings
   that outlive a run stay in the module that uses them: motorFocSet*(), motorServoSetLimit(). */
typedef struct {
    eMotorCtrlMode mode;
    float theta;            /* d axis on the first beat of RUN in rad: HOLD, CURRENT_SPIN; 0 for the steps */
    float ud;               /* HOLD, first voltage of VOLTAGE_STEP: V */
    float udStep;           /* Second voltage of VOLTAGE_STEP: V */
    int32_t spinStep;       /* SPIN, CURRENT_SPIN: signed target step in counts per beat */
    float spinSlope;        /* SPIN: V/F slope in V per count per beat */
    stMotorCtrlCurrentArgs current;
    stMotorCtrlServoArgs servo;
} stMotorCtrlArgs;

typedef struct {
    uint32_t mask;
    stMotorCtrlSample sample;
    int8_t captureResult;
} stMotorCtrlFault;

/* What JEOS has to tell the main loop: it fills the result, then advances the count. */
typedef struct {
    uint32_t tripCount;     /* The record is in stMotorCtrlFault */
    uint32_t clearCount;    /* Answered clear requests */
    uint32_t clearBlocked;  /* Limits that refused the last one, 0 = cleared */
    uint32_t prepCount;     /* Starts given up in CALIB */
    uint32_t prepBlocked;   /* Limits still violated then */
} stMotorCtrlReplies;

/* Consistent copy for the main loop. */
typedef struct {
    eMotorCtrlState state;
    eMotorCtrlMode mode;    /* Of the last accepted start */
    stMotorCtrlFault fault; /* Last trip, kept after a clear; mask 0 = none since boot */
    stMotorCtrlReplies replies;
} stMotorCtrlStatus;

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only, all of them. JEOS owns state changes, MOE and CCR while sampling. The
   int8_t functions return MOTORCTRL_OK or MOTORCTRL_ERR_*. */
void motorCtrlInit(void);               /* After a successful bspAdcInit(), before sampling */
void motorCtrlRun(void);                /* Periodic: publish a finished calibration */
void motorCtrlServiceCapture(void);     /* Comm task, after the upload service */
int8_t motorCtrlStartSampling(void);
int8_t motorCtrlStopSampling(void);
/* The commands with range checks are in motorrequest.h, these only hand over to JEOS. */
int8_t motorCtrlPostStart(const stMotorCtrlArgs *args);
int8_t motorCtrlPostStop(void);
int8_t motorCtrlPostClear(void);
bool motorCtrlIsIdle(void);
bool motorCtrlIsActive(eMotorCtrlMode mode);
stMotorCtrlSample motorCtrlGetSample(void);
void motorCtrlGetStatus(stMotorCtrlStatus *status);
void motorCtrlPrintAdcStats(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTRL_H */
/**************************End of file********************************/
