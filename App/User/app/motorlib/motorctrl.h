/************************************************************************************
* @file     : motorctrl.h
* @brief    : Motor control core.
* @details  : ADC JEOS handler (20 kHz, priority 0) with the protected
*             IDLE / CALIB / CHARGE / RUN / FAULT state machine, and the main-loop
*             request API. Shared types, units and fault bits of the motorlib
*             helpers (motorprotect, motorstats, motorscope, motortiming) live here.
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORCTRL_H
#define MOTORCTRL_H

#include <stdbool.h>

#include "bspadc.h"
#include "focmath.h"
#include "focpi.h"

/* vbus = adc x VDDA / 4096 x 26 (R45 75k / R46 3k, Shared/Docum/hardware.md 4.2);
   i = (adc - offset) x VDDA / 4096 / (5 mohm x 7.333). VDDA comes from VREFINT. */
#define MOTORCTRL_ADC_FULL_SCALE      4096.0f
#define MOTORCTRL_SHUNT_OHM           0.005f
#define MOTORCTRL_CURRENT_GAIN        7.333f
#define MOTORCTRL_VBUS_DIVIDER        26.0f
#define MOTORCTRL_MV_PER_V            1000UL
#define MOTORCTRL_MA_PER_A            1000UL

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
#define MOTORCTRL_ALIGN_PENDING       0         /* Window not settled yet, internal */
#define MOTORCTRL_ERR_ALIGN_MOVE      (-26)     /* Rotor did not follow the vector from +90 to 0 degrees */
#define MOTORCTRL_ERR_CURRENT         (-27)     /* Outside the range of cur, iq, torque or if, see MOTORCTRL_*_MAX_MA */
#define MOTORCTRL_ERR_BANDWIDTH       (-28)     /* Outside MOTORCTRL_CURRENT_BW_* or MOTORCTRL_SPEED_BW_* */
#define MOTORCTRL_ERR_SPEED           (-29)     /* Beyond +-MOTORCTRL_SPEED_MAX_RPM */
#define MOTORCTRL_ERR_RAMP            (-30)     /* Outside MOTORCTRL_SPEED_RAMP_MIN_RPM_S to _MAX_RPM_S */
#define MOTORCTRL_ERR_POSITION        (-31)     /* Beyond +-MOTORCTRL_POS_MAX_DEG */

/* M1 with AS5600 DIR low. The zero is fixed: spinning at +50 and -50 Hz gave 9.1 degrees
   on two days (2026-12-23 and 12-28), while a single ALIGN was off by up to 4.5. It
   belongs to this motor and its magnet; measure it again after changing either. */
#define MOTORCTRL_ELEC_ZERO_MDEG      9100L
#define MOTORCTRL_ELEC_ZERO_RAD       ((float)MOTORCTRL_ELEC_ZERO_MDEG * (MOTORCTRL_TWO_PI / MOTORCTRL_MDEG_PER_TURN))
#define MOTORCTRL_ALIGN_DIFF_MDEG     10000L    /* ALIGN warns beyond this distance from the fixed zero */
#define MOTORCTRL_POLE_PAIRS          7L
#define MOTORCTRL_ENCODER_DIR         (-1L)
#define MOTORCTRL_ALIGN_UD_MV         2000L
#define MOTORCTRL_ALIGN_PRE_MS        300U      /* Electrical +90 degrees */
#define MOTORCTRL_ALIGN_SETTLE_MS     200U      /* Minimum at zero before collecting */
#define MOTORCTRL_ALIGN_TIMEOUT_MS    1000U     /* Both holds combined, preparation not included */
#define MOTORCTRL_ALIGN_WINDOW        20U       /* Distinct consecutive RAW ANGLE samples */
#define MOTORCTRL_ALIGN_SPAN          2L        /* Max minus min in mechanical counts */
/* +90 to 0 electrical degrees is 4096 / 7 / 4 = 146 counts; about 30 % either way
   covers friction and sensor error. Negative = the rotor turned the wrong way. */
#define MOTORCTRL_ALIGN_MOVE_MIN      100L
#define MOTORCTRL_ALIGN_MOVE_MAX      190L
#define MOTORCTRL_ENCODER_MAX_AGE_US  5000U     /* Five nominal AS5600 read periods */
#define MOTORCTRL_FILTER_DELAY_S      0.000286f /* AS5600 filter only */
/* From the sample at the peak to the middle of the voltage computed from it:
   25 us until the valley loads it, plus half of the 50 us it lasts. */
#define MOTORCTRL_VOLTAGE_DELAY_S     0.00005f
#define MOTORCTRL_US_PER_S            1000000U
#define MOTORCTRL_SECONDS_PER_MIN     60.0f
#define MOTORCTRL_MS_PER_S            1000U
#define MOTORCTRL_MRAD_PER_RAD        1000.0f
#define MOTORCTRL_MDEG_PER_TURN       360000.0f
#define MOTORCTRL_DEG_PER_TURN        360.0f

/* Calibration takes 51 ms and a rotor coasts down from 100 Hz in about 0.3 s. After this
   the request is dropped, so that a bus that comes back later cannot start the motor. */
#define MOTORCTRL_PREP_TIMEOUT_MS     1000U
#define MOTORCTRL_CHARGE_TICKS        200U      /* 10 ms with all low sides on */
/* d-axis voltage in the open-loop frame: SPIN at 0 Hz, the default for HOLD. */
#define MOTORCTRL_OPEN_LOOP_UD_MV     1000L
#define MOTORCTRL_OPEN_LOOP_UD_V      ((float)MOTORCTRL_OPEN_LOOP_UD_MV / (float)MOTORCTRL_MV_PER_V)
#define MOTORCTRL_OPEN_LOOP_UQ_V      0.0f
#define MOTORCTRL_HOLD_SECONDS        1U
/* 2.5 V / 2.78 ohm (M1, multimeter) = 0.9 A at standstill: covers the 2 V the Rs and
   Ls tests need, stays below 1 A (normal heating) and the 1.8 A trip. */
#define MOTORCTRL_HOLD_UD_MAX_MV      2500L
/* STEP: 50 ms at each voltage. The rotor settles in about 20 ms and the capture keeps
   10.2 ms before its trigger; the 28 ms after the trigger end inside the second part. */
#define MOTORCTRL_STEP_TICKS          1000U
/* Current loop, M1 (2804) measured in S2. Pole-zero cancellation: Kp = L * wc, Ki = R * wc. */
#define MOTORCTRL_MOTOR_RS_OHM        2.79f
#define MOTORCTRL_MOTOR_LS_H          0.00076f
#define MOTORCTRL_MOTOR_FLUX_WB       0.0035f   /* From the datasheet; I/F at +-50 Hz measured 0.00345 (2026-12-28) */
/* Same bound as HOLD: a wrong PI at standstill ends at 0.9 A, below the 1.8 A trip. */
#define MOTORCTRL_CURRENT_LIMIT_V     ((float)MOTORCTRL_HOLD_UD_MAX_MV / (float)MOTORCTRL_MV_PER_V)
/* Anti-windup test, a CURRENT_STEP that cannot reach its first reference: 0.6 V drives
   at most 215 mA. Without anti-windup the integrator reaches about 25 V in 50 ms
   (2026-12-28, worked out from the measured current). */
#define MOTORCTRL_AW_TEST_LIMIT_V     0.6f
#define MOTORCTRL_AW_TEST_FROM_MA     250L
#define MOTORCTRL_AW_TEST_TO_MA       50L
#define MOTORCTRL_CURRENT_MAX_MA      500L      /* 100 -> 500 mA at 1 kHz needs 2.3 V, below the limit */
#define MOTORCTRL_IQ_MAX_MA           300L      /* 11 mNm, a hand can hold the rotor against it */
/* TORQUE: the rotor turns freely. Measured on M1 from standstill: 100 mA reaches the
   overspeed trip in 0.13 s, 50 mA in 0.39 s; friction takes about 28 mA. */
#define MOTORCTRL_TORQUE_MAX_MA       100L
#define MOTORCTRL_TORQUE_SECONDS      10U       /* Then RUN returns to IDLE by itself */
#define MOTORCTRL_CURRENT_BW_HZ       500L      /* Default bandwidth */
#define MOTORCTRL_CURRENT_BW_MIN_HZ   100L
#define MOTORCTRL_CURRENT_BW_MAX_HZ   2000L     /* 12 % overshoot in simulation from the 50 us delay */
/* SPEED: speed loop around the q-axis current loop, M1 measured in S5. The PI treats the
   rotor as Kt / (J * s): Kp = J * wc / Kt, and the integrator takes over at wc / 5. */
#define MOTORCTRL_MOTOR_KT            0.0362f   /* N*m/A = 1.5 * 7 * 0.00345 Wb */
#define MOTORCTRL_MOTOR_J_KGM2        0.00000339f   /* Rotor and magnet, no load (2026-12-29) */
#define MOTORCTRL_SPEED_KI_DIVIDER    5.0f
#define MOTORCTRL_SPEED_PERIOD_S      0.001f    /* One AS5600 read */
#define MOTORCTRL_SPEED_BW_HZ         10L       /* Default bandwidth */
#define MOTORCTRL_SPEED_BW_MIN_HZ     5L
#define MOTORCTRL_SPEED_BW_MAX_HZ     20L       /* Simulated up to here: the angle is about 2.5 ms old */
#define MOTORCTRL_SPEED_MAX_RPM       700L      /* 82 electrical Hz, the overspeed trip is at 100 */
/* Defaults after boot and range of motorCtrlSetSpeedLimit(). 300 mA slows M1 down at
   33000 rpm/s, so above that the current limit sets the deceleration, not the ramp. */
#define MOTORCTRL_SPEED_IQ_MA         100L
#define MOTORCTRL_SPEED_IQ_MIN_MA     50L       /* Friction takes about 28 mA */
#define MOTORCTRL_SPEED_IQ_MAX_MA     300L
#define MOTORCTRL_SPEED_RAMP_RPM_S    5000L     /* Needs 49 mA, and friction 28 mA */
#define MOTORCTRL_SPEED_RAMP_MIN_RPM_S 1000L
#define MOTORCTRL_SPEED_RAMP_MAX_RPM_S 50000L
/* POSITION: trapezoid planner and position loop around the speed loop (S5). Each loop is
   4 times slower than the one inside it or more: 5, 20 and 500 Hz. */
#define MOTORCTRL_POS_MAX_DEG         3600L     /* 10 turns either way from where the loop started */
#define MOTORCTRL_POS_BW_HZ           5L
#define MOTORCTRL_POS_SPEED_BW_HZ     20L
#define MOTORCTRL_POS_PLAN_RPM        300L
#define MOTORCTRL_POS_PLAN_RPM_S      5000L     /* Needs 49 mA, and friction 28 mA */
#define MOTORCTRL_POS_COMMAND_RPM_S   50000L    /* Ramp of the speed loop, must not slow the planner down */
/* Limit of the speed command: 300 for the plan, 100 to catch up. Without it a rotor held
   720 degrees behind and let go reaches the overspeed trip (simulated). */
#define MOTORCTRL_POS_COMMAND_MAX_RPM 400L
#define MOTORCTRL_SPIN_RAMP_HZ_S      5L        /* Electrical Hz per second */
/* SPIN V/F slope: 2*pi * 0.0035 Wb = 22 mV per electrical Hz cancels the back-EMF (2804). */
#define MOTORCTRL_SPIN_MV_PER_HZ      22L
#define MOTORCTRL_SPIN_MV_PER_HZ_MAX  1000L     /* Input sanity bound, far above any motor used here */
#define MOTORCTRL_MILLIHZ_PER_HZ      1000U
/* CURRENT_SPIN (I/F): the angle is commanded, the current loop pulls the rotor along.
   At 300 mA M1 lags by about 4 degrees and swings by up to 30 at its own 23 Hz while the
   ramp passes 7 to 15 and 22 to 26 Hz (measured). Simulated: 17 degrees at 100 mA. */
#define MOTORCTRL_IF_CURRENT_MA       300L      /* Default */
#define MOTORCTRL_IF_CURRENT_MIN_MA   100L      /* Friction takes about 28 mA; cogging may need more than 100 */
#define MOTORCTRL_IF_CURRENT_MAX_MA   300L
#define MOTORCTRL_IF_MAX_HZ           80L       /* 2.1 V at 300 mA, clear of the 100 Hz overspeed trip */
#define MOTORCTRL_IF_PRE_MS           500U      /* At +90 degrees, then */
#define MOTORCTRL_IF_SETTLE_MS        1000U     /* at 0 before the ramp: the swing after the jump dies out in 0.2 s */
#define MOTORCTRL_IF_LOST_RAD         (MOTORCTRL_TWO_PI * 0.25f)    /* The pull weakens beyond 90 degrees */
#define MOTORCTRL_IF_LOST_TICKS       100U      /* 5 ms: half of the time a stopped rotor spends beyond it at 50 Hz */
#define MOTORCTRL_TWO_PI              6.28318531f
/* For the one-off modes: the release build would inline them into the interrupt and fill
   the CCM code area with them. */
#define MOTORCTRL_FLASH_CODE          __attribute__((noinline))

/* Fault bits: limits from motorprotect plus the state machine's own check. */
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

typedef enum {
    eMOTORCTRL_IDLE = 0,
    eMOTORCTRL_CALIB,
    eMOTORCTRL_CHARGE,
    eMOTORCTRL_RUN,
    eMOTORCTRL_FAULT
} eMotorCtrlState;

typedef enum {
    eMOTORCTRL_REQUEST_NONE = 0,
    eMOTORCTRL_REQUEST_OFFSET,
    eMOTORCTRL_REQUEST_START,
    eMOTORCTRL_REQUEST_HOLD,
    eMOTORCTRL_REQUEST_SPIN,
    eMOTORCTRL_REQUEST_VOLTAGE_STEP,
    eMOTORCTRL_REQUEST_CURRENT_STEP,    /* id step at theta = 0 */
    eMOTORCTRL_REQUEST_IQ_STEP,         /* iq step at the rotor angle */
    eMOTORCTRL_REQUEST_TORQUE,          /* Constant iq at the rotor angle */
    eMOTORCTRL_REQUEST_CURRENT_SPIN,    /* I/F: constant id at a commanded turning angle */
    eMOTORCTRL_REQUEST_SPEED,           /* Speed loop, iq at the rotor angle */
    eMOTORCTRL_REQUEST_POSITION,        /* Position loop around the speed loop */
    eMOTORCTRL_REQUEST_STOP,
    eMOTORCTRL_REQUEST_CLEAR,
    eMOTORCTRL_REQUEST_ALIGN
} eMotorCtrlRequest;

/* One PWM period. */
typedef struct {
    stBspAdcRaw raw;
    stFocMathAbc current;   /* Phase U/V/W in A, zero before the first offset */
    float vbus;             /* Bus voltage in V */
    float theta;            /* Command angle in rad on this beat */
    float ud;               /* Command d-axis voltage in V on this beat */
    float uq;               /* Command q-axis voltage in V, in the frame of theta like ud */
    stFocMathDq currentDq;  /* id and iq in A, see motorCtrlMeasureDq() for the frame */
    float thetaE;           /* Rotor electrical angle in [0, 2*pi), rad */
    float omegaE;           /* Signed electrical speed in rad/s, zero if stale or offline */
    bool thetaEValid;       /* Fresh encoder sample */
    bool currentValid;      /* Currents use the published offset */
} stMotorCtrlSample;

typedef struct {
    uint32_t mask;
    stMotorCtrlSample sample;
    int8_t captureResult;
} stMotorCtrlFault;

/* Arguments of CURRENT_STEP and CURRENT_SPIN (d axis), IQ_STEP and TORQUE (q axis); the
   other axis is kept at zero. TORQUE and CURRENT_SPIN use only fromA. SPEED and POSITION
   use neither reference, their speed loop sets iq. The gains apply to both axes and use the L measured on the d axis. The q steps
   fit a larger L (0.9 to 1.1 mH, not measured directly), overshoot stays below 3 %. */
typedef struct {
    float fromA;            /* First reference in A */
    float toA;              /* Second reference in A */
    float kp;               /* V/A */
    float kiTs;             /* V/A per beat */
    float limitV;           /* Voltage vector limit: MOTORCTRL_CURRENT_LIMIT_V, or less in the anti-windup test */
    bool noAntiWindup;      /* Anti-windup test only: integrate on d although the voltage is limited */
} stMotorCtrlCurrentStep;

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only. Initialize after a successful bspAdcInit(), before sampling. */
void motorCtrlInit(void);
void motorCtrlUpdateSpeed(void);        /* Main loop, after each sensor task update */
stMotorCtrlSample motorCtrlGetSample(void);
/* Main loop only. All commands return MOTORCTRL_OK or an error code.
   JEOS owns state changes, MOE and CCR while sampling. */
int8_t motorCtrlStartSampling(void);
int8_t motorCtrlStopSampling(void);
int8_t motorCtrlRequestStart(bool runAfterCalib);
int8_t motorCtrlRequestAlign(void);
int8_t motorCtrlRequestHold(float thetaRad, int32_t udMilliVolt);
int8_t motorCtrlRequestVoltageStep(int32_t fromMilliVolt, int32_t toMilliVolt);
int8_t motorCtrlRequestCurrentStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz);
int8_t motorCtrlRequestAntiWindupTest(bool antiWindup);
int8_t motorCtrlRequestIqStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz);
int8_t motorCtrlRequestTorque(int32_t milliAmp, int32_t bandwidthHz);
int8_t motorCtrlRequestCurrentSpin(int32_t targetMilliHz, int32_t milliAmp);  /* Signed electrical frequency */
int8_t motorCtrlRequestSpeed(int32_t rpm, int32_t bandwidthHz);     /* Also changes the target of a running speed loop */
int8_t motorCtrlRequestPosition(int32_t degrees);   /* From the start angle, also changes the target of a running position loop */
int8_t motorCtrlSetSpeedLimit(int32_t milliAmp, int32_t rampRpmPerS);   /* IDLE only, for the next speed loop */
int8_t motorCtrlSetFeedForward(bool enable);
int8_t motorCtrlSetAngleLead(bool enable);
int8_t motorCtrlRequestSpin(int32_t targetMilliHz, int32_t milliVoltPerHz);  /* Signed electrical frequency */
int8_t motorCtrlRequestStop(void);
int8_t motorCtrlRequestClear(void);
int8_t motorCtrlRequestCapture(void);   /* MOTORCTRL_ERR_ADC_OFF or MOTORSCOPE_* */
int8_t motorCtrlSetRawAngleStream(bool enable);     /* IDLE only: raw angle, age and VBUS instead of ia, ib, theta */
void motorCtrlServiceCapture(void);     /* Comm task, after the upload service */
void motorCtrlRun(void);                /* Periodic service, including deferred logs */
void motorCtrlPrintState(void);
void motorCtrlPrintAdcStats(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTRL_H */
/**************************End of file********************************/
