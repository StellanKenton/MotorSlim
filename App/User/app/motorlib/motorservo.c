/************************************************************************************
* @file     : motorservo.c
* @brief    : Speed and position loop around the q-axis current loop.
* @details  : See motorservo.h. JEOS owns the loops and the speed estimate. The main loop writes
*             only the target, one aligned word, and in IDLE the limits.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorservo.h"

#include <stddef.h>
#include "stm32g4xx.h"

#include "as5600.h"
#include "motorfoc.h"
#include "sensortask.h"

_Static_assert(SENSORTASK_PERIOD_MS == 1U, "MOTORCTRL_SPEED_PERIOD_S is one angle read");

static stMotorServo gMotorServo;                        /* JEOS only after motorServoInit() */
static volatile stMotorServoStatus gMotorServoStatus;   /* Main writes target, JEOS the rest */
static volatile stMotorServoLimit gMotorServoLimit = {MOTORCTRL_SPEED_IQ_MA, MOTORCTRL_SPEED_RAMP_RPM_S};   /* Main writes in IDLE, JEOS reads */

/**
* @brief  : Set the constants of both loops.
* @param  : None
* @return : None
* @note   : Main loop, once, before the ADC is armed.
**/
void motorServoInit(void) {
    stFocPos *const lPos = &gMotorServo.pos;

    gMotorServo.speed.accelGain = MOTORCTRL_MOTOR_J_KGM2 / (MOTORCTRL_MOTOR_KT * MOTORCTRL_SPEED_PERIOD_S);
    lPos->speed.accelGain = gMotorServo.speed.accelGain;
    lPos->speed.ramp.maxStep = (float)MOTORCTRL_POS_COMMAND_RPM_S * MOTORCTRL_RAD_S_PER_RPM * MOTORCTRL_SPEED_PERIOD_S;
    lPos->planner.maxSpeed = (float)MOTORCTRL_POS_PLAN_RPM * MOTORCTRL_RAD_S_PER_RPM;
    lPos->planner.maxStep = (float)MOTORCTRL_POS_PLAN_RPM_S * MOTORCTRL_RAD_S_PER_RPM * MOTORCTRL_SPEED_PERIOD_S;
    lPos->planner.period = MOTORCTRL_SPEED_PERIOD_S;
    lPos->kPos = MOTORCTRL_TWO_PI * (float)MOTORCTRL_POS_BW_HZ;
    lPos->maxCommand = (float)MOTORCTRL_POS_COMMAND_MAX_RPM * MOTORCTRL_RAD_S_PER_RPM;
    rotorSpeedInit(&gMotorServo.rotor, SystemCoreClock);
}

/**
* @brief  : Set the target of the coming or the running loop.
* @param  : target Speed in rad/s, or angle in rad from where RUN started.
* @return : None
* @note   : Main loop, at any time: a single aligned word, JEOS reads it once per angle.
**/
void motorServoSetTarget(float target) {
    gMotorServoStatus.target = target;
}

/**
* @brief  : Set the iq limit and the ramp of the next run.
* @param  : limit New limits, already checked.
* @return : None
* @note   : Main loop, in IDLE with no request pending. Kept until the next call or a reset.
**/
void motorServoSetLimit(const stMotorServoLimit *limit) {
    if (limit != NULL) {
        gMotorServoLimit = *limit;
    }
}

/**
* @brief  : Limits of the next run.
* @param  : None
* @return : The present setting.
* @note   : Main loop only.
**/
stMotorServoLimit motorServoGetLimit(void) {
    return gMotorServoLimit;
}

/**
* @brief  : Copy the target and the latest results.
* @param  : status Destination.
* @return : None
* @note   : Main loop only. Mask JEOS for the multi-field copy.
**/
void motorServoGetStatus(stMotorServoStatus *status) {
    const uint32_t lPrimask = __get_PRIMASK();

    if (status == NULL) {
        return;
    }
    __disable_irq();
    *status = gMotorServoStatus;
    __set_PRIMASK(lPrimask);
}

/**
* @brief  : Take the gains and limits of a new run and forget the old speed.
* @param  : args Speed-loop gains.
* @param  : position True for the position loop, false for the speed loop.
* @return : None
* @note   : JEOS only, when a start is taken.
**/
void motorServoConfigure(const stMotorCtrlServoArgs *args, bool position) {
    stFocSpeed *const lSpeed = position ? &gMotorServo.pos.speed : &gMotorServo.speed;

    gMotorServo.position = position;
    lSpeed->pi.kp = args->kp;
    lSpeed->pi.kiTs = args->kiTs;
    lSpeed->iqMax = (float)gMotorServoLimit.milliAmp / (float)MOTORCTRL_MA_PER_A;
    /* POSITION keeps its own ramp */
    gMotorServo.speed.ramp.maxStep = (float)gMotorServoLimit.rampRpmPerS * MOTORCTRL_RAD_S_PER_RPM * MOTORCTRL_SPEED_PERIOD_S;
    rotorSpeedReset(&gMotorServo.rotor);
}

/**
* @brief  : Let the loops start from the first angle of RUN.
* @param  : None
* @return : None
* @note   : JEOS only, at RUN entry.
**/
void motorServoStart(void) {
    gMotorServo.started = false;
    gMotorServoStatus.iqRef = 0.0f;         /* Not the one left by the last run */
}

/**
* @brief  : Feed the speed estimate with a new angle.
* @param  : sample This beat, tells whether the latest angle is fresh.
* @return : True once per new angle, about every millisecond.
* @note   : JEOS only. The sensor task gets the same angle up to 1 ms later. The encoder
*           direction is applied here and in motorServoPositionLoop(), nowhere else.
**/
static bool motorServoMeasure(const stMotorCtrlSample *sample) {
    const float lScale = (float)MOTORCTRL_ENCODER_DIR * MOTORCTRL_RAD_S_PER_RPM;
    stAs5600Sample lAngle;

    if (!sample->thetaEValid) {
        rotorSpeedReset(&gMotorServo.rotor);        /* The rotor may turn unseen meanwhile */
        return false;
    }
    if ((as5600GetSample(&lAngle) != AS5600_OK) || (lAngle.sequence == gMotorServo.sequence)) {
        return false;
    }
    gMotorServo.sequence = lAngle.sequence;
    rotorSpeedUpdate(&gMotorServo.rotor, lAngle.raw, lAngle.cycles);
    gMotorServoStatus.speed = gMotorServo.rotor.rpm * lScale;
    return true;
}

/**
* @brief  : Fill the speed window before RUN needs it.
* @param  : sample This beat.
* @return : MOTORCTRL_BEAT_OK
* @note   : JEOS only, every beat of CALIB and CHARGE.
**/
uint32_t motorServoPrepare(stMotorCtrlSample *sample) {
    (void)motorServoMeasure(sample);
    return MOTORCTRL_BEAT_OK;
}

/**
* @brief  : Run the speed loop once.
* @param  : None
* @return : False if the speed loop rejected its input.
* @note   : JEOS only, in RUN, once per new angle. The first call takes the present speed as
*           the first command. That is far below the speed of a rotor that was coasting:
*           CHARGE has just braked it for 10 ms with all low sides on (300 to about 40 rpm
*           in simulation).
**/
static bool motorServoSpeedLoop(void) {
    const float lMeas = gMotorServoStatus.speed;
    float lIqRef;

    if (!gMotorServo.started) {
        gMotorServo.started = true;
        if (focSpeedStart(&gMotorServo.speed, lMeas) != FOCSPEED_OK) {
            return false;
        }
    }
    if (focSpeedStep(&gMotorServo.speed, gMotorServoStatus.target, lMeas, &lIqRef) != FOCSPEED_OK) {
        return false;
    }
    gMotorServoStatus.command = gMotorServo.speed.ramp.value;
    gMotorServoStatus.iqRef = lIqRef;
    return true;
}

/**
* @brief  : Run the position loop once.
* @param  : None
* @return : False if the position loop rejected its input.
* @note   : JEOS only, in RUN, once per new angle. The first angle of RUN becomes angle 0.
*           The angle counts turns: a step between two reads is taken the shortest way, so
*           it must stay below half a turn (30000 rpm at 1 kHz).
**/
MOTORCTRL_FLASH_CODE static bool motorServoPositionLoop(void) {
    const float lRadPerCount = (float)MOTORCTRL_ENCODER_DIR * (MOTORCTRL_TWO_PI / (float)ROTORSPEED_COUNTS_PER_REV);
    const float lSpeed = gMotorServoStatus.speed;
    float lMeas;
    float lIqRef;

    if (!gMotorServo.started) {
        gMotorServo.started = true;
        gMotorServo.zeroCounts = rotorSpeedGetPosition(&gMotorServo.rotor);
        if (focPosStart(&gMotorServo.pos, 0.0f, lSpeed) != FOCPOS_OK) {
            return false;
        }
    }
    lMeas = (float)(rotorSpeedGetPosition(&gMotorServo.rotor) - gMotorServo.zeroCounts) * lRadPerCount;
    if (focPosStep(&gMotorServo.pos, gMotorServoStatus.target, lMeas, lSpeed, &lIqRef) != FOCPOS_OK) {
        return false;
    }
    gMotorServoStatus.plan = gMotorServo.pos.planner.position;
    gMotorServoStatus.angle = lMeas;
    gMotorServoStatus.command = gMotorServo.pos.speed.ramp.value;
    gMotorServoStatus.iqRef = lIqRef;
    return true;
}

/**
* @brief  : Keep the rotor at the target speed or angle: current loop every beat, outer loops once per angle.
* @param  : sample This beat, with currentDq measured at the rotor angle.
* @return : MOTORCTRL_BEAT_OK, MOTORCTRL_FAULT_ENCODER or MOTORCTRL_FAULT_FOC.
* @note   : JEOS only, in RUN, until STOP or a trip. The current loop comes first: its duties
*           must be written before the valley, 25 us after the peak, and the outer loops take
*           too long for that. Their iq reference is used from the next beat on, 50 us later;
*           it is 0 until the first angle of RUN, 1 ms at most. Without a valid angle this
*           trips on the same beat, like TORQUE; that also covers a stuck main loop, which
*           starts the angle reads. STOP turns the outputs off and the rotor coasts.
**/
uint32_t motorServoRun(stMotorCtrlSample *sample) {
    const stFocMathDq lRef = {0.0f, gMotorServoStatus.iqRef};
    uint32_t lOutcome;
    bool lOk;

    if (!sample->thetaEValid) {
        return MOTORCTRL_FAULT_ENCODER;
    }
    lOutcome = motorFocRegulate(sample, sample->thetaE, sample->omegaE, &lRef);
    if ((lOutcome != MOTORCTRL_BEAT_OK) || !motorServoMeasure(sample)) {
        return lOutcome;                    /* Tripped, or no new angle */
    }
    lOk = gMotorServo.position ? motorServoPositionLoop() : motorServoSpeedLoop();
    return lOk ? MOTORCTRL_BEAT_OK : MOTORCTRL_FAULT_FOC;
}

/**************************End of file********************************/
