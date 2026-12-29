/************************************************************************************
* @file     : motordebug.c
* @brief    : "motor" console command for bring-up of the motor drive.
* @details  : Main-loop commands for protected startup, stop, fault recovery,
*             ADC sampling, offset calibration and scope capture.
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motordebug.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "bspadc.h"
#include "bsppwm.h"
#include "console.h"
#include "log.h"
#include "motorctrl.h"
#include "motorscope.h"
#include "motortiming.h"

static const char *const gMotorDebugTag = "motor";

#if CONSOLE_ENABLE
/**
* @brief  : Print frequency, dead time, MOE, duties and the latest ADC sample.
* @param  : None
* @return : CONSOLE_STATUS_OK
**/
static int8_t motorDebugStatus(void) {
    stMotorCtrlSample lSample;
    uint32_t lDuty[BSPPWM_PHASE_COUNT];

    motorCtrlPrintState();
    bspPwmGetDutyPercent(lDuty);
    LOG_I(gMotorDebugTag, "pwm %lu Hz, ARR %lu, DTG %lu (%lu ns), MOE %s, duty %lu/%lu/%lu %%, adc %s",
          (unsigned long)BSPPWM_PERIOD_HZ, (unsigned long)BSPPWM_ARR, (unsigned long)BSPPWM_DTG,
          (unsigned long)BSPPWM_DEAD_TIME_NS, (bspPwmIsOutputEnabled() != 0U) ? "on" : "off",
          (unsigned long)lDuty[0], (unsigned long)lDuty[1], (unsigned long)lDuty[2],
          (bspAdcIsRunning() != 0U) ? "on" : "off");
    /* Publish any just-completed batch before taking the current snapshot. */
    motorCtrlPrintAdcStats();
    lSample = motorCtrlGetSample();
    LOG_I(gMotorDebugTag, "adc raw U=%u V=%u W=%u VBUS=%u, VDDA %lu mV",
          (unsigned int)lSample.raw.u, (unsigned int)lSample.raw.v,
          (unsigned int)lSample.raw.w, (unsigned int)lSample.raw.vbus,
          (unsigned long)bspAdcGetVddaMv());
    LOG_I(gMotorDebugTag, "VBUS=%lu mV", (unsigned long)(lSample.vbus * MOTORCTRL_MV_PER_V));
    if (lSample.currentValid) {
        LOG_I(gMotorDebugTag, "current U=%ld V=%ld W=%ld mA",
              (long)(lSample.current.a * MOTORCTRL_MA_PER_A),
              (long)(lSample.current.b * MOTORCTRL_MA_PER_A),
              (long)(lSample.current.c * MOTORCTRL_MA_PER_A));
    }
    if (lSample.thetaEValid) {
        LOG_I(gMotorDebugTag, "thetaE=%lu mdeg, omegaE=%ld mrad/s",
              (unsigned long)(lSample.thetaE * (MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI)),
              (long)(lSample.omegaE * MOTORCTRL_MRAD_PER_RAD));
    } else {
        LOG_I(gMotorDebugTag, "thetaE invalid, omegaE=%ld mrad/s", (long)(lSample.omegaE * MOTORCTRL_MRAD_PER_RAD));
    }
    motorTimingPrint();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Translate a motor command failure into a console error.
* @param  : command Subcommand typed by the user.
* @param  : result MOTORCTRL_ERR_* or MOTORSCOPE_ERR_* code.
* @return : CONSOLE_STATUS_ERROR.
**/
static int8_t motorDebugError(const char *command, int8_t result) {
    const char *lReason;

    switch (result) {
    case MOTORCTRL_ERR_STATE:
        lReason = "requires IDLE with no pending request";
        break;
    case MOTORCTRL_ERR_ENCODER:
        lReason = "AS5600 offline or stale";
        break;
    case MOTORCTRL_ERR_FREQUENCY:
        lReason = "electrical Hz is 0 or beyond the limit (if: IF_MAX_HZ)";
        break;
    case MOTORCTRL_ERR_VOLTAGE:
        lReason = "voltage must be above 0 and within MOTORCTRL_HOLD_UD_MAX_MV (spin: at the target Hz), and a step must rise";
        break;
    case MOTORCTRL_ERR_CURRENT:
        lReason = "outside the mA range of this command, see motorctrl.h";
        break;
    case MOTORCTRL_ERR_BANDWIDTH:
        lReason = "bandwidth outside the range of this loop, see motorctrl.h";
        break;
    case MOTORCTRL_ERR_SPEED:
        lReason = "rpm beyond MOTORCTRL_SPEED_MAX_RPM";
        break;
    case MOTORCTRL_ERR_RAMP:
        lReason = "rpm/s outside MOTORCTRL_SPEED_RAMP_MIN_RPM_S to _MAX_RPM_S";
        break;
    case MOTORCTRL_ERR_POSITION:
        lReason = "degrees beyond MOTORCTRL_POS_MAX_DEG";
        break;
    case MOTORCTRL_ERR_ADC_START:
        lReason = "ADC start failed";
        break;
    case MOTORCTRL_ERR_ADC_STOP:
        lReason = "ADC stop timed out";
        break;
    case MOTORCTRL_ERR_ADC_OFF:
        lReason = "ADC is off";
        break;
    case MOTORCTRL_ERR_FAULT:
        lReason = "FAULT latched, outputs already off";
        break;
    case MOTORSCOPE_ERR_BUSY:
        lReason = "capture or upload in progress";
        break;
    case MOTORSCOPE_ERR_OFF:
        lReason = "motor scope unavailable";
        break;
    case MOTORCTRL_ERR_CLEAR:
        lReason = "requires FAULT with no pending request";
        break;
    default:
        lReason = "unknown motor error";
        break;
    }
    LOG_W(gMotorDebugTag, "%s rejected: %s (MOTORCTRL %d)", command, lReason, result);
    return CONSOLE_STATUS_ERROR;
}

/**
* @brief  : Report the motor state after a successful command.
* @param  : command Subcommand typed by the user.
* @param  : result Motor control result.
* @return : Console status.
**/
static int8_t motorDebugShowResult(const char *command, int8_t result) {
    return (result == MOTORCTRL_OK) ? motorDebugStatus() : motorDebugError(command, result);
}

/**
* @brief  : Parse the optional arguments of "motor hold [deg [mV]]".
* @param  : text Text after "hold": empty, or one space and the arguments.
* @param  : degrees Parsed angle, 0 when omitted.
* @param  : milliVolt Parsed voltage, MOTORCTRL_OPEN_LOOP_UD_MV when omitted.
* @return : True for whole numbers with the angle within +-MOTORDEBUG_HOLD_DEG_LIMIT.
* @note   : motorCtrlRequestHold() checks the voltage range.
**/
static bool motorDebugParseHold(const char *text, long *degrees, long *milliVolt) {
    char *lEnd;

    *degrees = 0L;
    *milliVolt = MOTORCTRL_OPEN_LOOP_UD_MV;
    if (text[0] == '\0') {
        return true;
    }
    if ((text[0] != ' ') || (text[1] == '\0')) {
        return false;
    }
    *degrees = strtol(&text[1], &lEnd, MOTORDEBUG_DECIMAL_BASE);
    if (*lEnd == ' ') {
        const char *lVoltage = &lEnd[1];

        /* Digits only: a negative voltage is the same vector as deg + 180. */
        if ((*lVoltage < '0') || (*lVoltage > '9')) {
            return false;
        }
        *milliVolt = strtol(lVoltage, &lEnd, MOTORDEBUG_DECIMAL_BASE);
    }
    return (*lEnd == '\0') && (*degrees >= -MOTORDEBUG_HOLD_DEG_LIMIT) && (*degrees <= MOTORDEBUG_HOLD_DEG_LIMIT);
}

/**
* @brief  : Parse the angle of "motor pos <deg>".
* @param  : text Text after "pos ".
* @param  : degrees Parsed angle.
* @return : True for exactly one whole number, with or without a minus sign.
* @note   : motorCtrlRequestPosition() checks the range.
**/
static bool motorDebugParsePosition(const char *text, long *degrees) {
    const char *lDigit = (*text == '-') ? &text[1] : text;
    char *lEnd;

    if ((*lDigit < '0') || (*lDigit > '9')) {
        return false;
    }
    *degrees = strtol(text, &lEnd, MOTORDEBUG_DECIMAL_BASE);
    return *lEnd == '\0';
}

/**
* @brief  : Parse the two voltages of "motor step <mV1> <mV2>".
* @param  : text Text after "step ".
* @param  : from First voltage in mV.
* @param  : to Second voltage in mV.
* @return : True for exactly two unsigned whole numbers separated by one space.
* @note   : motorCtrlRequestVoltageStep() checks the range and the order.
**/
static bool motorDebugParseStep(const char *text, long *from, long *to) {
    char *lEnd;

    if ((*text < '0') || (*text > '9')) {
        return false;
    }
    *from = strtol(text, &lEnd, MOTORDEBUG_DECIMAL_BASE);
    if ((lEnd[0] != ' ') || (lEnd[1] < '0') || (lEnd[1] > '9')) {
        return false;
    }
    *to = strtol(&lEnd[1], &lEnd, MOTORDEBUG_DECIMAL_BASE);
    return *lEnd == '\0';
}

/**
* @brief  : Parse whole numbers, the last one optional: "<mA|rpm> [Hz]", "<mA1> <mA2> [Hz]" or "<mA> [rpm/s]".
* @param  : text Text after the subcommand and one space.
* @param  : allowNegative True to accept a minus sign on all numbers but the last.
* @param  : omitted Value of the last number when it is left out.
* @param  : values Results in the order of the command.
* @param  : count Entries in values, the optional one included.
* @return : True for all of them, with or without the last, separated by one space.
* @note   : The motorCtrlRequest function checks the ranges.
**/
static bool motorDebugParseCurrent(const char *text, bool allowNegative, long omitted, long *values, uint32_t count) {
    char *lEnd;

    values[count - 1U] = omitted;
    for (uint32_t lIndex = 0U; lIndex < count; lIndex++) {
        const bool lSigned = allowNegative && (lIndex < (count - 1U));
        const char *lDigit = (lSigned && (*text == '-')) ? &text[1] : text;

        if ((*lDigit < '0') || (*lDigit > '9')) {
            return false;
        }
        values[lIndex] = strtol(text, &lEnd, MOTORDEBUG_DECIMAL_BASE);
        if (*lEnd == '\0') {
            return lIndex >= (count - 2U);     /* Only the last number is optional */
        }
        if (*lEnd != ' ') {
            return false;
        }
        text = &lEnd[1];
    }
    return false;       /* Text after the last number */
}

/**
* @brief  : Parse "<Hz> [number]" of spin and if without the floating-point libc parser.
* @param  : text Arguments after "spin " or "if ".
* @param  : milliHz Result in mHz.
* @param  : extra V/F slope or current; the caller sets the default first.
* @return : True for a decimal number with up to three fractional digits, then an
*           optional unsigned whole number.
* @note   : The motorCtrlRequest function checks the ranges.
**/
static bool motorDebugParseSpin(const char *text, int32_t *milliHz, long *extra) {
    const bool lReverse = (*text == '-');
    char *lEnd;
    unsigned long lWhole;
    uint32_t lMagnitude;

    if (lReverse || (*text == '+')) {
        text++;
    }
    if ((*text < '0') || (*text > '9')) {
        return false;
    }
    lWhole = strtoul(text, &lEnd, MOTORDEBUG_DECIMAL_BASE);
    if (lWhole >= ((unsigned long)INT32_MAX / MOTORCTRL_MILLIHZ_PER_HZ)) {
        return false;
    }
    lMagnitude = (uint32_t)lWhole * MOTORCTRL_MILLIHZ_PER_HZ;
    if (*lEnd == '.') {
        uint32_t lScale = MOTORCTRL_MILLIHZ_PER_HZ;

        lEnd++;
        if ((*lEnd < '0') || (*lEnd > '9')) {
            return false;
        }
        while ((lScale > 1U) && (*lEnd >= '0') && (*lEnd <= '9')) {
            lScale /= (uint32_t)MOTORDEBUG_DECIMAL_BASE;
            lMagnitude += (uint32_t)(*lEnd - '0') * lScale;
            lEnd++;
        }
    }
    if ((lEnd[0] == ' ') && (lEnd[1] >= '0') && (lEnd[1] <= '9')) {
        *extra = strtol(&lEnd[1], &lEnd, MOTORDEBUG_DECIMAL_BASE);
    }
    if (*lEnd != '\0') {
        return false;
    }
    *milliHz = lReverse ? -(int32_t)lMagnitude : (int32_t)lMagnitude;
    return true;
}

/**
* @brief  : Dispatch each command directly from the background task.
* @param  : arguments Text after the command name.
* @return : Console status for the selected operation.
**/
static int8_t motorDebugConsoleMotor(const char *arguments) {
    if (arguments[0] == '\0') {
        return motorDebugStatus();
    }
    if (strcmp(arguments, "start") == 0) {
        const int8_t lResult = motorCtrlRequestStart(true);

        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "startup requested: RUN keeps zero duty (all low sides on) until stop");
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strcmp(arguments, "align") == 0) {
        const int8_t lResult = motorCtrlRequestAlign();

        if (lResult != MOTORCTRL_OK) {
            return motorDebugError(arguments, lResult);
        }
        LOG_I(gMotorDebugTag, "align requested: ud %ld mV, 90 deg for %u ms, then 0 deg for at least %u ms",
              MOTORCTRL_ALIGN_UD_MV, MOTORCTRL_ALIGN_PRE_MS, MOTORCTRL_ALIGN_SETTLE_MS);
        return CONSOLE_STATUS_OK;
    }
    if (strncmp(arguments, "hold", strlen("hold")) == 0) {
        long lDeg;
        long lMilliVolt;
        int8_t lResult;

        if (!motorDebugParseHold(&arguments[strlen("hold")], &lDeg, &lMilliVolt)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = motorCtrlRequestHold((float)lDeg * MOTORDEBUG_RAD_PER_DEG, (int32_t)lMilliVolt);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "hold requested: theta %ld deg, ud %ld mV, %lu s, capture on the first beat",
                  lDeg, lMilliVolt, (unsigned long)MOTORCTRL_HOLD_SECONDS);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strncmp(arguments, "step ", strlen("step ")) == 0) {
        long lFrom;
        long lTo;
        int8_t lResult;

        if (!motorDebugParseStep(&arguments[strlen("step ")], &lFrom, &lTo)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = motorCtrlRequestVoltageStep((int32_t)lFrom, (int32_t)lTo);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "step requested: theta 0, ud %ld -> %ld mV, %lu beats each, capture on the step",
                  lFrom, lTo, (unsigned long)MOTORCTRL_STEP_TICKS);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if ((strncmp(arguments, "cur ", strlen("cur ")) == 0) || (strncmp(arguments, "iq ", strlen("iq ")) == 0)) {
        const bool lIq = (arguments[0] == 'i');
        long lValues[MOTORDEBUG_CUR_ARGS];
        int8_t lResult;

        if (!motorDebugParseCurrent(&arguments[lIq ? strlen("iq ") : strlen("cur ")], lIq, MOTORCTRL_CURRENT_BW_HZ,
                                    lValues, MOTORDEBUG_CUR_ARGS)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = lIq ? motorCtrlRequestIqStep((int32_t)lValues[0], (int32_t)lValues[1], (int32_t)lValues[2])
                      : motorCtrlRequestCurrentStep((int32_t)lValues[0], (int32_t)lValues[1], (int32_t)lValues[2]);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "%s step requested: %ld -> %ld mA at %ld Hz, %lu beats each, capture on the step",
                  lIq ? "iq" : "id", lValues[0], lValues[1], lValues[2], (unsigned long)MOTORCTRL_STEP_TICKS);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if ((strcmp(arguments, "aw on") == 0) || (strcmp(arguments, "aw off") == 0)) {
        const bool lOn = (strcmp(arguments, "aw on") == 0);
        const int8_t lResult = motorCtrlRequestAntiWindupTest(lOn);

        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "anti-windup test requested, anti-windup %s: id %ld -> %ld mA with the voltage limited",
                  lOn ? "on" : "off", MOTORCTRL_AW_TEST_FROM_MA, MOTORCTRL_AW_TEST_TO_MA);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strncmp(arguments, "torque ", strlen("torque ")) == 0) {
        long lValues[MOTORDEBUG_TORQUE_ARGS];
        int8_t lResult;

        if (!motorDebugParseCurrent(&arguments[strlen("torque ")], true, MOTORCTRL_CURRENT_BW_HZ, lValues, MOTORDEBUG_TORQUE_ARGS)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = motorCtrlRequestTorque((int32_t)lValues[0], (int32_t)lValues[1]);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "torque requested: iq %ld mA at %ld Hz until stop, a trip or %u s",
                  lValues[0], lValues[1], MOTORCTRL_TORQUE_SECONDS);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strncmp(arguments, "speed ", strlen("speed ")) == 0) {
        long lValues[MOTORDEBUG_SPEED_ARGS];
        int8_t lResult;

        /* 0: default bandwidth at a start, unchanged for a new target while running. */
        if (!motorDebugParseCurrent(&arguments[strlen("speed ")], true, 0L, lValues, MOTORDEBUG_SPEED_ARGS)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = motorCtrlRequestSpeed((int32_t)lValues[0], (int32_t)lValues[1]);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "speed target %ld rpm, until stop or a trip", lValues[0]);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strncmp(arguments, "pos ", strlen("pos ")) == 0) {
        long lDeg;
        int8_t lResult;

        if (!motorDebugParsePosition(&arguments[strlen("pos ")], &lDeg)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = motorCtrlRequestPosition((int32_t)lDeg);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "position target %ld deg from the start angle, until stop or a trip", lDeg);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strncmp(arguments, "limit ", strlen("limit ")) == 0) {
        long lValues[MOTORDEBUG_LIMIT_ARGS];

        if (!motorDebugParseCurrent(&arguments[strlen("limit ")], false, MOTORCTRL_SPEED_RAMP_RPM_S, lValues, MOTORDEBUG_LIMIT_ARGS)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        return motorDebugShowResult(arguments, motorCtrlSetSpeedLimit((int32_t)lValues[0], (int32_t)lValues[1]));
    }
    if ((strcmp(arguments, "ff on") == 0) || (strcmp(arguments, "ff off") == 0)) {
        return motorDebugShowResult(arguments, motorCtrlSetFeedForward(strcmp(arguments, "ff on") == 0));
    }
    if ((strcmp(arguments, "lead on") == 0) || (strcmp(arguments, "lead off") == 0)) {
        return motorDebugShowResult(arguments, motorCtrlSetAngleLead(strcmp(arguments, "lead on") == 0));
    }
    if (strncmp(arguments, "spin ", strlen("spin ")) == 0) {
        int32_t lMilliHz;
        long lSlope = MOTORCTRL_SPIN_MV_PER_HZ;
        int8_t lResult;

        if (!motorDebugParseSpin(&arguments[strlen("spin ")], &lMilliHz, &lSlope)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = motorCtrlRequestSpin(lMilliHz, (int32_t)lSlope);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "spin requested: %ld electrical mHz, ramp %ld Hz/s, ud %ld mV + %ld mV/Hz",
                  (long)lMilliHz, MOTORCTRL_SPIN_RAMP_HZ_S, MOTORCTRL_OPEN_LOOP_UD_MV, lSlope);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strncmp(arguments, "if ", strlen("if ")) == 0) {
        int32_t lMilliHz;
        long lMilliAmp = MOTORCTRL_IF_CURRENT_MA;
        int8_t lResult;

        if (!motorDebugParseSpin(&arguments[strlen("if ")], &lMilliHz, &lMilliAmp)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lResult = motorCtrlRequestCurrentSpin(lMilliHz, (int32_t)lMilliAmp);
        if (lResult == MOTORCTRL_OK) {
            LOG_I(gMotorDebugTag, "if requested: %ld electrical mHz at %ld mA, align %u ms, then ramp %ld Hz/s",
                  (long)lMilliHz, lMilliAmp, MOTORCTRL_IF_PRE_MS + MOTORCTRL_IF_SETTLE_MS, MOTORCTRL_SPIN_RAMP_HZ_S);
        }
        return motorDebugShowResult(arguments, lResult);
    }
    if (strcmp(arguments, "stop") == 0) {
        return motorDebugShowResult(arguments, motorCtrlRequestStop());
    }
    if (strcmp(arguments, "clear") == 0) {
        const int8_t lResult = motorCtrlRequestClear();

        /* JEOS decides on the next beat. The main loop logs the reply. */
        return (lResult == MOTORCTRL_OK) ? CONSOLE_STATUS_OK : motorDebugError(arguments, lResult);
    }
    if (strcmp(arguments, "adc on") == 0) {
        return motorDebugShowResult(arguments, motorCtrlStartSampling());
    }
    if (strcmp(arguments, "adc off") == 0) {
        return motorDebugShowResult(arguments, motorCtrlStopSampling());
    }
    if (strcmp(arguments, "offset") == 0) {
        return motorDebugShowResult(arguments, motorCtrlRequestStart(false));
    }
    if ((strcmp(arguments, "raw on") == 0) || (strcmp(arguments, "raw off") == 0)) {
        const bool lOn = (strcmp(arguments, "raw on") == 0);
        const int8_t lResult = motorCtrlSetRawAngleStream(lOn);

        if (lResult != MOTORCTRL_OK) {
            return motorDebugError(arguments, lResult);
        }
        LOG_I(gMotorDebugTag, "stream channels: %s", lOn ? MOTORSCOPE_RAW_NAMES : MOTORSCOPE_NAMES);
        return CONSOLE_STATUS_OK;
    }
    if (strcmp(arguments, "cap") == 0) {
        const int8_t lResult = motorCtrlRequestCapture();

        if (lResult != MOTORCTRL_OK) {
            return motorDebugError(arguments, lResult);
        }
        LOG_I(gMotorDebugTag, "capture armed, %u pre-trigger samples", MOTORSCOPE_CAPTURE_PRE);
        return CONSOLE_STATUS_OK;
    }
    return CONSOLE_STATUS_INVALID_ARGUMENT;
}

static const stConsoleCommand gMotorDebugConsoleCommand = {
    "motor", "start|align|hold deg|step|cur/iq mA|aw|torque mA|speed rpm|pos deg|limit mA|ff/lead|if/spin Hz|stop|clear|adc|offset|cap|raw", motorDebugConsoleMotor
};
#endif

/**
* @brief  : Initialize the PWM (outputs off) and ADC (not armed), register "motor".
* @param  : None
* @return : MOTORDEBUG_OK or MOTORDEBUG_ERR_* identifying the failed stage.
* @note   : Main-loop context, once at boot, after the clock is at 170 MHz. Stage
*           codes on purpose, not pass-through: BSPPWM, BSPADC and CONSOLE codes
*           overlap (-1, -2, ...), so the caller could not tell which init failed.
*           The driver code itself is logged at the failure.
**/
int8_t motorDebugInit(void) {
    const int8_t lPwm = bspPwmInit();
    int8_t lAdc;

    if (lPwm != BSPPWM_OK) {
        LOG_E(gMotorDebugTag, "bspPwmInit failed (BSPPWM %d)", lPwm);
        return MOTORDEBUG_ERR_PWM;
    }
    /* After the PWM: the ADC trigger comes from TIM1. */
    lAdc = bspAdcInit();
    if (lAdc != BSPADC_OK) {
        LOG_E(gMotorDebugTag, "bspAdcInit failed (BSPADC %d)", lAdc);
        return MOTORDEBUG_ERR_ADC;
    }
    LOG_I(gMotorDebugTag, "VDDA %lu mV (from VREFINT)", (unsigned long)bspAdcGetVddaMv());
#if CONSOLE_ENABLE
    const int8_t lConsole = consoleRegisterCommand(&gMotorDebugConsoleCommand);

    if (lConsole != CONSOLE_STATUS_OK) {
        LOG_E(gMotorDebugTag, "motor command registration failed (CONSOLE %d)", lConsole);
        return MOTORDEBUG_ERR_CONSOLE;
    }
#endif
    return MOTORDEBUG_OK;
}

/**************************End of file********************************/
