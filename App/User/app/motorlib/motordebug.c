/************************************************************************************
* @file     : motordebug.c
* @brief    : "motor" console command for bring-up of the motor drive.
* @details  : Main-loop commands for protected startup, stop, fault recovery,
*             ADC sampling, offset calibration and scope capture. The table says what
*             each one accepts, one parser checks it, and the ranges are checked by
*             motorrequest.c. Upper/mlinker/motorcmd.py parses these lines.
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motordebug.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "bspadc.h"
#include "bsppwm.h"
#include "console.h"
#include "log.h"
#include "motorctrl.h"
#include "motorreport.h"
#include "motorrequest.h"
#include "motorscope.h"
#include "motortiming.h"

static const char *const gMotorDebugTag = "motor";

#if CONSOLE_ENABLE
static const stMotorDebugReason gMotorDebugReasons[] = {
    {MOTORCTRL_ERR_STATE,     "requires IDLE with no pending request"},
    {MOTORCTRL_ERR_ENCODER,   "AS5600 offline or stale"},
    {MOTORCTRL_ERR_FREQUENCY, "electrical Hz is 0 or beyond the limit (if: IF_MAX_HZ)"},
    {MOTORCTRL_ERR_VOLTAGE,   "voltage must be above 0 and within MOTORCTRL_HOLD_UD_MAX_MV (spin: at the target Hz), and a step must rise"},
    {MOTORCTRL_ERR_CURRENT,   "outside the mA range of this command, see motorctrlcfg.h"},
    {MOTORCTRL_ERR_BANDWIDTH, "bandwidth outside the range of this loop, see motorctrlcfg.h"},
    {MOTORCTRL_ERR_SPEED,     "rpm beyond MOTORCTRL_SPEED_MAX_RPM"},
    {MOTORCTRL_ERR_RAMP,      "rpm/s outside MOTORCTRL_SPEED_RAMP_MIN_RPM_S to _MAX_RPM_S"},
    {MOTORCTRL_ERR_POSITION,  "degrees beyond MOTORCTRL_POS_MAX_DEG"},
    {MOTORCTRL_ERR_ADC_START, "ADC start failed"},
    {MOTORCTRL_ERR_ADC_STOP,  "ADC stop timed out"},
    {MOTORCTRL_ERR_ADC_OFF,   "ADC is off"},
    {MOTORCTRL_ERR_FAULT,     "FAULT latched, outputs already off"},
    {MOTORCTRL_ERR_CLEAR,     "requires FAULT with no pending request"},
    {MOTORSCOPE_ERR_BUSY,     "capture or upload in progress"},
    {MOTORSCOPE_ERR_OFF,      "motor scope unavailable"},
};

/**
* @brief  : Print frequency, dead time, MOE, duties and the latest ADC sample.
* @param  : None
* @return : None
**/
static void motorDebugStatus(void) {
    stMotorCtrlSample lSample;
    uint32_t lDuty[BSPPWM_PHASE_COUNT];

    motorReportState();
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
}

/**
* @brief  : Log why a command was refused.
* @param  : command Command as typed, with its arguments.
* @param  : result MOTORCTRL_ERR_* or MOTORSCOPE_ERR_* code.
* @return : None
**/
static void motorDebugLogRefusal(const char *command, int8_t result) {
    const char *lText = "unknown motor error";

    for (size_t lIndex = 0U; lIndex < (sizeof(gMotorDebugReasons) / sizeof(gMotorDebugReasons[0])); lIndex++) {
        if (gMotorDebugReasons[lIndex].code == result) {
            lText = gMotorDebugReasons[lIndex].text;
            break;
        }
    }
    LOG_W(gMotorDebugTag, "%s rejected: %s (MOTORCTRL %d)", command, lText, result);
}

/* Handlers, one per subcommand: request, then say what was accepted. */

/**
* @brief  : "motor start"
* @param  : values Not used.
* @return : Request result.
**/
static int8_t motorDebugStart(const long *values) {
    const int8_t lResult = motorRequestZero();

    (void)values;
    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "startup requested: RUN keeps zero duty (all low sides on) until stop");
    }
    return lResult;
}

/**
* @brief  : "motor stop"
* @param  : values Not used.
* @return : Request result.
**/
static int8_t motorDebugStop(const long *values) {
    (void)values;
    return motorCtrlPostStop();
}

/**
* @brief  : "motor clear"
* @param  : values Not used.
* @return : Request result.
* @note   : JEOS decides on the next beat. motorReportRun() logs the reply.
**/
static int8_t motorDebugClear(const long *values) {
    (void)values;
    return motorRequestClear();
}

/**
* @brief  : "motor offset"
* @param  : values Not used.
* @return : Request result.
**/
static int8_t motorDebugOffset(const long *values) {
    (void)values;
    return motorRequestOffset();
}

/**
* @brief  : "motor align"
* @param  : values Not used.
* @return : Request result.
**/
static int8_t motorDebugAlign(const long *values) {
    const int8_t lResult = motorRequestAlign();

    (void)values;
    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "align requested: ud %ld mV, 90 deg for %u ms, then 0 deg for at least %u ms",
              MOTORCTRL_ALIGN_UD_MV, MOTORCTRL_ALIGN_PRE_MS, MOTORCTRL_ALIGN_SETTLE_MS);
    }
    return lResult;
}

/**
* @brief  : "motor hold [deg [mV]]"
* @param  : values Electrical angle in degrees, voltage in mV.
* @return : Request result, or MOTORDEBUG_ERR_USAGE beyond +-MOTORDEBUG_HOLD_DEG_LIMIT.
**/
static int8_t motorDebugHold(const long *values) {
    int8_t lResult;

    if ((values[0] < -MOTORDEBUG_HOLD_DEG_LIMIT) || (values[0] > MOTORDEBUG_HOLD_DEG_LIMIT)) {
        return MOTORDEBUG_ERR_USAGE;
    }
    lResult = motorRequestHold((float)values[0] * MOTORDEBUG_RAD_PER_DEG, (int32_t)values[1]);
    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "hold requested: theta %ld deg, ud %ld mV, %lu s, capture on the first beat",
              values[0], values[1], (unsigned long)MOTORCTRL_HOLD_SECONDS);
    }
    return lResult;
}

/**
* @brief  : "motor step <mV1> <mV2>"
* @param  : values Both voltages in mV.
* @return : Request result.
**/
static int8_t motorDebugVoltageStep(const long *values) {
    const int8_t lResult = motorRequestVoltageStep((int32_t)values[0], (int32_t)values[1]);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "step requested: theta 0, ud %ld -> %ld mV, %lu beats each, capture on the step",
              values[0], values[1], (unsigned long)MOTORCTRL_STEP_TICKS);
    }
    return lResult;
}

/**
* @brief  : Say what an accepted current step does.
* @param  : axis "id" or "iq".
* @param  : values Both currents in mA, bandwidth in Hz.
* @param  : result Request result.
* @return : result
**/
static int8_t motorDebugLogCurrentStep(const char *axis, const long *values, int8_t result) {
    if (result == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "%s step requested: %ld -> %ld mA at %ld Hz, %lu beats each, capture on the step",
              axis, values[0], values[1], values[2], (unsigned long)MOTORCTRL_STEP_TICKS);
    }
    return result;
}

/**
* @brief  : "motor cur <mA1> <mA2> [Hz]"
* @param  : values Both id references in mA, bandwidth in Hz.
* @return : Request result.
**/
static int8_t motorDebugCurrentStep(const long *values) {
    return motorDebugLogCurrentStep("id", values, motorRequestCurrentStep((int32_t)values[0], (int32_t)values[1], (int32_t)values[2]));
}

/**
* @brief  : "motor iq <mA1> <mA2> [Hz]"
* @param  : values Both iq references in mA, bandwidth in Hz.
* @return : Request result.
**/
static int8_t motorDebugIqStep(const long *values) {
    return motorDebugLogCurrentStep("iq", values, motorRequestIqStep((int32_t)values[0], (int32_t)values[1], (int32_t)values[2]));
}

/**
* @brief  : "motor aw on|off"
* @param  : values 1 to run the test with anti-windup, 0 without.
* @return : Request result.
**/
static int8_t motorDebugAntiWindup(const long *values) {
    const bool lOn = (values[0] != 0L);
    const int8_t lResult = motorRequestAntiWindupTest(lOn);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "anti-windup test requested, anti-windup %s: id %ld -> %ld mA with the voltage limited",
              lOn ? "on" : "off", MOTORCTRL_AW_TEST_FROM_MA, MOTORCTRL_AW_TEST_TO_MA);
    }
    return lResult;
}

/**
* @brief  : "motor torque <mA> [Hz]"
* @param  : values iq in mA, bandwidth in Hz.
* @return : Request result.
**/
static int8_t motorDebugTorque(const long *values) {
    const int8_t lResult = motorRequestTorque((int32_t)values[0], (int32_t)values[1]);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "torque requested: iq %ld mA at %ld Hz until stop, a trip or %u s",
              values[0], values[1], MOTORCTRL_TORQUE_SECONDS);
    }
    return lResult;
}

/**
* @brief  : "motor speed <rpm> [Hz]"
* @param  : values Target in rpm, bandwidth in Hz: 0 = default at a start, unchanged while running.
* @return : Request result.
**/
static int8_t motorDebugSpeed(const long *values) {
    const int8_t lResult = motorRequestSpeed((int32_t)values[0], (int32_t)values[1]);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "speed target %ld rpm, until stop or a trip", values[0]);
    }
    return lResult;
}

/**
* @brief  : "motor pos <deg>"
* @param  : values Target in mechanical degrees.
* @return : Request result.
**/
static int8_t motorDebugPosition(const long *values) {
    const int8_t lResult = motorRequestPosition((int32_t)values[0]);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "position target %ld deg from the start angle, until stop or a trip", values[0]);
    }
    return lResult;
}

/**
* @brief  : "motor limit <mA> [rpm/s]"
* @param  : values Limit of the iq reference in mA, speed ramp in rpm/s.
* @return : Request result.
**/
static int8_t motorDebugLimit(const long *values) {
    return motorRequestSpeedLimit((int32_t)values[0], (int32_t)values[1]);
}

/**
* @brief  : "motor ff on|off"
* @param  : values 1 or 0.
* @return : Request result.
**/
static int8_t motorDebugFeedForward(const long *values) {
    return motorRequestFeedForward(values[0] != 0L);
}

/**
* @brief  : "motor lead on|off"
* @param  : values 1 or 0.
* @return : Request result.
**/
static int8_t motorDebugAngleLead(const long *values) {
    return motorRequestAngleLead(values[0] != 0L);
}

/**
* @brief  : "motor spin <Hz> [mV/Hz]"
* @param  : values Electrical frequency in mHz, V/F slope in mV/Hz.
* @return : Request result.
**/
static int8_t motorDebugSpin(const long *values) {
    const int8_t lResult = motorRequestSpin((int32_t)values[0], (int32_t)values[1]);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "spin requested: %ld electrical mHz, ramp %ld Hz/s, ud %ld mV + %ld mV/Hz",
              values[0], MOTORCTRL_SPIN_RAMP_HZ_S, MOTORCTRL_OPEN_LOOP_UD_MV, values[1]);
    }
    return lResult;
}

/**
* @brief  : "motor if <Hz> [mA]"
* @param  : values Electrical frequency in mHz, current in mA.
* @return : Request result.
**/
static int8_t motorDebugCurrentSpin(const long *values) {
    const int8_t lResult = motorRequestCurrentSpin((int32_t)values[0], (int32_t)values[1]);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "if requested: %ld electrical mHz at %ld mA, align %u ms, then ramp %ld Hz/s",
              values[0], values[1], MOTORCTRL_IF_PRE_MS + MOTORCTRL_IF_SETTLE_MS, MOTORCTRL_SPIN_RAMP_HZ_S);
    }
    return lResult;
}

/**
* @brief  : "motor adc on|off"
* @param  : values 1 or 0.
* @return : Request result.
**/
static int8_t motorDebugAdc(const long *values) {
    return (values[0] != 0L) ? motorCtrlStartSampling() : motorCtrlStopSampling();
}

/**
* @brief  : "motor raw on|off"
* @param  : values 1 or 0.
* @return : Request result.
**/
static int8_t motorDebugRawStream(const long *values) {
    const bool lOn = (values[0] != 0L);
    const int8_t lResult = motorRequestRawStream(lOn);

    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "stream channels: %s", lOn ? MOTORSCOPE_RAW_NAMES : MOTORSCOPE_NAMES);
    }
    return lResult;
}

/**
* @brief  : "motor cap"
* @param  : values Not used.
* @return : Request result.
**/
static int8_t motorDebugCapture(const long *values) {
    const int8_t lResult = motorRequestCapture();

    (void)values;
    if (lResult == MOTORCTRL_OK) {
        LOG_I(gMotorDebugTag, "capture armed, %u pre-trigger samples", MOTORSCOPE_CAPTURE_PRE);
    }
    return lResult;
}

/* clear, align, raw and cap change nothing the status shows at once. */
static const stMotorDebugCommand gMotorDebugCommands[] = {
    /* name     handler                status  arguments      required, accepted, with sign, defaults */
    {"start",  motorDebugStart,       true,  eMOTORDEBUG_ARGS_NONE,   0U, 0U, 0U, {0L}},
    {"stop",   motorDebugStop,        true,  eMOTORDEBUG_ARGS_NONE,   0U, 0U, 0U, {0L}},
    {"clear",  motorDebugClear,       false, eMOTORDEBUG_ARGS_NONE,   0U, 0U, 0U, {0L}},
    {"offset", motorDebugOffset,      true,  eMOTORDEBUG_ARGS_NONE,   0U, 0U, 0U, {0L}},
    {"align",  motorDebugAlign,       false, eMOTORDEBUG_ARGS_NONE,   0U, 0U, 0U, {0L}},
    {"hold",   motorDebugHold,        true,  eMOTORDEBUG_ARGS_WHOLE,  0U, 2U, 1U, {0L, MOTORCTRL_OPEN_LOOP_UD_MV}},
    {"step",   motorDebugVoltageStep, true,  eMOTORDEBUG_ARGS_WHOLE,  2U, 2U, 0U, {0L}},
    {"cur",    motorDebugCurrentStep, true,  eMOTORDEBUG_ARGS_WHOLE,  2U, 3U, 0U, {0L, 0L, MOTORCTRL_CURRENT_BW_HZ}},
    {"iq",     motorDebugIqStep,      true,  eMOTORDEBUG_ARGS_WHOLE,  2U, 3U, 2U, {0L, 0L, MOTORCTRL_CURRENT_BW_HZ}},
    {"aw",     motorDebugAntiWindup,  true,  eMOTORDEBUG_ARGS_SWITCH, 0U, 0U, 0U, {0L}},
    {"torque", motorDebugTorque,      true,  eMOTORDEBUG_ARGS_WHOLE,  1U, 2U, 1U, {0L, MOTORCTRL_CURRENT_BW_HZ}},
    {"speed",  motorDebugSpeed,       true,  eMOTORDEBUG_ARGS_WHOLE,  1U, 2U, 1U, {0L, 0L}},
    {"pos",    motorDebugPosition,    true,  eMOTORDEBUG_ARGS_WHOLE,  1U, 1U, 1U, {0L}},
    {"limit",  motorDebugLimit,       true,  eMOTORDEBUG_ARGS_WHOLE,  1U, 2U, 0U, {0L, MOTORCTRL_SPEED_RAMP_RPM_S}},
    {"ff",     motorDebugFeedForward, true,  eMOTORDEBUG_ARGS_SWITCH, 0U, 0U, 0U, {0L}},
    {"lead",   motorDebugAngleLead,   true,  eMOTORDEBUG_ARGS_SWITCH, 0U, 0U, 0U, {0L}},
    {"spin",   motorDebugSpin,        true,  eMOTORDEBUG_ARGS_MILLI,  1U, 2U, 1U, {0L, MOTORCTRL_SPIN_MV_PER_HZ}},
    {"if",     motorDebugCurrentSpin, true,  eMOTORDEBUG_ARGS_MILLI,  1U, 2U, 1U, {0L, MOTORCTRL_IF_CURRENT_MA}},
    {"adc",    motorDebugAdc,         true,  eMOTORDEBUG_ARGS_SWITCH, 0U, 0U, 0U, {0L}},
    {"raw",    motorDebugRawStream,   false, eMOTORDEBUG_ARGS_SWITCH, 0U, 0U, 0U, {0L}},
    {"cap",    motorDebugCapture,     false, eMOTORDEBUG_ARGS_NONE,   0U, 0U, 0U, {0L}},
};

/**
* @brief  : Tell whether a character is a decimal digit.
* @param  : character Character to test.
* @return : True for '0' to '9'.
**/
static inline bool motorDebugIsDigit(char character) {
    return (character >= '0') && (character <= '9');
}

/**
* @brief  : Parse one whole number.
* @param  : text Start of the number, moved behind it.
* @param  : withSign True to accept a sign.
* @param  : value Result, clamped to the range of long.
* @return : False if there is no digit.
**/
static bool motorDebugParseWhole(const char **text, bool withSign, long *value) {
    const char *const lStart = *text;
    char *lEnd;

    if (!motorDebugIsDigit((withSign && ((*lStart == '-') || (*lStart == '+'))) ? lStart[1] : *lStart)) {
        return false;
    }
    *value = strtol(lStart, &lEnd, MOTORDEBUG_DECIMAL_BASE);
    *text = lEnd;
    return true;
}

/**
* @brief  : Parse one number with up to three decimals, without the floating-point libc parser.
* @param  : text Start of the number, moved behind it.
* @param  : value Result x 1000.
* @return : False if there is no digit, none after the point, or the result does not fit.
**/
static bool motorDebugParseMilli(const char **text, long *value) {
    const char *lText = *text;
    const bool lReverse = (*lText == '-');
    char *lEnd;
    unsigned long lWhole;
    uint32_t lMagnitude;

    if (lReverse || (*lText == '+')) {
        lText++;
    }
    if (!motorDebugIsDigit(*lText)) {
        return false;
    }
    lWhole = strtoul(lText, &lEnd, MOTORDEBUG_DECIMAL_BASE);
    if (lWhole >= ((unsigned long)INT32_MAX / MOTORCTRL_MILLIHZ_PER_HZ)) {
        return false;
    }
    lMagnitude = (uint32_t)lWhole * MOTORCTRL_MILLIHZ_PER_HZ;
    if (*lEnd == '.') {
        uint32_t lScale = MOTORCTRL_MILLIHZ_PER_HZ;

        lEnd++;
        if (!motorDebugIsDigit(*lEnd)) {
            return false;
        }
        while ((lScale > 1U) && motorDebugIsDigit(*lEnd)) {
            lScale /= (uint32_t)MOTORDEBUG_DECIMAL_BASE;
            lMagnitude += (uint32_t)(*lEnd - '0') * lScale;
            lEnd++;
        }
    }
    *value = lReverse ? -(long)lMagnitude : (long)lMagnitude;
    *text = lEnd;
    return true;
}

/**
* @brief  : Parse the arguments of a command as its row says.
* @param  : command Row of the table.
* @param  : text Text after the name: empty, or one space in front of each argument.
* @param  : values Results, MOTORDEBUG_MAX_ARGS entries.
* @return : True if the arguments have the right form. The handler checks the ranges.
**/
static bool motorDebugParse(const stMotorDebugCommand *command, const char *text, long *values) {
    memcpy(values, command->defaults, sizeof(command->defaults));
    if (command->args == eMOTORDEBUG_ARGS_SWITCH) {
        values[0] = (strcmp(text, " on") == 0) ? 1L : 0L;
        return (values[0] != 0L) || (strcmp(text, " off") == 0);
    }
    for (uint32_t lIndex = 0U; lIndex < command->accepted; lIndex++) {
        bool lOk;

        if (*text == '\0') {
            return lIndex >= command->required;
        }
        if (*text != ' ') {
            return false;
        }
        text++;
        if ((command->args == eMOTORDEBUG_ARGS_MILLI) && (lIndex == 0U)) {
            lOk = motorDebugParseMilli(&text, &values[lIndex]);
        } else {
            lOk = motorDebugParseWhole(&text, lIndex < command->withSign, &values[lIndex]);
        }
        if (!lOk) {
            return false;
        }
    }
    return *text == '\0';       /* Nothing may follow the last one */
}

/**
* @brief  : Find a subcommand by name.
* @param  : name Text that starts with the name.
* @param  : length Characters of the name.
* @return : Row of the table, NULL if there is none.
**/
static const stMotorDebugCommand *motorDebugFind(const char *name, size_t length) {
    for (size_t lIndex = 0U; lIndex < (sizeof(gMotorDebugCommands) / sizeof(gMotorDebugCommands[0])); lIndex++) {
        const stMotorDebugCommand *const lCommand = &gMotorDebugCommands[lIndex];

        if ((strlen(lCommand->name) == length) && (strncmp(lCommand->name, name, length) == 0)) {
            return lCommand;
        }
    }
    return NULL;
}

/**
* @brief  : Run "motor" and its subcommands, directly in the background task.
* @param  : arguments Text after "motor ", empty for the status alone.
* @return : Console status.
**/
static int8_t motorDebugConsoleMotor(const char *arguments) {
    const size_t lLength = strcspn(arguments, " ");
    const stMotorDebugCommand *const lCommand = motorDebugFind(arguments, lLength);
    long lValues[MOTORDEBUG_MAX_ARGS];
    int8_t lResult;

    if (arguments[0] == '\0') {
        motorDebugStatus();
        return CONSOLE_STATUS_OK;
    }
    if ((lCommand == NULL) || !motorDebugParse(lCommand, &arguments[lLength], lValues)) {
        return CONSOLE_STATUS_INVALID_ARGUMENT;
    }
    lResult = lCommand->handler(lValues);
    if (lResult == MOTORDEBUG_ERR_USAGE) {
        return CONSOLE_STATUS_INVALID_ARGUMENT;
    }
    if (lResult != MOTORCTRL_OK) {
        motorDebugLogRefusal(arguments, lResult);
        return CONSOLE_STATUS_ERROR;
    }
    if (lCommand->showStatus) {
        motorDebugStatus();
    }
    return CONSOLE_STATUS_OK;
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
