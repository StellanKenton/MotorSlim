/************************************************************************************
* @file     : motordebug.c
* @brief    : "motor" console command for bring-up of the motor drive.
* @details  : "motor" prints the PWM settings and state; "motor pwm on" sets
*             50 / 25 / 75 % and MOE; "motor pwm off" clears MOE; "motor pwm a b c"
*             sets duties in percent without touching MOE; "motor adc on|off" arms or
*             disarms the current sampling (needs a handler registered with
*             bspAdcSetHandler()); "motor offset" measures offset with MOE off.
*             Main-loop context only.
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motordebug.h"

#include <stdlib.h>
#include <string.h>

#include "bspadc.h"
#include "bsppwm.h"
#include "console.h"
#include "log.h"
#include "motorctrl.h"

static const char *const gMotorDebugTag = "motor";
static uint32_t gMotorDebugDuty[MOTORDEBUG_PHASES] = {0U, 0U, 0U};   /* Last duties set, percent */

/**
* @brief  : Write the stored percent duties to the PWM.
* @param  : None
* @return : None
**/
static void motorDebugApplyDuty(void) {
    bspPwmSetDuty((float)gMotorDebugDuty[0] / (float)MOTORDEBUG_PERCENT,
                  (float)gMotorDebugDuty[1] / (float)MOTORDEBUG_PERCENT,
                  (float)gMotorDebugDuty[2] / (float)MOTORDEBUG_PERCENT);
}

/**
* @brief  : Print frequency, dead time, MOE and duties.
* @param  : None
* @return : CONSOLE_STATUS_OK
**/
static int8_t motorDebugStatus(void) {
    stBspAdcRaw lRaw = motorCtrlGetRaw();

    LOG_I(gMotorDebugTag, "pwm %lu Hz, ARR %lu, DTG %lu (%lu ns), MOE %s, duty %lu/%lu/%lu %%, adc %s",
          (unsigned long)BSPPWM_PERIOD_HZ, (unsigned long)BSPPWM_ARR, (unsigned long)BSPPWM_DTG,
          (unsigned long)BSPPWM_DEAD_TIME_NS, (bspPwmIsOutputEnabled() != 0U) ? "on" : "off",
          (unsigned long)gMotorDebugDuty[0], (unsigned long)gMotorDebugDuty[1], (unsigned long)gMotorDebugDuty[2],
          (bspAdcIsRunning() != 0U) ? "on" : "off");
    LOG_I(gMotorDebugTag, "adc raw U=%u V=%u W=%u VBUS=%u, VDDA %lu mV",
          (unsigned int)lRaw.u, (unsigned int)lRaw.v, (unsigned int)lRaw.w, (unsigned int)lRaw.vbus,
          (unsigned long)bspAdcGetVddaMv());
    motorCtrlPrintAdcStats();
    motorCtrlPrintTiming();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Parse "a b c", three duties in percent, 0..100.
* @param  : text Arguments after "pwm ".
* @return : CONSOLE_STATUS_OK, or CONSOLE_STATUS_INVALID_ARGUMENT (duties unchanged).
**/
static int8_t motorDebugParseDuty(const char *text) {
    uint32_t lDuty[MOTORDEBUG_PHASES];
    uint32_t lIndex;
    char *lEnd;

    for (lIndex = 0U; lIndex < MOTORDEBUG_PHASES; lIndex++) {
        unsigned long lValue = strtoul(text, &lEnd, MOTORDEBUG_DECIMAL_BASE);

        if ((lEnd == text) || (lValue > MOTORDEBUG_PERCENT)) {
            return CONSOLE_STATUS_INVALID_ARGUMENT;
        }
        lDuty[lIndex] = (uint32_t)lValue;
        text = lEnd;
    }
    if (*text != '\0') {
        return CONSOLE_STATUS_INVALID_ARGUMENT;
    }
    memcpy(gMotorDebugDuty, lDuty, sizeof(gMotorDebugDuty));
    motorDebugApplyDuty();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Start a fresh offset measurement with PWM outputs disabled.
* @param  : None
* @return : CONSOLE_STATUS_OK or CONSOLE_STATUS_ERROR.
**/
static int8_t motorDebugStartOffset(void) {
    if (bspPwmIsOutputEnabled() != 0U) {
        LOG_W(gMotorDebugTag, "offset requires MOE off; use motor pwm off");
        return CONSOLE_STATUS_ERROR;
    }
    if (bspAdcIsRunning() == 0U) {
        int8_t lRet = bspAdcStart();

        if (lRet != BSPADC_OK) {
            LOG_E(gMotorDebugTag, "offset: adc not started (%d)", lRet);
            return CONSOLE_STATUS_ERROR;
        }
    }
    motorCtrlStartAdcStats();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "motor [pwm on|off|a b c | adc on|off | offset]".
* @param  : arguments Text after the command name.
* @return : CONSOLE_STATUS_OK, or CONSOLE_STATUS_INVALID_ARGUMENT.
**/
static int8_t motorDebugConsoleMotor(const char *arguments) {
    int8_t lRet = CONSOLE_STATUS_OK;

    if (strcmp(arguments, "pwm on") == 0) {
        gMotorDebugDuty[0] = MOTORDEBUG_TEST_DUTY_A;
        gMotorDebugDuty[1] = MOTORDEBUG_TEST_DUTY_B;
        gMotorDebugDuty[2] = MOTORDEBUG_TEST_DUTY_C;
        motorDebugApplyDuty();
        motorCtrlCancelAdcStats();
        bspPwmOutputEnable();
        LOG_W(gMotorDebugTag, "outputs on: no motor and no bus voltage for this test");
    } else if (strcmp(arguments, "pwm off") == 0) {
        bspPwmOutputDisable();
    } else if (strcmp(arguments, "adc on") == 0) {
        int8_t lAdcRet = bspAdcStart();

        if (lAdcRet != BSPADC_OK) {
            LOG_E(gMotorDebugTag, "adc not started (%d)%s", lAdcRet,
                  (lAdcRet == BSPADC_ERR_HANDLER) ? ": register a handler with bspAdcSetHandler()" : "");
        }
    } else if (strcmp(arguments, "adc off") == 0) {
        motorCtrlCancelAdcStats();
        bspAdcStop();
    } else if (strcmp(arguments, "offset") == 0) {
        lRet = motorDebugStartOffset();
    } else if (strncmp(arguments, MOTORDEBUG_PWM_PREFIX, MOTORDEBUG_PWM_PREFIX_LEN) == 0) {
        lRet = motorDebugParseDuty(&arguments[MOTORDEBUG_PWM_PREFIX_LEN]);
    } else if (arguments[0] != '\0') {
        lRet = CONSOLE_STATUS_INVALID_ARGUMENT;
    } else {
        /* Status only */
    }
    if (lRet == CONSOLE_STATUS_OK) {
        (void)motorDebugStatus();
    }
    return lRet;
}

static const stConsoleCommand gMotorDebugConsoleCommand = {
    "motor", "Motor drive: [pwm on | pwm off | pwm <a%> <b%> <c%> | adc on | adc off | offset]", motorDebugConsoleMotor
};

/**
* @brief  : Initialize the PWM (outputs off) and the ADC (not armed), register "motor".
* @param  : None
* @return : MOTORDEBUG_OK, or the PWM / ADC / console status on failure.
* @note   : Main-loop context, once at boot, after the clock is at 170 MHz.
**/
int8_t motorDebugInit(void) {
    int8_t lRet = bspPwmInit();

    if (lRet != BSPPWM_OK) {
        return lRet;
    }
    /* After the PWM: the ADC trigger comes from TIM1 */
    lRet = bspAdcInit();
    if (lRet != BSPADC_OK) {
        return lRet;
    }
    LOG_I(gMotorDebugTag, "VDDA %lu mV (from VREFINT)", (unsigned long)bspAdcGetVddaMv());
#if CONSOLE_ENABLE
    return consoleRegisterCommand(&gMotorDebugConsoleCommand);
#else
    return MOTORDEBUG_OK;
#endif
}

/**************************End of file********************************/
