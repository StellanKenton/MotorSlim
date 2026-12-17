/************************************************************************************
* @file     : motordebug.c
* @brief    : "motor" console command for bring-up of the motor drive.
* @details  : "motor" prints the PWM settings and state; "motor pwm on" sets
*             50 / 25 / 75 % and MOE; "motor pwm off" clears MOE; "motor pwm a b c"
*             sets duties only with ADC stopped; "motor adc on|off" arms or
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
#include "scope.h"

static const char *const gMotorDebugTag = "motor";
static const uint32_t gMotorDebugTestDuty[MOTORDEBUG_PHASES] = {
    (uint32_t)(MOTORCTRL_TEST_DUTY_U * MOTORDEBUG_PERCENT),
    (uint32_t)(MOTORCTRL_TEST_DUTY_V * MOTORDEBUG_PERCENT),
    (uint32_t)(MOTORCTRL_TEST_DUTY_W * MOTORDEBUG_PERCENT)
};
static uint32_t gMotorDebugDuty[MOTORDEBUG_PHASES] = {0U, 0U, 0U};   /* Last duties set, percent */

/**
* @brief  : Set the three percent duties from the main loop with ADC stopped.
* @param  : duty Validated U/V/W percentages.
* @return : None
**/
static void motorDebugApplyDuty(const uint32_t duty[MOTORDEBUG_PHASES]) {
    memcpy(gMotorDebugDuty, duty, sizeof(gMotorDebugDuty));
    bspPwmSetDuty((float)gMotorDebugDuty[0] / (float)MOTORDEBUG_PERCENT,
                  (float)gMotorDebugDuty[1] / (float)MOTORDEBUG_PERCENT,
                  (float)gMotorDebugDuty[2] / (float)MOTORDEBUG_PERCENT);
}

/**
* @brief  : Hand CCR1-3 over to JEOS without switching a live custom PWM pattern.
* @param  : None
* @return : CONSOLE_STATUS_OK or CONSOLE_STATUS_ERROR.
* @note   : Main loop only. Preload the test duties before arming so "pwm on"
*           can enable MOE even if the first JEOS has not arrived yet.
**/
static int8_t motorDebugStartAdc(void) {
    int8_t lRet;

    if (bspAdcIsRunning() != 0U) {
        return CONSOLE_STATUS_OK;
    }
    if (bspPwmIsOutputEnabled() != 0U) {
        if (memcmp(gMotorDebugDuty, gMotorDebugTestDuty, sizeof(gMotorDebugDuty)) != 0) {
            LOG_W(gMotorDebugTag, "custom PWM active: use motor pwm off before starting ADC");
            return CONSOLE_STATUS_ERROR;
        }
    } else {
        motorDebugApplyDuty(gMotorDebugTestDuty);
    }
    lRet = bspAdcStart();
    if (lRet != BSPADC_OK) {
        LOG_E(gMotorDebugTag, "adc not started (%d)", lRet);
        return CONSOLE_STATUS_ERROR;
    }
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Print frequency, dead time, MOE, duties and the latest ADC sample.
* @param  : None
* @return : CONSOLE_STATUS_OK
**/
static int8_t motorDebugStatus(void) {
    stMotorCtrlSample lSample;

    LOG_I(gMotorDebugTag, "pwm %lu Hz, ARR %lu, DTG %lu (%lu ns), MOE %s, duty %lu/%lu/%lu %%, adc %s",
          (unsigned long)BSPPWM_PERIOD_HZ, (unsigned long)BSPPWM_ARR, (unsigned long)BSPPWM_DTG,
          (unsigned long)BSPPWM_DEAD_TIME_NS, (bspPwmIsOutputEnabled() != 0U) ? "on" : "off",
          (unsigned long)gMotorDebugDuty[0], (unsigned long)gMotorDebugDuty[1], (unsigned long)gMotorDebugDuty[2],
          (bspAdcIsRunning() != 0U) ? "on" : "off");
    /* Publish any just-completed batch before taking the current snapshot. */
    motorCtrlPrintAdcStats();
    lSample = motorCtrlGetSample();
    LOG_I(gMotorDebugTag, "adc raw U=%u V=%u W=%u VBUS=%u, VDDA %lu mV",
          (unsigned int)lSample.raw.u, (unsigned int)lSample.raw.v,
          (unsigned int)lSample.raw.w, (unsigned int)lSample.raw.vbus,
          (unsigned long)bspAdcGetVddaMv());
    if (lSample.currentValid) {
        LOG_I(gMotorDebugTag, "current U=%ld V=%ld W=%ld mA",
              (long)(lSample.current.a * MOTORDEBUG_MA_PER_A),
              (long)(lSample.current.b * MOTORDEBUG_MA_PER_A),
              (long)(lSample.current.c * MOTORDEBUG_MA_PER_A));
    }
    motorCtrlPrintTiming();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Parse "a b c", three duties in percent, 0..100.
* @param  : text Arguments after "pwm ".
* @return : CONSOLE_STATUS_OK, INVALID_ARGUMENT for bad input or ERROR while sampling.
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
    if (bspAdcIsRunning() != 0U) {
        LOG_W(gMotorDebugTag, "ADC owns PWM duties: use motor adc off before setting duties");
        return CONSOLE_STATUS_ERROR;
    }
    motorDebugApplyDuty(lDuty);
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
    if (motorDebugStartAdc() != CONSOLE_STATUS_OK) {
        return CONSOLE_STATUS_ERROR;
    }
    motorCtrlStartAdcStats();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "motor [pwm on|off|a b c | adc on|off | offset]".
* @param  : arguments Text after the command name.
* @return : Console status for the selected operation.
**/
static int8_t motorDebugConsoleMotor(const char *arguments) {
    int8_t lRet = CONSOLE_STATUS_OK;

    if (strcmp(arguments, "pwm on") == 0) {
        if (bspAdcIsRunning() == 0U) {
            motorDebugApplyDuty(gMotorDebugTestDuty);
        }
        motorCtrlCancelAdcStats();
        bspPwmOutputEnable();
        LOG_W(gMotorDebugTag, "outputs on: no motor and no bus voltage for this test");
    } else if (strcmp(arguments, "pwm off") == 0) {
        bspPwmOutputDisable();
    } else if (strcmp(arguments, "adc on") == 0) {
        lRet = motorDebugStartAdc();
    } else if (strcmp(arguments, "adc off") == 0) {
        motorCtrlCancelAdcStats();
        bspAdcStop();
        motorCtrlResetScope();
    } else if (strcmp(arguments, "cap") == 0) {
        lRet = motorCtrlRequestCapture();
        if (lRet == SCOPE_ERR_BUSY) {
            LOG_W(gMotorDebugTag, "capture or upload in progress");
            return CONSOLE_STATUS_ERROR;
        }
        if (lRet != SCOPE_OK) {
            LOG_W(gMotorDebugTag, "capture unavailable (%d): requires ADC on and motor scope", lRet);
            return CONSOLE_STATUS_ERROR;
        }
        LOG_I(gMotorDebugTag, "capture armed, %u pre-trigger samples", MOTORCTRL_CAPTURE_PRE);
        return CONSOLE_STATUS_OK;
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
    "motor", "Motor drive: [pwm on | pwm off | pwm <a%> <b%> <c%> | adc on | adc off | offset | cap]", motorDebugConsoleMotor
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
