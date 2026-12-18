/************************************************************************************
* @file     : bspadc.c
* @brief    : Phase current and bus voltage sampling: OPAMP1-3 + ADC1/ADC2 dual
*             injected simultaneous, triggered by TIM1 TRGO2 at the counter peak.
* @details  : See bspadc.h. bspAdcInit() configures and calibrates everything and
*             leaves the ADCs enabled but not armed; bspAdcStart() arms the
*             injected trigger. The TIM1 side (CH4 PWM mode 2, CCR4, TRGO2) is set
*             in bspPwmInit().
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bspadc.h"

#include <stddef.h>

#include "bsptick.h"
#include "stm32g4xx.h"
#include "stm32g4xx_ll_adc.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_opamp.h"

/* One analog input pin */
typedef struct {
    GPIO_TypeDef *port;
    uint32_t pin;
} stBspAdcPin;

/* Shared/Docum/hardware.md section 2: OPAMP VINP / VOUT / VINM and the bus divider */
static const stBspAdcPin gBspAdcPins[] = {
    {GPIOA, LL_GPIO_PIN_0},     /* ADC2_IN1   bus voltage */
    {GPIOA, LL_GPIO_PIN_1},     /* OP1_VINP   U */
    {GPIOA, LL_GPIO_PIN_2},     /* OP1_VOUT = ADC1_IN3 */
    {GPIOA, LL_GPIO_PIN_3},     /* OP1_VINM */
    {GPIOA, LL_GPIO_PIN_5},     /* OP2_VINM   V */
    {GPIOA, LL_GPIO_PIN_6},     /* OP2_VOUT = ADC2_IN3 */
    {GPIOA, LL_GPIO_PIN_7},     /* OP2_VINP */
    {GPIOB, LL_GPIO_PIN_0},     /* OP3_VINP   W */
    {GPIOB, LL_GPIO_PIN_1},     /* OP3_VOUT = ADC1_IN12 */
    {GPIOB, LL_GPIO_PIN_2},     /* OP3_VINM */
};

/* VINP0 / VINM0 is PA1/PA3 for OPAMP1, PA7/PA5 for OPAMP2, PB0/PB2 for OPAMP3 */
static OPAMP_TypeDef *const gBspAdcOpamps[] = {OPAMP1, OPAMP2, OPAMP3};

static volatile pfBspAdcHandler gBspAdcHandler = NULL;
static uint8_t gBspAdcReady = 0U;
static uint32_t gBspAdcVddaMv = BSPADC_VDDA_DEFAULT_MV;   /* Measured at init from VREFINT */

/**
* @brief  : Busy-wait on the DWT cycle counter.
* @param  : us Microseconds.
* @return : None
**/
static void bspAdcWaitUs(uint32_t us) {
    uint32_t lStart = bspTickGetCycles();
    uint32_t lCycles = us * (BSPADC_CORE_CLOCK_HZ / BSPTICK_US_PER_S);

    while ((bspTickGetCycles() - lStart) < lCycles) {
    }
}

/**
* @brief  : Put the OPAMP and ADC pins in analog mode.
* @param  : None
* @return : None
**/
static void bspAdcConfigPins(void) {
    uint32_t lIndex;

    for (lIndex = 0U; lIndex < (uint32_t)(sizeof(gBspAdcPins) / sizeof(gBspAdcPins[0])); lIndex++) {
        LL_GPIO_SetPinPull(gBspAdcPins[lIndex].port, gBspAdcPins[lIndex].pin, LL_GPIO_PULL_NO);
        LL_GPIO_SetPinMode(gBspAdcPins[lIndex].port, gBspAdcPins[lIndex].pin, LL_GPIO_MODE_ANALOG);
    }
}

/**
* @brief  : PC6 (was LED3) as push-pull output, idle high.
* @param  : None
* @return : None
**/
static void bspAdcConfigDebugPin(void) {
    LL_GPIO_SetOutputPin(GPIOC, LL_GPIO_PIN_6);
    LL_GPIO_SetPinOutputType(GPIOC, LL_GPIO_PIN_6, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinSpeed(GPIOC, LL_GPIO_PIN_6, LL_GPIO_SPEED_FREQ_VERY_HIGH);
    LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_6, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_6, LL_GPIO_MODE_OUTPUT);
}

/**
* @brief  : OPAMP1-3 standalone, inputs and output on pins, factory trimming.
* @param  : None
* @return : None
**/
static void bspAdcConfigOpamps(void) {
    uint32_t lIndex;

    for (lIndex = 0U; lIndex < (uint32_t)(sizeof(gBspAdcOpamps) / sizeof(gBspAdcOpamps[0])); lIndex++) {
        OPAMP_TypeDef *lOpamp = gBspAdcOpamps[lIndex];

        LL_OPAMP_Disable(lOpamp);
        LL_OPAMP_SetMode(lOpamp, LL_OPAMP_MODE_FUNCTIONAL);
        LL_OPAMP_SetFunctionalMode(lOpamp, LL_OPAMP_MODE_STANDALONE);
        LL_OPAMP_SetInputNonInverting(lOpamp, LL_OPAMP_INPUT_NONINVERT_IO0);
        LL_OPAMP_SetInputInverting(lOpamp, LL_OPAMP_INPUT_INVERT_IO0);
        /* Normal speed: the signal swings tens of mV around VDDA/2, slew rate is not the limit */
        LL_OPAMP_SetPowerMode(lOpamp, LL_OPAMP_POWERMODE_NORMALSPEED);
        LL_OPAMP_SetInternalOutput(lOpamp, LL_OPAMP_INTERNAL_OUTPUT_DISABLED);
        LL_OPAMP_SetTrimmingMode(lOpamp, LL_OPAMP_TRIMMING_FACTORY);
        LL_OPAMP_Enable(lOpamp);
    }
}

/**
* @brief  : Wake one ADC, calibrate it (single-ended) and set the sampling times.
* @param  : adc ADC1 or ADC2.
* @return : BSPADC_OK or BSPADC_ERR_CALIB.
* @note   : ADC disabled on entry.
**/
static int8_t bspAdcCalibrate(ADC_TypeDef *adc) {
    uint32_t lStart;

    LL_ADC_DisableDeepPowerDown(adc);
    LL_ADC_EnableInternalRegulator(adc);
    bspAdcWaitUs(BSPADC_REGULATOR_WAIT_US);

    LL_ADC_StartCalibration(adc, LL_ADC_SINGLE_ENDED);
    lStart = bspTickGetCycles();
    while (LL_ADC_IsCalibrationOnGoing(adc) != 0U) {
        if ((bspTickGetCycles() - lStart) > (BSPADC_TIMEOUT_US * (BSPADC_CORE_CLOCK_HZ / BSPTICK_US_PER_S))) {
            return BSPADC_ERR_CALIB;
        }
    }
    /* ADEN may be set only 4 ADC clocks after the end of the calibration */
    lStart = bspTickGetCycles();
    while ((bspTickGetCycles() - lStart) < BSPADC_CALIB_TO_ENABLE_CYCLES) {
    }
    return BSPADC_OK;
}

/**
* @brief  : Enable one ADC and wait for ADRDY.
* @param  : adc ADC1 or ADC2.
* @return : BSPADC_OK or BSPADC_ERR_READY.
**/
static int8_t bspAdcEnable(ADC_TypeDef *adc) {
    uint32_t lStart;

    LL_ADC_ClearFlag_ADRDY(adc);
    LL_ADC_Enable(adc);
    lStart = bspTickGetCycles();
    while (LL_ADC_IsActiveFlag_ADRDY(adc) == 0U) {
        if ((bspTickGetCycles() - lStart) > (BSPADC_TIMEOUT_US * (BSPADC_CORE_CLOCK_HZ / BSPTICK_US_PER_S))) {
            return BSPADC_ERR_READY;
        }
    }
    LL_ADC_ClearFlag_ADRDY(adc);
    return BSPADC_OK;
}

/**
* @brief  : Measure VDDA with ADC1: average VREFINT_SAMPLES conversions of VREFINT.
* @param  : None
* @return : BSPADC_OK, or BSPADC_ERR_VREFINT on a timeout or an implausible result.
* @note   : Init only: ADC1 enabled, injected trigger not armed, VREFEN set at least
*           LL_ADC_DELAY_VREFINT_STAB_US earlier. Uses the regular group with a software
*           start; the injected sampling does not use the regular group.
*           VREFINT_CAL is the factory reading of VREFINT at VDDA = VREFINT_CAL_VREF (3000 mV).
**/
static int8_t bspAdcMeasureVdda(void) {
    const uint32_t lTimeoutCycles = BSPADC_TIMEOUT_US * (BSPADC_CORE_CLOCK_HZ / BSPTICK_US_PER_S);
    uint32_t lSum = 0U;
    uint32_t lIndex;
    uint32_t lVddaMv;

    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
    LL_ADC_REG_SetContinuousMode(ADC1, LL_ADC_REG_CONV_SINGLE);
    LL_ADC_REG_SetOverrun(ADC1, LL_ADC_REG_OVR_DATA_OVERWRITTEN);
    LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_VREFINT);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_VREFINT, LL_ADC_SAMPLINGTIME_247CYCLES_5);

    for (lIndex = 0U; lIndex < BSPADC_VREFINT_SAMPLES; lIndex++) {
        uint32_t lStart;

        LL_ADC_ClearFlag_EOC(ADC1);
        LL_ADC_REG_StartConversion(ADC1);
        lStart = bspTickGetCycles();
        while (LL_ADC_IsActiveFlag_EOC(ADC1) == 0U) {
            if ((bspTickGetCycles() - lStart) > lTimeoutCycles) {
                return BSPADC_ERR_VREFINT;
            }
        }
        lSum += LL_ADC_REG_ReadConversionData12(ADC1);   /* Reading clears EOC */
    }
    if (lSum == 0U) {
        return BSPADC_ERR_VREFINT;
    }
    /* VDDA = 3000 mV x CAL / (sum / N), rounded; max 3000 x 4095 x 16 = 2.0e8 fits uint32 */
    lVddaMv = ((VREFINT_CAL_VREF * (uint32_t)(*VREFINT_CAL_ADDR) * BSPADC_VREFINT_SAMPLES) + (lSum / 2U)) / lSum;
    if ((lVddaMv < BSPADC_VDDA_MIN_MV) || (lVddaMv > BSPADC_VDDA_MAX_MV)) {
        return BSPADC_ERR_VREFINT;
    }
    gBspAdcVddaMv = lVddaMv;
    return BSPADC_OK;
}

/**
* @brief  : Configure OPAMP1-3, ADC1/ADC2 and the interrupt; does not arm the trigger.
* @param  : None
* @return : BSPADC_OK, or a negative BSPADC_ERR_* code.
* @note   : Main-loop context, once at boot after bspClockInit(), bspTickInit()
*             and bspPwmInit(). The OPAMPs run from here on, so the offset can be
*             measured as soon as bspAdcStart() is called with MOE = 0.
**/
int8_t bspAdcInit(void) {
    int8_t lRet;

    gBspAdcReady = 0U;
    if (SystemCoreClock != BSPADC_CORE_CLOCK_HZ) {
        return BSPADC_ERR_CLOCK;
    }

    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB |
                             LL_AHB2_GRP1_PERIPH_GPIOC | LL_AHB2_GRP1_PERIPH_ADC12);
    /* The OPAMPs are clocked with SYSCFG */
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);

    bspAdcConfigPins();
    bspAdcConfigDebugPin();
    bspAdcConfigOpamps();

    /* Common settings need both ADCs disabled */
    LL_ADC_SetCommonClock(ADC12_COMMON, LL_ADC_CLOCK_SYNC_PCLK_DIV4);
    LL_ADC_SetMultimode(ADC12_COMMON, LL_ADC_MULTI_DUAL_INJ_SIMULT);
    /* VREFINT for the VDDA measurement; it settles during calibration (12 us max) */
    LL_ADC_SetCommonPathInternalCh(ADC12_COMMON, LL_ADC_PATH_INTERNAL_VREFINT);

    lRet = bspAdcCalibrate(ADC1);
    if (lRet == BSPADC_OK) {
        lRet = bspAdcCalibrate(ADC2);
    }
    if (lRet != BSPADC_OK) {
        return lRet;
    }

    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_3, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_12, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_3, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_1, LL_ADC_SAMPLINGTIME_12CYCLES_5);

    /* No context queue: JSQR stays as written and every trigger runs the same sequence */
    LL_ADC_INJ_SetQueueMode(ADC1, LL_ADC_INJ_QUEUE_DISABLE);
    LL_ADC_INJ_SetQueueMode(ADC2, LL_ADC_INJ_QUEUE_DISABLE);

    lRet = bspAdcEnable(ADC1);
    if (lRet == BSPADC_OK) {
        lRet = bspAdcEnable(ADC2);
    }
    if (lRet != BSPADC_OK) {
        return lRet;
    }

    bspAdcWaitUs(LL_ADC_DELAY_VREFINT_STAB_US);
    lRet = bspAdcMeasureVdda();
    if (lRet != BSPADC_OK) {
        return lRet;
    }

    /* Both sequences have 2 ranks, so the two ADCs finish together. In dual mode
       the slave (ADC2) uses the master's trigger; its own trigger field is set
       the same for clarity. Ranks 3 and 4 are unused. */
    LL_ADC_INJ_ConfigQueueContext(ADC1, LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2, LL_ADC_INJ_TRIG_EXT_RISING,
                                  LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS,
                                  LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_12, LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_3);
    LL_ADC_INJ_ConfigQueueContext(ADC2, LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2, LL_ADC_INJ_TRIG_EXT_RISING,
                                  LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS,
                                  LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_1, LL_ADC_CHANNEL_3, LL_ADC_CHANNEL_3);

    LL_ADC_ClearFlag_JEOS(ADC1);
    LL_ADC_EnableIT_JEOS(ADC1);
    NVIC_SetPriority(ADC1_2_IRQn, BSPADC_IRQ_PRIORITY);
    NVIC_EnableIRQ(ADC1_2_IRQn);

    gBspAdcReady = 1U;
    return BSPADC_OK;
}

/**
* @brief  : Register the function called at the end of each injected sequence.
* @param  : handler Function called from the ADC1_2 interrupt, or NULL to remove.
* @return : None
* @note   : Main-loop context, with sampling stopped.
**/
void bspAdcSetHandler(pfBspAdcHandler handler) {
    gBspAdcHandler = handler;
}

/**
* @brief  : Arm the injected trigger: from the next TIM1 peak on, one sequence per period.
* @param  : None
* @return : BSPADC_OK, BSPADC_ERR_STATE before a successful bspAdcInit(), or
*             BSPADC_ERR_HANDLER if no handler is registered.
* @note   : Main-loop context. In dual mode only the master (ADC1) is started.
**/
int8_t bspAdcStart(void) {
    if (gBspAdcReady == 0U) {
        return BSPADC_ERR_STATE;
    }
    if (gBspAdcHandler == NULL) {
        return BSPADC_ERR_HANDLER;
    }
    LL_ADC_ClearFlag_JEOS(ADC1);
    LL_ADC_INJ_StartConversion(ADC1);
    return BSPADC_OK;
}

/**
* @brief  : Disarm the trigger; a sequence already running finishes first.
* @param  : None
* @return : BSPADC_OK, or BSPADC_ERR_STOP if JADSTP is still set after BSPADC_TIMEOUT_US.
* @note   : Main-loop context.
**/
int8_t bspAdcStop(void) {
    const uint32_t lTimeoutCycles = BSPADC_TIMEOUT_US * (BSPADC_CORE_CLOCK_HZ / BSPTICK_US_PER_S);
    uint32_t lStart;

    if (LL_ADC_INJ_IsConversionOngoing(ADC1) != 0U) {
        LL_ADC_INJ_StopConversion(ADC1);
        lStart = bspTickGetCycles();
        while (LL_ADC_INJ_IsStopConversionOngoing(ADC1) != 0U) {
            if ((uint32_t)(bspTickGetCycles() - lStart) >= lTimeoutCycles) {
                return BSPADC_ERR_STOP;
            }
        }
    }
    return BSPADC_OK;
}

/**
* @brief  : Whether the injected trigger is armed.
* @param  : None
* @return : 1 if sampling runs, 0 otherwise.
* @note   : Any context.
**/
uint8_t bspAdcIsRunning(void) {
    return (LL_ADC_INJ_IsConversionOngoing(ADC1) != 0U) ? 1U : 0U;
}

/**
* @brief  : Read the four results of the last injected sequence.
* @param  : raw Destination.
* @return : None
* @note   : Call from the handler; the data registers are overwritten at the next peak.
**/
void bspAdcReadRaw(stBspAdcRaw *raw) {
    raw->u = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_1);
    raw->v = LL_ADC_INJ_ReadConversionData12(ADC2, LL_ADC_INJ_RANK_1);
    raw->w = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_2);
    raw->vbus = LL_ADC_INJ_ReadConversionData12(ADC2, LL_ADC_INJ_RANK_2);
}

/**
* @brief  : VDDA measured from VREFINT at init.
* @param  : None
* @return : VDDA in mV; BSPADC_VDDA_DEFAULT_MV before a successful bspAdcInit().
* @note   : Any context. The ADC full scale is VDDA: volts = counts x VDDA / 4096.
**/
uint32_t bspAdcGetVddaMv(void) {
    return gBspAdcVddaMv;
}

/**
* @brief  : PC6 low (handler entry marker for the scope).
* @param  : None
* @return : None
**/
void bspAdcDebugPinLow(void) {
    LL_GPIO_ResetOutputPin(GPIOC, LL_GPIO_PIN_6);
}

/**
* @brief  : PC6 high (handler exit marker for the scope).
* @param  : None
* @return : None
**/
void bspAdcDebugPinHigh(void) {
    LL_GPIO_SetOutputPin(GPIOC, LL_GPIO_PIN_6);
}

/**
* @brief  : ADC1/ADC2 interrupt: end of the injected sequence of ADC1 (master).
* @param  : None
* @return : None
**/
void ADC1_2_IRQHandler(void) {
    if (LL_ADC_IsActiveFlag_JEOS(ADC1) != 0U) {
        /* Clear first: the write needs a few cycles to reach the peripheral */
        LL_ADC_ClearFlag_JEOS(ADC1);
        if (gBspAdcHandler != NULL) {
            gBspAdcHandler();
        }
    }
}

/**************************End of file********************************/
