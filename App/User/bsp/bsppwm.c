/************************************************************************************
* @file     : bsppwm.c
* @brief    : TIM1 three-phase complementary PWM for the FD6288T gate driver.
* @details  : Settings decided in FOC stage S1 step 2 (reasons in the S1 notes):
*             ARR 4250 center-aligned mode 1 (20 kHz); CHx and CHxN active high
*             (FD6288T outputs follow their inputs); dead time DTG 34 (200 ns);
*             idle level of all six outputs low with OSSI = 1 (every FET off when
*             MOE = 0); CCR preload, so a new duty takes effect at the next update
*             event. TIM1 is frozen and its outputs disabled while the core is
*             halted by the debugger. CH4 has no pin: it only makes the ADC
*             trigger (OC4REF on TRGO2, rising one count before the peak).
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bsppwm.h"

#include <stddef.h>
#include "stm32g4xx.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_system.h"
#include "stm32g4xx_ll_tim.h"

static const uint32_t gBspPwmChannels[] = {LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2, LL_TIM_CHANNEL_CH3};
static const uint32_t gBspPwmChannelsN[] = {LL_TIM_CHANNEL_CH1N, LL_TIM_CHANNEL_CH2N, LL_TIM_CHANNEL_CH3N};

/* Shared/Docum/hardware.md section 2; AF numbers from DS12589 Rev 6 table 13 */
static const stBspPwmPin gBspPwmPins[] = {
    {GPIOA, LL_GPIO_PIN_8, LL_GPIO_AF_6},   /* TIM1_CH1  -> HIN1 */
    {GPIOA, LL_GPIO_PIN_9, LL_GPIO_AF_6},   /* TIM1_CH2  -> HIN2 */
    {GPIOA, LL_GPIO_PIN_10, LL_GPIO_AF_6},  /* TIM1_CH3  -> HIN3 */
    {GPIOB, LL_GPIO_PIN_13, LL_GPIO_AF_6},  /* TIM1_CH1N -> LIN1 */
    {GPIOB, LL_GPIO_PIN_14, LL_GPIO_AF_6},  /* TIM1_CH2N -> LIN2 */
    {GPIOB, LL_GPIO_PIN_15, LL_GPIO_AF_4},  /* TIM1_CH3N -> LIN3, AF4 on this pin */
};

/**
* @brief  : Clamp a duty to [0, 1] and convert it to a compare value.
* @param  : duty Duty, 0 = high side always off, 1 = high side always on.
* @return : Compare value 0..BSPPWM_ARR.
**/
static uint32_t bspPwmDutyToCompare(float duty) {
    if (!(duty > BSPPWM_DUTY_MIN)) {
        /* Also catches NaN */
        return 0U;
    }
    if (duty >= BSPPWM_DUTY_MAX) {
        return BSPPWM_ARR;
    }
    return (uint32_t)((duty * (float)BSPPWM_ARR) + BSPPWM_ROUND_HALF);
}

/**
* @brief  : Configure one channel pair: PWM mode 1, preload, active high, idle low.
* @param  : channel  LL_TIM_CHANNEL_CHx.
* @param  : channelN LL_TIM_CHANNEL_CHxN of the same pair.
* @return : None
**/
static void bspPwmConfigChannel(uint32_t channel, uint32_t channelN) {
    /* PWM mode 1: OCxREF high while CNT < CCRx, so at the counter peak every high
       side is off and every low side is on (the current-sampling window) */
    LL_TIM_OC_SetMode(TIM1, channel, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_EnablePreload(TIM1, channel);
    LL_TIM_OC_SetPolarity(TIM1, channel, LL_TIM_OCPOLARITY_HIGH);
    LL_TIM_OC_SetPolarity(TIM1, channelN, LL_TIM_OCPOLARITY_HIGH);
    LL_TIM_OC_SetIdleState(TIM1, channel, LL_TIM_OCIDLESTATE_LOW);
    LL_TIM_OC_SetIdleState(TIM1, channelN, LL_TIM_OCIDLESTATE_LOW);
}

/**
* @brief  : Hand the six driver inputs to TIM1.
* @param  : None
* @return : None
* @note   : Called after TIM1 is configured with MOE = 0, so each pin drives its
*             idle level (low) the moment it switches to alternate function.
**/
static void bspPwmConfigPins(void) {
    uint32_t lIndex;

    for (lIndex = 0U; lIndex < (uint32_t)(sizeof(gBspPwmPins) / sizeof(gBspPwmPins[0])); lIndex++) {
        const stBspPwmPin *lPin = &gBspPwmPins[lIndex];

        LL_GPIO_SetAFPin_8_15(lPin->port, lPin->pin, lPin->alternate);
        LL_GPIO_SetPinSpeed(lPin->port, lPin->pin, LL_GPIO_SPEED_FREQ_HIGH);
        LL_GPIO_SetPinOutputType(lPin->port, lPin->pin, LL_GPIO_OUTPUT_PUSHPULL);
        LL_GPIO_SetPinPull(lPin->port, lPin->pin, LL_GPIO_PULL_NO);
        /* Mode last: until here the pin floats and the driver's input pull-down keeps the FET off */
        LL_GPIO_SetPinMode(lPin->port, lPin->pin, LL_GPIO_MODE_ALTERNATE);
    }
}

/**
* @brief  : Configure TIM1 and the six pins, start the counter with outputs off.
* @param  : None
* @return : BSPPWM_OK, or BSPPWM_ERR_CLOCK if the core does not run at
*             BSPPWM_TIMER_CLOCK_HZ (the PWM would have the wrong frequency and
*             dead time); TIM1 and the pins are left untouched then.
* @note   : Main-loop context, once at boot after bspClockInit(). Duty starts at 0.
**/
int8_t bspPwmInit(void) {
    uint32_t lIndex;

    if (SystemCoreClock != BSPPWM_TIMER_CLOCK_HZ) {
        return BSPPWM_ERR_CLOCK;
    }

    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);
    /* A breakpoint stops the counter and disables the outputs as if MOE were cleared */
    LL_DBGMCU_APB2_GRP1_FreezePeriph(LL_DBGMCU_APB2_GRP1_TIM1_STOP);

    LL_TIM_DisableCounter(TIM1);
    LL_TIM_DisableAllOutputs(TIM1);
    LL_TIM_SetPrescaler(TIM1, 0U);
    /* CENTER_DOWN = CMS 01 = center-aligned mode 1 (compare flags while counting down) */
    LL_TIM_SetCounterMode(TIM1, LL_TIM_COUNTERMODE_CENTER_DOWN);
    LL_TIM_SetClockDivision(TIM1, LL_TIM_CLOCKDIVISION_DIV1);
    LL_TIM_SetAutoReload(TIM1, BSPPWM_ARR);
    LL_TIM_EnableARRPreload(TIM1);
    LL_TIM_SetRepetitionCounter(TIM1, BSPPWM_REPETITION);

    for (lIndex = 0U; lIndex < (uint32_t)(sizeof(gBspPwmChannels) / sizeof(gBspPwmChannels[0])); lIndex++) {
        bspPwmConfigChannel(gBspPwmChannels[lIndex], gBspPwmChannelsN[lIndex]);
    }
    LL_TIM_OC_SetCompareCH1(TIM1, 0U);
    LL_TIM_OC_SetCompareCH2(TIM1, 0U);
    LL_TIM_OC_SetCompareCH3(TIM1, 0U);

    /* ADC trigger: PWM mode 2 makes OC4REF high while CNT >= CCR4 counting up, so it
       rises at CCR4 = ARR - 1, one count before the peak (the CMS mode only moves
       the CC4IF flag, not OC4REF). TRGO2 = OC4REF: one rising edge per period. */
    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_PWM2);
    LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH4);
    LL_TIM_OC_SetCompareCH4(TIM1, BSPPWM_ADC_TRIGGER_COMPARE);
    LL_TIM_SetTriggerOutput2(TIM1, LL_TIM_TRGO2_OC4);

    /* OSSI: with MOE = 0 the outputs are driven to their idle level (low), not
       released; OSSR: same for a disabled channel while MOE = 1 */
    LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);
    LL_TIM_OC_SetDeadTime(TIM1, BSPPWM_DTG);

    /* Load ARR, RCR and CCR preloads, then start; MOE stays 0 */
    LL_TIM_GenerateEvent_UPDATE(TIM1);
    LL_TIM_ClearFlag_UPDATE(TIM1);
    LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
                                  LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
                                  LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N |
                                  LL_TIM_CHANNEL_CH4);   /* CH4: PA11 is not set to TIM1 AF, no pin output */
    LL_TIM_SetCounter(TIM1, 0U);
    LL_TIM_EnableCounter(TIM1);

    bspPwmConfigPins();
    return BSPPWM_OK;
}

/**
* @brief  : Set the three phase duties.
* @param  : da Phase U duty, 0..1 (values outside are clamped).
* @param  : db Phase V duty, 0..1.
* @param  : dc Phase W duty, 0..1.
* @return : None
* @note   : Any context. Takes effect at the next update event (peak or valley);
*             matches the output of focMathSvpwm(). Pulses shorter than the dead
*             time disappear.
**/
void bspPwmSetDuty(float da, float db, float dc) {
    LL_TIM_OC_SetCompareCH1(TIM1, bspPwmDutyToCompare(da));
    LL_TIM_OC_SetCompareCH2(TIM1, bspPwmDutyToCompare(db));
    LL_TIM_OC_SetCompareCH3(TIM1, bspPwmDutyToCompare(dc));
}

/**
* @brief  : Snapshot all three programmed compares as rounded percentages.
* @param  : duty Destination for U, V and W.
* @return : None
* @note   : Main loop only. JEOS must not update CCRs midway through the copy.
**/
void bspPwmGetDutyPercent(uint32_t duty[BSPPWM_PHASE_COUNT]) {
    uint32_t lPrimask = __get_PRIMASK();

    if (duty == NULL) {
        return;
    }
    __disable_irq();
    duty[0] = LL_TIM_OC_GetCompareCH1(TIM1);
    duty[1] = LL_TIM_OC_GetCompareCH2(TIM1);
    duty[2] = LL_TIM_OC_GetCompareCH3(TIM1);
    __set_PRIMASK(lPrimask);
    for (uint32_t lIndex = 0U; lIndex < BSPPWM_PHASE_COUNT; lIndex++) {
        duty[lIndex] = (duty[lIndex] * BSPPWM_PERCENT + BSPPWM_ARR / 2U) / BSPPWM_ARR;
    }
}

/**
* @brief  : Set MOE: the six pins follow the PWM.
* @param  : None
* @return : None
* @note   : Main-loop context. Bootstrap capacitors must be charged before the
*             high sides can switch (S1 step 8, CHARGE state).
**/
void bspPwmOutputEnable(void) {
    LL_TIM_EnableAllOutputs(TIM1);
}

/**
* @brief  : Clear MOE: the six pins go to their idle level (all FETs off).
* @param  : None
* @return : None
* @note   : Any context, including fault handling in an interrupt.
**/
void bspPwmOutputDisable(void) {
    LL_TIM_DisableAllOutputs(TIM1);
}

/**
* @brief  : Whether MOE is set.
* @param  : None
* @return : 1 if the outputs follow the PWM, 0 if they sit at the idle level.
* @note   : Any context.
**/
uint8_t bspPwmIsOutputEnabled(void) {
    return (LL_TIM_IsEnabledAllOutputs(TIM1) != 0U) ? 1U : 0U;
}

/**************************End of file********************************/
