/************************************************************************************
* @file     : bspbutton.c
* @brief    : Active-high SW1 input on PC10.
* @details  : The board provides an external pull-down. Debounce in the main loop.
* @author   : Stellan
* @date     : 2026-12-17
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bspbutton.h"

#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_gpio.h"

/**
* @brief  : Configure SW1 as an input with the board pull-down.
* @param  : None
* @return : None
**/
void bspButtonInit(void) {
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOC);
    LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_10, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_10, LL_GPIO_MODE_INPUT);
}

/**
* @brief  : Read the raw SW1 level.
* @param  : None
* @return : True while PC10 is high.
**/
bool bspButtonSw1Pressed(void) {
    return LL_GPIO_IsInputPinSet(GPIOC, LL_GPIO_PIN_10) != 0U;
}

/**************************End of file********************************/
