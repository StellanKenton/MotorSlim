/************************************************************************************
* @file     : bsptick.h
* @brief    : 1 ms system tick on SysTick and DWT cycle counter.
* @details  : Provides the millisecond time base used by every timeout in the app,
*             and a core cycle counter for measuring short execution times.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPTICK_H
#define BSPTICK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSPTICK_RATE_HZ                 1000U
#define BSPTICK_US_PER_S                1000000U
#define BSPTICK_IRQ_PRIORITY            15U     /* Lowest: never delays the control loop */

#define BSPTICK_OK                      1
#define BSPTICK_ERR_PARAM               (-1)

int8_t bspTickInit(uint32_t coreClockHz);
uint32_t bspTickGetMs(void);
uint32_t bspTickGetCycles(void);
uint32_t bspTickCyclesToUs(uint32_t cycles);
void SysTick_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPTICK_H */
/**************************End of file********************************/
