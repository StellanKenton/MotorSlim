/************************************************************************************
* @file     : motorctrl.h
* @brief    : Motor control core.
* @details  : Phase current sampling handler and the control loop that runs in
*             the ADC JEOS interrupt (S1 step 3 onwards).
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORCTRL_H
#define MOTORCTRL_H

#include "bspadc.h"

#define MOTORCTRL_PHASE_COUNT         3U        /* U, V, W */
#define MOTORCTRL_STATS_SAMPLE_COUNT  1024U     /* Samples for offset and noise, 51.2 ms at 20 kHz */

#ifdef __cplusplus
extern "C" {
#endif


void motorCtrlInit(void);               /* Register the JEOS handler */
stBspAdcRaw motorCtrlGetRaw(void);     /* Latest raw sample, for display */
/* Main-loop offset measurement API. Start only with MOE clear. */
void motorCtrlStartAdcStats(void);
void motorCtrlCancelAdcStats(void);
void motorCtrlReportAdcStats(void);
void motorCtrlPrintAdcStats(void);
void motorCtrlPrintTiming(void);        /* Handler timing since the last call (S1 step 6) */

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTRL_H */
/**************************End of file********************************/
