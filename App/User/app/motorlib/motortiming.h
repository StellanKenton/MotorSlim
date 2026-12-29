/************************************************************************************
* @file     : motortiming.h
* @brief    : Duration and start time of the ADC JEOS handler (S1 step 6).
* @details  : The handler records each run; "motor" prints and restarts the
*             statistics.
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORTIMING_H
#define MOTORTIMING_H

#include <stdint.h>

#define MOTORTIMING_HZ_PER_MHZ        1000000U
#define MOTORTIMING_US_FRAC_SCALE     100U      /* Print times in us with 2 decimals */

/* Statistics since the last print. Times in core cycles, start and duty write in TIM1 counts. */
typedef struct {
    uint32_t runs;
    uint64_t cycSum;
    uint32_t cycMax;
    uint32_t entryMin;      /* Earliest start after the peak */
    uint32_t entryMax;      /* Latest start after the peak */
    uint32_t entryLate;     /* Starts with TIM1 counting up: more than half a period late */
    uint32_t writeMax;      /* Latest duty write after the peak */
    uint32_t writeLate;     /* Duty writes after the valley: they take effect one period later */
} stMotorTiming;

/* A time in microseconds with two decimals, for LOG_* without %f. */
typedef struct {
    unsigned long whole;
    unsigned long frac;
} stMotorTimingUs;

#ifdef __cplusplus
extern "C" {
#endif

void motorTimingRecord(uint32_t start, uint32_t tim1Cnt, uint32_t tim1Down);   /* JEOS, last */
void motorTimingRecordWrite(uint32_t tim1Cnt, uint32_t tim1Down);              /* JEOS, right after the duty write */
void motorTimingPrint(void);    /* Main loop */

#ifdef __cplusplus
}
#endif

#endif /* MOTORTIMING_H */
/**************************End of file********************************/
