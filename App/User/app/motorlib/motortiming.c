/************************************************************************************
* @file     : motortiming.c
* @brief    : Duration and start time of the ADC JEOS handler (S1 step 6).
* @details  : The trigger is the counter peak (CNT = ARR); after it TIM1 counts
*             down, so ARR - CNT is the time since the peak in TIM1 counts. TIM1 and
*             the core both run at 170 MHz: one count is one core cycle (5.9 ns).
*             Ownership: JEOS writes; the main loop snapshots and resets with IRQs
*             masked, so no run is counted twice or lost.
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motortiming.h"

#include "stm32g4xx.h"

#include "bsppwm.h"
#include "bsptick.h"
#include "log.h"

static const char *const gMotorTimingTag = "motortiming";
static const stMotorTiming gMotorTimingEmpty = {.entryMin = UINT32_MAX};
static volatile stMotorTiming gMotorTiming = {.entryMin = UINT32_MAX};

/**
* @brief  : Record the duration of this handler run and where in the period it started.
* @param  : start    DWT cycle count read first in the handler.
* @param  : tim1Cnt  TIM1->CNT read at handler start.
* @param  : tim1Down Non-zero if TIM1 was counting down at handler start.
* @return : None
* @note   : JEOS only, called last: it ends the timed span. Counting up at entry
*           means the start came after the valley: counted as late.
**/
void motorTimingRecord(uint32_t start, uint32_t tim1Cnt, uint32_t tim1Down) {
    const uint32_t lCycles = (uint32_t)(bspTickGetCycles() - start);

    gMotorTiming.runs++;
    gMotorTiming.cycSum += lCycles;
    if (lCycles > gMotorTiming.cycMax) {
        gMotorTiming.cycMax = lCycles;
    }
    if (tim1Down == 0U) {
        gMotorTiming.entryLate++;
        return;
    }
    const uint32_t lEntry = BSPPWM_ARR - tim1Cnt;

    if (lEntry < gMotorTiming.entryMin) {
        gMotorTiming.entryMin = lEntry;
    }
    if (lEntry > gMotorTiming.entryMax) {
        gMotorTiming.entryMax = lEntry;
    }
}

/**
* @brief  : Record how long after the peak this beat wrote its duties.
* @param  : tim1Cnt  TIM1->CNT read right after the write.
* @param  : tim1Down Non-zero if TIM1 was counting down then.
* @return : None
* @note   : JEOS only. The valley, 25 us after the peak, loads the duties. A write after it
*           takes effect one period later and is counted as late.
**/
void motorTimingRecordWrite(uint32_t tim1Cnt, uint32_t tim1Down) {
    if (tim1Down == 0U) {
        gMotorTiming.writeLate++;
        return;
    }
    const uint32_t lWrite = BSPPWM_ARR - tim1Cnt;

    if (lWrite > gMotorTiming.writeMax) {
        gMotorTiming.writeMax = lWrite;
    }
}

/**
* @brief  : Convert a cycle count to microseconds with two decimals.
* @param  : cycles  Number of clock cycles.
* @param  : clockHz Clock that counted them.
* @return : Whole microseconds and hundredths.
**/
static stMotorTimingUs motorTimingToUs(uint32_t cycles, uint32_t clockHz) {
    const uint32_t lCyclesPerUs = clockHz / MOTORTIMING_HZ_PER_MHZ;
    const uint64_t lHundredths = (lCyclesPerUs != 0U) ?
                                 (((uint64_t)cycles * MOTORTIMING_US_FRAC_SCALE) / lCyclesPerUs) : 0U;
    const stMotorTimingUs lUs = {
        (unsigned long)(lHundredths / MOTORTIMING_US_FRAC_SCALE),
        (unsigned long)(lHundredths % MOTORTIMING_US_FRAC_SCALE)
    };

    return lUs;
}

/**
* @brief  : Print the handler timing since the last call, then restart it.
* @param  : None
* @return : None
* @note   : Main loop only.
**/
void motorTimingPrint(void) {
    const uint32_t lPrimask = __get_PRIMASK();
    stMotorTiming lSnap;

    __disable_irq();
    lSnap = gMotorTiming;
    gMotorTiming = gMotorTimingEmpty;
    __set_PRIMASK(lPrimask);

    if (lSnap.runs == 0U) {
        LOG_I(gMotorTimingTag, "isr timing: no runs since the last report");
        return;
    }
    const stMotorTimingUs lAvg = motorTimingToUs((uint32_t)(lSnap.cycSum / lSnap.runs), SystemCoreClock);
    const stMotorTimingUs lMax = motorTimingToUs(lSnap.cycMax, SystemCoreClock);

    LOG_I(gMotorTimingTag, "isr time avg %lu.%02lu us max %lu.%02lu us over %lu runs",
          lAvg.whole, lAvg.frac, lMax.whole, lMax.frac, (unsigned long)lSnap.runs);
    if ((lSnap.writeMax != 0U) || (lSnap.writeLate != 0U)) {
        const stMotorTimingUs lWrite = motorTimingToUs(lSnap.writeMax, BSPPWM_TIMER_CLOCK_HZ);

        LOG_I(gMotorTimingTag, "duty written after peak max %lu.%02lu us, late %lu",
              lWrite.whole, lWrite.frac, (unsigned long)lSnap.writeLate);
    }
    if (lSnap.entryMin > lSnap.entryMax) {
        LOG_I(gMotorTimingTag, "isr start after peak: none while counting down, late %lu",
              (unsigned long)lSnap.entryLate);
        return;
    }
    const stMotorTimingUs lEntryMin = motorTimingToUs(lSnap.entryMin, BSPPWM_TIMER_CLOCK_HZ);
    const stMotorTimingUs lEntryMax = motorTimingToUs(lSnap.entryMax, BSPPWM_TIMER_CLOCK_HZ);

    LOG_I(gMotorTimingTag, "isr start after peak min %lu.%02lu us max %lu.%02lu us, late %lu",
          lEntryMin.whole, lEntryMin.frac, lEntryMax.whole, lEntryMax.frac,
          (unsigned long)lSnap.entryLate);
}

/**************************End of file********************************/
