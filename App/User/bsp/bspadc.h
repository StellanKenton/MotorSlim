/************************************************************************************
* @file     : bspadc.h
* @brief    : Phase current and bus voltage sampling: OPAMP1-3 + ADC1/ADC2 dual
*             injected simultaneous, triggered by TIM1 TRGO2 at the counter peak.
* @details  : Settings decided in FOC stage S1 step 3 (reasons in the S1 notes):
*             OPAMP1-3 standalone (external gain 22/3, bias VDDA/2), outputs on
*             their VOUT pins, which are also the ADC inputs. ADC clock HCLK/4 =
*             42.5 MHz synchronous (fixed latency to the TIM1 trigger), 12.5-cycle
*             sampling (294 ns, OPAMP output needs >= 200 ns; the slow channel
*             IN12 allows 470 ohm at 12.5 cycles). Trigger TIM1_TRGO2 (OC4REF,
*             CCR4 = ARR - 1) on the rising edge, so sampling starts at the peak
*             where every low side is on. Sequence:
*               rank 1: ADC1_IN3  PA2 phase U  | ADC2_IN3 PA6 phase V   (same instant)
*               rank 2: ADC1_IN12 PB1 phase W  | ADC2_IN1 PA0 bus voltage (588 ns later)
*             End of the injected sequence (JEOS of ADC1) calls the registered
*             handler at priority 0. PC6 is a debug output for that handler.
*             At init ADC1 also converts VREFINT (regular group, software start)
*             to measure VDDA, the ADC reference; bspAdcGetVddaMv() returns it.
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPADC_H
#define BSPADC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSPADC_OK                       1
#define BSPADC_ERR_CLOCK                (-1)    /* Core clock is not BSPADC_CORE_CLOCK_HZ */
#define BSPADC_ERR_CALIB                (-2)    /* Calibration did not finish in time */
#define BSPADC_ERR_READY                (-3)    /* ADRDY did not come in time */
#define BSPADC_ERR_HANDLER              (-4)    /* bspAdcStart() without a handler */
#define BSPADC_ERR_STATE                (-5)    /* bspAdcInit() not done or failed */
#define BSPADC_ERR_VREFINT              (-6)    /* VREFINT conversion timed out, or VDDA out of range */
#define BSPADC_ERR_STOP                 (-7)    /* JADSTP did not clear in time */

/* ADC clock = HCLK / 4: 170 MHz / 4 = 42.5 MHz (datasheet limit 52 MHz) */
#define BSPADC_CORE_CLOCK_HZ            170000000U
#define BSPADC_CLOCK_HZ                 42500000U

#define BSPADC_IRQ_PRIORITY             0U      /* Above TIM6 (1) and the RTT lock (2) */
#define BSPADC_REGULATOR_WAIT_US        20U     /* tADCVREG_STUP */
#define BSPADC_TIMEOUT_US               1000U   /* Calibration, ADRDY and stop */
#define BSPADC_CALIB_TO_ENABLE_CYCLES   (4U * (BSPADC_CORE_CLOCK_HZ / BSPADC_CLOCK_HZ))   /* 4 ADC clocks */

/* VDDA from VREFINT at init: VDDA = 3.0 V x VREFINT_CAL / VREFINT_DATA. VDDA moves with how
   the board is powered (3.44 V with the J-Link supplying it, 3.27 V without), so it is
   measured instead of assumed. Sampling 247.5 cycles = 5.8 us (DS12589 table 20: >= 4 us). */
#define BSPADC_VREFINT_SAMPLES          16U     /* Conversions averaged, 6.1 us each */
#define BSPADC_VDDA_MIN_MV              3000U   /* Plausible range for a 3.3 V rail */
#define BSPADC_VDDA_MAX_MV              3600U   /* VDDA absolute operating maximum */
#define BSPADC_VDDA_DEFAULT_MV          3300U   /* Until bspAdcInit() has measured it */

/* Raw 12-bit results of one PWM period */
typedef struct {
    uint16_t u;     /* ADC1 rank 1, PA2 */
    uint16_t v;     /* ADC2 rank 1, PA6 */
    uint16_t w;     /* ADC1 rank 2, PB1 */
    uint16_t vbus;  /* ADC2 rank 2, PA0 */
} stBspAdcRaw;

/* Called from the ADC1_2 interrupt at the end of each injected sequence (20 kHz) */
typedef void (*pfBspAdcHandler)(void);

int8_t bspAdcInit(void);
void bspAdcSetHandler(pfBspAdcHandler handler);
int8_t bspAdcStart(void);
int8_t bspAdcStop(void);
uint8_t bspAdcIsRunning(void);
void bspAdcReadRaw(stBspAdcRaw *raw);
uint32_t bspAdcGetVddaMv(void);
void bspAdcDebugPinLow(void);
void bspAdcDebugPinHigh(void);
void ADC1_2_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPADC_H */
/**************************End of file********************************/
