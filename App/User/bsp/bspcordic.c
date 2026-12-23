/************************************************************************************
* @file     : bspcordic.c
* @brief    : Sine and cosine from the CORDIC co-processor.
* @details  : Cosine function in q1.31: one write, two reads (cosine, then sine).
*             24 iterations, residual error up to 1.9e-6 (AN5325).
* @author   : Stellan
* @date     : 2026-12-23
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bspcordic.h"

#include <stddef.h>
#include <stdint.h>

#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_cordic.h"

/**
* @brief  : Clock the CORDIC and select sine and cosine of one angle.
* @param  : None
* @return : None
* @note   : Main loop, once. The modulus input stays at its reset value of 1.
**/
void bspCordicInit(void) {
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_CORDIC);
    LL_CORDIC_Config(CORDIC, LL_CORDIC_FUNCTION_COSINE, LL_CORDIC_PRECISION_6CYCLES, LL_CORDIC_SCALE_0,
                     LL_CORDIC_NBWRITE_1, LL_CORDIC_NBREAD_2, LL_CORDIC_INSIZE_32BITS, LL_CORDIC_OUTSIZE_32BITS);
}

/**
* @brief  : Sine and cosine of one angle.
* @param  : theta  Angle in rad, |theta| < 4 pi.
* @param  : sine   Result.
* @param  : cosine Result.
* @return : None
* @note   : Control interrupt only. The first read stalls the bus for the few cycles
*           the calculation takes, so there is no flag to poll and no endless wait.
**/
void bspCordicSinCos(float theta, float *sine, float *cosine) {
    if ((sine == NULL) || (cosine == NULL)) {
        return;
    }
    LL_CORDIC_WriteData(CORDIC, (uint32_t)(int32_t)(theta * BSPCORDIC_COUNTS_PER_RAD) << BSPCORDIC_SPARE_BITS);
    *cosine = (float)(int32_t)LL_CORDIC_ReadData(CORDIC) * BSPCORDIC_Q31_TO_FLOAT;
    *sine = (float)(int32_t)LL_CORDIC_ReadData(CORDIC) * BSPCORDIC_Q31_TO_FLOAT;
}

/**************************End of file********************************/
