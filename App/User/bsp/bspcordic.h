/************************************************************************************
* @file     : bspcordic.h
* @brief    : Sine and cosine from the CORDIC co-processor.
* @details  : One owner only: the control interrupt. A second user would swap results
*             with it, because a new angle queues behind an unread result.
* @author   : Stellan
* @date     : 2026-12-23
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPCORDIC_H
#define BSPCORDIC_H

#ifdef __cplusplus
extern "C" {
#endif

/* The input is the angle / pi in q1.31, and 32-bit wrap-around is one full turn.
   Convert with 2 bits to spare, then shift them out: valid for |theta| < 4 pi. */
#define BSPCORDIC_SPARE_BITS            2U
#define BSPCORDIC_COUNTS_PER_RAD        170891318.9f        /* 2^29 / pi */
#define BSPCORDIC_Q31_TO_FLOAT          4.656612873e-10f    /* 2^-31 */

/* Main loop, once, before the ADC interrupt starts */
void bspCordicInit(void);
/* Control interrupt only (or the main loop while the ADC is stopped) */
void bspCordicSinCos(float theta, float *sine, float *cosine);

#ifdef __cplusplus
}
#endif

#endif /* BSPCORDIC_H */
/**************************End of file********************************/
