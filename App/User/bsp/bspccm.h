/************************************************************************************
* @file     : bspccm.h
* @brief    : Load the control interrupt code into CCM SRAM.
* @details  : CCM SRAM runs code without flash wait states. stm32g431cb.ld lists the
*             functions that live there.
* @author   : Stellan
* @date     : 2026-12-23
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPCCM_H
#define BSPCCM_H

#ifdef __cplusplus
extern "C" {
#endif

/* First call in main(): functions placed in CCM are garbage before it. */
void bspCcmInit(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPCCM_H */
/**************************End of file********************************/
