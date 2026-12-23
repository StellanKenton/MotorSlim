/************************************************************************************
* @file     : bspccm.c
* @brief    : Load the control interrupt code into CCM SRAM.
* @details  : The vendor startup file only copies .data and clears .bss, and Firmware/
*             stays unmodified, so the two CCM sections are prepared here.
* @author   : Stellan
* @date     : 2026-12-23
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bspccm.h"

#include <stdint.h>

#include "stm32g4xx.h"

/* From stm32g431cb.ld, all 4-byte aligned */
extern const uint32_t _siccmtext[];     /* Load address in flash */
extern uint32_t _sccmtext[];
extern uint32_t _eccmtext[];
extern uint32_t _sccmbss[];
extern uint32_t _eccmbss[];

/**
* @brief  : Copy the CCM code from flash and clear the CCM variables.
* @param  : None
* @return : None
* @note   : Main-loop context, once, before any interrupt is enabled.
**/
void bspCcmInit(void) {
    const uint32_t *lFrom = _siccmtext;
    uint32_t *lTo;

    for (lTo = _sccmtext; lTo < _eccmtext; lTo++) {
        *lTo = *lFrom;
        lFrom++;
    }
    for (lTo = _sccmbss; lTo < _eccmbss; lTo++) {
        *lTo = 0U;
    }
    __DSB();    /* Finish the writes, then refetch: nothing stale runs from CCM */
    __ISB();
}

/**************************End of file********************************/
