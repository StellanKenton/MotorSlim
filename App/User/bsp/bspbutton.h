/************************************************************************************
* @file     : bspbutton.h
* @brief    : Active-high SW1 input on PC10.
* @details  : The board provides an external pull-down. Debounce in the main loop.
* @author   : Stellan
* @date     : 2026-12-17
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPBUTTON_H
#define BSPBUTTON_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void bspButtonInit(void);
bool bspButtonSw1Pressed(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPBUTTON_H */
/**************************End of file********************************/
