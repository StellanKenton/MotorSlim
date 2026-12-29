/************************************************************************************
* @file     : focpos.h
* @brief    : Trapezoid planner and position controller of the FOC position loop.
* @details  : Ported from foclearn sim/pos_loop.py, one call per new angle (1 ms).
*             All angles are mechanical and in rad, counted over several turns without
*             a wrap; all speeds are mechanical and in rad/s. Both are positive in the
*             direction a positive iq accelerates the rotor; the caller converts
*             degrees, rpm and the encoder direction. Pure computation, no logging, no
*             global state and no chip header, so the same file is also built on the PC
*             for SIL. An instance has a single owner: once the loop runs, only one
*             context may touch it.
* @author   : Stellan
* @date     : 2026-12-29
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef FOCPOS_H
#define FOCPOS_H

#include <stdint.h>

#include "focspeed.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOCPOS_OK                       1
#define FOCPOS_ERR_NULL                 (-1)    /* NULL pointer */
#define FOCPOS_ERR_PARAM                (-2)    /* NaN or infinite input, parameter out of range */

/* The target may jump, the plan stays continuous. The owner sets the last three. */
typedef struct {
    float position;     /* Planned angle (rad) */
    float velocity;     /* Planned speed (rad/s) */
    float maxSpeed;     /* Largest planned speed (rad/s), above 0 */
    float maxStep;      /* Largest speed change in one call (rad/s), above 0: acceleration times period */
    float period;       /* Time between two calls (s), above 0 */
} stFocPlanner;

/* The owner sets the planner limits, the speed loop, kPos and maxCommand, then calls focPosStart(). */
typedef struct {
    stFocPlanner planner;
    stFocSpeed speed;   /* Its ramp must be much faster than the planner */
    float kPos;         /* Position gain (1/s), 0 or above */
    float maxCommand;   /* Limit of the speed command (rad/s), above 0; more than maxSpeed of the planner,
                           the rest is for catching up */
} stFocPos;

int8_t focPlannerStart(stFocPlanner *planner, float position, float velocity);
int8_t focPlannerStep(stFocPlanner *planner, float target);
int8_t focPosStart(stFocPos *pos, float measPos, float measSpeed);
int8_t focPosStep(stFocPos *pos, float target, float measPos, float measSpeed, float *iqRef);

#ifdef __cplusplus
}
#endif

#endif /* FOCPOS_H */
/**************************End of file********************************/
