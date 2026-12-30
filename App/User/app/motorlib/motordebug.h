/************************************************************************************
* @file     : motordebug.h
* @brief    : "motor" console command for bring-up of the motor drive.
* @details  : Main-loop commands for protected startup, stop, fault recovery,
*             ADC sampling, offset calibration and scope capture. A new one is a handler
*             and a row in gMotorDebugCommands.
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORDEBUG_H
#define MOTORDEBUG_H

#include <stdbool.h>
#include <stdint.h>

#define MOTORDEBUG_OK                   1

#define MOTORDEBUG_ERR_PWM              (-20)
#define MOTORDEBUG_ERR_ADC              (-21)
#define MOTORDEBUG_ERR_CONSOLE          (-22)
#define MOTORDEBUG_ERR_USAGE            (-32)   /* From a handler: argument the command does not take */

#define MOTORDEBUG_HOLD_DEG_LIMIT       360L
#define MOTORDEBUG_RAD_PER_DEG          0.0174532925f
#define MOTORDEBUG_DECIMAL_BASE         10
#define MOTORDEBUG_MAX_ARGS             3U

/* What may follow the name of a subcommand. */
typedef enum {
    eMOTORDEBUG_ARGS_NONE = 0,
    eMOTORDEBUG_ARGS_SWITCH,            /* "on" or "off": values[0] is 1 or 0 */
    eMOTORDEBUG_ARGS_WHOLE,             /* Whole numbers */
    eMOTORDEBUG_ARGS_MILLI              /* The first one with up to three decimals, passed on x 1000 */
} eMotorDebugArgs;

typedef struct {
    const char *name;
    int8_t (*handler)(const long *values);      /* Returns MOTORCTRL_OK, a MOTORCTRL_ERR_* or MOTORSCOPE_ERR_* code or MOTORDEBUG_ERR_USAGE */
    bool showStatus;                    /* Print the motor state after success */
    eMotorDebugArgs args;
    uint8_t required;                   /* Numbers that must be there */
    uint8_t accepted;                   /* Numbers at most */
    uint8_t withSign;                   /* The first ones may have a sign */
    long defaults[MOTORDEBUG_MAX_ARGS]; /* Of the numbers left out */
} stMotorDebugCommand;

typedef struct {
    int8_t code;
    const char *text;
} stMotorDebugReason;

#ifdef __cplusplus
extern "C" {
#endif

int8_t motorDebugInit(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORDEBUG_H */
/**************************End of file********************************/
