/************************************************************************************
* @file     : main.h
* @brief    : App entry point.
* @details  : Types of the boot-time task table in main.c.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>

#include "taskmanager.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Every task init returns this on success (the shared int8_t convention); negative = not started */
#define MAIN_TASK_INIT_OK               1

typedef int8_t (*pfMainTaskInit)(void);

typedef struct {
    const char *name;
    pfMainTaskInit init;
    pfTaskManagerEntry entry;
    uint32_t periodMs;
} stMainTask;

#ifdef __cplusplus
}
#endif

#endif /* MAIN_H */
/**************************End of file********************************/
