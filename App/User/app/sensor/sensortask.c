/************************************************************************************
* @file     : sensortask.c
* @brief    : Sensor acquisition.
* @details  : Reads the AS5600 position sensor and the slow analog channels (bus
*             voltage, temperature), filters them and publishes the values to the
*             other tasks. Phase currents for the 20 kHz current loop are sampled in
*             the ADC interrupt, not here.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "sensortask.h"

/**
* @brief  : Prepare the sensor task before it is registered.
* @param  : None
* @return : SENSORTASK_OK on success, negative error code on failure.
* @note   : Main-loop context, once at boot.
**/
int8_t sensorTaskInit(void) {
    return SENSORTASK_OK;
}

/**
* @brief  : sensor task body, runs every SENSORTASK_PERIOD_MS.
* @param  : None
* @return : None
* @note   : Main-loop context only; must return quickly and never block.
**/
void sensorTaskRun(void) {
    /* Not implemented yet: AS5600 read, slow analog channels, filtering. */
}

/**************************End of file********************************/
