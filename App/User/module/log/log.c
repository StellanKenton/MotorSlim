/************************************************************************************
* @file     : log.c
* @brief    : Leveled log output (core).
* @details  : Builds one line in a static buffer and writes it through the port.
*             Lines longer than LOG_LINE_MAX are truncated but always end in "\r\n".
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "log.h"

#include <stdarg.h>
#include <stddef.h>

#include "logfmt.h"
#include "portlog.h"

static char gLogLine[LOG_LINE_MAX];
static uint8_t gLogReady = 0U;
static const char gLogLevelChar[] = { 'N', 'E', 'W', 'I', 'D' };

/**
* @brief  : Initialize the log port.
* @param  : None
* @return : LOG_OK on success, the port's negative status on failure.
* @note   : Main-loop context, once at boot. Independent of the core clock.
**/
int8_t logInit(void) {
    int8_t lRet = portLogInit();

    if (lRet != PORTLOG_OK) {
        return lRet;
    }
    gLogReady = 1U;
    return LOG_OK;
}

/**
* @brief  : Format and output one log line. Use the LOG_* macros instead.
* @param  : level LOG_LEVEL_ERROR..LOG_LEVEL_DEBUG.
* @param  : tag   Module tag, lower case.
* @param  : fmt   printf-style format, no %f.
* @return : LOG_OK on success, negative error code on failure.
* @note   : Main-loop context only.
**/
int8_t logPrint(uint8_t level, const char *tag, const char *fmt, ...) {
    va_list lArgs;
    uint32_t lNow;
    uint32_t lUsed;

    if (gLogReady == 0U) {
        return LOG_ERR_NOT_READY;
    }
    if ((level == LOG_LEVEL_NONE) || (level > LOG_LEVEL_DEBUG) || (tag == NULL) || (fmt == NULL)) {
        return LOG_ERR_PARAM;
    }

    /* Both calls truncate to fit and return the length written (< LOG_BODY_MAX) */
    lNow = portLogGetTickMs();
    lUsed = logFmtSnprintf(gLogLine, LOG_BODY_MAX, "[%5lu.%03lu] %c/%s: ", lNow / 1000U, lNow % 1000U, gLogLevelChar[level], tag);

    va_start(lArgs, fmt);
    lUsed += logFmtVsnprintf(&gLogLine[lUsed], LOG_BODY_MAX - lUsed, fmt, lArgs);
    va_end(lArgs);

    gLogLine[lUsed] = '\r';
    gLogLine[lUsed + 1U] = '\n';
    return portLogWrite(gLogLine, lUsed + 2U);
}

/**************************End of file********************************/
