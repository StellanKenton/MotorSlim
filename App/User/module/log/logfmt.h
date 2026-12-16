/************************************************************************************
* @file     : logfmt.h
* @brief    : Minimal printf-style formatter for the log core.
* @details  : Replaces newlib snprintf, which links malloc/sbrk and stdio state.
*             Supported: %d %i %u %x %X %c %s %p %%, flags '-' '0', width,
*             length 'l' 'h' 'z' (all 32-bit). Precision is parsed and ignored.
*             Not supported: %f %e %g %ll %n; formatting stops there with "<?>".
*             Reentrant: no static state, usable from any context.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef LOGFMT_H
#define LOGFMT_H

#include <stdarg.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Longest 32-bit number text: 10 decimal digits, or "0x" plus 8 hex digits */
#define LOGFMT_NUM_MAX                  12U
/* Field width cap, keeps a bad format from flooding the line */
#define LOGFMT_WIDTH_MAX                64U
#define LOGFMT_PRECISION_MAX            0xFFFFU
/* Longest %s argument scanned when no precision is given, in byte */
#define LOGFMT_STRING_MAX               0xFFFFU
#define LOGFMT_POINTER_DIGITS           8U
#define LOGFMT_UNSUPPORTED_TEXT         "<?>"
#define LOGFMT_NULL_TEXT                "(null)"

typedef struct {
    char *buf;
    uint32_t size;
    uint32_t pos;
} stLogFmtOut;

typedef struct {
    uint8_t leftAlign;
    uint8_t zeroPad;
    uint8_t isLong;
    uint8_t hasPrecision;
    uint32_t width;
    uint32_t precision;
} stLogFmtSpec;

uint32_t logFmtVsnprintf(char *buf, uint32_t size, const char *fmt, va_list args);
/* format attribute: compiler checks arguments against the format string */
uint32_t logFmtSnprintf(char *buf, uint32_t size, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

#ifdef __cplusplus
}
#endif

#endif /* LOGFMT_H */
/**************************End of file********************************/
