/************************************************************************************
* @file     : logfmt.c
* @brief    : Minimal printf-style formatter for the log core.
* @details  : Output is always NUL-terminated and silently truncated to fit.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "logfmt.h"

#include <stddef.h>

static const char gLogFmtDigitsLower[] = "0123456789abcdef";
static const char gLogFmtDigitsUpper[] = "0123456789ABCDEF";

static void logFmtPutChar(stLogFmtOut *out, char ch) {
    if ((out->pos + 1U) < out->size) {
        out->buf[out->pos] = ch;
        out->pos++;
    }
}

static void logFmtPutRepeat(stLogFmtOut *out, char ch, uint32_t count) {
    uint32_t lIndex;

    for (lIndex = 0U; lIndex < count; lIndex++) {
        logFmtPutChar(out, ch);
    }
}

/**
* @brief  : Emit one field with sign, padding and alignment.
* @param  : out  Output cursor.
* @param  : spec Parsed flags and width.
* @param  : sign '-' or '\0' for none.
* @param  : text Field text, not NUL-terminated.
* @param  : len  Text length in byte.
* @return : None
**/
static void logFmtPutField(stLogFmtOut *out, const stLogFmtSpec *spec, char sign, const char *text, uint32_t len) {
    uint32_t lTotal = len + ((sign != '\0') ? 1U : 0U);
    uint32_t lPad = (spec->width > lTotal) ? (spec->width - lTotal) : 0U;
    uint32_t lIndex;

    if ((spec->leftAlign == 0U) && (spec->zeroPad == 0U)) {
        logFmtPutRepeat(out, ' ', lPad);
    }
    if (sign != '\0') {
        logFmtPutChar(out, sign);
    }
    if ((spec->leftAlign == 0U) && (spec->zeroPad != 0U)) {
        logFmtPutRepeat(out, '0', lPad);
    }
    for (lIndex = 0U; lIndex < len; lIndex++) {
        logFmtPutChar(out, text[lIndex]);
    }
    if (spec->leftAlign != 0U) {
        logFmtPutRepeat(out, ' ', lPad);
    }
}

/**
* @brief  : Convert an unsigned value to digit text, most significant first.
* @param  : value  Value to convert.
* @param  : base   10 or 16.
* @param  : digits Digit table (lower or upper case).
* @param  : text   Output, at least LOGFMT_NUM_MAX byte.
* @return : Number of digits written.
**/
static uint32_t logFmtUintToText(uint32_t value, uint32_t base, const char *digits, char *text) {
    char lReverse[LOGFMT_NUM_MAX];
    uint32_t lCount = 0U;
    uint32_t lIndex;

    do {
        lReverse[lCount] = digits[value % base];
        lCount++;
        value /= base;
    } while ((value != 0U) && (lCount < LOGFMT_NUM_MAX));

    for (lIndex = 0U; lIndex < lCount; lIndex++) {
        text[lIndex] = lReverse[lCount - 1U - lIndex];
    }
    return lCount;
}

/**
* @brief  : Length of a string, bounded so unterminated input cannot run away.
* @param  : text   String.
* @param  : maxLen Upper bound in byte.
* @return : Length in byte, at most maxLen.
**/
static uint32_t logFmtStrLen(const char *text, uint32_t maxLen) {
    uint32_t lLen = 0U;

    while ((lLen < maxLen) && (text[lLen] != '\0')) {
        lLen++;
    }
    return lLen;
}

/**
* @brief  : Format into a buffer, like vsnprintf with a reduced feature set.
* @param  : buf  Output buffer.
* @param  : size Buffer size in byte, including the terminating NUL.
* @param  : fmt  Format string, see logfmt.h for the supported subset.
* @param  : args Arguments.
* @return : Characters written, excluding NUL (at most size - 1).
* @note   : Any context.
**/
uint32_t logFmtVsnprintf(char *buf, uint32_t size, const char *fmt, va_list args) {
    stLogFmtOut lOut = { buf, size, 0U };
    char lText[LOGFMT_NUM_MAX];
    uint8_t lStop = 0U;

    if ((buf == NULL) || (size == 0U)) {
        return 0U;
    }

    while ((fmt != NULL) && (*fmt != '\0') && (lStop == 0U)) {
        stLogFmtSpec lSpec = { 0U, 0U, 0U, 0U, 0U, 0U };
        uint32_t lLen;

        if (*fmt != '%') {
            logFmtPutChar(&lOut, *fmt);
            fmt++;
            continue;
        }
        fmt++;

        while ((*fmt == '-') || (*fmt == '0')) {
            if (*fmt == '-') {
                lSpec.leftAlign = 1U;
            } else {
                lSpec.zeroPad = 1U;
            }
            fmt++;
        }
        while ((*fmt >= '0') && (*fmt <= '9')) {
            lSpec.width = (lSpec.width * 10U) + (uint32_t)(*fmt - '0');
            if (lSpec.width > LOGFMT_WIDTH_MAX) {
                lSpec.width = LOGFMT_WIDTH_MAX;
            }
            fmt++;
        }
        if (*fmt == '.') {
            lSpec.hasPrecision = 1U;
            fmt++;
            while ((*fmt >= '0') && (*fmt <= '9')) {
                lSpec.precision = (lSpec.precision * 10U) + (uint32_t)(*fmt - '0');
                if (lSpec.precision > LOGFMT_PRECISION_MAX) {
                    lSpec.precision = LOGFMT_PRECISION_MAX;
                }
                fmt++;
            }
        }
        if ((*fmt == 'l') && (fmt[1] == 'l')) {
            /* 64-bit arguments are not supported */
            lStop = 1U;
        } else if (*fmt == 'l') {
            lSpec.isLong = 1U;
            fmt++;
        } else if ((*fmt == 'h') || (*fmt == 'z')) {
            /* short promotes to int, size_t is unsigned int on this target */
            fmt++;
        } else {
            /* no length modifier */
        }

        switch ((lStop != 0U) ? '\0' : *fmt) {
        case 'd':
        case 'i': {
            long lValue = (lSpec.isLong != 0U) ? va_arg(args, long) : (long)va_arg(args, int);
            uint32_t lMagnitude = (lValue < 0L) ? (0U - (uint32_t)lValue) : (uint32_t)lValue;

            lLen = logFmtUintToText(lMagnitude, 10U, gLogFmtDigitsLower, lText);
            logFmtPutField(&lOut, &lSpec, (lValue < 0L) ? '-' : '\0', lText, lLen);
            break;
        }
        case 'u':
        case 'x':
        case 'X': {
            uint32_t lValue = (lSpec.isLong != 0U) ? (uint32_t)va_arg(args, unsigned long) : (uint32_t)va_arg(args, unsigned int);
            uint32_t lBase = (*fmt == 'u') ? 10U : 16U;

            lLen = logFmtUintToText(lValue, lBase, (*fmt == 'X') ? gLogFmtDigitsUpper : gLogFmtDigitsLower, lText);
            logFmtPutField(&lOut, &lSpec, '\0', lText, lLen);
            break;
        }
        case 'p': {
            uint32_t lValue = (uint32_t)(uintptr_t)va_arg(args, void *);
            stLogFmtSpec lPtrSpec = { 0U, 1U, 0U, 0U, LOGFMT_POINTER_DIGITS, 0U };

            logFmtPutChar(&lOut, '0');
            logFmtPutChar(&lOut, 'x');
            lLen = logFmtUintToText(lValue, 16U, gLogFmtDigitsLower, lText);
            logFmtPutField(&lOut, &lPtrSpec, '\0', lText, lLen);
            break;
        }
        case 'c':
            lText[0] = (char)va_arg(args, int);
            logFmtPutField(&lOut, &lSpec, '\0', lText, 1U);
            break;
        case 's': {
            const char *lStr = va_arg(args, const char *);

            if (lStr == NULL) {
                lStr = LOGFMT_NULL_TEXT;
            }
            lSpec.zeroPad = 0U;
            lLen = logFmtStrLen(lStr, (lSpec.hasPrecision != 0U) ? lSpec.precision : LOGFMT_STRING_MAX);
            logFmtPutField(&lOut, &lSpec, '\0', lStr, lLen);
            break;
        }
        case '%':
            logFmtPutChar(&lOut, '%');
            break;
        default:
            /* Unsupported conversion: the argument list can no longer be trusted */
            lSpec.width = 0U;
            logFmtPutField(&lOut, &lSpec, '\0', LOGFMT_UNSUPPORTED_TEXT, logFmtStrLen(LOGFMT_UNSUPPORTED_TEXT, LOGFMT_STRING_MAX));
            lStop = 1U;
            break;
        }
        if (lStop == 0U) {
            fmt++;
        }
    }

    buf[lOut.pos] = '\0';
    return lOut.pos;
}

/**
* @brief  : Format into a buffer, variadic form of logFmtVsnprintf().
* @param  : buf  Output buffer.
* @param  : size Buffer size in byte, including the terminating NUL.
* @param  : fmt  Format string.
* @return : Characters written, excluding NUL.
* @note   : Any context.
**/
uint32_t logFmtSnprintf(char *buf, uint32_t size, const char *fmt, ...) {
    va_list lArgs;
    uint32_t lLen;

    va_start(lArgs, fmt);
    lLen = logFmtVsnprintf(buf, size, fmt, lArgs);
    va_end(lArgs);
    return lLen;
}

/**************************End of file********************************/
