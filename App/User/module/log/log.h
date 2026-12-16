/************************************************************************************
* @file     : log.h
* @brief    : Leveled log output (core).
* @details  : LOG_E / LOG_W / LOG_I / LOG_D format one line as
*             "[sss.mmm] L/tag: message\r\n" and hand it to the port (portlog.*).
*             Formatting uses newlib-nano vsnprintf: no %f, use %lu for uint32_t.
*             Main-loop context only: never call from an ISR.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef LOG_H
#define LOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LOG_LEVEL_NONE                  0U
#define LOG_LEVEL_ERROR                 1U
#define LOG_LEVEL_WARN                  2U
#define LOG_LEVEL_INFO                  3U
#define LOG_LEVEL_DEBUG                 4U

/* Compile-time filter; override with -DLOG_LEVEL=... */
#ifndef LOG_LEVEL
#define LOG_LEVEL                       LOG_LEVEL_DEBUG
#endif

/* One formatted line including the trailing "\r\n", in byte */
#define LOG_LINE_MAX                    128U
/* Room left for the prefix and message after reserving "\r\n", in byte */
#define LOG_BODY_MAX                    (LOG_LINE_MAX - 2U)

#define LOG_OK                          1
#define LOG_ERR_PARAM                   (-1)
#define LOG_ERR_NOT_READY               (-2)

int8_t logInit(void);
/* format attribute: lets the compiler check LOG_* arguments against the format string */
int8_t logPrint(uint8_t level, const char *tag, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

#if (LOG_LEVEL >= LOG_LEVEL_ERROR)
#define LOG_E(tag, ...)                 logPrint(LOG_LEVEL_ERROR, (tag), __VA_ARGS__)
#else
#define LOG_E(tag, ...)                 ((void)(tag))
#endif

#if (LOG_LEVEL >= LOG_LEVEL_WARN)
#define LOG_W(tag, ...)                 logPrint(LOG_LEVEL_WARN, (tag), __VA_ARGS__)
#else
#define LOG_W(tag, ...)                 ((void)(tag))
#endif

#if (LOG_LEVEL >= LOG_LEVEL_INFO)
#define LOG_I(tag, ...)                 logPrint(LOG_LEVEL_INFO, (tag), __VA_ARGS__)
#else
#define LOG_I(tag, ...)                 ((void)(tag))
#endif

#if (LOG_LEVEL >= LOG_LEVEL_DEBUG)
#define LOG_D(tag, ...)                 logPrint(LOG_LEVEL_DEBUG, (tag), __VA_ARGS__)
#else
#define LOG_D(tag, ...)                 ((void)(tag))
#endif

#ifdef __cplusplus
}
#endif

#endif /* LOG_H */
/**************************End of file********************************/
