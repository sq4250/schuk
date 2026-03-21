#ifndef _SYSTEM_DEBUG_LOG_H_
#define _SYSTEM_DEBUG_LOG_H_

#include <stdarg.h>
#include <stdio.h>
#include "system/log/system_log.h"

#ifndef RECEIVER_DEBUG_LOG
#define RECEIVER_DEBUG_LOG (0)
#endif

static inline void debug_log_info(const char *stage, const char *fmt, ...)
{
#if RECEIVER_DEBUG_LOG
    va_list args;
    char buffer[160];

    if ((NULL == stage) || (NULL == fmt))
    {
        return;
    }

    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    system_log_info(stage, "%s", buffer);
#else
    (void)stage;
    (void)fmt;
#endif
}

static inline void debug_log_error(const char *stage, const char *fmt, ...)
{
#if RECEIVER_DEBUG_LOG
    va_list args;
    char buffer[160];

    if ((NULL == stage) || (NULL == fmt))
    {
        return;
    }

    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    system_log_error(stage, "%s", buffer);
#else
    (void)stage;
    (void)fmt;
#endif
}

#if RECEIVER_DEBUG_LOG
#define DEBUG_LOG_RX(...)      debug_log_info("RX", __VA_ARGS__)
#define DEBUG_LOG_RX_ERR(...)  debug_log_error("RX", __VA_ARGS__)
#define DEBUG_LOG_APPLY(...)   debug_log_info("APPLY", __VA_ARGS__)
#else
#define DEBUG_LOG_RX(...)      ((void)0)
#define DEBUG_LOG_RX_ERR(...)  ((void)0)
#define DEBUG_LOG_APPLY(...)   ((void)0)
#endif

#endif
