#ifndef _SYSTEM_DEBUG_LOG_H_
#define _SYSTEM_DEBUG_LOG_H_

#include <stdarg.h>
#include <stdio.h>

#ifndef RECEIVER_DEBUG_LOG
#define RECEIVER_DEBUG_LOG (0)
#endif

static inline void debug_log_emit(const char *stage, const char *fmt, ...)
{
#if RECEIVER_DEBUG_LOG
    va_list args;

    if ((NULL == stage) || (NULL == fmt))
    {
        return;
    }

    printf("[%s] ", stage);

    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);

    printf("\r\n");
#else
    (void)stage;
    (void)fmt;
#endif
}

#if RECEIVER_DEBUG_LOG
#define DEBUG_LOG_RX(...)      debug_log_emit("RX", __VA_ARGS__)
#define DEBUG_LOG_RX_ERR(...)  debug_log_emit("RX_ERR", __VA_ARGS__)
#define DEBUG_LOG_APPLY(...)   debug_log_emit("APPLY", __VA_ARGS__)
#else
#define DEBUG_LOG_RX(...)      ((void)0)
#define DEBUG_LOG_RX_ERR(...)  ((void)0)
#define DEBUG_LOG_APPLY(...)   ((void)0)
#endif

#endif
