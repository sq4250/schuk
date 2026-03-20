#ifndef _SYSTEM_LOG_H_
#define _SYSTEM_LOG_H_

#include "zf_common_typedef.h"

typedef struct
{
    uint16 display_x_max;
    uint16 display_y_max;
    uint8 font_x_size;
    uint8 font_y_size;
    void (*write_text)(const char *str);
    void (*write_screen)(uint16 x, uint16 y, const char *str);
    void (*clear_screen)(void);
} system_log_sink_t;

#define SYS_ASSERT(x)               ((x) ? (void)0 : system_log_panic(__FILE__, __LINE__, #x, NULL))
#define SYS_LOGI(tag, fmt, ...)     system_log_info((tag), (fmt), ##__VA_ARGS__)
#define SYS_LOGW(tag, fmt, ...)     system_log_warn((tag), (fmt), ##__VA_ARGS__)
#define SYS_LOGE(tag, fmt, ...)     system_log_error((tag), (fmt), ##__VA_ARGS__)

// Transitional compatibility for legacy zf_* call sites.
#define zf_assert(x)                SYS_ASSERT(x)
#define zf_log(x, str)              do { if (!(x)) { system_log_error("ZF", "%s", (str)); } } while (0)

void    system_log_sink_init        (system_log_sink_t *sink);
void    system_log_set_sink         (const system_log_sink_t *sink);
void    system_log_init             (void);
void    system_log_write            (const char *str);
void    system_log_printf           (const char *fmt, ...);
void    system_log_info             (const char *tag, const char *fmt, ...);
void    system_log_warn             (const char *tag, const char *fmt, ...);
void    system_log_error            (const char *tag, const char *fmt, ...);
void    system_log_panic            (const char *file, int line, const char *expr, const char *msg);

#endif // _SYSTEM_LOG_H_
