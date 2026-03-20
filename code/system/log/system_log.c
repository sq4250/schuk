#include "system/log/system_log.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "printf_redirect.h"
#include "zf_common_interrupt.h"

#define SYSTEM_LOG_BUFFER_SIZE      (192u)

static system_log_sink_t g_system_log_sink;
static uint8 g_system_log_initialized = 0u;

static const char *system_log_file_name(const char *file)
{
    const char *name;

    if (NULL == file)
    {
        return "unknown";
    }

    name = file + strlen(file);
    while (name > file)
    {
        if ((name[-1] == '/') || (name[-1] == '\\'))
        {
            break;
        }
        name--;
    }
    return name;
}

static void system_log_transport_write(const char *str)
{
    if (NULL == str)
    {
        return;
    }

    (void)printf_redirect_write((const uint8 *)str, (uint32)strlen(str));
}

static void system_log_emit_screen(const char *text)
{
    uint16 line_y = 0u;
    uint16 chars_per_line;
    uint32 text_len;
    uint32 offset = 0u;
    char line_buffer[64];

    if ((NULL == text) || (NULL == g_system_log_sink.write_screen))
    {
        return;
    }

    if (NULL != g_system_log_sink.clear_screen)
    {
        g_system_log_sink.clear_screen();
    }

    chars_per_line = (uint16)(g_system_log_sink.display_x_max / g_system_log_sink.font_x_size);
    if ((0u == chars_per_line) || (chars_per_line >= sizeof(line_buffer)))
    {
        chars_per_line = (uint16)(sizeof(line_buffer) - 1u);
    }

    text_len = (uint32)strlen(text);
    while (offset < text_len)
    {
        uint32 chunk_len = text_len - offset;
        if (chunk_len > chars_per_line)
        {
            chunk_len = chars_per_line;
        }

        memcpy(line_buffer, &text[offset], chunk_len);
        line_buffer[chunk_len] = '\0';

        g_system_log_sink.write_screen(0u, line_y, line_buffer);
        line_y = (uint16)(line_y + g_system_log_sink.font_y_size);
        offset += chunk_len;
    }
}

static void system_log_emit_line(const char *text)
{
    if (NULL == text)
    {
        return;
    }

    if (NULL != g_system_log_sink.write_text)
    {
        g_system_log_sink.write_text(text);
        g_system_log_sink.write_text("\r\n");
    }

    system_log_emit_screen(text);
}

static void system_log_vemit(const char *level, const char *tag, const char *fmt, va_list args)
{
    char message_buffer[SYSTEM_LOG_BUFFER_SIZE];
    char final_buffer[SYSTEM_LOG_BUFFER_SIZE + 32u];

    if ((NULL == level) || (NULL == fmt) || (0u == g_system_log_initialized))
    {
        return;
    }

    vsnprintf(message_buffer, sizeof(message_buffer), fmt, args);

    if ((NULL != tag) && ('\0' != tag[0]))
    {
        snprintf(final_buffer, sizeof(final_buffer), "[%s][%s] %s", level, tag, message_buffer);
    }
    else
    {
        snprintf(final_buffer, sizeof(final_buffer), "[%s] %s", level, message_buffer);
    }

    system_log_emit_line(final_buffer);
}

void system_log_sink_init(system_log_sink_t *sink)
{
    if (NULL == sink)
    {
        return;
    }

    sink->display_x_max = 0xFFFFu;
    sink->display_y_max = 0xFFFFu;
    sink->font_x_size = 8u;
    sink->font_y_size = 16u;
    sink->write_text = system_log_transport_write;
    sink->write_screen = NULL;
    sink->clear_screen = NULL;
}

void system_log_set_sink(const system_log_sink_t *sink)
{
    if (NULL == sink)
    {
        return;
    }

    g_system_log_sink = *sink;
    g_system_log_initialized = 1u;
}

void system_log_init(void)
{
    system_log_sink_t sink;

    system_log_sink_init(&sink);
    system_log_set_sink(&sink);
}

void system_log_write(const char *str)
{
    if (NULL == str)
    {
        return;
    }

    if (0u == g_system_log_initialized)
    {
        system_log_init();
    }

    if (NULL != g_system_log_sink.write_text)
    {
        g_system_log_sink.write_text(str);
    }
}

void system_log_printf(const char *fmt, ...)
{
    va_list args;
    char buffer[SYSTEM_LOG_BUFFER_SIZE];

    if (NULL == fmt)
    {
        return;
    }

    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    system_log_write(buffer);
}

void system_log_info(const char *tag, const char *fmt, ...)
{
    va_list args;

    va_start(args, fmt);
    system_log_vemit("I", tag, fmt, args);
    va_end(args);
}

void system_log_warn(const char *tag, const char *fmt, ...)
{
    va_list args;

    va_start(args, fmt);
    system_log_vemit("W", tag, fmt, args);
    va_end(args);
}

void system_log_error(const char *tag, const char *fmt, ...)
{
    va_list args;

    va_start(args, fmt);
    system_log_vemit("E", tag, fmt, args);
    va_end(args);
}

void system_log_panic(const char *file, int line, const char *expr, const char *msg)
{
    char buffer[SYSTEM_LOG_BUFFER_SIZE + 32u];

    if (0u == g_system_log_initialized)
    {
        system_log_init();
    }

    assert_interrupt_config();

    snprintf(buffer,
             sizeof(buffer),
             "[P] %s:%d expr=%s %s",
             system_log_file_name(file),
             line,
             (NULL != expr) ? expr : "unknown",
             (NULL != msg) ? msg : "");
    system_log_emit_line(buffer);

    while (1)
    {
    }
}
