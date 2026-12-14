/*
 * platform/br50/open_printf_bridge.c
 *
 * R0c Open C11 ABI drop-in replacements superseding closed SDK printf.a
 * (printf-stdarg.c.o, puthex.c.o, log.c.o, dlog.c.o, put_float.c.o).
 * Routes character output to config_ulog_enable / early console without
 * floating-point soft-double bloat or closed log buffers.
 */

#include "phon/util/fmt.h"

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

extern const int config_ulog_enable __attribute__((weak));
extern const int config_dlog_enable __attribute__((weak));
extern int putchar(int a);
extern int puts(const char *s);

typedef struct {
    char *cur;
    char *end;
} bridge_out_t;

static void bridge_emit_char(char ch, void *ctx)
{
    bridge_out_t *o = (bridge_out_t *)ctx;
    if (o->cur != NULL) {
        if (o->end == NULL || o->cur < o->end - 1) {
            *o->cur = ch;
        }
        o->cur++;
    } else {
        (void)putchar((unsigned char)ch);
    }
}

int print(char **out, char *end, const char *format, va_list args)
{
    if (out != NULL && *out != NULL) {
        if (end != NULL && *out >= end) {
            return 0;
        }
        bridge_out_t sink = { *out, end };
        int n = phon_vformat_cb(bridge_emit_char, &sink, format, args);
        if (sink.end != NULL && sink.cur >= sink.end) {
            *(sink.end - 1) = '\0';
            *out = sink.end - 1;
        } else {
            *sink.cur = '\0';
            *out = sink.cur;
        }
        return n;
    }
    bridge_out_t sink = { NULL, NULL };
    return phon_vformat_cb(bridge_emit_char, &sink, format, args);
}

int vsnprintf(char *buf, unsigned long size, const char *fmt, va_list va)
{
    return phon_vsnprintf(buf, (size_t)size, fmt, va);
}

int snprintf(char *buf, unsigned long size, const char *fmt, ...)
{
    va_list va;
    va_start(va, fmt);
    int n = phon_vsnprintf(buf, (size_t)size, fmt, va);
    va_end(va);
    return n;
}

int sprintf(char *out, const char *format, ...)
{
    va_list va;
    va_start(va, format);
    int n = phon_vsnprintf(out, (out != NULL) ? 4096u : 0u, format, va);
    va_end(va);
    return n;
}

int vprintf(const char *fmt, va_list va)
{
    return print(NULL, NULL, fmt, va);
}

void perror(const char *s)
{
    if (s != NULL) {
        (void)puts(s);
    }
}

void put_u4hex(unsigned char dat)
{
    uint8_t v = dat & 0x0Fu;
    (void)putchar((v < 10u) ? ('0' + v) : ('A' + (v - 10u)));
}

/* --- log.c.o compatibility stubs --- */

static int g_log_time_offset = 0;

void log_early_init(int buf_size) { (void)buf_size; }
void log_level(int level) { (void)level; }
int  log_output_lock(void) { return 0; }
void log_output_unlock(void) {}
int  exception_log_output_lock(void) { return 0; }
void exception_log_output_unlock(void) {}
void log_print_time(void) {}
void log_print_time_to_buf(void *lb) { (void)lb; }
void *log_output_start(int len) { (void)len; return NULL; }
void log_output_end(void *lb) { (void)lb; }
void log_putchar(void *lb, char c) { (void)lb; (void)c; }
void log_put_u4hex(void *lb, unsigned char dat) { (void)lb; (void)dat; }
void log_put_u8hex(void *lb, unsigned char dat) { (void)lb; (void)dat; }
void log_dump(const uint8_t *buf, int len) { (void)buf; (void)len; }
void log_flush(void) {}
void log_set_time_offset(int offset) { g_log_time_offset = offset; }
int  log_get_time_offset(void) { return g_log_time_offset; }

/* --- dlog.c.o compatibility stubs (config_dlog_enable = 0) --- */

__attribute__((section(".dlog.rodata.head"), aligned(4), used))
const uint8_t dlog_head[256] = { 'D', 'L', 'O', 'G', ' ', 'V', '1', '.', '1', '.', '2', 0 };

int  dlog_init(void) { return 0; }
void dlog_close(void) {}
void dlog_enable(uint8_t en) { (void)en; }
void dlog_enable_in_exception(uint8_t en) { (void)en; }
int  dlog_flush2flash(uint32_t timeout) { (void)timeout; return 0; }
int  dlog_flush_check(void) { return 0; }
void dlog_flush_in_exception(void) {}
void dlog_level_set(int level) { (void)level; }
int  dlog_level_get(void) { return 0; }
int  dlog_output_type_set(int type) { (void)type; return 0; }
int  dlog_output_type_get(void) { return 0; }
int  dlog_log_type_set(int type) { (void)type; return 0; }
int  dlog_log_type_get(void) { return 0; }
int  dlog_info_sync(void) { return 0; }
void dlog_leaks_clear(void) {}
int  dlog_putchar(char c) { (void)c; return 0; }
int  dlog_put_buf(const uint8_t *buf, int len) { (void)buf; (void)len; return 0; }
void dlog_dmup(void) {}
int  dlog_read_from_flash(void *buf, int len) { (void)buf; (void)len; return 0; }
int  dlog_get_flash_data_size(void) { return 0; }
int  dlog_flash_exsit_get(void) { return 0; }
int  dlog_get_flash_exsit(void) { return 0; }
uint32_t dlog_get_head_hash(void) { return 0u; }
void dlog_exception_putchar(char c) { (void)c; }
void dlog_exception_puts(const char *s) { (void)s; }
void dlog_exception_put_buf(const uint8_t *buf, int len) { (void)buf; (void)len; }
int  dlog_get_rtc_time(void *t) { (void)t; return 0; }
int  dlog_get_rtc_time_ms(void) { return 0; }
void dlog_sample_test(void) {}
const char *const dlog_str_tab_array[1] = { NULL };

int dlog_print(const void *str_tab, uint32_t arg_bit_map_and_num, const char *format, ...)
{
    (void)str_tab;
    (void)arg_bit_map_and_num;
    (void)format;
    return 0;
}

const char lib_utils_version[] = "phon-fmt-1.0";
const char *get_lib_utils_version(void) { return lib_utils_version; }
