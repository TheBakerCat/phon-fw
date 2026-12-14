#ifndef PHON_UTIL_FMT_H
#define PHON_UTIL_FMT_H

/*
 * Stage 3 Open C11 Freestanding String Formatter & Hex Dump Helpers
 * Zero SDK headers, zero heap allocations, zero soft-double floating-point calls.
 */

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*phon_fmt_putc_fn)(char ch, void *ctx);

int phon_vformat_cb(phon_fmt_putc_fn putc_fn, void *ctx, const char *fmt, va_list args);
int phon_vsnprintf(char *buf, size_t size, const char *fmt, va_list args);
int phon_snprintf(char *buf, size_t size, const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_FMT_H */
