/*
 * Minimal Standalone Entry Point & Weak Stdio Fallbacks for JL701N (br28 / pi32v2).
 *
 * Clears .bss and calls the portable app_main() entry point from phon_app,
 * proving the full core + board + bsp + platform/br28 stack links cleanly on
 * pi32v2 (-mcpu=r3 +fprev1) without any br50-specific headers or archives.
 *
 * Weak vsnprintf/snprintf/sscanf stubs satisfy standalone skeleton linking
 * (JieLi's minimal libc.a omits them in favor of SDK printf.a) and yield
 * automatically once SDK printf.a is linked.
 */

#include "phon/util/fmt.h"

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#undef vsnprintf
#undef snprintf
#undef sscanf

extern uint8_t _phon_br28_bss_start;
extern uint8_t _phon_br28_bss_end;

extern void app_main(void);

__attribute__((weak))
int vsnprintf(char *restrict buf, size_t size, const char *restrict fmt, va_list ap)
{
    return phon_vsnprintf(buf, size, fmt, ap);
}

__attribute__((weak))
int snprintf(char *restrict buf, size_t size, const char *restrict fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const int rc = vsnprintf(buf, size, fmt, ap);
    va_end(ap);
    return rc;
}

__attribute__((weak))
int sscanf(const char *restrict str, const char *restrict fmt, ...)
{
    (void)str;
    (void)fmt;
    return 0;
}

#if defined(__ELF__)
__attribute__((section(".text.startup"), used))
#endif
void _start(void)
{
    for (uint8_t *p = &_phon_br28_bss_start; p < &_phon_br28_bss_end; ++p) {
        *p = 0u;
    }
    app_main();
    for (;;) {
        __asm__ volatile("" ::: "memory");
    }
}
