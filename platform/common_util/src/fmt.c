/*
 * Stage 3 Open C11 Freestanding String Formatter
 * Supports: %d %i %u %x %X %o %p %c %s %b %%, flags(- + space 0 #), width(*),
 * precision(.*), length(hh h l ll z). Zero heap, zero soft-double, small stack.
 */

#include "phon/util/fmt.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    char  *pos;
    char  *end;
} phon_buf_sink_t;

static void buf_putc(char ch, void *ctx)
{
    phon_buf_sink_t *s = (phon_buf_sink_t *)ctx;
    if (s->end == NULL || s->pos < s->end - 1) {
        *s->pos = ch;
    }
    s->pos++;
}

static void emit_rep(phon_fmt_putc_fn fn, void *ctx, char ch, int count, int *total)
{
    for (int i = 0; i < count; i++) {
        fn(ch, ctx);
        (*total)++;
    }
}

static int fmt_str_len(const char *s, int max_len)
{
    int n = 0;
    while (s[n] != '\0' && (max_len < 0 || n < max_len)) {
        n++;
    }
    return n;
}

int phon_vformat_cb(phon_fmt_putc_fn putc_fn, void *ctx, const char *fmt, va_list args)
{
    if (putc_fn == NULL || fmt == NULL) {
        return 0;
    }
    va_list ap;
    va_copy(ap, args);
    int total = 0;

    while (*fmt != '\0') {
        if (*fmt != '%') {
            putc_fn(*fmt++, ctx);
            total++;
            continue;
        }
        fmt++; /* skip '%' */
        if (*fmt == '%') {
            putc_fn('%', ctx);
            total++;
            fmt++;
            continue;
        }

        bool left_align = false;
        bool force_plus = false;
        bool space_plus = false;
        bool alt_form = false;
        bool zero_pad = false;
        for (;;) {
            if (*fmt == '-') { left_align = true; fmt++; }
            else if (*fmt == '+') { force_plus = true; fmt++; }
            else if (*fmt == ' ') { space_plus = true; fmt++; }
            else if (*fmt == '#') { alt_form = true; fmt++; }
            else if (*fmt == '0') { zero_pad = true; fmt++; }
            else { break; }
        }

        int width = 0;
        if (*fmt == '*') {
            width = va_arg(ap, int);
            if (width < 0) { left_align = true; width = -width; }
            fmt++;
        } else {
            while (*fmt >= '0' && *fmt <= '9') {
                width = width * 10 + (*fmt++ - '0');
            }
        }

        int prec = -1;
        if (*fmt == '.') {
            fmt++;
            prec = 0;
            if (*fmt == '*') {
                prec = va_arg(ap, int);
                if (prec < 0) { prec = -1; }
                fmt++;
            } else {
                while (*fmt >= '0' && *fmt <= '9') {
                    prec = prec * 10 + (*fmt++ - '0');
                }
            }
        }

        /* Length modifier: 0=default, 1=h, 2=hh, 3=l, 4=ll, 5=z */
        int len_mod = 0;
        if (*fmt == 'h') {
            fmt++;
            if (*fmt == 'h') { fmt++; len_mod = 2; } else { len_mod = 1; }
        } else if (*fmt == 'l') {
            fmt++;
            if (*fmt == 'l') { fmt++; len_mod = 4; } else { len_mod = 3; }
        } else if (*fmt == 'z') {
            fmt++;
            len_mod = 5;
        }

        char spec = *fmt;
        if (spec == '\0') { break; }
        fmt++;

        if (spec == 'c') {
            char ch = (char)va_arg(ap, int);
            int pad = (width > 1) ? (width - 1) : 0;
            if (!left_align) { emit_rep(putc_fn, ctx, ' ', pad, &total); }
            putc_fn(ch, ctx);
            total++;
            if (left_align) { emit_rep(putc_fn, ctx, ' ', pad, &total); }
            continue;
        }

        if (spec == 's') {
            const char *s = va_arg(ap, const char *);
            if (s == NULL) { s = "(null)"; }
            int slen = fmt_str_len(s, prec);
            int pad = (width > slen) ? (width - slen) : 0;
            if (!left_align) { emit_rep(putc_fn, ctx, ' ', pad, &total); }
            for (int i = 0; i < slen; i++) {
                putc_fn(s[i], ctx);
                total++;
            }
            if (left_align) { emit_rep(putc_fn, ctx, ' ', pad, &total); }
            continue;
        }

        unsigned long long uval = 0u;
        bool neg = false;
        unsigned base = 10u;
        bool upper = false;
        bool is_signed = (spec == 'd' || spec == 'i');

        if (spec == 'p') {
            uintptr_t pv = (uintptr_t)va_arg(ap, const void *);
            uval = (unsigned long long)pv;
            base = 16u;
            alt_form = true;
        } else if (is_signed) {
            long long sv = 0;
            if (len_mod == 4) { sv = va_arg(ap, long long); }
            else if (len_mod == 3) { sv = (long long)va_arg(ap, long); }
            else if (len_mod == 5) { sv = (long long)va_arg(ap, size_t); }
            else {
                int iv = va_arg(ap, int);
                if (len_mod == 2) { sv = (signed char)iv; }
                else if (len_mod == 1) { sv = (short)iv; }
                else { sv = iv; }
            }
            if (sv < 0) {
                neg = true;
                uval = (unsigned long long)(-(sv + 1)) + 1ULL;
            } else {
                uval = (unsigned long long)sv;
            }
        } else {
            if (spec == 'x') { base = 16u; }
            else if (spec == 'X') { base = 16u; upper = true; }
            else if (spec == 'o') { base = 8u; }
            else if (spec == 'b') { base = 2u; }
            else if (spec != 'u') {
                putc_fn('%', ctx);
                putc_fn(spec, ctx);
                total += 2;
                continue;
            }
            if (len_mod == 4) { uval = va_arg(ap, unsigned long long); }
            else if (len_mod == 3) { uval = (unsigned long long)va_arg(ap, unsigned long); }
            else if (len_mod == 5) { uval = (unsigned long long)va_arg(ap, size_t); }
            else {
                unsigned iv = va_arg(ap, unsigned);
                if (len_mod == 2) { uval = (unsigned char)iv; }
                else if (len_mod == 1) { uval = (unsigned short)iv; }
                else { uval = iv; }
            }
        }

        char digits[68];
        int ndig = 0;
        if (uval == 0ULL) {
            if (prec != 0) { digits[ndig++] = '0'; }
        } else {
            const char *alpha = upper ? "0123456789ABCDEF" : "0123456789abcdef";
            while (uval != 0ULL && ndig < (int)sizeof(digits)) {
                digits[ndig++] = alpha[uval % base];
                uval /= base;
            }
        }

        int zeros_prec = (prec > ndig) ? (prec - ndig) : 0;
        char prefix[3];
        int npfx = 0;
        if (is_signed) {
            if (neg) { prefix[npfx++] = '-'; }
            else if (force_plus) { prefix[npfx++] = '+'; }
            else if (space_plus) { prefix[npfx++] = ' '; }
        } else if (alt_form && (ndig > 0 || spec == 'p')) {
            if (base == 16u && (spec == 'p' || digits[0] != '0' || ndig > 1)) {
                prefix[npfx++] = '0';
                prefix[npfx++] = upper ? 'X' : 'x';
            } else if (base == 8u && zeros_prec == 0 && (ndig == 0 || digits[ndig - 1] != '0')) {
                prefix[npfx++] = '0';
            }
        }

        int body_len = npfx + zeros_prec + ndig;
        int pad = (width > body_len) ? (width - body_len) : 0;
        bool use_zero = zero_pad && !left_align && (prec < 0);

        if (!left_align && !use_zero) {
            emit_rep(putc_fn, ctx, ' ', pad, &total);
        }
        for (int i = 0; i < npfx; i++) {
            putc_fn(prefix[i], ctx);
            total++;
        }
        if (use_zero) {
            emit_rep(putc_fn, ctx, '0', pad, &total);
        }
        emit_rep(putc_fn, ctx, '0', zeros_prec, &total);
        for (int i = ndig - 1; i >= 0; i--) {
            putc_fn(digits[i], ctx);
            total++;
        }
        if (left_align) {
            emit_rep(putc_fn, ctx, ' ', pad, &total);
        }
    }

    va_end(ap);
    return total;
}

int phon_vsnprintf(char *buf, size_t size, const char *fmt, va_list args)
{
    if (buf == NULL && size > 0u) {
        return 0;
    }
    phon_buf_sink_t sink = { buf, (size > 0u) ? (buf + size) : buf };
    int total = 0;
    if (size == 0u) {
        /* Count length without touching buf */
        char dummy;
        phon_buf_sink_t cnt_sink = { &dummy, &dummy + 1 };
        /* Overwrite end == pos so buf_putc skips writes while incrementing? Easier: pass size=1? Wait: if size==0 we can't write dummy safely unless guarded! Actually cnt_sink has end=&dummy+1 so pos==end-1 writes nothing! */
        cnt_sink.pos = &dummy;
        cnt_sink.end = &dummy; /* pos >= end-1 -> never writes! */
        total = phon_vformat_cb(buf_putc, &cnt_sink, fmt, args);
        return total;
    }
    total = phon_vformat_cb(buf_putc, &sink, fmt, args);
    if (sink.pos < sink.end) {
        *sink.pos = '\0';
    } else {
        *(sink.end - 1) = '\0';
    }
    return total;
}

int phon_snprintf(char *buf, size_t size, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = phon_vsnprintf(buf, size, fmt, args);
    va_end(args);
    return n;
}
