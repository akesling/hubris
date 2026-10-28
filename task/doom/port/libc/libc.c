// The C library the game is built against, for a Hubris task: strings,
// formatted output, a heap, and files -- of which there is one, the WAD,
// which the game only asks after (it maps it rather than reading it; see
// doomgeneric_hubris.c). Writing a file fails as a read-only disk would,
// and the game carries on without its config and savegames, as it does
// when it cannot write them anywhere.
//
// Standard output and error go to the task (hubris_console), which puts
// them where they can be read; exit goes to the task too.

#include <ctype.h>
#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

extern void hubris_console(const char *text, size_t length);
extern _Noreturn void hubris_exit(int status);
extern const uint8_t *hubris_wad(uint32_t *length);

int errno;

//
// Strings.
//
// memcpy, memmove, memset and memcmp come from the task's Rust, as
// compiler_builtins provides them to everything else in the image.
//

void *memchr(const void *s, int c, size_t n)
{
    const unsigned char *p = s;

    for (; n > 0; --n, ++p)
    {
        if (*p == (unsigned char) c)
        {
            return (void *) p;
        }
    }
    return NULL;
}

size_t strlen(const char *s)
{
    const char *p = s;

    while (*p != '\0')
    {
        ++p;
    }
    return p - s;
}

char *strcpy(char *restrict to, const char *restrict from)
{
    char *p = to;

    while ((*p++ = *from++) != '\0')
    {
    }
    return to;
}

char *strncpy(char *restrict to, const char *restrict from, size_t n)
{
    size_t i = 0;

    for (; i < n && from[i] != '\0'; ++i)
    {
        to[i] = from[i];
    }
    for (; i < n; ++i)
    {
        to[i] = '\0';
    }
    return to;
}

char *strcat(char *restrict to, const char *restrict from)
{
    strcpy(to + strlen(to), from);
    return to;
}

char *strncat(char *restrict to, const char *restrict from, size_t n)
{
    char *p = to + strlen(to);

    while (n-- > 0 && *from != '\0')
    {
        *p++ = *from++;
    }
    *p = '\0';
    return to;
}

int strcmp(const char *a, const char *b)
{
    while (*a != '\0' && *a == *b)
    {
        ++a;
        ++b;
    }
    return (unsigned char) *a - (unsigned char) *b;
}

int strncmp(const char *a, const char *b, size_t n)
{
    for (; n > 0; --n, ++a, ++b)
    {
        if (*a != *b || *a == '\0')
        {
            return (unsigned char) *a - (unsigned char) *b;
        }
    }
    return 0;
}

int strcasecmp(const char *a, const char *b)
{
    while (*a != '\0' && tolower(*a) == tolower(*b))
    {
        ++a;
        ++b;
    }
    return tolower((unsigned char) *a) - tolower((unsigned char) *b);
}

int strncasecmp(const char *a, const char *b, size_t n)
{
    for (; n > 0; --n, ++a, ++b)
    {
        if (tolower(*a) != tolower(*b) || *a == '\0')
        {
            return tolower((unsigned char) *a) - tolower((unsigned char) *b);
        }
    }
    return 0;
}

char *strchr(const char *s, int c)
{
    for (;; ++s)
    {
        if (*s == (char) c)
        {
            return (char *) s;
        }
        if (*s == '\0')
        {
            return NULL;
        }
    }
}

char *strrchr(const char *s, int c)
{
    const char *found = NULL;

    for (;; ++s)
    {
        if (*s == (char) c)
        {
            found = s;
        }
        if (*s == '\0')
        {
            return (char *) found;
        }
    }
}

char *strstr(const char *haystack, const char *needle)
{
    size_t n = strlen(needle);

    for (; *haystack != '\0'; ++haystack)
    {
        if (strncmp(haystack, needle, n) == 0)
        {
            return (char *) haystack;
        }
    }
    return n == 0 ? (char *) haystack : NULL;
}

char *strdup(const char *s)
{
    size_t n = strlen(s) + 1;
    char *copy = malloc(n);

    if (copy != NULL)
    {
        memcpy(copy, s, n);
    }
    return copy;
}

char *strerror(int errnum)
{
    switch (errnum)
    {
        case ENOENT: return "No such file or directory";
        case EROFS: return "Read-only file system";
        case ENOMEM: return "Out of memory";
        default: return "Error";
    }
}

//
// Numbers.
//

long strtol(const char *s, char **end, int base)
{
    unsigned long magnitude;
    int negative = 0;

    while (isspace(*s))
    {
        ++s;
    }
    if (*s == '-' || *s == '+')
    {
        negative = *s++ == '-';
    }
    magnitude = strtoul(s, end, base);
    return negative ? -(long) magnitude : (long) magnitude;
}

unsigned long strtoul(const char *s, char **end, int base)
{
    unsigned long value = 0;
    const char *start = s;

    while (isspace(*s))
    {
        ++s;
    }
    if ((base == 0 || base == 16) && s[0] == '0' && (s[1] | 0x20) == 'x'
     && isxdigit(s[2]))
    {
        s += 2;
        base = 16;
    }
    else if (base == 0)
    {
        base = s[0] == '0' ? 8 : 10;
    }
    for (;; ++s)
    {
        int digit;

        if (isdigit(*s))
        {
            digit = *s - '0';
        }
        else if (isalpha(*s))
        {
            digit = (*s | 0x20) - 'a' + 10;
        }
        else
        {
            break;
        }
        if (digit >= base)
        {
            break;
        }
        value = value * base + digit;
        start = s + 1;
    }
    if (end != NULL)
    {
        *end = (char *) start;
    }
    return value;
}

int atoi(const char *s)
{
    return (int) strtol(s, NULL, 10);
}

long atol(const char *s)
{
    return strtol(s, NULL, 10);
}

double atof(const char *s)
{
    double value = 0, scale = 1;
    int negative = 0;

    while (isspace(*s))
    {
        ++s;
    }
    if (*s == '-' || *s == '+')
    {
        negative = *s++ == '-';
    }
    for (; isdigit(*s); ++s)
    {
        value = value * 10 + (*s - '0');
    }
    if (*s == '.')
    {
        for (++s; isdigit(*s); ++s)
        {
            scale /= 10;
            value += (*s - '0') * scale;
        }
    }
    return negative ? -value : value;
}

int abs(int n)
{
    return n < 0 ? -n : n;
}

long labs(long n)
{
    return n < 0 ? -n : n;
}

// An insertion sort: what the game sorts is short.
void qsort(void *base, size_t n, size_t size,
           int (*compare)(const void *, const void *))
{
    unsigned char *items = base;
    unsigned char held[64];
    size_t i, j;

    if (size > sizeof(held))
    {
        abort();
    }
    for (i = 1; i < n; ++i)
    {
        memcpy(held, items + i * size, size);
        for (j = i; j > 0 && compare(items + (j - 1) * size, held) > 0; --j)
        {
            memcpy(items + j * size, items + (j - 1) * size, size);
        }
        memcpy(items + j * size, held, size);
    }
}

//
// The heap: the game's own allocations outside its zone -- its WAD
// directory, chiefly, and strings -- from a fixed arena, first fit, as
// Kernighan and Ritchie's malloc does it, its free list kept in address
// order so that neighbours coalesce.
//

#ifndef HUBRIS_HEAP_SIZE
#define HUBRIS_HEAP_SIZE (96 * 1024)
#endif

typedef union header
{
    struct
    {
        union header *next;
        // In units of the header.
        size_t size;
    } s;
    long long align;
} header_t;

static header_t arena[HUBRIS_HEAP_SIZE / sizeof(header_t)];
static header_t base;
static header_t *freelist;

void *malloc(size_t bytes)
{
    size_t units = (bytes + sizeof(header_t) - 1) / sizeof(header_t) + 1;
    header_t *prev, *p;

    if (freelist == NULL)
    {
        arena[0].s.size = sizeof(arena) / sizeof(header_t);
        arena[0].s.next = &base;
        base.s.next = &arena[0];
        base.s.size = 0;
        freelist = &base;
    }

    prev = freelist;
    for (p = prev->s.next;; prev = p, p = p->s.next)
    {
        if (p->s.size >= units)
        {
            if (p->s.size == units)
            {
                prev->s.next = p->s.next;
            }
            else
            {
                p->s.size -= units;
                p += p->s.size;
                p->s.size = units;
            }
            freelist = prev;
            return p + 1;
        }
        if (p == freelist)
        {
            errno = ENOMEM;
            return NULL;
        }
    }
}

void free(void *ptr)
{
    header_t *block, *p;

    if (ptr == NULL)
    {
        return;
    }
    block = (header_t *) ptr - 1;
    for (p = freelist; !(block > p && block < p->s.next); p = p->s.next)
    {
        if (p >= p->s.next && (block > p || block < p->s.next))
        {
            break;
        }
    }
    if (block + block->s.size == p->s.next)
    {
        block->s.size += p->s.next->s.size;
        block->s.next = p->s.next->s.next;
    }
    else
    {
        block->s.next = p->s.next;
    }
    if (p + p->s.size == block)
    {
        p->s.size += block->s.size;
        p->s.next = block->s.next;
    }
    else
    {
        p->s.next = block;
    }
    freelist = p;
}

void *calloc(size_t n, size_t size)
{
    void *p = malloc(n * size);

    if (p != NULL)
    {
        memset(p, 0, n * size);
    }
    return p;
}

void *realloc(void *ptr, size_t size)
{
    void *moved;
    size_t had;

    if (ptr == NULL)
    {
        return malloc(size);
    }
    had = (((header_t *) ptr - 1)->s.size - 1) * sizeof(header_t);
    if (had >= size)
    {
        return ptr;
    }
    moved = malloc(size);
    if (moved != NULL)
    {
        memcpy(moved, ptr, had);
        free(ptr);
    }
    return moved;
}

//
// Formatted output.
//

typedef struct
{
    char *buffer;
    size_t size;
    size_t length;
} sink_t;

static void Put(sink_t *sink, char c)
{
    if (sink->length + 1 < sink->size)
    {
        sink->buffer[sink->length] = c;
    }
    ++sink->length;
}

static void PutPadded(sink_t *sink, const char *text, size_t n, int width,
                      int left, char pad)
{
    int fill = width > (int) n ? width - (int) n : 0;

    if (!left)
    {
        // Zero padding goes after a sign.
        if (pad == '0' && n > 0 && (text[0] == '-' || text[0] == '+'))
        {
            Put(sink, *text++);
            --n;
        }
        for (; fill > 0; --fill)
        {
            Put(sink, pad);
        }
    }
    while (n-- > 0)
    {
        Put(sink, *text++);
    }
    for (; fill > 0; --fill)
    {
        Put(sink, ' ');
    }
}

// Digits of value in base, at least precision of them, with a sign or
// prefix, into the end of digits; the start of them is returned.
static char *Digits(char *end, unsigned long long value, int base,
                    int upper, int precision, const char *prefix)
{
    const char *numerals = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    char *p = end;
    int count = 0;

    while (value != 0 || count < precision)
    {
        *--p = numerals[value % base];
        value /= base;
        ++count;
    }
    for (count = strlen(prefix); count > 0; --count)
    {
        *--p = prefix[count - 1];
    }
    return p;
}

int vsnprintf(char *s, size_t n, const char *format, va_list ap)
{
    sink_t sink = { s, n, 0 };

    for (; *format != '\0'; ++format)
    {
        char digits[48];
        char *end = digits + sizeof(digits);
        int left = 0, plus = 0, space = 0, alternate = 0;
        int width = 0, precision = -1, longs = 0;
        char pad = ' ';
        unsigned long long value;
        int negative;

        if (*format != '%')
        {
            Put(&sink, *format);
            continue;
        }

        for (;; ++format)
        {
            char flag = format[1];

            if (flag == '-') left = 1;
            else if (flag == '0') pad = '0';
            else if (flag == '+') plus = 1;
            else if (flag == ' ') space = 1;
            else if (flag == '#') alternate = 1;
            else break;
        }
        ++format;
        if (*format == '*')
        {
            width = va_arg(ap, int);
            if (width < 0)
            {
                left = 1;
                width = -width;
            }
            ++format;
        }
        for (; isdigit(*format); ++format)
        {
            width = width * 10 + (*format - '0');
        }
        if (*format == '.')
        {
            precision = 0;
            ++format;
            if (*format == '*')
            {
                precision = va_arg(ap, int);
                ++format;
            }
            for (; isdigit(*format); ++format)
            {
                precision = precision * 10 + (*format - '0');
            }
        }
        for (;; ++format)
        {
            if (*format == 'l') ++longs;
            else if (*format == 'z' || *format == 't') longs = 1;
            else if (*format == 'j') longs = 2;
            else if (*format != 'h') break;
        }
        if (left)
        {
            pad = ' ';
        }

        switch (*format)
        {
            case 'd':
            case 'i':
            {
                long long signedvalue = longs == 2 ? va_arg(ap, long long)
                                      : longs == 1 ? va_arg(ap, long)
                                      : va_arg(ap, int);
                const char *sign = signedvalue < 0 ? "-"
                                 : plus ? "+" : space ? " " : "";

                negative = signedvalue < 0;
                value = negative ? -(unsigned long long) signedvalue
                                 : (unsigned long long) signedvalue;
                if (precision >= 0)
                {
                    pad = ' ';
                }
                char *p = Digits(end, value, 10, 0,
                                 precision < 0 ? 1 : precision, sign);
                PutPadded(&sink, p, end - p, width, left, pad);
                break;
            }
            case 'u':
            case 'x':
            case 'X':
            case 'o':
            {
                int base = *format == 'u' ? 10 : *format == 'o' ? 8 : 16;
                const char *prefix = "";

                value = longs == 2 ? va_arg(ap, unsigned long long)
                      : longs == 1 ? va_arg(ap, unsigned long)
                      : va_arg(ap, unsigned int);
                if (alternate && value != 0)
                {
                    prefix = base == 16 ? (*format == 'X' ? "0X" : "0x")
                           : base == 8 ? "0" : "";
                }
                if (precision >= 0)
                {
                    pad = ' ';
                }
                char *p = Digits(end, value, base, *format == 'X',
                                 precision < 0 ? 1 : precision, prefix);
                PutPadded(&sink, p, end - p, width, left, pad);
                break;
            }
            case 'p':
            {
                char *p = Digits(end, (uintptr_t) va_arg(ap, void *), 16, 0,
                                 1, "0x");
                PutPadded(&sink, p, end - p, width, left, ' ');
                break;
            }
            case 'c':
            {
                char c = (char) va_arg(ap, int);
                PutPadded(&sink, &c, 1, width, left, ' ');
                break;
            }
            case 's':
            {
                const char *text = va_arg(ap, const char *);
                size_t length = 0;

                if (text == NULL)
                {
                    text = "(null)";
                }
                while (text[length] != '\0'
                    && (precision < 0 || length < (size_t) precision))
                {
                    ++length;
                }
                PutPadded(&sink, text, length, width, left, ' ');
                break;
            }
            case 'f':
            case 'g':
            case 'e':
            {
                // Fixed point, whatever was asked: the game prints only
                // the odd frame rate.
                double d = va_arg(ap, double);
                unsigned long long whole, fraction, scale = 1;
                int places = precision < 0 ? 6 : precision, i;
                char *p;

                negative = d < 0;
                if (negative)
                {
                    d = -d;
                }
                if (d != d || d > 1e18)
                {
                    PutPadded(&sink, d != d ? "nan" : "inf", 3, width, left,
                              ' ');
                    break;
                }
                for (i = 0; i < places && i < 9; ++i)
                {
                    scale *= 10;
                }
                whole = (unsigned long long) d;
                fraction = (unsigned long long) ((d - whole) * scale + 0.5);
                if (fraction >= scale)
                {
                    ++whole;
                    fraction -= scale;
                }
                p = end;
                if (i > 0)
                {
                    p = Digits(p, fraction, 10, 0, i, "");
                    *--p = '.';
                }
                p = Digits(p, whole, 10, 0, 1, negative ? "-" : "");
                PutPadded(&sink, p, end - p, width, left, pad);
                break;
            }
            case '%':
                Put(&sink, '%');
                break;
            case '\0':
                --format;
                break;
            default:
                Put(&sink, '%');
                Put(&sink, *format);
                break;
        }
    }

    if (n > 0)
    {
        s[sink.length < n ? sink.length : n - 1] = '\0';
    }
    return (int) sink.length;
}

int vsprintf(char *s, const char *format, va_list ap)
{
    return vsnprintf(s, SIZE_MAX, format, ap);
}

int snprintf(char *s, size_t n, const char *format, ...)
{
    va_list ap;
    int length;

    va_start(ap, format);
    length = vsnprintf(s, n, format, ap);
    va_end(ap);
    return length;
}

int sprintf(char *s, const char *format, ...)
{
    va_list ap;
    int length;

    va_start(ap, format);
    length = vsnprintf(s, SIZE_MAX, format, ap);
    va_end(ap);
    return length;
}

//
// Files: the console's two, and the WAD's.
//

struct hubris_file
{
    // What it is: the console, or the WAD, read from where it is mapped.
    enum { CONSOLE, WAD } kind;
    long position;
    int eof;
};

static struct hubris_file console_files[3] = {
    { CONSOLE }, { CONSOLE }, { CONSOLE },
};

FILE *const stdin = &console_files[0];
FILE *const stdout = &console_files[1];
FILE *const stderr = &console_files[2];

int vfprintf(FILE *stream, const char *format, va_list ap)
{
    char line[256];
    va_list again;
    int length;

    va_copy(again, ap);
    length = vsnprintf(line, sizeof(line), format, ap);
    if (length >= (int) sizeof(line))
    {
        // Longer than a line: the game's banners and error messages.
        char *whole = malloc(length + 1);

        if (whole != NULL)
        {
            vsnprintf(whole, length + 1, format, again);
            fwrite(whole, 1, length, stream);
            free(whole);
            va_end(again);
            return length;
        }
        length = sizeof(line) - 1;
    }
    va_end(again);
    fwrite(line, 1, length, stream);
    return length;
}

int fprintf(FILE *stream, const char *format, ...)
{
    va_list ap;
    int length;

    va_start(ap, format);
    length = vfprintf(stream, format, ap);
    va_end(ap);
    return length;
}

int vprintf(const char *format, va_list ap)
{
    return vfprintf(stdout, format, ap);
}

int printf(const char *format, ...)
{
    va_list ap;
    int length;

    va_start(ap, format);
    length = vfprintf(stdout, format, ap);
    va_end(ap);
    return length;
}

int fputs(const char *s, FILE *stream)
{
    fwrite(s, 1, strlen(s), stream);
    return 0;
}

int puts(const char *s)
{
    fputs(s, stdout);
    return fputc('\n', stdout);
}

int fputc(int c, FILE *stream)
{
    char byte = (char) c;

    fwrite(&byte, 1, 1, stream);
    return (unsigned char) c;
}

int putchar(int c)
{
    return fputc(c, stdout);
}

// A file is there only if it is the WAD: by its extension, as
// doomgeneric_hubris.c opens it.
static int IsWad(const char *path)
{
    size_t n = strlen(path);

    return n >= 4 && strcasecmp(path + n - 4, ".wad") == 0;
}

FILE *fopen(const char *path, const char *mode)
{
    static struct hubris_file wad;
    uint32_t length;

    if (mode[0] != 'r' || strchr(mode, '+') != NULL)
    {
        errno = EROFS;
        return NULL;
    }
    if (!IsWad(path) || hubris_wad(&length) == NULL)
    {
        errno = ENOENT;
        return NULL;
    }
    wad.kind = WAD;
    wad.position = 0;
    wad.eof = 0;
    return &wad;
}

int fclose(FILE *stream)
{
    return 0;
}

size_t fread(void *ptr, size_t size, size_t n, FILE *stream)
{
    uint32_t length;
    const uint8_t *wad;
    size_t want = size * n, left;

    if (stream->kind != WAD || size == 0)
    {
        return 0;
    }
    wad = hubris_wad(&length);
    left = stream->position < (long) length ? length - stream->position : 0;
    if (want > left)
    {
        want = left - left % size;
        stream->eof = 1;
    }
    memcpy(ptr, wad + stream->position, want);
    stream->position += want;
    return want / size;
}

size_t fwrite(const void *ptr, size_t size, size_t n, FILE *stream)
{
    if (stream->kind != CONSOLE)
    {
        return 0;
    }
    hubris_console(ptr, size * n);
    return n;
}

int fgetc(FILE *stream)
{
    unsigned char c;

    return fread(&c, 1, 1, stream) == 1 ? c : EOF;
}

char *fgets(char *s, int n, FILE *stream)
{
    int i = 0, c = 0;

    while (i < n - 1 && (c = fgetc(stream)) != EOF)
    {
        s[i++] = (char) c;
        if (c == '\n')
        {
            break;
        }
    }
    if (i == 0)
    {
        return NULL;
    }
    s[i] = '\0';
    return s;
}

int fseek(FILE *stream, long offset, int whence)
{
    uint32_t length;

    if (stream->kind != WAD)
    {
        return -1;
    }
    hubris_wad(&length);
    if (whence == SEEK_CUR)
    {
        offset += stream->position;
    }
    else if (whence == SEEK_END)
    {
        offset += length;
    }
    if (offset < 0)
    {
        errno = EINVAL;
        return -1;
    }
    stream->position = offset;
    stream->eof = 0;
    return 0;
}

long ftell(FILE *stream)
{
    return stream->kind == WAD ? stream->position : -1;
}

int fflush(FILE *stream)
{
    return 0;
}

int feof(FILE *stream)
{
    return stream->eof;
}

int ferror(FILE *stream)
{
    return 0;
}

int fileno(FILE *stream)
{
    return stream->kind == CONSOLE ? (int) (stream - console_files) : 3;
}

int isatty(int fd)
{
    return fd <= 2;
}

int remove(const char *path)
{
    errno = EROFS;
    return -1;
}

int rename(const char *from, const char *to)
{
    errno = EROFS;
    return -1;
}

int mkdir(const char *path, mode_t mode)
{
    errno = EROFS;
    return -1;
}

//
// Formatted input, as the game parses its arguments and its config file:
// conversions %d %i %u %x %o %c %s and %[...], with widths.
//

static int ScanNumber(const char **in, int base, int width, long *out)
{
    char field[32];
    char *end;
    int n = 0;

    if (width <= 0 || width >= (int) sizeof(field))
    {
        width = sizeof(field) - 1;
    }
    while (n < width && (*in)[n] != '\0' && !isspace((*in)[n]))
    {
        field[n] = (*in)[n];
        ++n;
    }
    field[n] = '\0';
    *out = strtol(field, &end, base);
    if (end == field || (end == field + 1 && (field[0] == '-' || field[0] == '+')))
    {
        return 0;
    }
    *in += end - field;
    return 1;
}

static int vsscanf(const char *in, const char *format, va_list ap)
{
    int assigned = 0;

    for (; *format != '\0'; ++format)
    {
        int width = 0;

        if (isspace(*format))
        {
            while (isspace(*in))
            {
                ++in;
            }
            continue;
        }
        if (*format != '%' || format[1] == '%')
        {
            if (*format == '%')
            {
                ++format;
            }
            if (*in != *format)
            {
                break;
            }
            ++in;
            continue;
        }
        for (++format; isdigit(*format); ++format)
        {
            width = width * 10 + (*format - '0');
        }
        if (*format != 'c' && *format != '[')
        {
            while (isspace(*in))
            {
                ++in;
            }
        }
        if (*in == '\0')
        {
            return assigned == 0 ? EOF : assigned;
        }
        switch (*format)
        {
            case 'd':
            case 'i':
            case 'u':
            case 'x':
            case 'o':
            {
                int base = *format == 'd' || *format == 'u' ? 10
                         : *format == 'x' ? 16 : *format == 'o' ? 8 : 0;
                long value;

                if (!ScanNumber(&in, base, width, &value))
                {
                    return assigned;
                }
                *va_arg(ap, int *) = (int) value;
                ++assigned;
                break;
            }
            case 'c':
            {
                char *to = va_arg(ap, char *);
                int n = width > 0 ? width : 1;

                while (n-- > 0 && *in != '\0')
                {
                    *to++ = *in++;
                }
                ++assigned;
                break;
            }
            case 's':
            {
                char *to = va_arg(ap, char *);
                int n = 0;

                while (*in != '\0' && !isspace(*in) && (width == 0 || n < width))
                {
                    to[n++] = *in++;
                }
                to[n] = '\0';
                ++assigned;
                break;
            }
            case '[':
            {
                const char *set = ++format;
                int negated = *set == '^', n = 0;
                char *to = va_arg(ap, char *);

                if (negated)
                {
                    ++set;
                }
                format = strchr(set + 1, ']');
                if (format == NULL)
                {
                    return assigned;
                }
                while (*in != '\0' && (width == 0 || n < width))
                {
                    const char *member = memchr(set, *in, format - set);

                    if ((member != NULL) == negated)
                    {
                        break;
                    }
                    to[n++] = *in++;
                }
                if (n == 0)
                {
                    return assigned;
                }
                to[n] = '\0';
                ++assigned;
                break;
            }
            default:
                return assigned;
        }
    }
    return assigned;
}

int sscanf(const char *s, const char *format, ...)
{
    va_list ap;
    int assigned;

    va_start(ap, format);
    assigned = vsscanf(s, format, ap);
    va_end(ap);
    return assigned;
}

// There is no file a config could be read from.
int fscanf(FILE *stream, const char *format, ...)
{
    return EOF;
}

//
// The process.
//

char *getenv(const char *name)
{
    return NULL;
}

int system(const char *command)
{
    return -1;
}

_Noreturn void exit(int status)
{
    hubris_exit(status);
}

_Noreturn void abort(void)
{
    hubris_exit(-1);
}
