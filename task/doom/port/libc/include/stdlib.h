#ifndef HUBRIS_STDLIB_H
#define HUBRIS_STDLIB_H

#include <stddef.h>

#define EXIT_SUCCESS 0
#define EXIT_FAILURE 1

void *malloc(size_t size);
void *calloc(size_t n, size_t size);
void *realloc(void *ptr, size_t size);
void free(void *ptr);

int atoi(const char *s);
long atol(const char *s);
double atof(const char *s);
long strtol(const char *s, char **end, int base);
unsigned long strtoul(const char *s, char **end, int base);

int abs(int n);
long labs(long n);

void qsort(void *base, size_t n, size_t size, int (*compare)(const void *, const void *));

char *getenv(const char *name);
int system(const char *command);

_Noreturn void exit(int status);
_Noreturn void abort(void);

#endif
