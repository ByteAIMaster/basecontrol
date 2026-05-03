#pragma once

#if defined(_WIN32) && !defined(__CYGWIN__)

#include <time.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>
#include <errno.h>
#include <sys/types.h>
#include <process.h>
#include <io.h>
#include <stdint.h>

#ifndef F_GETFL
#define F_GETFL 3
#endif

#ifndef F_SETFL
#define F_SETFL 4
#endif

#ifndef F_SETFD
#define F_SETFD 2
#endif

#ifndef FD_CLOEXEC
#define FD_CLOEXEC 1
#endif

#ifndef F_NOCACHE
#define F_NOCACHE 0
#endif

#ifndef O_NONBLOCK
#define O_NONBLOCK 0x4000
#endif

#ifndef O_DIRECT
#define O_DIRECT 0
#endif

#ifndef O_SYNC
#define O_SYNC 0
#endif

#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif

#ifndef S_IFLNK
#define S_IFLNK 0
#endif

#ifndef SIGTRAP
#define SIGTRAP 5
#endif

#ifndef SIGHUP
#define SIGHUP 1
#endif

#ifndef SIGQUIT
#define SIGQUIT 3
#endif

#ifndef SIGPIPE
#define SIGPIPE 13
#endif

#ifndef SIGALRM
#define SIGALRM 14
#endif

#ifndef SA_NOCLDSTOP
#define SA_NOCLDSTOP 0
#endif

static inline struct tm *gmtime_r(const time_t *timep, struct tm *result)
{
    return gmtime_s(result, timep) == 0 ? result : NULL;
}

static inline struct tm *localtime_r(const time_t *timep, struct tm *result)
{
    return localtime_s(result, timep) == 0 ? result : NULL;
}

#ifdef __cplusplus
static inline struct tm *gmtime_r(const long *timep, struct tm *result)
{
    const time_t t = *timep;
    return gmtime_r(&t, result);
}

static inline struct tm *localtime_r(const long *timep, struct tm *result)
{
    const time_t t = *timep;
    return localtime_r(&t, result);
}
#endif

static inline int apm_windows_ffs(int value)
{
    return __builtin_ffs(value);
}

#ifndef ffs
#define ffs(value) apm_windows_ffs(value)
#endif

static inline void *memmem(const void *haystack, size_t haystacklen, const void *needle, size_t needlelen)
{
    if (needlelen == 0) {
        return (void *)haystack;
    }
    if (haystacklen < needlelen) {
        return NULL;
    }

    const unsigned char *haystack_bytes = (const unsigned char *)haystack;
    const unsigned char *needle_bytes = (const unsigned char *)needle;
    const size_t last = haystacklen - needlelen;

    for (size_t i = 0; i <= last; i++) {
        if (haystack_bytes[i] == needle_bytes[0] &&
            memcmp(&haystack_bytes[i], needle_bytes, needlelen) == 0) {
            return (void *)&haystack_bytes[i];
        }
    }

    return NULL;
}

static inline char *apm_windows_strndup(const char *str, size_t max_len)
{
    size_t len = 0;
    while (len < max_len && str[len] != '\0') {
        len++;
    }
    char *copy = (char *)malloc(len + 1);
    if (copy == NULL) {
        return NULL;
    }
    memcpy(copy, str, len);
    copy[len] = '\0';
    return copy;
}

#ifndef strndup
#define strndup(str, max_len) apm_windows_strndup((str), (max_len))
#endif

static inline long random(void)
{
    return rand();
}

static inline void srandom(unsigned int seed)
{
    srand(seed);
}

static inline int fcntl(int fd, int cmd, ...)
{
    (void)fd;
    (void)cmd;
    if (cmd == F_SETFL) {
        return 0;
    }
    return 0;
}

static inline int fsync(int fd)
{
    return _commit(fd);
}

static inline int kill(int, int)
{
    return 0;
}

static inline int getppid(void)
{
    return 0;
}

static inline pid_t setsid(void)
{
    return -1;
}

static inline unsigned int alarm(unsigned int)
{
    return 0;
}

static inline int readlink(const char *, char *, size_t)
{
    return -1;
}

static inline pid_t apm_windows_fork(void)
{
    return -1;
}

#ifndef fork
#define fork() apm_windows_fork()
#endif

static inline int pipe(int[2])
{
    return -1;
}

static inline int apm_windows_posix_memalign(void **memptr, size_t alignment, size_t size)
{
    (void)alignment;
    *memptr = malloc(size);
    return *memptr == NULL ? ENOMEM : 0;
}

#ifndef posix_memalign
#define posix_memalign(memptr, alignment, size) apm_windows_posix_memalign((memptr), (alignment), (size))
#endif

static inline int vasprintf(char **strp, const char *fmt, va_list ap)
{
    va_list ap_copy;
    va_copy(ap_copy, ap);
    const int len = vsnprintf(NULL, 0, fmt, ap_copy);
    va_end(ap_copy);
    if (len < 0) {
        *strp = NULL;
        return -1;
    }
    *strp = (char *)malloc((size_t)len + 1);
    if (*strp == NULL) {
        return -1;
    }
    return vsnprintf(*strp, (size_t)len + 1, fmt, ap);
}

static inline int asprintf(char **strp, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const int ret = vasprintf(strp, fmt, ap);
    va_end(ap);
    return ret;
}

#ifdef __cplusplus
template <typename From, typename To>
static inline void swab(const From *from, To *to, ssize_t n)
{
    const uint8_t *src = (const uint8_t *)from;
    uint8_t *dst = (uint8_t *)to;
    for (ssize_t i = 0; i + 1 < n; i += 2) {
        dst[i] = src[i + 1];
        dst[i + 1] = src[i];
    }
}
#endif

static inline ssize_t pread(int fd, void *buf, size_t count, off_t offset)
{
    const __int64 current = _lseeki64(fd, 0, SEEK_CUR);
    if (current < 0) {
        return -1;
    }
    if (_lseeki64(fd, offset, SEEK_SET) < 0) {
        return -1;
    }
    const int ret = _read(fd, buf, (unsigned int)count);
    _lseeki64(fd, current, SEEK_SET);
    return ret;
}

static inline ssize_t pwrite(int fd, const void *buf, size_t count, off_t offset)
{
    const __int64 current = _lseeki64(fd, 0, SEEK_CUR);
    if (current < 0) {
        return -1;
    }
    if (_lseeki64(fd, offset, SEEK_SET) < 0) {
        return -1;
    }
    const int ret = _write(fd, buf, (unsigned int)count);
    _lseeki64(fd, current, SEEK_SET);
    return ret;
}

#endif
