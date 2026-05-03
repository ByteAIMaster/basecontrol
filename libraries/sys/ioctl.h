#pragma once

#if defined(_WIN32) && !defined(__CYGWIN__)
#include <stdarg.h>
#include <winsock2.h>

#ifndef TIOCOUTQ
#define TIOCOUTQ 0x5411
#endif

static inline int ioctl(int fd, long request, ...)
{
    va_list ap;
    va_start(ap, request);
    void *argp = va_arg(ap, void *);
    va_end(ap);

    if (request == FIONBIO && argp != NULL) {
        return ioctlsocket(SOCKET(fd), FIONBIO, (u_long *)argp);
    }
    return -1;
}
#else
#include_next <sys/ioctl.h>
#endif
