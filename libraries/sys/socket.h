#pragma once

#if defined(_WIN32) && !defined(__CYGWIN__)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <winsock2.h>
#include <ws2tcpip.h>

#ifdef ABSOLUTE
#undef ABSOLUTE
#endif

#ifdef ERROR
#undef ERROR
#endif

#ifndef MSG_DONTWAIT
#define MSG_DONTWAIT 0
#endif

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

#ifndef SHUT_RDWR
#define SHUT_RDWR SD_BOTH
#endif

#ifdef __cplusplus
static inline int send(SOCKET s, const void *buf, size_t len, int flags)
{
    return ::send(s, (const char *)buf, int(len), flags);
}

static inline int sendto(SOCKET s, const void *buf, size_t len, int flags, const struct sockaddr *to, socklen_t tolen)
{
    return ::sendto(s, (const char *)buf, int(len), flags, to, tolen);
}

static inline int recv(SOCKET s, void *buf, size_t len, int flags)
{
    return ::recv(s, (char *)buf, int(len), flags);
}

static inline int recvfrom(SOCKET s, void *buf, size_t len, int flags, struct sockaddr *from, socklen_t *fromlen)
{
    return ::recvfrom(s, (char *)buf, int(len), flags, from, fromlen);
}
#endif
#else
#include_next <sys/socket.h>
#endif
