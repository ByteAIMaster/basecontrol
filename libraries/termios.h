#pragma once

#if defined(_WIN32) && !defined(__CYGWIN__)

#define TCSANOW 0
#define PARENB 0x0100
#define PARODD 0x0200
#define CSTOPB 0x0400

struct termios {
    unsigned int c_cflag;
};

static inline int tcgetattr(int, struct termios *)
{
    return -1;
}

static inline int tcsetattr(int, int, const struct termios *)
{
    return -1;
}

static inline int cfsetspeed(struct termios *, int)
{
    return 0;
}

#else
#include_next <termios.h>
#endif
