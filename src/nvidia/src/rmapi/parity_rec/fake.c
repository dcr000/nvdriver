// fake.c: a made-up driver for the test of rec.c. Loaded behind rec.so, it answers ioctl() for files whose name begins with "nvidia".
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
int ioctl(int fd, unsigned long request, ...) {
    va_list args;
    va_start(args, request);
    void *arg = va_arg(args, void *);
    va_end(args);
    char link[40], path[256];
    snprintf(link, sizeof link, "/proc/self/fd/%d", fd);
    ssize_t n = readlink(link, path, 255);
    path[n < 0 ? 0 : n] = 0;
    if (!strstr(path, "/nvidia")) return ((int (*)(int, unsigned long, ...))dlsym(RTLD_NEXT, "ioctl"))(fd, request, arg);
    uint32_t *top = arg, *params;
    memcpy(&params, top + 4, 8);
    switch (request & 0xff) {
    case 0x2b:                                       // allocation
        if (!top[2]) top[2] = 0xc1d00001;
        top[10] = top[3] == 0xfff0 ? 0x22 : 0;
        return 0;
    case 0x29: top[3] = 0; return 0;                 // free
    case 0x2a:                                       // control
        top[7] = 0;
        if (top[2] == 0x201) params[0] = 0x4100;     // the attached GPUs: one
        if (top[2] == 0x801401) { uint8_t *table; memcpy(&table, params + 2, 8); memset(table, 0x5a, params[0]); }
        if (top[2] == 0x20800142) params[0] = 0x4100;
        if (top[2] == 0xbad) { errno = EFAULT; return -1; }
        return 0;
    default: top[0] = 7; return 0;
    }
}
