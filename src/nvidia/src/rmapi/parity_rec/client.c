// client.c: asks the made-up driver of fake.c in all the ways that rec.c must see.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#define IOWR(nr, size) (0xc0000000ul | (unsigned long)(size) << 16 | 0x4600 | (nr))
static int fd;
static uint32_t client;
static int control(uint32_t object, uint32_t cmd, void *params, uint32_t size) {
    uint32_t top[8] = {client, object, cmd, 0, 0, 0, size, 0xffff};
    memcpy(top + 4, &params, 8);
    return ioctl(fd, IOWR(0x2a, 32), top);
}
static uint32_t alloc(uint32_t parent, uint32_t handle, uint32_t class, void *params, uint32_t size) {
    uint32_t top[12] = {client, parent, handle, class};
    memcpy(top + 4, &params, 8);
    top[8] = size;
    ioctl(fd, IOWR(0x2b, 48), top);
    return top[2];
}
static void *thread(void *none) { uint32_t id = 0; control(2, 0x20800142, &id, 4); return none; }
int main(int argc, char **argv) {
    fd = open(argv[1], O_RDWR);
    if (argc > 2) { thread(0); return 0; }                                    // the second program, after exec
    void (*mark)(const char *) = (void (*)(const char *))dlsym(RTLD_DEFAULT, "p100_rec_mark");
    if (!mark) return 10;
    client = alloc(0, 0, 0x41, 0, 0);
    int next = open("/dev/null", O_RDONLY);
    if (next != fd + 1) return 11;                                            // the recorder's file has a high number
    errno = 0;
    if (ioctl(next, TCGETS, client ? (void *)argv : 0) != -1 || errno != ENOTTY) return 12;
    uint32_t ids[32];
    memset(ids, 0xff, sizeof ids);
    control(client, 0x201, ids, sizeof ids);
    uint32_t device[14] = {0};
    alloc(client, 1, 0x80, device, sizeof device);
    uint32_t sub = 0;
    alloc(1, 2, 0x2080, &sub, 0);                                             // no size
    alloc(2, 3, 0xfff0, 0, 0);                                                // refused
    char *pages = mmap(0, 8192, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    munmap(pages + 4096, 4096);
    struct { uint32_t len, pad; char *table; } caps = {3, 0, pages + 4096 - 10};   // ten bytes before memory that is not there
    mark("caps(first)");
    control(1, 0x801401, &caps, sizeof caps);
    mark("caps(again)");
    control(1, 0x801401, &caps, sizeof caps);
    mark("rest()");
    control(2, 0x20800111, 0, 0);
    errno = 0;
    if (control(2, 0xbad, &sub, 4) != -1 || errno != EFAULT) return 13;
    char *big = calloc(1, 70000);
    control(2, 0x20809999, big, 70000);
    uint32_t card[16] = {0};
    ioctl(fd, IOWR(200, 64), card);
    if (card[0] != 7) return 14;
    pthread_t t;
    pthread_create(&t, 0, thread, 0);
    pthread_join(t, 0);
    pid_t child = fork();
    if (!child) { mark("child()"); thread(0); _exit(0); }
    waitpid(child, 0, 0);
    child = fork();
    if (!child) { execl(argv[0], argv[0], argv[1], "again", (char *)0); _exit(1); }
    waitpid(child, 0, 0);
    uint32_t old[4] = {client, client, 1, 9};
    ioctl(fd, IOWR(0x29, 16), old);
    return 0;
}
