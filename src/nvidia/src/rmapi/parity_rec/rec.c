// rec.c: records what a program asks NVIDIA's driver, from inside the program (LD_PRELOAD). Follows il3.c, which made the recordings of 25 December.
//
//   gcc -O2 -fPIC -shared -o rec.so rec.c -ldl
//   P100_REC_DIR=<folder> LD_PRELOAD=$PWD/rec.so <program>
//
// New against il3.c: one file per process (<folder>/<pid>.log), so that two processes never mix their lines; the parameters of allocations; the
// handles of frees; what the pointers inside a control's parameters name; the device file; marks (p100_rec_mark) that say which question of the
// program a control belongs to. The old lines read as before.
//
// It only looks at the arguments of ioctl() before and after the call, in the program's own memory, and hands every call on unchanged. No tracing,
// no kernel part, no register. THE FILES ARE PRIVATE: they hold UUIDs and serial numbers.
//
//   <time> <tid> proc pid <n> ppid <n> args <text>
//   <time> <tid> mark <text>
//   <time> <tid> alloc parent <hex> new <hex> class <hex> status <hex> took <s> psize <n> in <hex> out <hex>
//   <time> <tid> free root <hex> parent <hex> old <hex> status <hex> took <s>
//   <time> <tid> ctrl obj <hex> cmd <hex> size <n> status <hex> took <s> in <hex> out <hex> [ptr <offset> <hex before> <hex after>]...
//   <time> <tid> nr <hex> size <n> rc <n> took <s> on <file> top <hex before> <hex after>
//   <time> <tid> uvm nr <hex> rc <n> took <s>
//
// "=" after a pointer's bytes: they are the same after the call.
// psize 0: the caller gave no size. Then `in` and `out` are the 256 bytes behind the pointer (fewer if they cannot be read), and the reader cuts
// them to the size of the class. "-" stands for no bytes.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

enum { MAX_PARAMS = 65536, MAX_TOP = 4096, GUESS = 256, MAX_POINTERS = 8, MAX_NESTED = 8192, SCAN = 4096, PAGE = 4096 };

static int (*real_ioctl)(int, unsigned long, ...);
static int log_fd = -1;
static pid_t log_pid;

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    return (double)(t.tv_sec % 100000) + (double)t.tv_nsec / 1e9;
}
static long tid(void) { return syscall(SYS_gettid); }

// Reads the program's own memory without a fault when an address is not mapped. Gives the number of bytes read.
static size_t peek(void *to, uint64_t from, size_t len) {
    struct iovec there[2 + MAX_PARAMS / PAGE], here = {to, len};
    size_t n = 0, done = 0;
    while (done < len && n < sizeof there / sizeof *there) {
        size_t part = PAGE - (from + done) % PAGE;
        if (part > len - done) part = len - done;
        there[n].iov_base = (void *)(uintptr_t)(from + done);
        there[n++].iov_len = part;
        done += part;
    }
    ssize_t got = process_vm_readv(getpid(), &here, 1, there, n, 0);
    return got < 0 ? 0 : (size_t)got;
}

// One line, written with one write(). Every thread has its own.
struct line { char *text; size_t len, room; };
static __thread struct line line;
static int fits(size_t more) {
    if (line.len + more <= line.room) return 1;
    size_t room = (line.len + more) * 2;
    char *text = realloc(line.text, room);
    if (!text) return 0;
    line.text = text;
    line.room = room;
    return 1;
}
__attribute__((format(printf, 1, 2))) static void add(const char *format, ...) {
    va_list args;
    if (!fits(512)) return;
    va_start(args, format);
    int n = vsnprintf(line.text + line.len, 512, format, args);
    va_end(args);
    if (n > 0) line.len += n < 512 ? (size_t)n : 511;
}
static void add_hex(const uint8_t *bytes, size_t len) {
    static const char digits[] = "0123456789abcdef";
    if (!fits(2 * len + 2)) return;
    line.text[line.len++] = ' ';
    if (!len) line.text[line.len++] = '-';
    for (size_t i = 0; i < len; i++) {
        line.text[line.len++] = digits[bytes[i] >> 4];
        line.text[line.len++] = digits[bytes[i] & 15];
    }
}
static void start(double t) {
    line.len = 0;
    add("%.6f %ld ", t, tid());
}
static void end(void) {
    if (!fits(1)) return;
    line.text[line.len++] = '\n';
    for (size_t done = 0; done < line.len;) {
        ssize_t n = write(log_fd, line.text + done, line.len - done);
        if (n <= 0) break;
        done += (size_t)n;
    }
}

// The file of this process. A child of fork() gets its own.
static int ready(void) {
    pid_t pid = getpid();
    if (log_fd >= 0 && log_pid == pid) return 1;
    const char *folder = getenv("P100_REC_DIR");
    if (!folder) return 0;
    char path[4096], args[400];
    snprintf(path, sizeof path, "%s/%d.log", folder, (int)pid);
    int fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0600);
    if (fd < 0) return 0;
    // High up, so that the program gets the numbers for its own files that it would get without us.
    int high = fcntl(fd, F_DUPFD_CLOEXEC, 900);
    if (high >= 0) {
        close(fd);
        fd = high;
    }
    log_fd = fd;
    log_pid = pid;
    int in = open("/proc/self/cmdline", O_RDONLY | O_CLOEXEC);
    ssize_t n = in < 0 ? 0 : read(in, args, sizeof args - 1);
    if (in >= 0) close(in);
    if (n < 0) n = 0;
    for (ssize_t i = 0; i < n; i++)
        if (args[i] < ' ') args[i] = ' ';
    args[n] = 0;
    start(now());
    add("proc pid %d ppid %d args %s", (int)pid, (int)getppid(), args);
    end();
    return 1;
}

__attribute__((visibility("default"))) void p100_rec_mark(const char *text) {
    int saved = errno;
    if (ready()) {
        start(now());
        add("mark %s", text);
        end();
    }
    errno = saved;
}

static const char *device(int fd, char *path, size_t room) {
    char link[40];
    snprintf(link, sizeof link, "/proc/self/fd/%d", fd);
    ssize_t n = readlink(link, path, room - 1);
    path[n < 0 ? 0 : n] = 0;
    char *name = strrchr(path, '/');
    return name ? name + 1 : path;
}

struct nested { uint32_t at; size_t len; uint8_t *before; };

// The places in the parameters that hold an address which can be read, with the bytes there. The length is not known, so it is up to MAX_NESTED.
static unsigned find_pointers(const uint8_t *params, size_t len, struct nested *found, uint8_t *room) {
    unsigned n = 0;
    for (size_t at = 0; at + 8 <= len && at < SCAN && n < MAX_POINTERS; at += 8) {
        uint64_t value;
        memcpy(&value, params + at, 8);
        if (value < 0x10000 || value >= 0x800000000000) continue;
        size_t got = peek(room + n * MAX_NESTED, value, MAX_NESTED);
        if (!got) continue;
        found[n] = (struct nested){(uint32_t)at, got, room + n * MAX_NESTED};
        n++;
    }
    return n;
}

struct space { uint8_t before[MAX_PARAMS], after[MAX_PARAMS], nested[MAX_POINTERS * MAX_NESTED], again[MAX_NESTED]; };

__attribute__((visibility("default"))) int ioctl(int fd, unsigned long request, ...) {
    va_list args;
    va_start(args, request);
    void *arg = va_arg(args, void *);
    va_end(args);
    if (!real_ioctl) *(void **)&real_ioctl = dlsym(RTLD_NEXT, "ioctl");
    unsigned type = (request >> 8) & 0xff, nr = request & 0xff, size = (request >> 16) & 0x3fff;
    int saved = errno;
    if ((type != 0x46 && type != 0x6d && type != 0) || !arg) return real_ioctl(fd, request, arg);
    char path[256];
    const char *name = device(fd, path, sizeof path);
    static __thread struct space *space;
    if (strncmp(name, "nvidia", 6) || !ready() || (!space && !(space = malloc(sizeof *space)))) {
        errno = saved;
        return real_ioctl(fd, request, arg);
    }
    uint32_t top[MAX_TOP / 4], after_top[MAX_TOP / 4];
    int rc, result;
    double t0, t1;
    if (type != 0x46) {
        errno = saved;
        t0 = now();
        rc = real_ioctl(fd, request, arg);
        result = errno;
        t1 = now();
        start(t0);
        add("%s nr %02x rc %d took %.6f", type ? "nvkms" : "uvm", nr, rc, t1 - t0);
        end();
        errno = result;
        return rc;
    }
    size_t top_len = size < MAX_TOP ? size : MAX_TOP;
    memset(top, 0, 64);
    memcpy(top, arg, top_len);
    int control = nr == 0x2a && top_len >= 32, alloc = nr == 0x2b && top_len >= 32;
    uint64_t pointer = 0;
    size_t want = 0, got = 0;
    if (control || alloc) {
        memcpy(&pointer, top + 4, 8);
        want = control ? top[6] : size == 0x30 ? top[8] : top[6];
        size_t len = alloc && !want ? GUESS : want;
        if (len > MAX_PARAMS) len = MAX_PARAMS;
        got = pointer && len ? peek(space->before, pointer, len) : 0;
    }
    struct nested found[MAX_POINTERS];
    unsigned pointers = control ? find_pointers(space->before, got, found, space->nested) : 0;
    errno = saved;
    t0 = now();
    rc = real_ioctl(fd, request, arg);
    result = errno;
    t1 = now();
    memset(after_top, 0, 64);
    memcpy(after_top, arg, top_len);
    size_t out = got ? peek(space->after, pointer, got) : 0;
    start(t0);
    if (control) {
        add("ctrl obj %08x cmd %08x size %u status %x took %.6f in", top[1], top[2], top[6], rc ? 0xe0000000u | (unsigned)result : after_top[7], t1 - t0);
        add_hex(space->before, got);
        add(" out");
        add_hex(space->after, out);
        for (unsigned i = 0; i < pointers; i++) {
            uint64_t from;
            memcpy(&from, space->before + found[i].at, 8);
            size_t len = peek(space->again, from, found[i].len);
            add(" ptr %x", found[i].at);
            add_hex(found[i].before, found[i].len);
            if (len == found[i].len && !memcmp(space->again, found[i].before, len)) add(" =");
            else add_hex(space->again, len);
        }
    } else if (alloc) {
        // hObjectNew is taken after the call: with 0 the driver chooses the handle.
        add("alloc parent %08x new %08x class %08x status %x took %.6f psize %zu in", top[1], after_top[2], top[3],
            rc ? 0xe0000000u | (unsigned)result : after_top[size == 0x30 ? 10 : 7], t1 - t0, want);
        add_hex(space->before, got);
        add(" out");
        add_hex(space->after, out);
    } else if (nr == 0x29 && top_len >= 16) {
        add("free root %08x parent %08x old %08x status %x took %.6f", top[0], top[1], top[2], rc ? 0xe0000000u | (unsigned)result : after_top[3], t1 - t0);
    } else {
        add("nr %02x size %u rc %d took %.6f on %s top", nr, size, rc, t1 - t0, name);
        add_hex((uint8_t *)top, top_len);
        add_hex((uint8_t *)after_top, top_len);
    }
    end();
    errno = result;
    return rc;
}
