/**
 * @file syscalls.c
 * @brief newlib 最小系统调用桩(裸机)
 *
 * printf/snprintf 需要 _write 等符号。这里不分配堆, 只用静态 buffer 给 _sbrk,
 * 让 newlib 的 stdio 能正常工作而不会因为缺符号链接失败。
 */
#include <errno.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <stdint.h>

#undef errno
extern int errno;

void log_write(const char *s, uint32_t len);   /* bsp_uart.c */

int _write(int fd, char *ptr, int len)
{
    (void)fd;
    log_write(ptr, (uint32_t)len);
    return len;
}

int _read(int fd, char *ptr, int len)
{
    (void)fd; (void)ptr; (void)len;
    return 0;
}

int _close(int fd)
{
    (void)fd;
    return -1;
}

int _lseek(int fd, int ptr, int dir)
{
    (void)fd; (void)ptr; (void)dir;
    return 0;
}

int _fstat(int fd, struct stat *st)
{
    (void)fd;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int fd)
{
    (void)fd;
    return 1;
}

int _kill(int pid, int sig)
{
    (void)pid; (void)sig;
    errno = EINVAL;
    return -1;
}

int _getpid(void)
{
    return 1;
}

/* 极简 _sbrk: 用一个静态数组充当堆, 给 newlib 内部可能的分配兜底 */
static char heap[8192];
static uint32_t heap_used;

void *_sbrk(int incr)
{
    if (heap_used + (uint32_t)incr > sizeof(heap)) {
        errno = ENOMEM;
        return (void *)-1;
    }
    void *prev = &heap[heap_used];
    heap_used += (uint32_t)incr;
    return prev;
}