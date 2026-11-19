/**
 * @file bsp_output.c
 * @brief 单实例 flock 文件锁与 stdout 非阻塞原子行输出实现
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "bsp_output.h"

#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

int BspLockAcquire(void) {
    /* 打开或创建临时锁文件，并使用 LOCK_EX | LOCK_NB 尝试非阻塞加排他锁 */
    int fd = open("/tmp/drone-nano.lock", O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (fd < 0) {
        return -1;
    }
    if (flock(fd, LOCK_EX | LOCK_NB)) {
        /* 加锁失败说明已有另一个 drone-nano 进程持有该锁，立即关闭句柄报错退出 */
        close(fd);
        return -1;
    }
    return fd;
}

void BspLockRelease(int fd) {
    if (fd >= 0) {
        close(fd);
    }
}

int BspOutputInit(BspOutputInstance *output, size_t capacity,
                  const volatile sig_atomic_t *running) {
    output->atomic_limit = capacity;
    output->running = running;
    output->original_flags = fcntl(STDOUT_FILENO, F_GETFL);

    struct stat info;
    if (output->original_flags < 0 || fstat(STDOUT_FILENO, &info)) {
        return -1;
    }

    /*
     * 若 stdout 连接的是匿名管道或命名管道（例如通过 SSH 通道或 "| python3 tof_bridge.py" 启动），
     * 查询内核保证单次原子写入的字节上限 _PC_PIPE_BUF：只要单行长度不超过该值，
     * 非阻塞管道在空间不足时会直接返回 EAGAIN，而不会只写出一半字节造成 JSON 截断。
     */
    if (S_ISFIFO(info.st_mode)) {
        long limit = fpathconf(STDOUT_FILENO, _PC_PIPE_BUF);
        if (limit < 1) {
            errno = EINVAL;
            return -1;
        }
        if ((size_t)limit < output->atomic_limit) {
            output->atomic_limit = (size_t)limit;
        }
    }

    /* 开启非阻塞输出：下游消费过慢导致管道写满时不挂死采集进程，而是立即触发输出故障退出 */
    return fcntl(STDOUT_FILENO, F_SETFL, output->original_flags | O_NONBLOCK);
}

int BspOutputWrite(const BspOutputInstance *output, const char *data, size_t length) {
    if (length > output->atomic_limit) {
        errno = EMSGSIZE;
        return -1;
    }

    ssize_t written;
    do {
        written = write(STDOUT_FILENO, data, length);
    } while (written < 0 && errno == EINTR && *output->running);

    if (written < 0) {
        return -1;
    }
    /* 不对部分写入（短写）做续写重试，一旦实际写出字节数少于整行长度直接按 I/O 故障处理 */
    if ((size_t)written != length) {
        errno = EIO;
        return -1;
    }
    return 0;
}

int BspOutputDeInit(BspOutputInstance *output) {
    if (output->original_flags < 0) {
        return 0;
    }
    int flags = output->original_flags;
    output->original_flags = -1;
    return fcntl(STDOUT_FILENO, F_SETFL, flags);
}