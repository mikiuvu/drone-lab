/**
 * @file platform.c
 * @brief ST VL53L5CX 官方驱动的 Linux I²C 读写、单调微秒时钟与可取消延时实现
 */
#define _POSIX_C_SOURCE 200809L
#include "platform.h"
#include <errno.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <time.h>

/* 单次 I²C 分块的最大数据字节数（兼容 Linux 内核 i2c-dev 驱动缓冲限制），寄存器地址固定占 2 字节 */
enum { I2C_CHUNK_BYTES = 256, I2C_REGISTER_BYTES = 2 };

uint64_t monotonic_us(void) {
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now)) {
        perror("CLOCK_MONOTONIC");
        return 0;
    }
    /* 秒转微秒 + 纳秒转微秒 */
    return (uint64_t)now.tv_sec * 1000000ULL + (uint64_t)now.tv_nsec / 1000ULL;
}

/**
 * @brief 每次系统调用前统一检查设备是否允许继续操作（取消信号、超时期限、历史错误锁存）
 * @return 1 表示状态正常可继续；0 表示需要立即中止操作，并将 errno 恢复为锁存的错误原因
 */
static int platform_ready(VL53L5CX_Platform *p) {
    if (!p) {
        return 1;
    }
    /* 1. 若外部收到 Ctrl+C / SIGTERM 将 running 置 0，锁存取消错误 ECANCELED */
    if (!p->io_errno && p->running && !*p->running) {
        p->io_errno = ECANCELED;
    }
    /* 2. 若设置了绝对超时时刻 deadline_us，检查当前时间是否已超期 */
    if (!p->io_errno && p->deadline_us) {
        uint64_t now = monotonic_us();
        if (!now) {
            p->io_errno = EIO;
        } else if (now >= p->deadline_us) {
            p->io_errno = ETIMEDOUT;
        }
    }
    /* 3. 一旦存在锁存错误，后续所有寄存器读写全部快速失败，防止驱动在故障总线上反复重试 */
    if (p->io_errno) {
        errno = p->io_errno;
        return 0;
    }
    return 1;
}

uint8_t RdMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t count) {
    uint8_t *begin = data;
    uint32_t total = count;

    /* 1. 预清零整个输出缓冲区：ST 驱动在异常分支仍可能读取结果内存，清零可防止残留旧帧被误当新数据 */
    memset(data, 0, count);

    while (count) {
        if (!platform_ready(p)) {
            memset(begin, 0, total);
            return 1;
        }

        /* 2. 按最多 256 字节切分本次读取长度，并将 16 位寄存器地址拆成大端序（高 8 位在前） */
        uint16_t size = count > I2C_CHUNK_BYTES ? I2C_CHUNK_BYTES : (uint16_t)count;
        uint8_t address[I2C_REGISTER_BYTES] = {(uint8_t)(reg >> 8), (uint8_t)reg};

        /*
         * 3. 构造标准 I²C 复合读写事务（先寻址寄存器，再重复起始连续读取）：
         *    - messages[0]: 写方向（flags=0），向从机发送 2 字节目标寄存器地址；
         *    - messages[1]: 读方向（I2C_M_RD），总线不发 STOP 直接发 Repeated Start 连续读回 size 字节；
         *    注意 p->address 是 8 位地址，Linux 内核 i2c_msg.addr 需要右移 1 位还原为 7 位地址（如 0x29）。
         */
        struct i2c_msg messages[2] = {
            {.addr = p->address >> 1, .flags = 0, .len = I2C_REGISTER_BYTES, .buf = address},
            {.addr = p->address >> 1, .flags = I2C_M_RD, .len = size, .buf = data},
        };
        struct i2c_rdwr_ioctl_data request = {.msgs = messages, .nmsgs = 2};

        int result = ioctl(p->fd, I2C_RDWR, &request);
        if (result != 2) {
            /* 未完整执行完 2 条子消息即视为传输失败，锁存错误并将已读出的半帧数据全部抹零 */
            p->io_errno = result < 0 ? errno : EIO;
            memset(begin, 0, total);
            errno = p->io_errno;
            return 1;
        }

        /* 4. 仅在内核确认两条消息全部完成后，累加流量统计并推进下一块寄存器地址与缓冲指针 */
        p->read_payload_bytes += size;
        reg += size;
        data += size;
        count -= size;
    }
    return 0;
}

uint8_t WrMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t count) {
    while (count) {
        if (!platform_ready(p)) {
            return 1;
        }

        /* 1. 单次最多截取 256 字节，拼入 [2 字节大端寄存器地址 + 数据载荷] 连续发送缓冲 */
        uint16_t size = count > I2C_CHUNK_BYTES ? I2C_CHUNK_BYTES : (uint16_t)count;
        uint8_t buffer[I2C_CHUNK_BYTES + I2C_REGISTER_BYTES] = {(uint8_t)(reg >> 8), (uint8_t)reg};
        memcpy(buffer + I2C_REGISTER_BYTES, data, size);

        /* 2. 单条写消息完成 16 位寄存器地址与数据载荷的连续下发 */
        struct i2c_msg message = {
            .addr = p->address >> 1,
            .flags = 0,
            .len = (uint16_t)(size + I2C_REGISTER_BYTES),
            .buf = buffer,
        };
        struct i2c_rdwr_ioctl_data request = {.msgs = &message, .nmsgs = 1};

        int result = ioctl(p->fd, I2C_RDWR, &request);
        if (result != 1) {
            p->io_errno = result < 0 ? errno : EIO;
            errno = p->io_errno;
            return 1;
        }

        p->write_payload_bytes += size;
        reg += size;
        data += size;
        count -= size;
    }
    return 0;
}

uint8_t RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *v) {
    return RdMulti(p, reg, v, 1);
}

uint8_t WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t v) {
    return WrMulti(p, reg, &v, 1);
}

uint8_t WaitMs(VL53L5CX_Platform *p, uint32_t ms) {
    if (!platform_ready(p)) {
        return 1;
    }

    struct timespec wait = {.tv_sec = ms / 1000, .tv_nsec = (long)(ms % 1000) * 1000000L};
    /* nanosleep 若被系统信号打断会返回非零并将剩余未睡完的时间写回 wait */
    while (nanosleep(&wait, &wait)) {
        if (errno != EINTR) {
            if (p) {
                p->io_errno = errno;
            }
            return 1;
        }
        /* 若打断我们的是退出信号或已到超时截止时间，platform_ready 会返回 0 从而提前结束等待 */
        if (!platform_ready(p)) {
            return 1;
        }
        /* 主循环传入 p==NULL 做空闲轮询休眠时，一旦收到信号立即返回 0 交回主循环收尾退出 */
        if (!p) {
            return 0;
        }
    }
    return platform_ready(p) ? 0 : 1;
}

void SwapBuffer(uint8_t *data, uint16_t size) {
    /* VL53L5CX 内部按大端 32 位字组织测距数据包，主机侧按每 4 字节一组首尾对调还原为小端序 */
    for (uint16_t index = 0; index + 3 < size; index += 4) {
        uint8_t first = data[index];
        uint8_t second = data[index + 1];
        data[index] = data[index + 3];
        data[index + 1] = data[index + 2];
        data[index + 2] = second;
        data[index + 3] = first;
    }
}