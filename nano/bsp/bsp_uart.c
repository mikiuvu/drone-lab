/**
 * @file bsp_uart.c
 * @brief Linux termios 原始串口初始化与 poll 非阻塞接收实现
 */
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif

#include "bsp_uart.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <termios.h>
#include <unistd.h>

/**
 * @brief 将数值型波特率映射为 Linux 内核 termios 所需的 Bxxxx 宏常量
 */
static bool serial_speed(unsigned baud, speed_t *speed) {
    switch (baud) {
        case 57600:
            *speed = B57600;
            break;
        case 115200:
            *speed = B115200;
            break;
        case 230400:
            *speed = B230400;
            break;
        case 460800:
            *speed = B460800;
            break;
        case 921600:
            *speed = B921600;
            break;
        default:
            return false;
    }
    return true;
}

bool BspUartSupportsBaud(unsigned baud) {
    speed_t speed;
    return serial_speed(baud, &speed);
}

int BspUartInit(BspUartInstance *uart, const BspUart_Init_Config_s *config) {
    uart->fd = -1;
    speed_t speed;
    if (!serial_speed(config->baud, &speed)) {
        errno = EINVAL;
        return -1;
    }

    /*
     * 1. 打开串口设备节点：
     *    - O_RDONLY  : 只读打开，禁止向飞控发送数据
     *    - O_NOCTTY  : 不将该串口设为当前进程的控制终端，防止串口收到特殊字符终止本进程
     *    - O_NONBLOCK: 非阻塞打开与读写，无数据时立即返回而不挂起主线程
     *    - O_CLOEXEC : 若产生子进程自动关闭该句柄，避免句柄泄漏
     */
    int fd = open(config->path, O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        perror(config->path);
        return -1;
    }

    struct termios tty;
    if (tcgetattr(fd, &tty)) {
        perror("tcgetattr");
        close(fd);
        return -1;
    }

    /*
     * 2. 配置为原始二进制传输模式（Raw Mode）：
     *    Linux 串口默认按字符终端工作（会把 0x0D 转成 0x0A、遇到 0x03 当 Ctrl+C 处理并按行缓冲），
     *    调用 cfmakeraw 关闭所有字符转义、回显与奇偶校验，确保 MAVLink 二进制帧原样透传；
     *    同时开启接收器（CREAD）、忽略调制解调器控制线（CLOCAL）并关闭硬件流控（~CRTSCTS）。
     */
    cfmakeraw(&tty);
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    if (cfsetispeed(&tty, speed) || cfsetospeed(&tty, speed) ||
        tcsetattr(fd, TCSANOW, &tty)) {
        perror("UART configure");
        close(fd);
        return -1;
    }

    uart->fd = fd;
    return 0;
}

ssize_t BspUartPollRead(const BspUartInstance *uart, void *buffer, size_t capacity) {
    /* 1. timeout=0 立即查询内核接收缓冲区状态，不阻塞等待 */
    struct pollfd descriptor = {.fd = uart->fd, .events = POLLIN};
    int events = poll(&descriptor, 1, 0);
    if (events < 0) {
        /* 若仅被系统信号中断则本轮视作无数据，其余负值代表底层描述符异常 */
        return errno == EINTR ? 0 : -1;
    }
    if (!events) {
        return 0;
    }
    /* 2. 检查串口错误、USB 转串口拔出挂断（POLLHUP）或无效句柄（POLLNVAL） */
    if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        errno = EIO;
        return -1;
    }
    if (!(descriptor.revents & POLLIN)) {
        return 0;
    }

    /* 3. 从内核缓冲区取走可读字节；若读到 0 字节代表文件流已到末尾（EOF/对端关闭），按断线报错 */
    ssize_t count = read(uart->fd, buffer, capacity);
    if (count < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
            return 0;
        }
        return -1;
    }
    if (!count) {
        errno = EIO;
        return -1;
    }
    return count;
}

void BspUartDeInit(BspUartInstance *uart) {
    if (uart->fd >= 0) {
        close(uart->fd);
        uart->fd = -1;
    }
}