/**
 * @file bsp_uart.h
 * @brief Linux 串口（UART）板级支持包头文件
 * @note 面向飞控 MAVLink 遥测接收设计：串口固定以“只读 + 非阻塞 + 原始二进制模式（Raw Mode）”工作，
 *       从物理与驱动层面保证采集器只听不发，绝不会向飞控误发任何字节。
 */
#ifndef DRONE_NANO_BSP_UART_H
#define DRONE_NANO_BSP_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <sys/types.h>

/* ===================== 串口配置与实例结构体 ===================== */

/**
 * @brief 串口初始化配置结构体（由上层模块填充后传入 BspUartInit）
 */
typedef struct {
    const char *path; // Linux 串口设备节点路径，例如 "/dev/ttyS1" 或 "/dev/ttyUSB0"
    unsigned baud;    // 通信波特率（单位 bit/s），支持 57600 / 115200 / 230400 / 460800 / 921600
} BspUart_Init_Config_s;

/**
 * @brief 串口运行时实例句柄（持有底层设备文件描述符）
 */
typedef struct {
    int fd; // 已打开的串口设备文件描述符；未启用或已关闭时为 -1
} BspUartInstance;

/* ===================== 串口操作接口 ===================== */

/**
 * @brief 检查给定的十进制波特率是否在受支持的白名单内
 * @param baud 待检查的波特率数值（如 115200）
 * @return true 表示支持该波特率，false 表示不支持
 */
bool BspUartSupportsBaud(unsigned baud);

/**
 * @brief 打开并配置只读非阻塞原始串口
 * @param uart   待初始化的串口实例指针（失败时其 fd 会被置为 -1）
 * @param config 串口路径与波特率配置结构体指针
 * @return 0 表示初始化成功，-1 表示设备打开失败或 termios 参数设置失败
 */
int BspUartInit(BspUartInstance *uart, const BspUart_Init_Config_s *config);

/**
 * @brief 非阻塞轮询并读取一次串口接收缓冲（零等待，不卡住主循环）
 * @param uart     已初始化的串口实例指针
 * @param buffer   用于存放所读字节的目标缓冲区
 * @param capacity 目标缓冲区的最大字节容量
 * @return >0 表示本次实际读到的字节数；
 *          0 表示当前串口无新数据可读（或被信号临时打断），主循环可继续去读传感器；
 *         -1 表示串口发生硬件错误、USB 拔出或对端挂断（errno 标明具体原因）
 */
ssize_t BspUartPollRead(const BspUartInstance *uart, void *buffer, size_t capacity);

/**
 * @brief 关闭串口设备并复位实例文件描述符为 -1（未打开时调用安全无副作用）
 * @param uart 串口实例指针
 */
void BspUartDeInit(BspUartInstance *uart);

#endif