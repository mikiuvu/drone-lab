/**
 * @file platform.h
 * @brief ST VL53L5CX 官方驱动（ULD）的 Linux I²C 硬件抽象层头文件
 * @note ST 官方驱动源码（vl53l5cx_api.c）不直接操作硬件外设，而是固定包含本文件名为
 *       "platform.h" 的头文件，并通过调用下方声明的 RdMulti / WrMulti / WaitMs / SwapBuffer
 *       完成全部寄存器读写、延时与字节序转换。此接口访问真实总线，离线仿真不经过此层。
 */
#ifndef DRONE_PLATFORM_H
#define DRONE_PLATFORM_H

#include <stdint.h>
#include <string.h>
#include <signal.h>

/* ===================== 传感器底层总线句柄 ===================== */

/**
 * @brief 单颗 VL53L5CX 传感器的底层总线与运行状态句柄
 * @note 该结构体会被内嵌在每个传感器的 VL53L5CX_Configuration.platform 成员中，
 *       多颗传感器各自独立持有一份实例，互不干扰。
 */
typedef struct {
    uint16_t address;                    // ULD 8 位设备地址（即 7 位 I²C 地址左移 1 位，例如 0x29 << 1 = 0x52）
    int fd;                              // Linux 打开 /dev/i2c-N 后返回的文件描述符；未打开时为 -1
    const volatile sig_atomic_t *running;// 指向全局运行标志的指针；收到退出信号变为 0 时中止后续总线传输
    uint64_t deadline_us;                // 操作超时截止时刻（单调时钟微秒）；0 表示不限时，用于防止固件下载或停机卡死
    int io_errno;                        // 错误锁存器：记录首次发生的系统 errno，阻止驱动在断线后继续盲目收发；重用前由调用方清零
    uint64_t read_payload_bytes;         // 累计成功读取的有效寄存器数据字节数（不含设备地址、寄存器号及 ACK 开销）
    uint64_t write_payload_bytes;        // 累计成功写入的有效寄存器数据字节数（不含设备地址、寄存器号及 ACK 开销）
} VL53L5CX_Platform;

/* ===================== ST ULD 驱动输出裁剪宏 ===================== */
/*
 * VL53L5CX 每帧结果包含多个可选数据块，单帧需要通过 I²C 读取的总字节数完全由下方宏决定：
 *   - 每个测距分区（共 8×8 = 64 区）仅保留最近/最强的 1 个目标；
 *   - 关闭未写入 JSONL 的有效 SPAD 数量、反射率百分比与运动指示器块；
 *   - 仅关闭 SPAD 和反射率时单帧为 1116 B，关闭占 144 B 的运动指示块后降至 972 B，
 *     在 10 Hz 采样下每颗传感器每秒可减少约 1.4 kB 的 I²C 总线占用。
 */
#define VL53L5CX_NB_TARGET_PER_ZONE 1U
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L5CX_DISABLE_MOTION_INDICATOR

/* ===================== ST ULD 要求的底层接口函数 ===================== */

/**
 * @brief 读取单个 16 位寄存器地址处的 1 字节数据
 * @param p   传感器底层平台句柄指针（须已打开有效 fd）
 * @param reg 传感器内部 16 位寄存器地址
 * @param v   用于接收读取字节的输出指针
 * @return 0 表示成功，1 表示取消、超时或总线传输失败
 */
uint8_t RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *v);

/**
 * @brief 向单个 16 位寄存器地址写入 1 字节数据
 * @param p   传感器底层平台句柄指针（须已打开有效 fd）
 * @param reg 传感器内部 16 位寄存器地址
 * @param v   待写入的单字节数值
 * @return 0 表示成功，1 表示取消、超时或总线传输失败
 */
uint8_t WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t v);

/**
 * @brief 连续读取多个寄存器字节（超过 256 字节时自动分块）
 * @param p     传感器底层平台句柄指针（不得为空）
 * @param reg   起始 16 位寄存器地址，每读完一块自动向后递增
 * @param data  接收数据的缓冲区（容量至少为 count 字节）
 * @param count 需要读取的总字节数
 * @return 0 表示全部读取成功；1 表示失败（失败时整个输出缓冲区会被清零）
 * @attention 每块使用一次 I2C_RDWR 组合事务（写寄存器地址 + Repeated Start + 读数据）；
 *            deadline_us 仅在两次系统调用之间检查，无法强行打断内核正在执行的单次 ioctl。
 */
uint8_t RdMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t count);

/**
 * @brief 连续向多个寄存器写入数据（用于常规配置及约 84 KB 的传感器固件烧录）
 * @param p     传感器底层平台句柄指针（不得为空）
 * @param reg   起始 16 位寄存器地址，每写完一块自动向后递增
 * @param data  待发送的数据源缓冲区（至少包含 count 字节）
 * @param count 需要写入的总字节数（内部按每块最多 256 字节拆分发送）
 * @return 0 表示全部写入成功；1 表示失败（中途失败时已成功写入的前序分块无法回滚）
 */
uint8_t WrMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t count);

/**
 * @brief 毫秒级延时等待，支持退出信号唤醒与超时截止检查
 * @param p  传感器平台句柄指针；传 NULL 时作为主循环通用休眠（被信号打断后直接返回 0 以便主循环退出）
 * @param ms 需要等待的毫秒数
 * @return 0 表示等待正常结束（或 p==NULL 时被退出信号唤醒）；1 表示检测到平台错误、超时或取消
 */
uint8_t WaitMs(VL53L5CX_Platform *p, uint32_t ms);

/**
 * @brief 按 4 字节（32 位字）为单位原地翻转字节序（大端 <-> 小端互转）
 * @param data 待翻转的可写字节缓冲区
 * @param size 缓冲区字节长度；末尾不足 4 字节的余数部分保持原样不动
 */
void SwapBuffer(uint8_t *data, uint16_t size);

/**
 * @brief 获取 Linux 系统单调递增时钟（CLOCK_MONOTONIC）的微秒计数值
 * @return 自系统启动以来的微秒数；系统调用异常时打印错误并返回 0
 * @note 单调递增且不受系统日历时间跳变影响；与飞控开机时钟相互独立，二者不可直接相减
 */
uint64_t monotonic_us(void);

#endif