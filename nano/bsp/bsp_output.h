/**
 * @file bsp_output.h
 * @brief 单实例进程排他锁与标准输出（stdout）非阻塞原子写入板级封装
 * @note 采集程序通过标准输出（stdout）向上位机 SSH 通道或下游桥接进程输送 JSONL 数据流。
 *       本文件负责两项系统级保护：
 *       1. 通过 /tmp/drone-nano.lock 文件锁保证同一时刻全板只有一个采集实例访问传感器；
 *       2. 限制单条输出不超过 Linux 管道原子写上限（PIPE_BUF，通常为 4096 B）并设为非阻塞，
 *          确保下游消费者卡慢或断开时立刻报错停机，绝不写出半截损坏的 JSON 行。
 */
#ifndef DRONE_NANO_BSP_OUTPUT_H
#define DRONE_NANO_BSP_OUTPUT_H

#include <signal.h>
#include <stddef.h>

/* ===================== 标准输出流实例结构体 ===================== */

/**
 * @brief 标准输出流控制实例
 */
typedef struct {
    int original_flags;                  // 进入程序前 stdout 原本的 fcntl 状态标志，退出时用于恢复现场；未保存时为 -1
    size_t atomic_limit;                 // 单次允许写出的最大字节上限（取缓冲区容量与管道 PIPE_BUF 的较小值）
    const volatile sig_atomic_t *running;// 指向全局运行标志，用于在系统调用被信号打断时判断是否继续重试
} BspOutputInstance;

/* ===================== 排他锁与输出流接口 ===================== */

/**
 * @brief 获取采集器全局单实例文件排他锁（/tmp/drone-nano.lock）
 * @return >=0 表示成功拿到锁并返回锁文件描述符；-1 表示已有另一个采集进程正在运行或无权限创建锁
 */
int BspLockAcquire(void);

/**
 * @brief 释放并关闭单实例文件排他锁（进程退出或调用本函数关闭句柄后内核自动解锁）
 * @param fd BspLockAcquire 返回的锁文件描述符（传入负数时安全忽略）
 */
void BspLockRelease(int fd);

/**
 * @brief 初始化标准输出流：保存原标志、查询管道原子写上限并开启 O_NONBLOCK 非阻塞模式
 * @param output   待初始化的输出流实例指针
 * @param capacity 上层行缓冲区的最大字节容量（如 4096）
 * @param running  全局运行标志指针（生命周期须覆盖至 BspOutputDeInit）
 * @return 0 表示配置成功，-1 表示查询或设置 stdout 属性失败
 */
int BspOutputInit(BspOutputInstance *output, size_t capacity,
                  const volatile sig_atomic_t *running);

/**
 * @brief 向标准输出一次性完整写出整条记录（保证整行成功或整行失败）
 * @param output 已初始化的输出流实例指针
 * @param data   包含末尾换行符 '\n' 的完整记录首地址
 * @param length 待写出的字节总长度
 * @return 0 表示全部字节一次性写出成功；-1 表示超长（EMSGSIZE）、管道满背压（EAGAIN）、断管（EPIPE）或短写（EIO）
 */
int BspOutputWrite(const BspOutputInstance *output, const char *data, size_t length);

/**
 * @brief 恢复标准输出原有的阻塞/状态标志（初始化中途失败时调用同样安全）
 * @param output 输出流实例指针
 * @return 0 表示恢复成功或无需恢复，-1 表示 fcntl 恢复调用失败
 */
int BspOutputDeInit(BspOutputInstance *output);

#endif