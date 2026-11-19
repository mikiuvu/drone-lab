/**
 * @file mavlink_rx.h
 * @brief 飞控 MAVLink 串口接收与姿态/心跳解析模块头文件
 * @note 负责从只读串口非阻塞读取字节流，送入 MAVLink 通道 0 状态机完成校验与解帧：
 *       - 收到 ATTITUDE (#30)  : 过滤非有限浮点后将弧度换算为角度制输出；
 *       - 收到 HEARTBEAT (#0)  : 提取电机解锁标志与飞控类型输出；
 *       - 其余消息或 CRC 损坏帧 : 由解析器自动丢弃，不阻塞主循环、不向飞控回传任何数据。
 */
#ifndef DRONE_NANO_MAVLINK_RX_H
#define DRONE_NANO_MAVLINK_RX_H

#include "bsp/bsp_uart.h"
#include "jsonl_packer.h"

/* ===================== 配置、实例与返回状态定义 ===================== */

/**
 * @brief MAVLink 接收模块初始化配置结构体
 */
typedef struct {
    BspUart_Init_Config_s uart; // 底层串口设备路径与波特率配置
} MavlinkRx_Init_Config_s;

/**
 * @brief MAVLink 接收模块运行时实例结构体
 */
typedef struct {
    BspUartInstance uart;      // 底层只读非阻塞串口实例
    uint64_t uart_bytes_total; // 串口累计读取到的原始总字节数（含未通过 CRC 校验的字节，用于链路诊断）
} MavlinkRxInstance;

/**
 * @brief 单轮 MAVLink 轮询解析结果枚举
 */
typedef enum {
    MAVLINK_RX_OK,           // 本轮接收解析完成（或当前串口暂无新字节）
    MAVLINK_RX_SERIAL_ERROR, // 底层串口发生读取错误或设备断开（对应进程退出码 EXIT_SERIAL）
    MAVLINK_RX_OUTPUT_ERROR, // 解析成功后写出 JSONL 失败（对应进程退出码 EXIT_OUTPUT）
} MavlinkRxResult;

/* ===================== 模块生命周期与轮询接口 ===================== */

/**
 * @brief 初始化 MAVLink 接收串口并清零累计字节计数
 * @param receiver 待初始化的接收模块实例指针
 * @param config   串口路径与波特率配置指针
 * @return 0 表示初始化成功，-1 表示底层串口打开或配置失败
 */
int MavlinkRxInit(MavlinkRxInstance *receiver, const MavlinkRx_Init_Config_s *config);

/**
 * @brief 执行一轮有界限流的串口读取与 MAVLink 逐字节解析
 * @param receiver 已初始化的接收模块实例指针
 * @param packer   用于输出 attitude / heartbeat 记录的 JSONL 打包器指针
 * @param running  全局运行标志指针（收到退出信号时提前跳出批次循环）
 * @return 见 MavlinkRxResult 枚举说明
 * @note 单次调用最多读取 4 批、每批 2048 字节（上限 8 KB），防止高波特率串口持续涌入数据时饿死 ToF 测距轮询；
 *       跨批次拆分到达的半包数据会自动保存在 MAVLink 通道 0 的内部静态组帧缓冲区中，下次调用继续拼接。
 */
MavlinkRxResult MavlinkRxTask(MavlinkRxInstance *receiver, JsonlPacker *packer,
                             const volatile sig_atomic_t *running);

/**
 * @brief 关闭 MAVLink 接收串口并释放资源
 * @param receiver 接收模块实例指针
 */
void MavlinkRxDeInit(MavlinkRxInstance *receiver);

#endif