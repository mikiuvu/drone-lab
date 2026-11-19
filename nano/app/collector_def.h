/**
 * @file collector_def.h
 * @brief Nano 机载采集器应用层全局常量、退出码与总配置结构体定义
 * @note 集中汇总整机传感器容量上限、进程退出状态码表与运行期外设总配置结构体。
 *       区别在于：Linux 采集程序支持通过命令行参数（--sensor / --hz / --mavlink 等）动态填入
 *       Collector_Config_s，换串口或改频率时无需修改头文件重新编译。
 */
#ifndef DRONE_NANO_COLLECTOR_DEF_H
#define DRONE_NANO_COLLECTOR_DEF_H

#include "modules/mavlink_rx.h"
#include "modules/tof_vl53l5cx.h"

/* ===================== 硬件容量上限 ===================== */

/* 单台无人机最多同时接入的 VL53L5CX 8×8 测距传感器数量 */
enum { COLLECTOR_MAX_SENSORS = 2 };

/* ===================== 进程退出状态码表（实机排错速查） ===================== */

/**
 * @brief 采集器进程退出码定义（上位机与 SSH 终端可根据 $? 直接定位故障点）
 */
typedef enum {
    COLLECTOR_OK = 0, // 正常结束（例如收到 Ctrl+C / SIGTERM 信号安全停机，或查询 --help）
    EXIT_INIT = 1,    // 初始化阶段失败（注册系统信号失败、传感器未探测到或固件烧录失败）
    EXIT_ARGS = 2,    // 命令行参数错误（缺少必选参数、数字格式非法、两颗传感器共用同一总线与地址等）
    EXIT_LOCK = 3,    // 单实例锁冲突（后台已有另一个 drone-nano 进程正在运行，需先停止旧进程）
    EXIT_SENSOR = 4,  // 运行期传感器故障（I²C 通信断开、连续 5 秒无新数据超时，或退出时停机指令失败）
    EXIT_SERIAL = 5,  // 飞控串口故障（串口设备不存在、权限不足、读取报错或运行中途串口线拔出）
    EXIT_OUTPUT = 6,  // 标准输出流故障（下游消费进程卡死导致管道写满、SSH/管道断开或发生半行短写）
} CollectorExitCode;

/* ===================== 整机运行期总配置结构体 ===================== */

/**
 * @brief 采集器整机初始化配置表（由 CollectorParseArgs 解析命令行参数生成，只读传入 CollectorInit）
 */
typedef struct {
    ToF_Init_Config_s sensors[COLLECTOR_MAX_SENSORS]; // 最多两颗 ToF 传感器的总线路径、7 位地址与帧率配置
    unsigned sensor_count;                            // 本次实际启用的 ToF 传感器数量（1 或 2）
    MavlinkRx_Init_Config_s mavlink;                  // 可选飞控 MAVLink 串口配置；mavlink.uart.path 为 NULL 时禁用串口接收
    unsigned vehicle;                                 // 当前无人机编号（默认 0，范围 0～245，用于多机数据区分）
} Collector_Config_s;

#endif