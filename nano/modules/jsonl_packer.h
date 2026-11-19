/**
 * @file jsonl_packer.h
 * @brief 采集数据 JSONL（每行一条独立 JSON 对象）格式化与原子发送模块头文件
 * @note 输出协议遵循 schema=1、source="NANO"，共编码三类实时消息：
 *       1. "tof"       : 64 区测距距离（mm）、目标状态码、信号/环境光强度、标准差与 I²C 耗时统计；
 *       2. "attitude"  : 飞控欧拉角姿态（度）及飞控开机时钟与本地接收时钟双时间戳；
 *       3. "heartbeat" : 飞控解锁状态（armed）与自驾仪固件类型。
 */
#ifndef DRONE_NANO_JSONL_PACKER_H
#define DRONE_NANO_JSONL_PACKER_H

#include "bsp/bsp_output.h"
#include "tof_vl53l5cx.h"

/* 单行 JSON 组装缓冲区大小（对齐 Linux 默认管道原子写入上限 4096 字节） */
enum { JSONL_RECORD_CAPACITY = 4096 };

/* ===================== 打包器实例与元数据结构体 ===================== */

/**
 * @brief JSONL 行组装打包器实例
 */
typedef struct {
    char record[JSONL_RECORD_CAPACITY]; // 单条 JSON 文本拼接缓冲区
    size_t length;                      // 当前正在拼接的字节长度
    bool valid;                         // 当前记录有效标志；一旦发生格式化错误或缓冲溢出立即锁存为 false
    unsigned vehicle;                   // 当前无人机编号（写入每条记录的 "vehicle" 字段）
    const BspOutputInstance *output;    // 绑定的底层标准输出流实例指针
} JsonlPacker;

/**
 * @brief MAVLink 消息公共包头与接收统计元数据
 */
typedef struct {
    unsigned system_id;        // 发送端 MAVLink 系统 ID（通常飞控为 1）
    unsigned component_id;     // 发送端 MAVLink 组件 ID（通常自驾仪为 1）
    unsigned sequence;         // MAVLink 包序号（0～255 循环，用于上位机观察串口丢包）
    uint64_t rx_monotonic_us;  // Nano 串口读出该批字节时的本地单调时钟微秒数
    uint64_t uart_bytes_total; // 自程序启动以来串口累计收到的原始总字节数
} JsonlMavlinkMetadata;

/* ===================== 打包输出接口 ===================== */

/**
 * @brief 初始化 JSONL 打包器并绑定底层输出流与无人机编号
 * @param packer  待初始化的打包器实例指针
 * @param output  已初始化的标准输出流实例指针（须存活至最后一次打包结束）
 * @param vehicle 无人机编号（0～245）
 */
void JsonlPackerInit(JsonlPacker *packer, const BspOutputInstance *output, unsigned vehicle);

/**
 * @brief 将单颗 ToF 传感器的 64 区最新测距结果编码为一条 JSONL 并原子写出
 * @param packer 打包器实例指针
 * @param sensor 已读回有效数据的 ToF 传感器实例指针（仅在整行成功写出后才会令 sensor->sequence 自增）
 * @return 0 表示完整写出成功，-1 表示缓冲超限或底层输出失败
 */
int JsonlPackToF(JsonlPacker *packer, ToFInstance *sensor);

/**
 * @brief 将飞控姿态消息编码为一条 type="attitude" 的 JSONL 并原子写出
 * @param packer    打包器实例指针
 * @param metadata  MAVLink 包头与本地接收时间元数据
 * @param boot_ms   飞控自上电以来的毫秒时间戳（内部乘以 1000 转为 source_time_us）
 * @param roll_deg  横滚角（单位：度，须为有限浮点数）
 * @param pitch_deg 俯仰角（单位：度，须为有限浮点数）
 * @param yaw_deg   偏航角（单位：度，须为有限浮点数）
 * @return 0 表示完整写出成功，-1 表示缓冲超限或底层输出失败
 */
int JsonlPackAttitude(JsonlPacker *packer, const JsonlMavlinkMetadata *metadata,
                     uint32_t boot_ms, double roll_deg, double pitch_deg, double yaw_deg);

/**
 * @brief 将飞控心跳包编码为一条 type="heartbeat" 的 JSONL 并原子写出
 * @param packer    打包器实例指针
 * @param metadata  MAVLink 包头与本地接收时间元数据
 * @param armed     飞控电机当前是否已解锁（true 已解锁，false 未解锁）
 * @param autopilot 飞控自驾仪固件类型编号（MAV_AUTOPILOT 枚举值，如 PX4 为 12）
 * @return 0 表示完整写出成功，-1 表示缓冲超限或底层输出失败
 */
int JsonlPackHeartbeat(JsonlPacker *packer, const JsonlMavlinkMetadata *metadata,
                      bool armed, unsigned autopilot);

#endif