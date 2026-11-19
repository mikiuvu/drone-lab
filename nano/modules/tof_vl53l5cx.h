/**
 * @file tof_vl53l5cx.h
 * @brief ST VL53L5CX 8×8 多区激光测距传感器模块头文件
 * @note 采用“配置结构体 ToF_Init_Config_s + 运行实例 ToFInstance”封装单颗传感器的完整生命周期：
 *       总线打开 -> 芯片在位探测 -> 烧录约 84 KB 内部固件 -> 设置 8×8 分辨率与帧率 ->
 *       启动测距 -> 非阻塞就绪轮询与读帧 -> 5 秒失帧看门狗 -> 退出时独立限时停机。
 */
#ifndef DRONE_NANO_TOF_VL53L5CX_H
#define DRONE_NANO_TOF_VL53L5CX_H

#include <stdbool.h>

#include "vl53l5cx_api.h"

/* ===================== 模块常量与状态定义 ===================== */

/* 固定工作在 8×8 分辨率模式，单帧共 64 个测距分区 */
enum { TOF_ZONE_COUNT = 64 };

/**
 * @brief 单颗 VL53L5CX 传感器的初始化配置结构体
 */
typedef struct {
    char bus[128];         // I²C 总线设备路径，例如 "/dev/i2c-1"
    unsigned address;      // 传感器 7 位 I²C 从机地址（出厂默认 0x29，有效范围 0x08～0x77）
    unsigned frequency_hz; // 8×8 模式下的测距输出频率（单位 Hz，硬件支持范围 1～15 Hz）
} ToF_Init_Config_s;

/**
 * @brief 单颗 VL53L5CX 传感器的运行时实例结构体（各传感器独立持有，不共享缓存）
 */
typedef struct {
    VL53L5CX_Configuration device; // ST 官方驱动句柄（内嵌 device.platform 底层 I²C 状态）
    VL53L5CX_ResultsData result;   // 最近一次成功读取的 64 区完整测距结果（距离、状态、信号强度等）
    unsigned index;                // 传感器零基编号（0 代表第 1 颗，1 代表第 2 颗，对应 JSONL 的 sensor 字段）
    uint64_t sequence;             // 当前传感器已成功输出的帧序号（从 0 开始，写出成功后才自增）
    uint64_t last_frame_us;        // 最近一次成功读完新帧的本地单调时钟微秒数（用于 5 秒失帧超时检测）
    uint64_t poll_start_us;        // 本轮查询数据就绪标志（check_data_ready）前的微秒时刻
    uint64_t read_start_us;        // 检测到数据就绪、开始读取整帧数据前的微秒时刻（作为本帧 source_time_us）
    uint64_t read_end_us;          // 整帧 64 区数据通过 I²C 读取完毕后的微秒时刻
    bool started;                  // 测距启动标志：一旦置 true，无论后续是否报错，退出时都必须发命令停止激光发射
} ToFInstance;

/**
 * @brief 单次调用 ToFTask 轮询后的返回状态枚举
 */
typedef enum {
    TOF_TASK_ERROR = -1, // I²C 通信失败或寄存器读取异常，上层应中止采集并进入清理
    TOF_TASK_IDLE,       // 传感器当前尚未产出新的一帧测距数据，主循环可继续处理其他任务
    TOF_TASK_FRAME,      // 已成功读回一整帧 64 区新数据，存放在 sensor->result 中待打包输出
    TOF_TASK_STOPPED,    // 轮询或读帧期间检测到外部退出信号（*running == 0），请求立即结束主循环
} ToFTaskResult;

/* ===================== 传感器生命周期与任务接口 ===================== */

/**
 * @brief 初始化单颗 VL53L5CX 传感器并启动连续测距（单颗总耗时上限 30 秒）
 * @param sensor  待初始化的零值传感器实例指针
 * @param config  总线路径、7 位地址与频率配置指针
 * @param index   传感器零基编号（0 或 1）
 * @param running 全局运行标志指针（生命周期须保持至 ToFDeInit 完成）
 * @return 0 表示启动成功，-1 表示打开总线、探测芯片、下载固件或启动测距失败
 * @attention 即使返回 -1（中途失败），调用方在退出前仍须对该实例调用 ToFDeInit 以关闭句柄并尝试停机。
 */
int ToFInit(ToFInstance *sensor, const ToF_Init_Config_s *config, unsigned index,
            const volatile sig_atomic_t *running);

/**
 * @brief 刷新失帧看门狗起始时间戳（应在所有传感器均初始化完毕后统一调用）
 * @param sensor 已初始化的传感器实例指针
 * @note 第 2 颗传感器通过 I²C 下载 84 KB 固件通常耗时数秒；若在第 1 颗启动时就开始计时，
 *       会导致刚进入主循环时第 1 颗就被误判为“超过 5 秒无数据”。
 */
void ToFBeginPolling(ToFInstance *sensor);

/**
 * @brief 执行一次传感器数据就绪查询，若就绪则整帧读入 sensor->result 并记录读取耗时
 * @param sensor 传感器实例指针
 * @return 见 ToFTaskResult 枚举说明
 */
ToFTaskResult ToFTask(ToFInstance *sensor);

/**
 * @brief 检查传感器是否已连续超过 5 秒未产出新帧（硬件死机或线缆松脱看门狗）
 * @param sensor 传感器实例指针
 * @return 0 表示正常未超时，-1 表示已超时 5 秒并已向 stderr 打印告警
 */
int ToFCheckTimeout(const ToFInstance *sensor);

/**
 * @brief 安全停止传感器激光测距并关闭 I²C 总线句柄
 * @param sensor 传感器实例指针
 * @return 0 表示正常停止并关闭，-1 表示发送停止测距指令失败（硬件状态未确认，但 fd 仍会被关闭）
 */
int ToFDeInit(ToFInstance *sensor);

#endif