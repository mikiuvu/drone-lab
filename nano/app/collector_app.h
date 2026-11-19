/**
 * @file collector_app.h
 * @brief Nano 机载采集器应用层总控头文件（参数解析 + Init / Task / DeInit 生命周期）
 * @note 应用层负责把底层 BSP（文件锁、标准输出流、串口）与功能模块（ToF 测距、MAVLink 解析、JSONL 打包）
 *       装配到同一个 CollectorApp 实例中，并在单线程主循环中按固定顺序调度执行。
 */
#ifndef DRONE_NANO_COLLECTOR_APP_H
#define DRONE_NANO_COLLECTOR_APP_H

#include "collector_def.h"

/* ===================== 参数解析结果与总控实例结构体 ===================== */

/**
 * @brief 命令行参数解析结果状态
 */
typedef enum {
    COLLECTOR_ARGS_OK,      // 参数合法，已完整填入 Collector_Config_s
    COLLECTOR_ARGS_HELP,    // 用户传入了 --help，已打印用法说明，程序应直接以 0 退出
    COLLECTOR_ARGS_INVALID, // 参数缺失、数值越界或语法不合法，已打印错误提示，应以 EXIT_ARGS (2) 退出
} CollectorParseResult;

/**
 * @brief 采集器应用总控实例（汇总持有全部模块实例与系统句柄，避免散落的全局变量）
 */
typedef struct {
    ToFInstance sensors[COLLECTOR_MAX_SENSORS]; // 两颗 VL53L5CX 测距模块实例
    unsigned sensors_attempted;                 // 已进入初始化流程的传感器个数（决定退出清理时需要遍历几颗）
    MavlinkRxInstance mavlink;                  // 飞控 MAVLink 串口接收与解析模块实例
    BspOutputInstance output;                   // 标准输出管道原子写入控制实例
    JsonlPacker packer;                         // JSONL 格式化打包器实例
    int lock_fd;                                // /tmp/drone-nano.lock 单实例排他锁文件句柄
    const volatile sig_atomic_t *running;       // 指向 main.c 中由信号回调置零的全局运行标志
} CollectorApp;

/* ===================== 应用层生命周期接口 ===================== */

/**
 * @brief 解析并严格校验命令行参数，生成整机运行配置表
 * @param config 输出参数：解析成功后写入完整的传感器、串口与飞机编号配置（串口路径直接引用 argv 字符串）
 * @param argc   命令行参数个数
 * @param argv   命令行参数字符串数组
 * @return 见 CollectorParseResult 枚举说明
 */
CollectorParseResult CollectorParseArgs(Collector_Config_s *config, int argc, char **argv);

/**
 * @brief 整机初始化总入口：依次获取单实例锁、配置 stdout、打开飞控串口、启动各颗 ToF 传感器
 * @param app     待初始化的应用总控实例指针
 * @param config  已通过校验的整机配置表指针
 * @param running 全局运行标志指针（生命周期须保持至 CollectorDeInit 结束）
 * @return COLLECTOR_OK (0) 表示全部就绪；非零值表示对应阶段初始化失败
 * @attention 即使本函数返回非零错误码，调用方也必须继续调用 CollectorDeInit(&app, result) 完成已开资源的回收！
 */
CollectorExitCode CollectorInit(CollectorApp *app, const Collector_Config_s *config,
                                const volatile sig_atomic_t *running);

/**
 * @brief 应用主循环单拍调度任务（穿插轮询飞控串口与各颗 ToF 传感器，空闲休眠 2 ms）
 * @param app 已初始化的应用总控实例指针
 * @return COLLECTOR_OK (0) 表示本拍正常完成；非零退出码表示发生设备、串口或输出故障，主循环应立即退出
 */
CollectorExitCode CollectorTask(CollectorApp *app);

/**
 * @brief 整机反初始化与清理总入口：停止所有已启动传感器的激光测距、关闭串口、恢复 stdout 并释放文件锁
 * @param app    应用总控实例指针
 * @param result 主循环或初始化阶段的当前退出码（若此前为 0 但清理停机失败，则升级为对应硬件故障码；若已有故障码则优先保留原故障原因）
 * @return 最终作为进程退出状态返回的 CollectorExitCode
 */
CollectorExitCode CollectorDeInit(CollectorApp *app, CollectorExitCode result);

#endif