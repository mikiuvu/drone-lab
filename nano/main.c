/**
 * @file main.c
 * @brief LicheeRV Nano 机载传感器与飞控姿态采集程序总入口
 * @note 程序整体执行链路：
 *       1. CollectorParseArgs : 解析并校验命令行参数，生成 Collector_Config_s 配置结构体；
 *       2. sigaction          : 注册退出与断管信号（只置位原子标志，不在中断上下文做耗时 I/O）；
 *       3. CollectorInit      : 加单实例锁、配置非阻塞 stdout、打开只读飞控串口、烧录并启动 VL53L5CX；
 *       4. CollectorTask      : 单线程周期轮询串口 MAVLink 与最多两颗 ToF 传感器，逐行原子输出 JSONL；
 *       5. CollectorDeInit    : 无论正常结束还是故障跳出，统一发送传感器停止测距指令并关闭全部句柄。
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "app/collector_app.h"

/*
 * 全局运行状态标志（由异步信号回调置零，主循环据此安全跳出）：
 * sig_atomic_t 保证信号异步触发时读写该变量是不可分割的原子操作。
 */
static volatile sig_atomic_t running = 1;

/**
 * @brief 系统信号异步回调函数（仅将 running 置 0，资源释放交由主循环跳出后在 CollectorDeInit 中安全执行）
 */
static void interrupted(int signal_number) {
    (void)signal_number;
    running = 0;
}

int main(int argc, char **argv) {
    running = 1;

    /* 1. 解析命令行参数填充整机配置表 */
    Collector_Config_s config;
    CollectorParseResult parsed = CollectorParseArgs(&config, argc, argv);
    if (parsed != COLLECTOR_ARGS_OK) {
        return parsed == COLLECTOR_ARGS_HELP ? COLLECTOR_OK : EXIT_ARGS;
    }

    /*
     * 2. 注册三类关键系统信号：
     *    - SIGINT  : 终端按下 Ctrl+C
     *    - SIGTERM : 上位机点击“停止采集”或执行 kill -TERM
     *    - SIGPIPE : 下游接收管道断开（拦截它以防进程被内核直接杀死，确保还能执行传感器停机清理）
     */
    struct sigaction action = {.sa_handler = interrupted};
    sigemptyset(&action.sa_mask);
    if (sigaction(SIGINT, &action, NULL) ||
        sigaction(SIGTERM, &action, NULL) ||
        sigaction(SIGPIPE, &action, NULL)) {
        return EXIT_INIT;
    }

    /* 3. 初始化硬件模块 -> 循环执行单拍采集任务 -> 统一停机清理并返回退出码 */
    CollectorApp app;
    CollectorExitCode result = CollectorInit(&app, &config, &running);
    while (result == COLLECTOR_OK && running) {
        result = CollectorTask(&app);
    }
    return CollectorDeInit(&app, result);
}