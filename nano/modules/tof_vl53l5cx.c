/**
 * @file tof_vl53l5cx.c
 * @brief ST VL53L5CX 多区测距传感器初始化、轮询读帧、超时监测与安全停机实现
 */
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include "tof_vl53l5cx.h"

#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

int ToFInit(ToFInstance *sensor, const ToF_Init_Config_s *config, unsigned index,
            const volatile sig_atomic_t *running) {
    VL53L5CX_Platform *platform = &sensor->device.platform;
    sensor->index = index;
    platform->running = running;

    /* 1. 设置 30 秒初始化总超时截止时间，打开对应 /dev/i2c-N 总线，并将 7 位地址左移 1 位转为 ULD 8 位格式 */
    platform->deadline_us = monotonic_us() + 30000000ULL;
    platform->fd = open(config->bus, O_RDWR | O_CLOEXEC);
    platform->address = (uint16_t)(config->address << 1);
    if (platform->fd < 0) {
        perror(config->bus);
        return -1;
    }

    /* 2. 在位握手探测：读取芯片 Device ID 与 Revision ID，确认接线、供电与地址正确 */
    uint8_t alive = 0;
    fprintf(stderr, "Sensor %u: probe %s at 0x%02x\n", index + 1, config->bus, config->address);
    if (vl53l5cx_is_alive(&sensor->device, &alive) || !alive) {
        fprintf(stderr, "Sensor %u not detected\n", index + 1);
        return -1;
    }

    /*
     * 3. 加载内部固件并写入工作参数：
     *    VL53L5CX 芯片内部无掉电非易失固件区，每次上电都需由主机通过 vl53l5cx_init()
     *    经 I²C 写入约 84 KB 固件镜像，随后设为 8×8（64 区）模式及指定输出频率。
     */
    fprintf(stderr, "Sensor %u: loading ST firmware\n", index + 1);
    if (!*running || vl53l5cx_init(&sensor->device) ||
        !*running || vl53l5cx_set_resolution(&sensor->device, TOF_ZONE_COUNT) ||
        !*running || vl53l5cx_set_ranging_frequency_hz(&sensor->device, (uint8_t)config->frequency_hz) ||
        !*running) {
        fprintf(stderr, "Sensor %u initialization failed\n", index + 1);
        return -1;
    }

    /* 4. 在发出启动测距命令前先置 started=true：即使命令返回瞬间报错，硬件可能已开始发光，退出时也必须尝试关停 */
    sensor->started = true;
    if (vl53l5cx_start_ranging(&sensor->device) || !*running) {
        fprintf(stderr, "Sensor %u ranging start failed\n", index + 1);
        return -1;
    }

    /* 初始化完成，解除 30 秒单次期限限制，交由运行期的 5 秒失帧看门狗接管监测 */
    platform->deadline_us = 0;
    return 0;
}

void ToFBeginPolling(ToFInstance *sensor) {
    sensor->last_frame_us = monotonic_us();
}

ToFTaskResult ToFTask(ToFInstance *sensor) {
    const volatile sig_atomic_t *running = sensor->device.platform.running;
    uint8_t ready = 0;

    /* 1. 查询传感器内部新帧就绪寄存器，未就绪立即返回 IDLE 让出 CPU */
    sensor->poll_start_us = monotonic_us();
    if (vl53l5cx_check_data_ready(&sensor->device, &ready)) {
        fprintf(stderr, "Sensor %u readiness check failed\n", sensor->index + 1);
        return TOF_TASK_ERROR;
    }
    if (!*running) {
        return TOF_TASK_STOPPED;
    }
    if (!ready) {
        return TOF_TASK_IDLE;
    }

    /* 2. 新帧已就绪：记录读取起止单调时钟并一次性读回 64 区测距包（约 972 B 有效载荷） */
    sensor->read_start_us = monotonic_us();
    if (vl53l5cx_get_ranging_data(&sensor->device, &sensor->result)) {
        fprintf(stderr, "Sensor %u frame read failed\n", sensor->index + 1);
        return TOF_TASK_ERROR;
    }
    sensor->read_end_us = monotonic_us();
    sensor->last_frame_us = sensor->read_end_us;
    return *running ? TOF_TASK_FRAME : TOF_TASK_STOPPED;
}

int ToFCheckTimeout(const ToFInstance *sensor) {
    /* 连续 5 秒（5,000,000 微秒）未读到新帧视为传感器挂死或掉线 */
    if (monotonic_us() - sensor->last_frame_us > 5000000ULL) {
        fprintf(stderr, "Sensor %u: no new data for 5 seconds\n", sensor->index + 1);
        return -1;
    }
    return 0;
}

int ToFDeInit(ToFInstance *sensor) {
    VL53L5CX_Platform *platform = &sensor->device.platform;
    int result = 0;
    if (sensor->started) {
        /*
         * 清理阶段需要向硬件补发停止测距指令：
         * 先解除运行取消指针、清空先前锁存的 I/O 错误，并单独赋予 250 ms 超时保护，
         * 既保证收到 Ctrl+C 后仍能顺利把停机指令发出去，又防止总线彻底短路时卡死退出流程。
         */
        platform->running = NULL;
        platform->io_errno = 0;
        platform->deadline_us = monotonic_us() + 250000ULL;
        if (vl53l5cx_stop_ranging(&sensor->device) || platform->io_errno) {
            fprintf(stderr, "Sensor %u stop failed; hardware state unconfirmed\n", sensor->index + 1);
            result = -1;
        }
        sensor->started = false;
    }
    if (platform->fd >= 0) {
        close(platform->fd);
        platform->fd = -1;
    }
    return result;
}