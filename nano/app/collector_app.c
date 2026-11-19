/**
 * @file collector_app.c
 * @brief Nano 机载采集器严格命令行校验、外设顺序初始化、交错轮询调度与异常兜底清理实现
 */
#include "collector_app.h"

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * @brief 严格解析无符号整数：拒绝空串、正负号、前导空白、尾部多余字符（如 "10junk"）及 32 位溢出
 */
static bool parse_unsigned(const char *text, int base, unsigned *value) {
    if (!text || !*text) {
        return false;
    }
    /* C 标准库 strtoul 默认允许前导空格与 '+'/'-' 号，此处先校验首字符必须为合法数字（或十六进制字母） */
    if (!((*text >= '0' && *text <= '9') ||
          (base == 16 && ((*text >= 'a' && *text <= 'f') || (*text >= 'A' && *text <= 'F'))))) {
        return false;
    }
    char *end;
    errno = 0;
    unsigned long parsed = strtoul(text, &end, base);
    if (errno || *end || parsed > UINT_MAX) {
        return false;
    }
    *value = (unsigned)parsed;
    return true;
}

/**
 * @brief 解析 "/dev/i2c-N:0xADDR" 格式的传感器参数，校验总线编号为纯数字且 7 位 I²C 地址落在 0x08～0x77
 */
static bool parse_sensor(const char *text, ToF_Init_Config_s *sensor) {
    const char *colon = strchr(text, ':');
    if (!colon || (size_t)(colon - text) >= sizeof(sensor->bus) ||
        strncmp(text, "/dev/i2c-", 9) || colon <= text + 9) {
        return false;
    }
    for (const char *digit = text + 9; digit < colon; digit++) {
        if (*digit < '0' || *digit > '9') {
            return false;
        }
    }
    if (!parse_unsigned(colon + 1, 16, &sensor->address) ||
        sensor->address < 8 || sensor->address > 0x77) {
        return false;
    }
    memcpy(sensor->bus, text, (size_t)(colon - text));
    sensor->bus[colon - text] = '\0';
    return true;
}

static void usage(void) {
    puts("drone-nano --sensor /dev/i2c-N:0x29 [--sensor /dev/i2c-M:0x29] [--vehicle 0] [--hz 10] [--mavlink /dev/ttyS1 --baud 115200]");
    puts("Addresses are 7-bit. Same bus/address pairs are rejected. Default 8x8 / 10 Hz. No flight commands are sent.");
}

CollectorParseResult CollectorParseArgs(Collector_Config_s *config, int argc, char **argv) {
    /* 1. 设置缺省参数：飞控串口默认 115200 波特率，ToF 默认 10 Hz，飞机编号默认 0 */
    *config = (Collector_Config_s){.mavlink.uart.baud = 115200};
    unsigned hz = 10;

    for (int index = 1; index < argc; index++) {
        const char *flag = argv[index];
        if (!strcmp(flag, "--help")) {
            usage();
            return COLLECTOR_ARGS_HELP;
        }
        /* 除 --help 外，其余选项均采用“--选项名 参数值”成对出现的形式 */
        if (index + 1 >= argc) {
            usage();
            return COLLECTOR_ARGS_INVALID;
        }

        const char *value = argv[++index];
        if (!strcmp(flag, "--sensor")) {
            if (config->sensor_count >= COLLECTOR_MAX_SENSORS ||
                !parse_sensor(value, &config->sensors[config->sensor_count])) {
                fprintf(stderr, "Invalid sensor argument (maximum two sensors)\n");
                return COLLECTOR_ARGS_INVALID;
            }
            config->sensor_count++;
        } else if (!strcmp(flag, "--hz")) {
            if (!parse_unsigned(value, 10, &hz)) {
                fprintf(stderr, "Invalid Hz\n");
                return COLLECTOR_ARGS_INVALID;
            }
        } else if (!strcmp(flag, "--baud")) {
            if (!parse_unsigned(value, 10, &config->mavlink.uart.baud)) {
                fprintf(stderr, "Invalid baud rate\n");
                return COLLECTOR_ARGS_INVALID;
            }
        } else if (!strcmp(flag, "--vehicle")) {
            if (!parse_unsigned(value, 10, &config->vehicle) || config->vehicle > 245) {
                fprintf(stderr, "Invalid vehicle id\n");
                return COLLECTOR_ARGS_INVALID;
            }
        } else if (!strcmp(flag, "--mavlink")) {
            config->mavlink.uart.path = value;
        } else {
            usage();
            return COLLECTOR_ARGS_INVALID;
        }
    }

    /* 2. 跨参数联合合法性校验：至少 1 颗传感器、8×8 帧率 1～15 Hz、串口须为 /dev/ 绝对设备路径 */
    const char *serial_path = config->mavlink.uart.path;
    if (config->sensor_count < 1 || hz < 1 || hz > 15 ||
        !BspUartSupportsBaud(config->mavlink.uart.baud) ||
        (serial_path && (strncmp(serial_path, "/dev/", 5) || !serial_path[5]))) {
        usage();
        return COLLECTOR_ARGS_INVALID;
    }

    /* 3. 拦截两颗传感器挂载在同一 I²C 总线且使用相同地址的冲突配置 */
    if (config->sensor_count == 2 &&
        !strcmp(config->sensors[0].bus, config->sensors[1].bus) &&
        config->sensors[0].address == config->sensors[1].address) {
        fprintf(stderr, "Two sensors cannot share a bus/address. Use separate buses or assign addresses using LPn first.\n");
        return COLLECTOR_ARGS_INVALID;
    }

    for (unsigned index = 0; index < config->sensor_count; index++) {
        config->sensors[index].frequency_hz = hz;
    }
    return COLLECTOR_ARGS_OK;
}

CollectorExitCode CollectorInit(CollectorApp *app, const Collector_Config_s *config,
                                const volatile sig_atomic_t *running) {
    /* 1. 清零总控结构体并将尚未打开的句柄置为 -1，确保初始化中途失败时 CollectorDeInit 不会误关 fd 0 */
    memset(app, 0, sizeof(*app));
    app->running = running;
    app->mavlink.uart.fd = -1;
    app->output.original_flags = -1;

    /* 2. 获取单实例文件锁：防止后台残留采集进程与当前进程同时读写同一颗传感器 */
    app->lock_fd = BspLockAcquire();
    if (app->lock_fd < 0) {
        fprintf(stderr, "Another collector is running (or lock unavailable)\n");
        return EXIT_LOCK;
    }

    /* 3. 初始化标准输出管道（非阻塞 + 原子行上限探测）与 JSONL 打包器 */
    if (BspOutputInit(&app->output, JSONL_RECORD_CAPACITY, running)) {
        perror("stdout configure");
        return EXIT_OUTPUT;
    }
    JsonlPackerInit(&app->packer, &app->output, config->vehicle);

    /* 4. 若用户指定了 --mavlink 串口，打开并配置只读非阻塞飞控串口 */
    if (config->mavlink.uart.path && MavlinkRxInit(&app->mavlink, &config->mavlink)) {
        return EXIT_SERIAL;
    }

    /* 5. 逐颗探测 VL53L5CX、烧录 84 KB 固件并启动测距 */
    for (unsigned index = 0; index < config->sensor_count && *running; index++) {
        app->sensors_attempted++;
        if (ToFInit(&app->sensors[index], &config->sensors[index], index, running)) {
            return EXIT_INIT;
        }
    }
    if (!*running) {
        return EXIT_INIT;
    }

    /* 6. 待全部传感器固件加载完成后再统一启动 5 秒失帧计时，防止后一颗烧录耗时导致前一颗误报超时 */
    for (unsigned index = 0; index < app->sensors_attempted; index++) {
        ToFBeginPolling(&app->sensors[index]);
    }
    fprintf(stderr, "Capture ready; polling timestamps are not exposure timestamps. UART is receive-only.\n");
    return COLLECTOR_OK;
}

static CollectorExitCode output_failed(void) {
    perror("JSON output failed (slow/disconnected consumer or partial write)");
    return EXIT_OUTPUT;
}

static CollectorExitCode poll_uart(CollectorApp *app) {
    if (app->mavlink.uart.fd < 0) {
        return COLLECTOR_OK;
    }
    MavlinkRxResult result = MavlinkRxTask(&app->mavlink, &app->packer, app->running);
    if (result == MAVLINK_RX_SERIAL_ERROR) {
        perror("UART receive failed");
        return EXIT_SERIAL;
    }
    if (result == MAVLINK_RX_OUTPUT_ERROR) {
        return output_failed();
    }
    return COLLECTOR_OK;
}

CollectorExitCode CollectorTask(CollectorApp *app) {
    /*
     * 单拍交错轮询时序：
     *   先收一轮飞控串口 -> 轮询传感器 0 -> 再收一轮飞控串口 -> (若有)轮询传感器 1 -> 再收一轮串口 -> 休眠 2 ms
     * 原因：单帧 64 区 I²C 读取约需数毫秒，每处理完一颗传感器立刻穿插排空一次串口缓冲，可避免高频 MAVLink 积压溢出。
     */
    CollectorExitCode result = poll_uart(app);
    if (result != COLLECTOR_OK) {
        return result;
    }

    for (unsigned index = 0; index < app->sensors_attempted && *app->running; index++) {
        ToFInstance *sensor = &app->sensors[index];
        ToFTaskResult frame = ToFTask(sensor);
        if (frame == TOF_TASK_ERROR) {
            return EXIT_SENSOR;
        }
        if (frame == TOF_TASK_STOPPED) {
            break;
        }
        if (frame == TOF_TASK_FRAME && JsonlPackToF(&app->packer, sensor)) {
            return output_failed();
        }
        if (ToFCheckTimeout(sensor)) {
            return EXIT_SENSOR;
        }
        if (*app->running) {
            result = poll_uart(app);
            if (result != COLLECTOR_OK) {
                return result;
            }
        }
    }

    /* 2 ms 仅为空闲轮询节拍间隔，让出 Linux CPU 时间片；实际测距帧率仍由传感器硬件定时器（1～15 Hz）决定 */
    if (*app->running && WaitMs(NULL, 2)) {
        return EXIT_SENSOR;
    }
    return COLLECTOR_OK;
}

CollectorExitCode CollectorDeInit(CollectorApp *app, CollectorExitCode result) {
    /* 1. 停止所有曾尝试启动的传感器激光测距并关闭 I²C 句柄；若此前无故障但停机失败，返回 EXIT_SENSOR */
    for (unsigned index = 0; index < app->sensors_attempted; index++) {
        if (ToFDeInit(&app->sensors[index]) && result == COLLECTOR_OK) {
            result = EXIT_SENSOR;
        }
    }
    app->sensors_attempted = 0;

    /* 2. 关闭飞控串口、恢复 stdout 原始阻塞标志并释放 /tmp/drone-nano.lock 文件锁 */
    MavlinkRxDeInit(&app->mavlink);
    if (BspOutputDeInit(&app->output) && result == COLLECTOR_OK) {
        result = EXIT_OUTPUT;
    }
    BspLockRelease(app->lock_fd);
    app->lock_fd = -1;
    return result;
}