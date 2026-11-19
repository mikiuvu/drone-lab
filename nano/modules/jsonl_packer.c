/**
 * @file jsonl_packer.c
 * @brief 测距、姿态与心跳记录的无动态内存 JSONL 组装与整行原子写出实现
 */
#include "jsonl_packer.h"

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>

void JsonlPackerInit(JsonlPacker *packer, const BspOutputInstance *output, unsigned vehicle) {
    packer->output = output;
    packer->vehicle = vehicle;
    packer->length = 0;
    packer->valid = false;
}

/**
 * @brief 向行缓冲区末尾安全追加格式化文本；若剩余空间不足以容纳完整内容及结尾 '\0'，锁存 valid=false
 */
static void append_record(JsonlPacker *packer, const char *format, ...) {
    if (!packer->valid) {
        return;
    }
    size_t remaining = sizeof(packer->record) - packer->length;
    va_list args;
    va_start(args, format);
    int length = vsnprintf(packer->record + packer->length, remaining, format, args);
    va_end(args);
    if (length < 0 || (size_t)length >= remaining) {
        packer->valid = false;
        return;
    }
    packer->length += (size_t)length;
}

/**
 * @brief 重置行缓冲区并写入所有记录共用的统一协议头
 */
static void begin_record(JsonlPacker *packer, const char *kind) {
    packer->length = 0;
    packer->valid = true;
    append_record(packer, "{\"schema\":1,\"type\":\"%s\",\"source\":\"NANO\",", kind);
}

/**
 * @brief 确认拼装过程无截断后，交由底层输出流一次性原子写出整行
 */
static int finish_record(const JsonlPacker *packer) {
    if (!packer->valid) {
        errno = EMSGSIZE;
        return -1;
    }
    return BspOutputWrite(packer->output, packer->record, packer->length);
}

int JsonlPackToF(JsonlPacker *packer, ToFInstance *sensor) {
    const VL53L5CX_ResultsData *result = &sensor->result;
    begin_record(packer, "tof");

    /*
     * 1. 写入传感器身份、帧计数、采集各阶段微秒时间戳、累计 I²C 有效载荷流量与硅片温度（°C）：
     *    注意 source_time_us 记录的是检测到数据就绪（read_start_us）的 Nano 本地单调时钟，并非光学曝光时刻。
     */
    append_record(packer,
                  "\"vehicle\":%u,\"sensor\":%u,\"sequence\":%llu,\"sensor_streamcount\":%u,"
                  "\"source_time_us\":%llu,\"read_end_us\":%llu,\"time_basis\":\"nano_data_ready_poll\","
                  "\"poll_start_us\":%llu,\"read_start_us\":%llu,\"data_read_us\":%llu,"
                  "\"i2c_read_payload_bytes_total\":%llu,\"i2c_write_payload_bytes_total\":%llu,"
                  "\"temperature_c\":%d,\"distance_mm\":[",
                  packer->vehicle, sensor->index, (unsigned long long)sensor->sequence,
                  (unsigned)sensor->device.streamcount, (unsigned long long)sensor->read_start_us,
                  (unsigned long long)sensor->read_end_us, (unsigned long long)sensor->poll_start_us,
                  (unsigned long long)sensor->read_start_us,
                  (unsigned long long)(sensor->read_end_us - sensor->read_start_us),
                  (unsigned long long)sensor->device.platform.read_payload_bytes,
                  (unsigned long long)sensor->device.platform.write_payload_bytes, result->silicon_temp_degc);

    /* 2. 按驱动原始 0～63 区顺序依次输出：距离(mm)、状态码(5/9代表有效)、检出目标数、信号率、环境光与噪声标准差(mm) */
    for (unsigned zone = 0; zone < TOF_ZONE_COUNT; zone++) {
        append_record(packer, "%s%d", zone ? "," : "", result->distance_mm[zone]);
    }
    append_record(packer, "],\"status\":[");
    for (unsigned zone = 0; zone < TOF_ZONE_COUNT; zone++) {
        append_record(packer, "%s%u", zone ? "," : "", (unsigned)result->target_status[zone]);
    }
    append_record(packer, "],\"targets\":[");
    for (unsigned zone = 0; zone < TOF_ZONE_COUNT; zone++) {
        append_record(packer, "%s%u", zone ? "," : "", (unsigned)result->nb_target_detected[zone]);
    }
    append_record(packer, "],\"signal_kcps_spad\":[");
    for (unsigned zone = 0; zone < TOF_ZONE_COUNT; zone++) {
        append_record(packer, "%s%u", zone ? "," : "", result->signal_per_spad[zone]);
    }
    append_record(packer, "],\"ambient_kcps_spad\":[");
    for (unsigned zone = 0; zone < TOF_ZONE_COUNT; zone++) {
        append_record(packer, "%s%u", zone ? "," : "", result->ambient_per_spad[zone]);
    }
    append_record(packer, "],\"sigma_mm\":[");
    for (unsigned zone = 0; zone < TOF_ZONE_COUNT; zone++) {
        append_record(packer, "%s%u", zone ? "," : "", (unsigned)result->range_sigma_mm[zone]);
    }
    append_record(packer, "]}\n");

    /* 3. 整行一次性写出；仅在写出成功后再递增帧序号，避免失败帧占用序号 */
    if (finish_record(packer)) {
        return -1;
    }
    sensor->sequence++;
    return 0;
}

int JsonlPackAttitude(JsonlPacker *packer, const JsonlMavlinkMetadata *metadata,
                     uint32_t boot_ms, double roll_deg, double pitch_deg, double yaw_deg) {
    begin_record(packer, "attitude");
    append_record(packer,
                  "\"vehicle\":%u,\"system_id\":%u,\"component_id\":%u,\"source_time_us\":%llu,"
                  "\"nano_rx_monotonic_us\":%llu,\"time_basis\":\"fc_boot\","
                  "\"mavlink_sequence\":%u,\"uart_bytes_total\":%llu,"
                  "\"roll_deg\":%.5f,\"pitch_deg\":%.5f,\"yaw_deg\":%.5f}\n",
                  packer->vehicle, metadata->system_id, metadata->component_id,
                  (unsigned long long)boot_ms * 1000ULL,
                  (unsigned long long)metadata->rx_monotonic_us, metadata->sequence,
                  (unsigned long long)metadata->uart_bytes_total, roll_deg, pitch_deg, yaw_deg);
    return finish_record(packer);
}

int JsonlPackHeartbeat(JsonlPacker *packer, const JsonlMavlinkMetadata *metadata,
                      bool armed, unsigned autopilot) {
    begin_record(packer, "heartbeat");
    append_record(packer,
                  "\"vehicle\":%u,\"system_id\":%u,\"component_id\":%u,\"armed\":%s,\"autopilot\":%u,"
                  "\"nano_rx_monotonic_us\":%llu,\"mavlink_sequence\":%u,\"uart_bytes_total\":%llu}\n",
                  packer->vehicle, metadata->system_id, metadata->component_id,
                  armed ? "true" : "false", autopilot,
                  (unsigned long long)metadata->rx_monotonic_us, metadata->sequence,
                  (unsigned long long)metadata->uart_bytes_total);
    return finish_record(packer);
}