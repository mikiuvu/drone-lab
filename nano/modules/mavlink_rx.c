/**
 * @file mavlink_rx.c
 * @brief 飞控 MAVLink 字节流有界读取、CRC 帧校验与 ATTITUDE / HEARTBEAT 解包实现
 */
#include "mavlink_rx.h"

#include "common/mavlink.h"

#include <math.h>

/* 单次轮询最多连读 4 批、每批最多 2048 字节，兼顾吞吐量与 ToF 轮询实时性 */
enum { UART_BATCH_COUNT = 4, UART_BATCH_CAPACITY = 2048 };

int MavlinkRxInit(MavlinkRxInstance *receiver, const MavlinkRx_Init_Config_s *config) {
    receiver->uart_bytes_total = 0;
    return BspUartInit(&receiver->uart, &config->uart);
}

MavlinkRxResult MavlinkRxTask(MavlinkRxInstance *receiver, JsonlPacker *packer,
                             const volatile sig_atomic_t *running) {
    uint8_t bytes[UART_BATCH_CAPACITY];
    mavlink_message_t message;
    mavlink_status_t status;

    for (unsigned batch = 0; batch < UART_BATCH_COUNT && *running; batch++) {
        /* 1. 非阻塞读取一批串口数据：等于 0 代表内核接收缓冲已排空，立即结束本轮任务 */
        ssize_t count = BspUartPollRead(&receiver->uart, bytes, sizeof(bytes));
        if (count < 0) {
            return MAVLINK_RX_SERIAL_ERROR;
        }
        if (!count) {
            return MAVLINK_RX_OK;
        }

        /* 2. 打上本地单调时钟接收戳，并累加原始串口字节流量 */
        uint64_t received = monotonic_us();
        receiver->uart_bytes_total += (uint64_t)count;

        /*
         * 3. 逐字节送入 MAVLink 通道 0 解析器：
         *    mavlink_parse_char 在内部静态通道缓存中维护半包状态并校验帧头、长度与 CRC-16/MCRF4XX；
         *    只有当最后一个 CRC 字节匹配通过时才返回非零并将完整报文拷入 message。
         */
        for (ssize_t index = 0; index < count && *running; index++) {
            if (!mavlink_parse_char(MAVLINK_COMM_0, bytes[index], &message, &status)) {
                continue;
            }

            const JsonlMavlinkMetadata metadata = {
                .system_id = message.sysid,
                .component_id = message.compid,
                .sequence = message.seq,
                .rx_monotonic_us = received,
                .uart_bytes_total = receiver->uart_bytes_total,
            };

            if (message.msgid == MAVLINK_MSG_ID_ATTITUDE) {
                mavlink_attitude_t attitude;
                mavlink_msg_attitude_decode(&message, &attitude);
                /* 拦截 NaN / Inf 非法浮点数，避免生成非标准 JSON（JSON 规范不支持 NaN 字面量） */
                if (!isfinite(attitude.roll) || !isfinite(attitude.pitch) || !isfinite(attitude.yaw)) {
                    continue;
                }
                /*
                 * 弧度转角度（180 / pi ≈ 57.295779513）；
                 * 注意飞控开机时间（time_boot_ms）与 Nano 本地单调时钟（received）分属两套独立晶振时钟，
                 * 此处原样分开输出，不在采集层做跨时钟相减或坐标系旋转。
                 */
                const double rad_to_deg = 57.295779513;
                if (JsonlPackAttitude(packer, &metadata, attitude.time_boot_ms,
                                      attitude.roll * rad_to_deg, attitude.pitch * rad_to_deg,
                                      attitude.yaw * rad_to_deg)) {
                    return MAVLINK_RX_OUTPUT_ERROR;
                }
            } else if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                mavlink_heartbeat_t heartbeat;
                mavlink_msg_heartbeat_decode(&message, &heartbeat);
                /* 提取 base_mode 最高位（0x80，MAV_MODE_FLAG_SAFETY_ARMED）判断飞控当前是否已解锁 */
                if (JsonlPackHeartbeat(packer, &metadata,
                                       (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0,
                                       heartbeat.autopilot)) {
                    return MAVLINK_RX_OUTPUT_ERROR;
                }
            }
        }
    }
    return MAVLINK_RX_OK;
}

void MavlinkRxDeInit(MavlinkRxInstance *receiver) {
    BspUartDeInit(&receiver->uart);
}