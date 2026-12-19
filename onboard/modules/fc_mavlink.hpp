/**
 * @file fc_mavlink.hpp
 * @brief 定义 Nano 与 PX4 的串口通信、飞控状态反馈和定位回传接口。
 * @note 看门狗按 Nano 的本机时间计时；定位融合与 ODOMETRY 使用飞控开机时间。
 */
#pragma once  // 同一编译单元只引入一份飞控接口和反馈类型。

#include "bsp/bsp_serial.hpp"  // 设备路径、串口配置和按字节收发接口。
#include "modules/localization/localization.hpp"  // 供观测注入和定位解回传使用。
#include "modules/timesync_filter.hpp"  // 把板载传感器的时间戳换到飞控时间轴。

#include <common/mavlink.h>  // 消息、帧解析状态和 ODOMETRY 载荷类型。

namespace onboard {  // 以下接口由板载任务负责调度。

/** @brief 定位串口上的 PX4 飞控；任一 ID 为 0 时从合格心跳识别相应 ID。 */
struct Fc_Init_Config_s {
    Serial_Init_Config_s serial;                       ///< 连接飞控的 Linux 串口及其参数。
    uint8_t system_id{0};                              ///< 飞控系统 ID，0 表示从心跳学习。
    uint8_t component_id{MAV_COMP_ID_AUTOPILOT1};       ///< 飞控组件 ID，默认主飞控组件，0 表示从心跳学习。
};

/* ===================== 飞控反馈 ===================== */

/** @brief 飞控状态及本机接收时间。着地确认仅使用新鲜心跳和着地消息。 */
struct FlightFeedback {
    uint64_t heartbeat_us{0};    ///< 最近心跳的本机单调时间，us。
    uint64_t landed_us{0};       ///< 最近着地状态的本机单调时间，us。
    bool armed{false};           ///< 最新心跳报告的解锁状态。
    bool offboard{false};        ///< 最新 PX4 心跳报告的 Offboard 状态。
    bool on_ground{false};       ///< 最新着地状态为 MAV_LANDED_STATE_ON_GROUND。
    bool link_interrupted{false};///< 恢复收包时发现此前心跳曾超时，锁存至实例结束。

    /**
     * @brief 检查最近一次飞控心跳是否未满 3 s。
     * @param now_us 本机当前单调时间，us。
     * @return 已收到有效且未超时的心跳时为 true。
     */
    bool Fresh(uint64_t now_us) const;
    /**
     * @brief 结合有效心跳和未满 500 ms 的着地消息确认触地。
     * @param now_us 本机当前单调时间，us。
     * @return 两类反馈均未过期且飞控明确报告在地面时为 true。
     */
    bool Grounded(uint64_t now_us) const;
    /**
     * @brief 判断台架模式下是否可向飞控发送定位数据。
     * @param now_us 本机当前单调时间，us。
     * @return 飞控未解锁、未进入 Offboard 且确认着地时为 true。
     */
    bool BenchOutputAllowed(uint64_t now_us) const;
};

/* ===================== MAVLink 串口通信 ===================== */

/** @brief 飞控串口解包与上行发送，在飞控与 Nano 的坐标系和时间轴之间换算。 */
class FcMavlinkInstance {
public:  // 应用层按周期处理串口，并按需读取飞控反馈。
    /**
     * @brief 保存飞控身份配置并打开串口，目标身份由后续心跳确认。
     * @param config 串口参数与可选的飞控身份过滤条件。
     * @param error 串口打开失败时填写诊断。
     * @return 串口是否初始化成功。
     */
    bool Init(const Fc_Init_Config_s& config, std::string& error);
    /**
     * @brief 轮询串口、解包并处理飞控观测，定期发送心跳和对时请求。
     * @param localization 接收已转换到定位坐标系和时间轴的观测。
     * @param floor_z_m ENU 地面高度，m，用于将离地距离变成绝对高度。
     * @param error 串口收发失败时填写诊断。
     * @return 串口处理未出错时为 true；单条观测被丢弃不算串口故障。
     */
    bool Task(LocalizationInstance& localization, double floor_z_m, std::string& error);
    /**
     * @brief 台架输出条件满足时，向飞控发送一帧 ODOMETRY。
     * @param estimate 使用飞控时间的 ENU 位置和速度、FLU 到 ENU 的姿态及估计协方差。
     * @return 整帧写入串口时为 true；条件不满足或写入失败时为 false。
     */
    bool SendOdometry(const Estimate& estimate);
    /**
     * @brief 将 Nano 传感器采样时刻换到飞控开机时间轴。
     * @param local_us 待换算的本机单调时间，us。
     * @param now_us 判断同步是否过期的本机当前时间，us。
     * @return 飞控时间，us；没有可用的换算结果时为空。
     */
    std::optional<uint64_t> RemoteUs(uint64_t local_us, uint64_t now_us) const;
    /**
     * @brief 读取接收未满 250 ms 的飞控姿态。
     * @param now_us 本机当前单调时间，us。
     * @param out_rpy 成功时填入按 ENU 世界系、FLU 机体系表达的横滚、俯仰和偏航，rad。
     * @return 姿态存在、未过期且数值有效时为 true。
     */
    bool AttitudeRpy(uint64_t now_us, Eigen::Vector3d& out_rpy) const;
    /**
     * @brief 读取实例内部的最新飞控反馈。
     * @return 心跳、着地等状态的引用，使用前按当前时间检查时效。
     */
    const FlightFeedback& Feedback() const;
    /** @brief 关闭与飞控相连的串口。 */
    void DeInit();

private:  // 收发路径共用已锁定的飞控身份和串口。
    bool Handle(const mavlink_message_t& message, uint64_t now_us,  // 接收时间是 Nano 单调时间，us，和消息中的采样时间分开。
                LocalizationInstance& localization, double floor_z_m);  // 把通过检查的飞控观测投递给定位，地面高度单位 m。
    bool RequestMessageIntervals();  // 建连或恢复时配置姿态、IMU 和着地状态的推送周期。
    bool SendHeartbeat();  // 告诉串口上的节点 Nano 正作为机载计算机运行。
    bool SendTimesync(int64_t tc1, int64_t ts1);  // tc1 为 0 时发起探测；应答时保留对端 ts1，单位均为 ns。
    bool Send(const mavlink_message_t& message);  // 已编码的 MAVLink 消息写成串口字节流。
    bool RequestInterval(uint32_t message_id, float interval_us);  // 向已识别的飞控请求指定消息的周期，us。

    Fc_Init_Config_s config_;                              ///< 串口配置及心跳筛选规则的副本。
    SerialInstance serial_;                                ///< 飞控串口实例。
    TimesyncFilter timesync_;                              ///< Nano 单调时钟到飞控开机时钟的偏差估计。
    FlightFeedback feedback_;                              ///< 最近的心跳与着地状态，附本机接收时间。
    mavlink_message_t rx_buffer_{};                         ///< 跨多次串口读取累积的未完成帧。
    mavlink_status_t rx_status_{};                          ///< 收帧状态机记录进度及校验信息。
    mavlink_status_t tx_status_{};                          ///< 各种上行帧共用的编码状态和发送序号。
    uint8_t target_system_{0};                             ///< 已锁定的 PX4 系统 ID，0 表示尚未识别。
    uint8_t target_component_{0};                          ///< 已锁定的 PX4 组件 ID。
    uint64_t heartbeat_tx_us_{0};                          ///< 上次发送心跳的本机时间，us。
    uint64_t timesync_tx_us_{0};                           ///< 上次主动探测对时的本机时间，us。
    uint64_t attitude_time_us_{0};                         ///< 最新姿态的飞控采样时间，us，用于丢弃乱序帧。
    uint64_t attitude_rx_us_{0};                           ///< 最新姿态的本机接收时间，us，用于检查是否失效。
    Eigen::Vector3d attitude_rpy_{Eigen::Vector3d::Zero()};  ///< 按 ENU/FLU 转换的横滚、俯仰和偏航，rad。
    Eigen::Vector2d last_reliable_xy_{Eigen::Vector2d::Zero()};  ///< 最近可信的 ENU 水平位置，m；水平失效时保持此值。
};

/**
 * @brief 将 ENU / FLU 定位解打包为 MAVLink LOCAL_FRD / BODY_FRD。
 * @param estimate 定位解和顺序为 x/y/z/yaw/vx/vy/vz 的状态协方差。
 * @param reliable_xy 缓存可信 ENU 水平位置，m；仅在水平有效时更新。
 * @return 含位置、姿态、机体速度及其协方差的 ODOMETRY 载荷。
 * @note 本工程的 LOCAL_FRD 世界轴按北、东、地排列，和 NED 的轴向相同。
 */
mavlink_odometry_t MakeOdometry(const Estimate& estimate, Eigen::Vector2d& reliable_xy);

}
