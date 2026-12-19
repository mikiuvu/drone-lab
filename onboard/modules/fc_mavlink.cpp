/**
 * @file fc_mavlink.cpp
 * @brief MAVLink 串口收发、PX4 观测接入与板端定位回传。
 * @note PX4 使用 NED（北、东、地）和 FRD（前、右、下），板端定位使用 ENU（东、北、天）和 FLU（前、左、上）。
 */
#include "fc_mavlink.hpp"  // 飞控反馈、串口实例和里程计构包接口。

#include "platform.h"  // 心跳、对时和串口收包共用本机单调时钟。

#include <algorithm>  // 给偏航方差设下限。
#include <cmath>      // 检查传感器数值，按姿态投影测距。
#include <limits>     // 用 NaN 表示不可用的里程计速度。

namespace onboard {  // 板载飞控通信与应用层定位的交界。
namespace {  // 协议常量及换轴函数只在本文件使用。

/* ===================== 协议标识与坐标变换 ===================== */

constexpr uint8_t kSystemId = 200;  // Nano 发送消息使用的本端系统 ID，与飞控目标 ID 分开。
constexpr uint8_t kComponentId = MAV_COMP_ID_ONBOARD_COMPUTER;  // 在 MAVLink 上标识本端为机载计算机。
constexpr uint64_t kHeartbeatTimeoutUs = 3000000;  // 3 s 没有心跳判失联，单位 us。
constexpr uint64_t kAttitudeTimeoutUs = 250000;  // 姿态接收满 250 ms 后不再用于测距投影或 IMU 姿态参考，单位 us。
constexpr double kPi = 3.14159265358979323846;  // 偏航零方向从北转到东需要 90°，计算使用 rad。

bool fresh(uint64_t now, uint64_t stamp, uint64_t timeout) {  // 像电机离线看门狗，用本机收包时刻判断反馈是否还能用。
    return stamp && now >= stamp && now - stamp < timeout;  // 零值表示未收到过；先排除时间倒序，再比较无符号时间差。
}

Eigen::Matrix3d worldTransform() {  // 定位世界坐标 ENU 换到本工程按 NED 方向布置的飞控 LOCAL_FRD。
    Eigen::Matrix3d matrix;  // 同一个 3×3 变换也用于姿态和位置误差。
    matrix << 0, 1, 0,  // 飞控 x 指北，取 ENU 的 y。
              1, 0, 0,  // 飞控 y 指东，取 ENU 的 x。
              0, 0,-1;  // 飞控 z 指地，取 ENU 的 z 并反号。
    return matrix;  // 因此世界位置 (东, 北, 天) 映射为 (北, 东, -天)。
}

Eigen::Matrix3d bodyTransform() {  // 机体 FLU 与 FRD 前向相同，绕前轴转半圈即可对齐。
    return Eigen::Vector3d(1, -1, -1).asDiagonal();  // (前, 左, 上) → (前, -左, -上)；反向转换也用同一矩阵。
}

}

/* ===================== 飞控在线与着地确认 ===================== */

bool FlightFeedback::Fresh(uint64_t now_us) const {  // 用 Nano 的时间判断飞控是否在线，不依赖对时完成。
    return fresh(now_us, heartbeat_us, kHeartbeatTimeoutUs);  // 未建连或心跳间断达到 3 s 都不可用。
}

bool FlightFeedback::Grounded(uint64_t now_us) const {  // 触地由飞控明确报告，不能拿解锁状态代替。
    return Fresh(now_us) && fresh(now_us, landed_us, 500000) && on_ground;  // 心跳在线且着地报告未满 500 ms 才可信。
}

bool FlightFeedback::BenchOutputAllowed(uint64_t now_us) const {  // 台架回传前同时确认状态和链路。
    return !armed && !offboard && Grounded(now_us);  // 必须未解锁、非 Offboard、已确认在地面。
}

/* ===================== 外部定位数据打包 ===================== */

mavlink_odometry_t MakeOdometry(const Estimate& estimate, Eigen::Vector2d& reliable_xy) {  // 位置、速度、姿态和不确定度要在同一帧内换到协议要求的坐标系。
    const Eigen::Matrix3d world = worldTransform();  // 换世界轴：交换东、北，反转竖直方向。
    const Eigen::Matrix3d body = bodyTransform();  // 换机体轴：前轴不变，左右、上下反号。
    const Eigen::Matrix3d rotation = estimate.orientation_flu_to_enu.toRotationMatrix();  // 把 FLU 机体向量旋到 ENU 世界的原始姿态。
    const Eigen::Quaterniond attitude((world * rotation * body).eval());  // 从右往左看：FRD→FLU→ENU→飞控世界系。
    if (estimate.xy_valid) {  // 水平参考丢失时不让不可信的水平漂移继续改写输出。
        reliable_xy = estimate.position_m.head<2>();  // 保存最后可信的东向和北向位置，m。
    }
    const Eigen::Vector3d position = world *  // 用北、东、地的轴序输出飞控世界位置。
        Eigen::Vector3d(reliable_xy.x(), reliable_xy.y(), estimate.position_m.z());  // 水平沿用可信缓存，高度取本次定位解。
    // 速度用机体系表达，先从 ENU 旋入 FLU，再转换到 FRD。
    const Eigen::Matrix3d velocity_rotation = body * rotation.transpose();  // 姿态矩阵转置即逆旋转；最后把机体左、上轴反号。
    const Eigen::Vector3d velocity = velocity_rotation * estimate.velocity_mps;  // 输出沿机体前、右、下的速度，m/s，不是北、东、地世界速度。
    const bool velocity_valid = (estimate.xy_valid || estimate.flow_valid) && velocity.allFinite();  // 水平定位或光流至少有一项支撑，且三轴数值都正常。

    mavlink_odometry_t odometry{};  // 先清零载荷，未填的协议字段保持初值。
    odometry.time_usec = estimate.time_us;  // 保留融合时刻的飞控开机时间，us，不用发包时刻替代。
    odometry.frame_id = MAV_FRAME_LOCAL_FRD;  // 位置和姿态参考固定的局部世界系，本工程选取 NED 轴向。
    odometry.child_frame_id = MAV_FRAME_BODY_FRD;  // 速度与机身一起转，不能按固定世界轴读取。
    odometry.x = position.x();  // 北向位置，m，来自 ENU 的 y。
    odometry.y = position.y();  // 东向位置，m，来自 ENU 的 x。
    odometry.z = position.z();  // 向地为正，m，来自 ENU 高度的负值。
    odometry.q[0] = attitude.w();  // MAVLink 四元数按 w、x、y、z 排列，标量部放第一个。
    odometry.q[1] = attitude.x();  // 四元数的 x 分量，不是横滚角。
    odometry.q[2] = attitude.y();  // 四元数的 y 分量，不是俯仰角。
    odometry.q[3] = attitude.z();  // 四元数的 z 分量，不是偏航角。
    const float nan = std::numeric_limits<float>::quiet_NaN();  // 未知速度不能填零，否则会被理解成机体静止。
    odometry.vx = velocity_valid ? static_cast<float>(velocity.x()) : nan;  // 前向速度，m/s；无速度参考时标为未知。
    odometry.vy = velocity_valid ? static_cast<float>(velocity.y()) : nan;  // 右向速度，m/s，等于机体 FLU 左向速度取反。
    odometry.vz = velocity_valid ? static_cast<float>(velocity.z()) : nan;  // 下向速度，m/s，等于机体 FLU 上向速度取反。
    odometry.estimator_type = MAV_ESTIMATOR_TYPE_VISION;  // 将数据源标识为外部视觉类定位。
    odometry.quality = estimate.z_valid ? (estimate.xy_valid ? 100 : 80) : 0;  // 高度和水平齐全给 100，仅高度可用给 80，无高度给 0。

    using Covariance6 = Eigen::Matrix<double, 6, 6>;  // MAVLink 分别上报两组 6×6 不确定度矩阵。
    Covariance6 pose_cov = Covariance6::Zero();  // 行列顺序为位置 x/y/z、横滚/俯仰/偏航；未赋值的交叉项为零。
    Covariance6 velocity_cov = Covariance6::Zero();  // 行列顺序为线速度 vx/vy/vz、角速度 roll/pitch/yaw；未赋值的交叉项为零。
    pose_cov.block<3, 3>(0, 0) = world * estimate.covariance.block<3, 3>(0, 0) * world.transpose();  // 用 T·P·Tᵀ 同时换行和列：东、北方差对调，与竖轴相关的交叉项反号。
    Eigen::Matrix3d enu_velocity_cov = estimate.covariance.block<3, 3>(4, 4);  // 源状态顺序 x/y/z/yaw/vx/vy/vz，取第 4～6 号的世界速度协方差。
    for (int axis = 0; axis < 2; ++axis) {  // 依次处理两个水平轴，竖直方向的方差仍来自估计。
        if (!estimate.xy_valid) {  // 缓存的水平位置不应当作新的可信位置量测。
            pose_cov.row(axis).setZero();  // 清掉失效水平轴和其他量之间的相关项。
            pose_cov.col(axis).setZero();  // 对称位置也清掉，免得矩阵上下三角不一致。
            pose_cov(axis, axis) = 10000;  // 用 10000 m² 表示水平位置不确定度很大。
        }
        if (!velocity_valid) {  // 把失效的世界水平速度误差模型修正后，再转进机体。
            enu_velocity_cov.row(axis).setZero();  // 不保留失效水平速度与其他轴之间的旧相关项。
            enu_velocity_cov.col(axis).setZero();  // 另一半交叉项同步清除，保持对称。
            enu_velocity_cov(axis, axis) = 10000;  // 用 10000 (m/s)² 放大该水平速度轴的不确定度。
        }
    }
    pose_cov(3, 3) = 0.02;  // 七维定位状态不估横滚方差，报文使用固定值 0.02 rad²。
    pose_cov(4, 4) = 0.02;  // 俯仰也不在七维状态里，使用固定方差 0.02 rad²。
    pose_cov(5, 5) = std::max(0.01, estimate.covariance(3, 3));  // 偏航反向不改变其方差，下限为 0.01 rad²。
    velocity_cov.block<3, 3>(0, 0) = velocity_rotation * enu_velocity_cov * velocity_rotation.transpose();  // 用和线速度相同的旋转换协方差；转轴会混合方差，反号会改变交叉项符号。
    velocity_cov.diagonal().tail<3>().setConstant(0.1);  // 三个角速度轴使用固定方差 0.1 (rad/s)²。
    // MAVLink 将两个对称 6×6 协方差矩阵分别按行打包为 21 个上三角元素。
    std::size_t index = 0;  // 两个数组分别使用同一套上三角打包下标。
    for (int row = 0; row < 6; ++row) {  // 按协议的变量顺序逐行处理。
        for (int column = row; column < 6; ++column) {  // 从对角线往右，避免重复发送对称项。
            odometry.pose_covariance[index] = pose_cov(row, column);  // 同时传位置和姿态的方差及交叉项。
            odometry.velocity_covariance[index] = velocity_cov(row, column);  // 机体线速度和角速度不确定度使用相同布局。
            ++index;  // 两个数组同步前进，保持相同行列对应同一下标。
        }
    }
    return odometry;  // 所有上报量已经在协议要求的坐标系中，再交给发送层封帧。
}

/* ===================== 飞控串口收发 ===================== */

bool FcMavlinkInstance::Init(const Fc_Init_Config_s& config, std::string& error) {  // 先挂好串口，等第一帧合格心跳确认对端。
    config_ = config;  // 收包时继续用这里保存的 ID 规则筛选飞控。
    return serial_.Init(config.serial, error);  // 串口打开失败时由底层给出诊断。
}

bool FcMavlinkInstance::Send(const mavlink_message_t& message) {  // 各种 MAVLink 消息最终共用串口发送入口。
    std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> data{};  // 缓冲按协议最长整帧分配，不仅是消息载荷大小。
    const auto length = mavlink_msg_to_send_buffer(data.data(), &message);  // 序列化得到含帧头和校验的实际字节数。
    return serial_.WriteAll(data.data(), length);  // 一次消息必须写完全部字节，不能把短写当成发送成功。
}

bool FcMavlinkInstance::SendHeartbeat() {  // 本端周期性报到，和接收 PX4 心跳是两条独立路径。
    mavlink_heartbeat_t heartbeat{};  // 没有飞控模式等信息，本端心跳相应字段保留零值。
    heartbeat.type = MAV_TYPE_ONBOARD_CONTROLLER;  // 本端声明自己是机载计算机。
    heartbeat.autopilot = MAV_AUTOPILOT_INVALID;  // 不冒充可控制飞行的自动驾驶仪。
    heartbeat.system_status = MAV_STATE_ACTIVE;  // 对外报告程序处于运行状态。
    mavlink_message_t message{};  // 当前心跳由编码器生成完整帧。
    mavlink_msg_heartbeat_encode_status(kSystemId, kComponentId, &tx_status_, &message, &heartbeat);  // 写入本端 ID，沿用与其他消息共用的发送序号。
    return Send(message);  // 写失败交给串口循环上报。
}

bool FcMavlinkInstance::SendTimesync(int64_t tc1, int64_t ts1) {  // 探测请求和回包共用同一消息类型。
    mavlink_timesync_t frame{};  // 载荷中的时刻都用 ns。
    frame.tc1 = tc1;  // 请求填 0；应答填本机当前单调时间。
    frame.ts1 = ts1;  // 请求填本机发送时刻；应答原样带回对端的请求时刻。
    frame.target_system = target_system_;  // 不把定向对时送给总线上的其他系统。
    frame.target_component = target_component_;  // 只与心跳识别出的飞控组件对时。
    mavlink_message_t message{};  // 用协议编码生成请求或回包。
    mavlink_msg_timesync_encode_status(kSystemId, kComponentId, &tx_status_, &message, &frame);  // 保持本端身份和上行序号连续。
    return Send(message);  // 让调用者区分对时消息未写出与对端未应答。
}

bool FcMavlinkInstance::RequestInterval(uint32_t message_id, float interval_us) {  // 由 PX4 自己定期发观测，Nano 不为每个样本轮询一次飞控。
    mavlink_command_long_t command{};  // 只用到消息号和周期两个参数，其余参数保持零值。
    command.target_system = target_system_;  // 指定已确认的飞控系统。
    command.target_component = target_component_;  // 周期配置发给该系统的实际飞控组件。
    command.command = MAV_CMD_SET_MESSAGE_INTERVAL;  // 操作是设置指定遥测消息的发送间隔。
    command.param1 = message_id;  // 指出哪个遥测消息的周期要改。
    command.param2 = interval_us;  // PX4 这里接收的是周期 us，而不是频率 Hz。
    mavlink_message_t message{};  // 给 MAVLink 编码器准备整帧对象。
    mavlink_msg_command_long_encode_status(kSystemId, kComponentId, &tx_status_, &message, &command);  // 按 COMMAND_LONG 封帧并登记发送序号。
    return target_system_ && Send(message);  // 未识别目标时不发送，避免误将命令广播到串口。
}

bool FcMavlinkInstance::RequestMessageIntervals() {  // 初次建连和中断后恢复时重新下发遥测周期。
    return RequestInterval(MAVLINK_MSG_ID_ATTITUDE, 20000) &&  // 姿态 20,000 us，50 Hz，供姿态参考和斜距投影。
           RequestInterval(MAVLINK_MSG_ID_HIGHRES_IMU, 10000) &&  // 高分辨率 IMU 10,000 us，100 Hz，驱动预测步。
           RequestInterval(MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 100000);  // 扩展状态 100,000 us，10 Hz，提供着地状态。
}

bool FcMavlinkInstance::SendOdometry(const Estimate& estimate) {  // 先检查台架状态，再将定位解封成上行消息。
    if (!feedback_.BenchOutputAllowed(monotonic_us())) {  // 使用当前本机时间检查心跳和着地消息，不使用估计采样时间。
        return false;  // 条件不满足时不写串口，也不更新回传用的可信位置缓存。
    }
    const auto odometry = MakeOdometry(estimate, last_reliable_xy_);  // 把 ENU/FLU 的定位解换到飞控用的世界系与机体系。
    mavlink_message_t message{};  // 协议编码前先准备整帧缓冲。
    mavlink_msg_odometry_encode_status(kSystemId, kComponentId, &tx_status_, &message, &odometry);  // 打包 ODOMETRY（消息号 331）。
    return Send(message);  // 结果反映是否写完整帧。
}

/* ===================== 飞控消息分发与观测转换 ===================== */

bool FcMavlinkInstance::Handle(const mavlink_message_t& message, uint64_t now_us,  // 此时帧已完整并通过协议校验，接下来检查来源和数据能否使用。
                               LocalizationInstance& localization, double floor_z_m) {  // 只有量测消息进入定位，心跳和对时更新通信状态。
    if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {  // 先从飞控心跳识别对端，再允许其余消息进入本实例。
        mavlink_heartbeat_t heartbeat{};  // 心跳载荷中有自动驾驶仪类型、解锁位和飞行模式。
        mavlink_msg_heartbeat_decode(&message, &heartbeat);  // 从 MAVLink 字段布局取出实际状态，避免直接强转串口缓冲。
        if (heartbeat.autopilot != MAV_AUTOPILOT_PX4 ||  // 只认 PX4；地面站或其他机载计算机不能把看门狗喂活。
            (config_.system_id && message.sysid != config_.system_id) ||  // 配了非零系统 ID，就不接收其他飞控系统。
            (config_.component_id && message.compid != config_.component_id) ||  // 非零组件配置进一步锁定实际飞控组件。
            (target_system_ && (message.sysid != target_system_ || message.compid != target_component_))) {  // 首次识别后不让另一个信号源顶替当前飞控。
            return true;  // 合法但不属于本实例的帧应忽略，不算串口错误。
        }
        const bool connected = feedback_.Fresh(now_us);  // 刷新前查旧心跳，才能分清持续在线和断开后恢复。
        if (feedback_.heartbeat_us && !connected) {  // 已连过才有历史中断，首帧不算掉线重连。
            feedback_.link_interrupted = true;  // 锁存中断记录，恢复收包也不抹掉这次掉线。
        }
        const bool armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;  // 解锁状态来自基础模式位，不从自定义飞行模式猜。
        if (!connected || armed != feedback_.armed) {  // 初次连接、重连或解锁状态变化后，旧着地报告不再可信。
            feedback_.landed_us = 0;  // 必须等新的扩展状态，不能沿用上一次的着地结论。
        }
        feedback_.armed = armed;  // 供静止判定和台架回传判断使用。
        feedback_.heartbeat_us = now_us;  // 用 Nano 收到合格帧的时刻喂心跳看门狗，单位 us。
        const auto main_mode = (heartbeat.custom_mode >> 16) & 0xff;  // PX4 的主模式在 custom_mode 的第 16～23 位。
        feedback_.offboard = main_mode == 6 && (heartbeat.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED);  // 主模式值 6 是 Offboard，但只有启用自定义模式字段时才有效。
        target_system_ = message.sysid;  // 第一次合格心跳确定接下来向哪个系统发命令和对时。
        target_component_ = message.compid;  // 同时记录组件号，后续滤掉该系统的其他组件。
        return connected || RequestMessageIntervals();  // 首次建连或重连才下发推送周期，避免每拍心跳都发配置命令。
    }
    if (!target_system_ || message.sysid != target_system_ || message.compid != target_component_) {  // 未握手或来源不符，不能把这帧当成目标飞控的观测。
        return true;  // 跳过与目标飞控无关的消息，继续收下一个字节。
    }
    if (message.msgid == MAVLINK_MSG_ID_TIMESYNC) {  // 对时独立于观测融合，可在姿态和 IMU 都未就绪时进行。
        mavlink_timesync_t packet{};  // 对时载荷包含两端时刻和可选的目标地址。
        mavlink_msg_timesync_decode(&message, &packet);  // 取出 ns 时间戳和目标 ID，不能把 ts1 当飞控采样时间。
        if ((packet.target_system && packet.target_system != kSystemId) ||  // 目标系统号为零允许广播；非零时必须指向 Nano。
            (packet.target_component && packet.target_component != kComponentId)) {  // 非零目标组件也要与本端一致。
            return true;  // 发给其他节点的探测不参与本端对时。
        }
        const auto local_ns = static_cast<int64_t>(now_us * 1000);  // 收包时钟由 us 转 ns，与 TIMESYNC 字段单位统一。
        if (!packet.tc1 && packet.ts1 > 0) {  // tc1 为零且带有效发送时刻，表示飞控在向 Nano 发起探测。
            return SendTimesync(local_ns, packet.ts1);  // 填本机当前时刻，原样退回飞控发来的 ts1。
        }
        timesync_.Accept(packet.tc1, packet.ts1, local_ns);  // 对 Nano 发出的探测配对回包，用 RTT 筛掉排队过久的样本。
        return true;  // 回包未通过同步筛选不等于串口损坏。
    }
    if (!feedback_.Fresh(now_us)) {  // 遥测量测需要在线心跳背书，收得到零星数据也不能绕过看门狗。
        return true;  // 暂不处理姿态、着地和传感器消息。
    }
    if (message.msgid == MAVLINK_MSG_ID_EXTENDED_SYS_STATE) {  // 着地状态可直接按本机接收时间使用，不等待时钟对齐。
        mavlink_extended_sys_state_t extended{};  // 载荷提供着地状态枚举，不是直接测得的离地高度。
        mavlink_msg_extended_sys_state_decode(&message, &extended);  // 解出 PX4 的起飞、飞行、降落或在地面等状态。
        feedback_.landed_us = now_us;  // 触地状态的时效从本机收包开始计算，单位 us。
        feedback_.on_ground = extended.landed_state == MAV_LANDED_STATE_ON_GROUND;  // 必须明确报告在地面；未知或降落中都不算。
        return true;  // 这类反馈不直接作为高度量测送进定位。
    }
    if (message.msgid == MAVLINK_MSG_ID_ATTITUDE) {  // 单独缓存飞控姿态，后续 IMU 预测和测距投影都会用到。
        mavlink_attitude_t attitude{};  // 载荷含航空坐标约定下的横滚、俯仰、偏航，rad。
        mavlink_msg_attitude_decode(&message, &attitude);  // 同时取出飞控开机计时，用于滤除乱序姿态。
        const auto time = static_cast<uint64_t>(attitude.time_boot_ms) * 1000;  // 飞控开机 ms 转 us，先扩大类型再乘。
        if (time <= attitude_time_us_ || !std::isfinite(attitude.roll) ||  // 旧姿态或非有限横滚不能用于投影。
            !std::isfinite(attitude.pitch) || !std::isfinite(attitude.yaw)) {  // 俯仰、偏航也必须有效，否则会把 NaN 带入定位。
            return true;  // 坏帧不改缓存，也不刷新姿态有效期。
        }
        // PX4 偏航以北为零、顺时针向右为正；ENU 以东为零、逆时针向左为正。
        attitude_rpy_ = {attitude.roll, -attitude.pitch, kPi / 2 - attitude.yaw};  // 前轴不变所以横滚不变；俯仰轴反向，偏航从北基准换到东基准后反向。
        attitude_time_us_ = time;  // 飞控采样时间用于比较下一帧是否更新。
        attitude_rx_us_ = now_us;  // Nano 收包时间用于检查缓存有没有超过 250 ms。
        return true;  // 缓存供后续观测使用，姿态帧本身不触发预测步。
    }
    const auto clock_us = RemoteUs(now_us, now_us);  // 把当前收包时间换到飞控时间轴，用于量测标时和 IMU 时效检查。
    if (!clock_us) {  // 尚未同步或同步样本过期时，不能比较两端时间或给量测补时间。
        return true;  // 先等有效对时，再把传感器观测送进定位。
    }
    if (message.msgid == MAVLINK_MSG_ID_HIGHRES_IMU) {  // 高频 IMU 比力驱动定位预测，也可能带气压计更新。
        mavlink_highres_imu_t imu{};  // 载荷含飞控采样时间、物理量与字段更新掩码。
        mavlink_msg_highres_imu_decode(&message, &imu);  // 读出机体 FRD 比力和角速度，协议已经换算为物理单位。
        if (!imu.time_usec || imu.time_usec > *clock_us + 20000 ||  // 不信零时间戳；最多容许比当前飞控时刻超前 20 ms。
            *clock_us > imu.time_usec + 500000) {  // 排除晚到超过 500 ms 的串口积压数据。
            return true;  // 不让异常时间差把惯性积分步长拉偏。
        }
        InertialSample sample;  // 组出供定位使用的 FLU 样本，姿态与比力的可用性分别标记。
        sample.time_us = imu.time_usec;  // 积分使用飞控的样本时间，而不是可能抖动的串口到达时间。
        sample.attitude_rpy = attitude_rpy_;  // 引用最近一条换算成 ENU/FLU 的姿态，rad。
        sample.attitude_valid = fresh(now_us, attitude_rx_us_, kAttitudeTimeoutUs);  // 姿态缓存超过时限时不能当成当前 IMU 姿态。
        sample.specific_force_flu = {imu.xacc, -imu.yacc, -imu.zacc};  // FRD 向右、向下为正；换到 FLU 时 Y/Z 取反，单位 m/s²。
        sample.angular_rate_flu = {imu.xgyro, -imu.ygyro, -imu.zgyro};  // 和陀螺仪机体系换轴一样，前轴不动，左右与上下轴角速度反号，单位 rad/s。
        sample.acceleration_valid = (imu.fields_updated & 0x7) == 0x7;  // 位 0～2 分别表示 XYZ 加速度更新，三轴必须都有新值。
        sample.grounded = !feedback_.armed && feedback_.Grounded(now_us);  // 同时满足未解锁和新鲜着地反馈才进入地面判定。
        sample.stationary = sample.grounded && (imu.fields_updated & 0x38) == 0x38 &&  // 位 3～5 表示 XYZ 陀螺更新，不能拿旧陀螺数据判静止。
            sample.angular_rate_flu.norm() < 0.15 &&  // 整体转速小于 0.15 rad/s，排除在地面上被转动的情况。
            std::abs(sample.specific_force_flu.norm() - 9.80665) < 0.6;  // 静止时比力模长约为 1 g，偏差达到 0.6 m/s² 就不判静止。
        localization.Predict(sample);  // 把时间、有效标志和静止状态一起送给惯性预测。
        if (imu.fields_updated & HIGHRES_IMU_UPDATED_ABS_PRESSURE) {  // 只有绝对气压字段更新时才另做一次气压融合。
            localization.FusePressure(imu.time_usec, imu.abs_pressure);  // 气压用 hPa，时间沿用同一飞控采样时刻。
        }
    } else if (message.msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR) {  // 飞控上的单点测距用来补高度，和 Nano 的 64 格 ToF 阵列是两路数据。
        mavlink_distance_sensor_t range{};  // 测距载荷含安装方向和以 cm 表示的读数及量程。
        mavlink_msg_distance_sensor_decode(&message, &range);  // 同时拆出安装方向，否则朝前量出的距离也可能被误当成高度。
        if (range.orientation == MAV_SENSOR_ROTATION_PITCH_270 && range.current_distance > 0 &&  // 只接配置为正下视的传感器，其距离必须为正。
            range.current_distance >= range.min_distance && range.current_distance <= range.max_distance &&  // 读数必须落在设备报告的有效量程内。
            fresh(now_us, attitude_rx_us_, kAttitudeTimeoutUs)) {  // 投影斜距时需要未过期的横滚和俯仰。
            const double down = std::cos(attitude_rpy_.x()) * std::cos(attitude_rpy_.y());  // 机体下向测距射线在世界竖直方向上的投影比例。
            if (down > 0.7) {  // 视线太斜时可能量到墙面或障碍物，不按地面处理。
                localization.FuseHeight(*clock_us, floor_z_m + range.current_distance * 0.01 * down);  // cm 转 m，取斜距的竖直分量，再加 ENU 地面高程。
            }
        }
    } else if (message.msgid == MAVLINK_MSG_ID_OPTICAL_FLOW_RAD) {  // 光流先扣掉转动造成的像面位移，再换成地面平移速度。
        mavlink_optical_flow_rad_t flow{};  // 载荷给的是积分角度，不是直接给 m/s。
        mavlink_msg_optical_flow_rad_decode(&message, &flow);  // 取出光流积分、陀螺积分、距离和质量等级。
        if (flow.integration_time_us && flow.integration_time_us <= 250000 &&  // 积分窗必须为正且最多 250 ms，避免除零或混入过久的运动。
            flow.distance > 0 && std::isfinite(flow.distance)) {  // 需要有效的正距离才能把转角换成地面位移。
            const double scale = flow.distance * 1e6 / flow.integration_time_us;  // 用距离 m 除以积分时长 s，乘补偿后的积分角即可得 m/s。
            const Eigen::Vector2d velocity(  // 输出定位接口所用的机体水平速度，不直接当 ENU 世界速度。
                -(flow.integrated_y - flow.integrated_ygyro) * scale,  // 绕 Y 轴的残余像流对应机体前向位移，按本工程方向取反。
                -(flow.integrated_x - flow.integrated_xgyro) * scale);  // 绕 X 轴的残余像流对应机体左向位移，按本工程方向取反。
            if (velocity.allFinite()) {  // 积分分量中有 NaN 时不能把结果送入滤波器。
                localization.FuseFlow(*clock_us, velocity, flow.quality / 255.0);  // 用换算后的收包时间标记速度，把质量从 0～255 缩放到 0～1。
            }
        }
    } else if (message.msgid == MAVLINK_MSG_ID_SCALED_PRESSURE) {  // 飞控独立上报的气压也可作为高度参考。
        mavlink_scaled_pressure_t pressure{};  // 这条路径只取绝对气压，不用差压或温度字段。
        mavlink_msg_scaled_pressure_decode(&message, &pressure);  // 绝对气压已经按协议缩放为 hPa。
        localization.FusePressure(*clock_us, pressure.press_abs);  // 使用换到飞控时间轴的接收时刻融合气压。
    }
    return true;  // 未使用的消息和被筛掉的观测不算串口收发错误。
}

/* ===================== 串口轮询与周期发送 ===================== */

bool FcMavlinkInstance::Task(LocalizationInstance& localization, double floor_z_m, std::string& error) {  // 每拍先消化接收数据，再检查本端心跳和对时的发送周期。
    std::array<uint8_t, 2048> bytes{};  // 一次从串口取一批字节，不假设驱动会按 MAVLink 帧边界返回数据。
    for (unsigned round = 0; round < 8; ++round) {  // 每拍最多读八批，避免积压字节挤掉周期发送和其他任务。
        const auto count = serial_.PollRead(bytes.data(), bytes.size());  // 非阻塞取当前可读的字节，空时让出本轮。
        if (count < 0) {  // 驱动返回负值说明串口读取失败，不同于暂时没数据。
            error = "flight controller serial link lost";  // 向上层报告飞控串口收包路径出错。
            return false;  // 不再继续使用发生读取故障的串口。
        }
        if (!count) {  // 现在没有字节可读，不忙等下一帧。
            break;  // 接下来仍要按期发送本端消息。
        }
        for (int index = 0; index < count; ++index) {  // 像步兵裁判系统串口解包一样逐字节推进状态机，半帧可能跨多次读取。
            mavlink_message_t message{};  // 只有拼出的完整帧才交给分发器，未拼完的数据留在 rx_buffer_。
            if (mavlink_frame_char_buffer(&rx_buffer_, &rx_status_, bytes[index], &message, nullptr) == MAVLINK_FRAMING_OK &&  // 认帧头、按长度收载荷并校验 CRC，校验通过才处理。
                !Handle(message, monotonic_us(), localization, floor_z_m)) {  // 用解出完整帧的本机时刻标记接收；若分发要回复而写失败则报错。
                error = "flight controller serial write failed";  // 建连的周期配置或 TIMESYNC 应答都可能触发这条写错误。
                return false;  // 不能把回复写失败混同于正常丢弃无效观测。
            }
        }
    }
    const uint64_t now = monotonic_us();  // 接收处理完后重新读时钟，本轮两个周期发送用同一时刻。
    if (!fresh(now, heartbeat_tx_us_, 1000000)) {  // 首次运行或距上次满 1 s 时主动发本端心跳，不用等待飞控上线。
        heartbeat_tx_us_ = now;  // 以本次开始发送的本机时间为下一次计时起点。
        if (!SendHeartbeat()) {  // 心跳必须完整写出，但不要求飞控确认。
            error = "flight controller heartbeat write failed";  // 单独标记本端周期心跳没有写成功。
            return false;  // 停止本轮，不在同一故障串口上继续发对时包。
        }
    }
    if (target_system_ && !fresh(now, timesync_tx_us_, 1000000)) {  // 识别目标飞控后每 1 s 主动探测一次，持续跟踪两板时钟差。
        timesync_tx_us_ = now;  // 调度仍按本机 us 计时，不受偏差更新影响。
        const auto stamp = static_cast<int64_t>(now * 1000);  // TIMESYNC 的 ts1 用 ns，把本机发送时刻换单位。
        timesync_.Request(stamp);  // 等待带回同一个 ts1 的应答，后续用收包时间减它得到 RTT。
        if (!SendTimesync(0, stamp)) {  // 请求的 tc1 必须为 0，飞控收到后才会填上自己的时刻回包。
            error = "flight controller TIMESYNC write failed";  // 区分主动探测写失败和已发送但回包超时。
            return false;  // 将串口写故障交给上层处理。
        }
    }
    return true;  // 这一拍没有串口错误；是否在线仍由最后一帧飞控心跳判断。
}

/* ===================== 时间与反馈查询 ===================== */

std::optional<uint64_t> FcMavlinkInstance::RemoteUs(uint64_t local_us, uint64_t now_us) const {  // 采样时刻可以早于当前查询时间，样本时效仍用当前时间判断。
    return timesync_.ToRemoteUs(static_cast<int64_t>(local_us * 1000), static_cast<int64_t>(now_us * 1000));  // 两个本机时刻转 ns 交给对时滤波器，换算后的飞控时刻仍用 us。
}

bool FcMavlinkInstance::AttitudeRpy(uint64_t now_us, Eigen::Vector3d& out_rpy) const {  // 供应用层取最近的 ENU/FLU 姿态，不把缓存初值当观测。
    if (!fresh(now_us, attitude_rx_us_, kAttitudeTimeoutUs) || !attitude_rpy_.allFinite()) {  // 接收未满 250 ms 且三个角度都有限才交给调用方。
        return false;  // 失败不覆盖调用方已有的姿态。
    }
    out_rpy = attitude_rpy_;  // 输出已换轴的横滚、俯仰、偏航，rad。
    return true;  // 调用方现在可以使用 out_rpy。
}

const FlightFeedback& FcMavlinkInstance::Feedback() const {  // 应用检查链路、解锁和着地时读取同一份反馈。
    return feedback_;  // 只借用当前状态，读取时仍需检查时间戳是否过期。
}

void FcMavlinkInstance::DeInit() {  // 收发任务结束后关闭通向飞控的设备。
    serial_.DeInit();  // 由串口实例释放底层文件描述符。
}

}
