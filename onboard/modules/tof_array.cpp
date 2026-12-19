/**
 * @file tof_array.cpp
 * @brief 轮询 ToF 设备，检查失帧、筛选回波并换算距离。
 * @note 和 CAN 电机离线看门狗一样，按设备刷新收帧时间；收到帧不代表 64 个格子都有有效回波。
 */
#include "tof_array.hpp"  // 阵列接口及 8×8 帧定义。

#include "platform.h"  // 无外部起点时读取板端单调时钟。

#include <algorithm>  // 检查测距状态码是否在白名单里。

namespace onboard {

/* ===================== 阵列初始化与轮询 ===================== */

TofArrayInstance::TofArrayInstance(std::vector<std::unique_ptr<TofDevice>> devices)  // 设备顺序决定后续关联的安装外参。
    : devices_(std::move(devices)) {}  // 转移驱动对象所有权，保留原顺序。

bool TofArrayInstance::Init(const std::vector<Tof_Init_Config_s>& config,
                            const volatile std::sig_atomic_t* running, uint64_t now_us,  // 运行标志交给驱动；起点使用本机时间，us。
                            std::string& error) {  // 诊断应指出配置问题或首个启动失败的设备。
    if (config.size() != devices_.size()) {
        error = "ToF configuration count does not match device count";
        return false;  // 不进入轮询，避免用错设备或外参。
    }
    if (!DeInit(error)) {
        return false;
    }
    configs_ = config;  // 后续每帧都要用该传感器自己的状态白名单。
    last_frame_us_.resize(devices_.size());
    for (std::size_t index = 0; index < config.size(); ++index) {  // 按外参编号逐颗启动，后面的设备不抢前一颗的初始化流程。
        ++opened_;  // 初始化可能做到一半才报错，失败设备也要交给 DeInit 清理。
        if (!devices_[index]->Init(config[index], running, error)) {
            return false;  // 保留首个驱动故障，已尝试启动的设备等待清理。
        }
    }
    // 全部设备启动后再开始计时，避免把启动耗时计入失帧时长。
    std::fill(last_frame_us_.begin(), last_frame_us_.end(), now_us ? now_us : monotonic_us());
    return true;  // 阵列全部启动，下一拍可以开始检查数据就绪。
}

TofPoll TofArrayInstance::Task(uint64_t now_us, std::vector<TofObservation>& observations,
                              std::size_t& count, std::string& error) {  // 观测数和驱动诊断分别交给调用方。
    observations.clear();
    observations.reserve(opened_);
    count = 0;
    for (std::size_t index = 0; index < opened_; ++index) {  // 每颗设备各读一次，避免等某一颗出帧卡住整轮。
        TofRawFrame raw;  // 先接收一整帧毫米读数和状态码，后续逐格筛选。
        const auto result = devices_[index]->Task(raw, error);  // 驱动区分没出新帧、已读到帧、取消和读错。
        if (result == TofPoll::Error || result == TofPoll::Stopped) {
            return result;  // 原样向上传递故障或停止，便于应用层分别处理。
        }
        if (result == TofPoll::Idle) {  // 轮询通常比帧率快，偶尔读不到新帧是正常的。
            if (now_us >= last_frame_us_[index] && now_us - last_frame_us_[index] >= 5000000) {  // 达到 5 s 未收整帧即判离线，先防止无符号时间差下溢。
                error = "ToF " + std::to_string(index) + ": no frame for 5 s";  // 输出掉线设备的外参索引，便于定位传感器。
                return TofPoll::Error;  // 与电机 daemon 掉线一样，立即报故障而不是继续用旧数据。
            }
            continue;  // 这颗先跳过，其余设备仍可供帧。
        }
        auto& observation = observations.emplace_back();
        ++count;
        observation.local_time_us = raw.local_time_us;  // 保留驱动读帧起点，后续据此转换到飞控时间轴。
        observation.frame.sensor_index = static_cast<int>(index);  // 观测压紧后仍用原设备号查安装外参。
        last_frame_us_[index] = now_us;  // 完整帧就能喂看门狗，即使前方空旷、没有一个格子测到物体。
        const auto& accepted = configs_[index].valid_status;  // 状态白名单按传感器配置，而不是写死在数据路径里。
        for (std::size_t cell = 0; cell < kTofCells; ++cell) {  // 一次展开 8×8 共 64 个格子，不再把面阵当成单点测距。
            observation.frame.distance_m[cell] = raw.distance_mm[cell] * 0.001;  // 毫米转米，与地图和安装外参的单位统一。
            observation.frame.valid[cell] = raw.distance_mm[cell] > 0 &&  // 零或负距离不是可融合的回波。
                std::find(accepted.begin(), accepted.end(), raw.status[cell]) != accepted.end();  // 正距离也要通过置信度状态白名单。
        }
    }
    return count ? TofPoll::Frame : TofPoll::Idle;  // 有一颗产出整帧就可交给上层，否则等待下轮。
}

/* ===================== 阵列关停 ===================== */

bool TofArrayInstance::DeInit(std::string& error) {  // 退出或初始化中途失败都走同一个资源回收入口。
    bool stopped = true;  // 记录是否所有设备都顺利停下，不影响后续清理。
    while (opened_) {  // 从最后一颗尝试启动的设备开始逆序清理。
        std::string local_error;  // 用独立缓冲收取本颗故障，不覆盖前面已有的诊断。
        if (!devices_[--opened_]->DeInit(local_error)) {  // 即使停机操作报错，仍继续处理其余设备。
            if (!error.empty()) {  // 多颗设备都出错时保留每一条诊断。
                error += "; ";  // 分隔多条设备错误，首条不加分隔符。
            }
            error += local_error;  // 汇总给上层日志，保留驱动返回的故障原因。
            stopped = false;  // 任何一颗设备未正常停止，最终都要报失败。
        }
    }
    return stopped;  // 全部清理完后再报告整组结果。
}

}
