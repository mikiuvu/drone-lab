/**
 * @file onboard_def.hpp
 * @brief 机载主控启动时用的整机配置单。
 * @note 相当于步兵工程的 robot_def.h：把飞控、地图、ToF、相机和视觉模块的初始化参数
 *       放在一起；启动时由 LoadOnboardConfig 从 JSON 读入并填好各模块要用的参数。
 */
#pragma once // 整机配置类型只定义一次。

#include "app/vision_scheduler.hpp" // 双视觉启动时选哪套算力分配。
#include "modules/apriltag_obs.hpp" // 标签检测、相机标定和校准参数。
#include "modules/fc_mavlink.hpp"    // 飞控串口与 MAVLink 身份。
#include "modules/tof_array.hpp"    // ToF 设备列表及定位使用的配置。
#include "modules/vision_obs.hpp"   // 共享相机输入和装甲板视觉模块配置。

namespace onboard { // 机载应用的整机配置。

/* ===================== 应用初始化参数 ===================== */

/** @brief 汇总整机硬件、模块标定、任务策略和日志设置。 */
struct Onboard_Init_Config_s {
    Fc_Init_Config_s flight_controller;             ///< 找哪个 PX4 串口、用多少波特率、认哪个设备身份。
    Localization_Init_Config_s localization;        ///< 定位用的场地地图、初始位姿和 ToF 安装外参。
    std::vector<Tof_Init_Config_s> sensors;          ///< ToF 配置列表，顺序与定位的安装外参索引对应。
    Camera_Init_Config_s camera{};                  ///< 两个视觉任务读同一个相机帧源，各拿只读引用。
    Vision_Init_Config_s vision{};                  ///< 装甲板检测、模型和四角点 PnP 标定；默认不开模块。
    AprilTag_Init_Config_s apriltag{};              ///< 标签检测和航向校准；默认不开模块。
    VisionResourceAllocation vision_resource{};     ///< 两路视觉启动时采用的开关、频率和 nice。
    bool has_vision_resource{false};                ///< 区分 JSON 显式写了 vision_resource，还是走默认分配。
    std::string log{"-"};                           ///< JSONL 日志路径；`-` 写标准输出，空字符串不输出。
};

}  // namespace onboard
