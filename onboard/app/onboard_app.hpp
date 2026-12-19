/**
 * @file onboard_app.hpp
 * @brief 机载版 robot.c 总控：把设备、定位、双视觉和日志任务接起来。
 * @note 实机走 RunRtos，像步兵 FreeRTOS 一样分任务、定节拍、走消息中心；
 *       主机测试可以用 OnboardTask 一拍一拍推进，方便控制每次设备返回什么。
 */
#pragma once // 总控类型只定义一次。

#include "onboard_def.hpp" // 整机启动配置单。
#include "rtos_task.hpp"    // Linux 线程版周期任务。
#include "topic_bus.hpp"    // 任务间的最新值邮箱与日志事件队列。

#include <array>    // ToF 快照中的 8×8 距离和有效标志。
#include <atomic>   // 跨线程读取运行和故障标志。
#include <deque>
#include <mutex>    // 多线程不能同时修改故障文本。
#include <optional> // 对时未就绪时没有飞控时间戳。
#include <string>   // 错误说明和待输出的日志行。
#include <vector>

namespace onboard { // 机载应用的类型和入口。

/* ===================== 跨任务发布-订阅消息载荷 ===================== */

/** @brief FcLocTask 向视觉与 AprilTag 任务广播的飞控时钟对时与姿态快照 */
struct FcStateSnapshot {
    uint64_t local_time_us{0};          ///< 飞控快照在本机发布的单调时钟，us。
    bool time_synced{false};            ///< 本机和飞控时钟的偏差是否可用。
    int64_t remote_minus_local_us{0}; ///< 飞控开机时钟减本机单调时钟，us。
    ImuTiltSnapshot imu_tilt{};        ///< 标签选解用的重力方向及飞控状态。
    bool offboard{false};             ///< 飞控当前是否处在 Offboard 模式。

    /** @brief 将本机采样时刻换成飞控开机时间（us），对时未就绪或结果不为正时返回空。 */
    std::optional<uint64_t> MapToRemoteUs(uint64_t sample_local_us) const {
        if (!time_synced) { // 偏差不可信时别把本机时间冒充飞控时间。
            return std::nullopt; // 由调用方决定是否保留本机时间。
        }
        const int64_t mapped = static_cast<int64_t>(sample_local_us) + remote_minus_local_us; // 有符号计算，偏差可以为负。
        return mapped > 0 ? std::optional<uint64_t>(static_cast<uint64_t>(mapped)) : std::nullopt; // 过滤不合法的飞控时刻。
    }
};

/** @brief FcLocTask 向 TelemetryTask 发布的最新七维定位快照 */
struct LocalizationTelemetrySnapshot {
    Estimate estimate{};       ///< 定位器最近一次完整估计。
    bool armed{false};         ///< 生成快照时飞控是否解锁。
    bool offboard{false};      ///< 生成快照时是否在 Offboard 模式。
    bool time_sync{false};     ///< 当时能否映射到飞控开机时钟。
    bool imu_bias_ready{false}; ///< IMU 偏差估计是否就绪。
};

/** @brief FcLocTask 向 TelemetryTask 发布的单颗 8x8 ToF 可视化测距快照 */
struct TofTelemetrySnapshot {
    int sensor_index{0};                      ///< 对应整机配置里的 ToF 槽位。
    uint64_t time_us{0};                      ///< 原始测距采样时间，us；时钟域看 time_sync。
    bool time_sync{false};                    ///< true 是飞控时钟，false 是本机单调时钟。
    std::array<int, kTofCells> distance_mm{}; ///< 给上位机画 8×8 热图的逐格距离，mm。
    std::array<int, kTofCells> valid_mask{};  ///< 与距离逐格对应，1 有效、0 无效。
};

/* ===================== 应用生命周期 ===================== */

/** @brief 单拍或并发主循环的执行结果。 */
enum class TaskResult { Running, Finished, Fault }; ///< Running 继续跑；Finished 正常停机；Fault 有错误。

/** @brief 读取整机 JSON、校验地图和模块配置；文件打不开或参数不合法时抛出异常。 */
Onboard_Init_Config_s LoadOnboardConfig(const std::filesystem::path& path);

/** @brief 将视觉观测写成带换行的 JSONL，include_sync 控制是否带对时状态。 */
std::string FormatVisionJsonLine(const VisionObservation& obs, bool include_sync = true);

/**
 * @brief 像步兵 RobotInit 一样先把模块接好，再选择实机并发或测试单拍。
 * @note FcLocTask（FIFO 60、50 Hz）收发飞控、融合观测；TofTask（FIFO 45，默认 10 Hz）
 *       读测距。CamCapTask（nice 0，默认 50 Hz）把同一帧交给两路视觉；ArmorNpuTask
 *       等新图投 TPU，AprilTagTask 查标签校准航向，两路节拍和 nice 都可运行中调整。
 *       TelemetryTask（nice +15、5 Hz）批量输出 JSONL，定位与视觉不用直接做文件 I/O。
 */
class OnboardInstance {
public: // 总控生命周期和运行期策略接口。
    /** @brief 接管传入的 ToF 设备和可选相机；测试可在这里注入替身。 */
    explicit OnboardInstance(std::vector<std::unique_ptr<TofDevice>> devices,
                             std::unique_ptr<CameraDevice> camera = nullptr);
    ~OnboardInstance(); ///< 销毁时先等待后台线程退出，再由各成员析构。

    /**
     * @brief 按整机配置初始化日志、定位、设备及视觉模块。
     * @param config 启动配置单，实例会保存一份。
     * @param running 可空；由入口保持有效的退出信号标志，变为 0 时停止。
     * @param error 失败原因。
     * @return 模块全部就绪时返回 true。
     */
    bool OnboardInit(const Onboard_Init_Config_s& config,
                     const volatile std::sig_atomic_t* running, std::string& error);

    /** @brief 一次执行飞控、传感器、定位和日志步骤；用于不启线程的确定性测试。 */
    TaskResult OnboardTask(std::string& error);

    /** @brief 启动优先级分开的后台任务；主循环收管道命令，停机或故障后汇合再返回。 */
    TaskResult RunRtos(std::string& error);

    /* ===================== 运行中切换视觉算力 ===================== */

    /** @brief 应用一个预设，并返回新快照；keep_auto_policy 为 true 时保留旧的自动换档开关。 */
    VisionResourceSnapshot SetVisionResourcePreset(VisionResourcePreset preset,
                                                   bool keep_auto_policy = false,
                                                   const std::string& source = "flight_mission");
    /** @brief 从装甲板滑杆比例换算两路策略，手动设置后关闭自动换档。 */
    VisionResourceSnapshot SetVisionResourceRatio(double armor_share_pct,
                                                  const std::string& source = "flight_mission");
    /** @brief 应用整套开关、限频和 nice 设置，返回裁剪后的快照。 */
    VisionResourceSnapshot SetVisionResourceAllocation(const VisionResourceAllocation& alloc,
                                                       const std::string& source = "flight_mission");
    /** @brief 开关飞控自动换档，不改当前运行参数。 */
    VisionResourceSnapshot SetVisionAutoFlightPolicy(bool enabled,
                                                     const std::string& source = "flight_mission");
    /** @brief 线程安全地取回两路任务的当前运行参数。 */
    VisionResourceAllocation GetVisionResourceAllocation() const;
    /** @brief 取回含可用性、版本和来源的完整快照。 */
    VisionResourceSnapshot GetVisionResourceSnapshot() const;

    /** @brief 先停任务再关闭设备和日志，最后释放进程排他锁。 */
    bool OnboardDeInit(std::string& error);

private: // 模块句柄及两个运行模式各自的状态。
    /** @brief 保存第一条后台故障，通知其他任务停机。 */
    void RecordFault(const std::string& message);
    /** @brief 发停机通知、唤醒等相机帧的线程，并依次 Join。 */
    void StopRtosTasks();
    /** @brief 把定位、ToF 快照和事件队列写成 JSONL；force_all 也写最后一条定位快照。 */
    void FlushTelemetry(bool force_all);
    /** @brief 汇总飞控解锁、落地和新鲜横滚俯仰，供标签选解。 */
    ImuTiltSnapshot BuildImuTilt(uint64_t now_us) const;

    Onboard_Init_Config_s config_;                      ///< 各模块和线程共用的启动时配置副本。
    const volatile std::sig_atomic_t* running_{nullptr}; ///< 入口持有的信号退出标志。
    ProcessLock process_lock_;                        ///< 避免两个实例同时占用硬件。
    RuntimeLog log_;                                  ///< JSONL 文件或标准输出。
    LocalizationInstance localization_;                ///< 位置、速度与航向融合。
    FcMavlinkInstance fc_;                            ///< 飞控串口、MAVLink 与对时状态。
    TofArrayInstance tof_;                            ///< 测距设备及每颗最新帧。
    std::unique_ptr<CameraDevice> camera_;             ///< 两个视觉任务共用的取帧设备。
    VisionObsInstance vision_;                        ///< 装甲板模型工作器与检测观测。
    AprilTagObsInstance apriltag_;                    ///< 标签检测和航向校准。
    VisionResourceController vision_sched_;           ///< 两路视觉热调参数和版本。

    /* 单线程步进模式节拍计时 */
    uint64_t startup_us_{0};                       ///< 初始化完成的本机时间，us
    uint64_t tick_us_{0};                          ///< 最近一次定位发布节拍，本机时间，us
    uint64_t log_us_{0};                           ///< 最近一次定位 JSONL 输出，本机时间，us
    uint64_t apriltag_poll_us_{0};                 ///< 单拍模式下 AprilTag 最近抽帧时间，us
    uint64_t armor_submit_us_{0};                  ///< 单拍模式下 Armor 最近提交时间，us
    bool single_last_armed_{false};                ///< 单拍模式下上次飞控解锁状态
    std::vector<uint64_t> tof_log_us_;                  ///< 各颗 ToF 最近一次 JSONL 快照输出时间，us。
    uint64_t last_odometry_us_{0};                 ///< 最近发送的位姿时间戳，飞控开机时间，us

    /* 类 FreeRTOS 多任务调度句柄与 LatestTopic 消息总线 */
    std::atomic<bool> rtos_active_{false}; ///< 所有后台任务共用的继续运行标志。
    std::atomic<bool> rtos_fault_{false};  ///< 有任务记录了故障，供主线程识别退出原因。
    std::mutex fault_mutex_;             ///< 保护第一个故障的文本。
    std::string fault_error_;            ///< 最早导致并发运行停止的报错。

    LatestTopic<FcStateSnapshot> fc_state_topic_;                            ///< 飞控任务发给两路视觉的状态。
    std::deque<LatestTopic<TofObservation>> tof_topics_;                    ///< 测距任务发给定位的逐颗观测。
    LatestTopic<AprilTagObservation> apriltag_cal_topic_;                   ///< 标签任务送给定位的航向观测。
    LatestTopic<LocalizationTelemetrySnapshot> loc_telemetry_topic_;        ///< 供遥测刷新定位面板。
    std::deque<LatestTopic<TofTelemetrySnapshot>> tof_telemetry_topics_;    ///< 供遥测刷新逐颗 ToF 热图。
    BoundedEventQueue<std::string, 128> telemetry_queue_;                   ///< 待统一输出的事件行，满时丢最老的。
#ifdef ONBOARD_WITH_VISION // 无视觉版不声明相机帧类型。
    LatestTopic<CameraRawFrame> camera_topic_; ///< 采集任务发布，两个视觉任务读同一份图。
#endif // ONBOARD_WITH_VISION

    uint64_t telemetry_loc_seq_{0};                     ///< 遥测已写过的定位快照序号。
    std::vector<uint64_t> telemetry_tof_seq_;         ///< 遥测已写过的各颗测距快照序号。

    PeriodicTask fc_loc_task_;    ///< 最高优先级的飞控收发与融合。
    PeriodicTask tof_task_;       ///< 独立轮询测距设备。
    PeriodicTask cam_cap_task_;   ///< 一次读图，发给两路订阅者。
    PeriodicTask armor_npu_task_; ///< 提交新帧并收取 TPU 输出。
    PeriodicTask apriltag_task_;  ///< 灰度检测并发布校准观测。
    PeriodicTask telemetry_task_; ///< 低优先级日志输出线程。
};

}  // namespace onboard
