/**
 * @file vision_scheduler.hpp
 * @brief 在 SG2002 的单核 C906 上给装甲板检测和 AprilTag 校准分配运行机会。
 * @note TPU 跑模型时，装甲板任务仍要用 CPU 搬帧和取结果。只改 nice，挡不住装甲板一直有活，
 *       AprilTag 仍可能很久才算一帧。所以同时控制任务开关、帧率上限和 nice：关停不卸载模型，
 *       限频让任务按间隔睡一会儿，nice 越大越肯让 CPU。
 *       飞行状态机可在起飞对准、巡航、自瞄、降落时调用 C++ 接口换档；
 *       上位机 Drone Lab 可经 SSH 管道发单行 JSON，不停程序也能调。
 */
#pragma once // 同一编译单元只定义一次算力接口。

#include <nlohmann/json_fwd.hpp> // 这里只声明 JSON 接口，实现在 .cpp。

#include <cstdint>     // 对外报告定宽的配置版本号。
#include <functional> // 管道命令成功后回调发送快照。
#include <mutex>      // 多个线程不能同时读写同一套半更新的参数。
#include <optional>   // 自动策略关闭时没有新快照。
#include <string>     // 保留来源和管道上的半行指令。
#include <string_view> // 解析命令和档位名时借用文本。

namespace onboard { // 机载应用的视觉调度接口。

/* ===================== 算力分配预设与参数结构体 ===================== */

/** @brief 视觉任务算力分配档位枚举 */
enum class VisionResourcePreset {
    ArmorOnly,        ///< 纯装甲板识别（Armor 全速 nice 0；AprilTag 暂停挂起）
    ArmorPriority,    ///< 装甲板优先（Armor 全速 nice 0；AprilTag 2.0Hz 低频纠偏 nice +10）
    Balanced,         ///< 均衡双开（Armor 限频 10.0Hz nice +2；AprilTag 6.0Hz nice +2）
    AprilTagPriority, ///< AprilTag 优先（Armor 降频 4.0Hz nice +10；AprilTag 12.0Hz nice 0）
    AprilTagOnly,     ///< 纯 AprilTag 校准（Armor 暂停挂起；AprilTag 全速 nice 0）
    Custom,           ///< 自定义精细参数组合
};

/** @brief 两路任务共用的设定，每次在控制器锁内整套拷贝。 */
struct VisionResourceAllocation {
    VisionResourcePreset preset{VisionResourcePreset::ArmorPriority}; ///< 当前档位名，默认装甲板优先。
    double armor_share_pct{80.0};  ///< 0～100 的分配滑杆，不是实际 CPU 占用百分比。
    bool armor_enabled{true};      ///< 是否向 TPU 投递新帧，关掉仍保留模型。
    double armor_max_hz{0.0};      ///< 每秒最多投递多少帧，Hz；0 不限频。
    int armor_nice{0};             ///< ArmorNpuTask 的目标 nice，范围 -20～+19。
    bool apriltag_enabled{true};   ///< 是否继续做标签检测和位姿计算。
    double apriltag_max_hz{2.0};   ///< 每秒最多检测多少帧，Hz；0 表示有新帧就处理。
    int apriltag_nice{10};         ///< AprilTagTask 的目标 nice，越大越让 CPU。
    bool auto_flight_policy{true}; ///< 是否在飞控解锁或上锁时自动换档。
};

/** @brief 带模块可用性、递增版本号与触发来源的资源状态快照 */
struct VisionResourceSnapshot {
    VisionResourceAllocation allocation{}; ///< 本次快照带出的整套运行策略。
    bool armor_available{false};    ///< 启动时是否准备了装甲板模块，与运行期开关分开。
    bool apriltag_available{false}; ///< 启动时是否准备了 AprilTag 模块。
    uint64_t revision{0};           ///< 策略被写入一次就加一，查询不会改版本。
    std::string source{"init"};     ///< 最近一次写入来源，如 config、auto_armed、flight_mission、host_gui。
};

/* ===================== 预设与比例换算工具函数 ===================== */

/** @brief 返回用于配置和 JSON 遥测的固定档位名。 */
const char* VisionPresetToString(VisionResourcePreset preset);

/** @brief 按固定拼写解析档位；不认识时返回 false，不改 out。 */
bool ParseVisionPreset(std::string_view text, VisionResourcePreset& out);

/** @brief 裁剪并规范化分配参数（消除 NaN/越界值） */
VisionResourceAllocation SanitizeVisionAllocation(VisionResourceAllocation alloc);

/** @brief 生成指定预设档位的标准算力分配参数 */
VisionResourceAllocation MakeVisionAllocationForPreset(VisionResourcePreset preset,
                                                       bool auto_flight_policy = false);

/** @brief 把 0%～100% 滑杆位置换成两路开关、帧率上限和 nice；两端会关掉另一路。 */
VisionResourceAllocation MakeVisionAllocationByRatio(double armor_share_pct,
                                                     bool auto_flight_policy = false);

/** @brief 根据模块启用情况生成缺省初始分配参数（兼容未配置 vision_resource 段的旧 JSON） */
VisionResourceAllocation MakeDefaultVisionAllocation(bool vision_enabled,
                                                     bool apriltag_enabled,
                                                     double pre_takeoff_hz);

/** @brief 在 base 基础上加载 vision_resource 对象；可先选档，再覆盖单项参数。 */
VisionResourceAllocation ParseVisionResourceConfigJson(const nlohmann::json& j,
                                                       const VisionResourceAllocation& base);

/* ===================== 线程安全资源分配控制器 ===================== */

/** @brief 保存当前档位，供两路工作线程按拍读取，并向遥测提供同版本快照。 */
class VisionResourceController {
public: // 配置、飞行状态机和上位机命令共用这些入口。
    VisionResourceController() = default; ///< 启动时由 Init 写入可用模块和第一套策略。

    /** @brief 写入初始策略和实际可用模块，版本从 1 开始。 */
    void Init(const VisionResourceAllocation& initial, bool armor_available,
              bool apriltag_available, const std::string& source = "config");

    /** @brief 一键切到指定档位，默认关闭飞控自动换档；返回应用后的快照。 */
    VisionResourceSnapshot ApplyPreset(VisionResourcePreset preset,
                                       bool keep_auto_policy = false,
                                       const std::string& source = "flight_mission");

    /** @brief 按滑杆比例换档，默认关闭飞控自动换档；返回应用后的快照。 */
    VisionResourceSnapshot ApplyRatio(double armor_share_pct,
                                      bool keep_auto_policy = false,
                                      const std::string& source = "flight_mission");

    /** @brief 应用整套自定义参数并裁掉越界值，返回同版本快照。 */
    VisionResourceSnapshot ApplyAllocation(const VisionResourceAllocation& alloc,
                                           const std::string& source = "flight_mission");

    /** @brief 单独开关自动换档，不改当前两路运行参数。 */
    VisionResourceSnapshot SetAutoFlightPolicy(bool enabled,
                                               const std::string& source = "flight_mission");

    /**
     * @brief 飞控解锁或上锁时按可用模块切换策略。
     * @param armed 飞控当前是否解锁。
     * @param pre_takeoff_hz 上锁时的 AprilTag 目标频率，Hz。
     * @param in_flight_hz 解锁时的 AprilTag 目标频率，Hz。
     * @return 开启自动策略时返回新版本快照，否则返回 std::nullopt。
     */
    std::optional<VisionResourceSnapshot> OnFlightArmedChanged(bool armed,
                                                               double pre_takeoff_hz,
                                                               double in_flight_hz);

    /** @brief 同时读回分配参数、模块可用性、版本和来源，供遥测使用。 */
    VisionResourceSnapshot Snapshot() const;
    /** @brief 只拷贝两路运行参数，供任务每拍决定要不要跑。 */
    VisionResourceAllocation Allocation() const;

private: // 快照里的字段总在同一把锁下读取。
    mutable std::mutex mutex_;          ///< 保证读到同一版本的配置和说明信息。
    VisionResourceAllocation current_{}; ///< 工作线程下一拍读取的分配方案。
    bool armor_available_{false};       ///< 启动时装甲板模块是否可用。
    bool apriltag_available_{false};    ///< 启动时 AprilTag 模块是否可用。
    uint64_t revision_{0};               ///< 当前快照版本。
    std::string source_{"init"};         ///< 最后一次写入者的标签。
};

/* ===================== JSON 控制指令解析、遥测格式化与管道轮询 ===================== */

/**
 * @brief 解析单行 JSON，查询当前策略或切换参数。
 * @param line 从输入流取出的一行命令。
 * @param ctrl 被查询或更新的控制器。
 * @param out_snap 成功时输出当前快照。
 * @param out_error 解析失败返回 false 时填入原因。
 * @return 命令成功处理时返回 true。
 * @note 支持：
 *       1) {"cmd":"get_vision_resource"}
 *       2) {"cmd":"set_vision_resource", "preset":"balanced", ...}
 *       3) {"cmd":"set_vision_resource", "armor_share_pct":65.0, ...}
 *       4) {"cmd":"set_vision_resource", "armor_enabled":true, "armor_max_hz":8.0, ...}
 */
bool ParseVisionResourceCommandJson(std::string_view line, VisionResourceController& ctrl,
                                    VisionResourceSnapshot& out_snap, std::string& out_error);

/** @brief 将当前资源状态快照格式化为单行 JSONL（{"type":"vision_resource", ...}\n） */
std::string FormatVisionResourceJsonLine(const VisionResourceSnapshot& snap);

/** @brief 轮询 SSH 管道上的 JSON 行；默认见到交互终端就停用，不抢键盘输入。 */
class StdinCommandPoller {
public: // 由主循环或遥测线程定期调用，不另外起一个读线程。
    /** @brief 接入输入描述符 fd，默认是 stdin；require_non_tty 为 true 时排除终端。 */
    void Init(int fd = 0, bool require_non_tty = true);
    /** @brief 先查输入是否可读，再处理收齐的 JSON 行；成功才调用 on_response。 */
    void Poll(VisionResourceController& ctrl,
              const std::function<void(const VisionResourceSnapshot&)>& on_response);

private: // 两次 Poll 之间保留输入状态。
    int fd_{-1};           ///< 借用的输入描述符，不负责关闭。
    bool active_{false};    ///< 输入可轮询；读到结束或错误后停用。
    std::string pending_{}; ///< 已收字节，末尾半行留待下一拍拼齐。
};

}  // namespace onboard
