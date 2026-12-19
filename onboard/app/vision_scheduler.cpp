/**
 * @file vision_scheduler.cpp
 * @brief 把双视觉档位和上位机热调命令换成任务实际读取的参数。
 * @note 控制器只更新开关、限频和 nice；装甲板任务按投递间隔让出 CPU，
 *       AprilTag 任务按新的周期醒来。关掉一路任务时不销毁已初始化的模块。
 */
#include "vision_scheduler.hpp" // 两路视觉参数、控制器和指令接口。

#include <nlohmann/json.hpp> // 配置解析以及 JSONL 遥测。

#include <algorithm> // 把频率和 nice 限在允许范围。
#include <array>     // 每次读取管道用固定大小的临时缓冲。
#include <cmath>     // 筛掉非有限值，并把插值结果四舍五入。
#include <poll.h>    // 先查管道有没有字节可读，不停下任务来等。
#include <stdexcept> // 配置文件非法时报告具体字段。
#include <unistd.h>  // 区分终端与管道，再读取输入。

namespace onboard { // 两路视觉任务共享这套调度参数。
namespace { // 滑杆换算的内部工具。

using Json = nlohmann::json; // 配置、控制行和回传行使用相同 JSON 类型。

/** @brief 在相邻两档之间按滑杆位置插值，不跑到两端之外。 */
double lerp(double a, double b, double t) {
    const double c = std::clamp(t, 0.0, 1.0); // 当前区段最左端为 0，最右端为 1。
    return a + (b - a) * c; // 从起始值走当前区段的一部分。
}

/** @brief 帧率和滑杆值保留一位小数，便于调参和回显。 */
double roundOneDecimal(double v) {
    return std::round(v * 10.0) / 10.0; // 先把小数点后一位搬到整数位再取整。
}

}  // namespace

/* ===================== 档位名、参数范围和默认档位 ===================== */

const char* VisionPresetToString(VisionResourcePreset preset) { // 用固定名字连通配置和遥测。
    switch (preset) { // 档位标签保持协议里的原拼写。
        case VisionResourcePreset::ArmorOnly: // 只跑装甲板。
            return "armor_only"; // 对应上位机的单路档。
        case VisionResourcePreset::ArmorPriority: // 装甲板优先，两路都开。
            return "armor_priority"; // 对应上位机的装甲板优先档。
        case VisionResourcePreset::Balanced: // 两路按均衡档限频。
            return "balanced"; // 对应上位机的均衡档。
        case VisionResourcePreset::AprilTagPriority: // AprilTag 优先，两路都开。
            return "apriltag_priority"; // 对应上位机的标签优先档。
        case VisionResourcePreset::AprilTagOnly: // 只跑 AprilTag。
            return "apriltag_only"; // 对应上位机的标签单路档。
        case VisionResourcePreset::Custom: // 参数不受固定档限制。
            return "custom"; // 对应上位机的自定义档。
    }
    return "custom"; // 未知枚举值不输出虚构的协议名字。
}

bool ParseVisionPreset(std::string_view text, VisionResourcePreset& out) { // 从协议名字找内部档位。
    if (text == "armor_only") { // 只跑装甲板的指令。
        out = VisionResourcePreset::ArmorOnly; // 交给调用方选单路参数。
        return true; // 这个名字合法。
    }
    if (text == "armor_priority") { // 双路运行，偏装甲板。
        out = VisionResourcePreset::ArmorPriority; // 返回对应预设。
        return true; // 调用方可继续处理该档参数。
    }
    if (text == "balanced") { // 双路均衡档。
        out = VisionResourcePreset::Balanced; // 返回均衡档枚举。
        return true; // 不用走未知档位分支。
    }
    if (text == "apriltag_priority") { // 双路运行，偏标签检测。
        out = VisionResourcePreset::AprilTagPriority; // 返回标签优先档枚举。
        return true; // 调用方可选这套限频参数。
    }
    if (text == "apriltag_only") { // 只跑标签检测的指令。
        out = VisionResourcePreset::AprilTagOnly; // 返回标签单路档。
        return true; // 这个名字合法。
    }
    if (text == "custom") { // 允许调用方继续填写单项参数。
        out = VisionResourcePreset::Custom; // 标成自定义档。
        return true; // 自定义也是明确支持的档位。
    }
    return false; // 拼写不认识时保留调用方原值。
}

VisionResourceAllocation SanitizeVisionAllocation(VisionResourceAllocation alloc) { // 校正一份参数，避免坏输入进工作线程。
    if (!std::isfinite(alloc.armor_share_pct)) { // 滑杆不能用 NaN 或无穷表示。
        alloc.armor_share_pct = 50.0; // 无效就先回到中点。
    }
    alloc.armor_share_pct = std::clamp(alloc.armor_share_pct, 0.0, 100.0); // 滑杆只在 0～100% 内。

    if (!std::isfinite(alloc.armor_max_hz) || alloc.armor_max_hz <= 0.0) { // 不拿无效或非正频率去换算周期。
        alloc.armor_max_hz = 0.0; // 统一写成不限频，是否运行仍看开关。
    } else { // 正值才启用装甲板投递限频。
        alloc.armor_max_hz = std::clamp(alloc.armor_max_hz, 0.2, 120.0); // 限频设定范围 0.2～120 Hz。
    }

    if (!std::isfinite(alloc.apriltag_max_hz) || alloc.apriltag_max_hz <= 0.0) { // 这个值也不能直接用来计算周期。
        alloc.apriltag_max_hz = 0.0; // 交给任务等相机新帧，不另外限频。
    } else { // 正值则给 AprilTag 定节拍。
        alloc.apriltag_max_hz = std::clamp(alloc.apriltag_max_hz, 0.2, 60.0); // 限频设定范围 0.2～60 Hz。
    }

    alloc.armor_nice = std::clamp(alloc.armor_nice, -20, 19); // 装甲板 nice 裁到 Linux 接受的区间。
    alloc.apriltag_nice = std::clamp(alloc.apriltag_nice, -20, 19); // AprilTag 用同一套 nice 范围。
    return alloc; // 把修正后的整套参数交回。
}

VisionResourceAllocation MakeVisionAllocationForPreset(VisionResourcePreset preset, // preset 只选运行参数。
                                                       bool auto_flight_policy) { // 自动换档仍由调用方决定。
    VisionResourceAllocation alloc{}; // 起一份独立参数，不改当前控制器。
    alloc.preset = preset; // 保留选中的档位名供回显。
    alloc.auto_flight_policy = auto_flight_policy; // 档位和自动换档不是一回事。

    switch (preset) { // 每档同时安排开关、上限和谦让度。
        case VisionResourcePreset::ArmorOnly: // 只让装甲板接新帧。
            alloc.armor_share_pct = 100.0; // 滑杆显示在装甲板一端。
            alloc.armor_enabled = true; // TPU 接收新帧。
            alloc.armor_max_hz = 0.0; // 有新帧就尝试送，不另限频。
            alloc.armor_nice = 0; // 装甲板按普通线程基准跑。
            alloc.apriltag_enabled = false; // 不启动下一轮标签检测。
            alloc.apriltag_max_hz = 0.0; // 关闭时不设标签频率上限。
            alloc.apriltag_nice = 15; // 关闭后的标签轮询也很谦让。
            break; // 单路档参数齐了。
        case VisionResourcePreset::ArmorPriority: // 装甲板全速，标签低频校准。
            alloc.armor_share_pct = 80.0; // 对应滑杆靠装甲板的一档。
            alloc.armor_enabled = true; // 正常投递 TPU。
            alloc.armor_max_hz = 0.0; // 不限制装甲板提交频率。
            alloc.armor_nice = 0; // 装甲板先于高 nice 的标签线程获得更多运行时间。
            alloc.apriltag_enabled = true; // 标签仍能提供航向校准。
            alloc.apriltag_max_hz = 2.0; // 留少量标签更新机会。
            alloc.apriltag_nice = 10; // 两路都就绪时标签更肯让 CPU。
            break; // 保持两路开启。
        case VisionResourcePreset::Balanced: // 两边都限频，nice 相同。
            alloc.armor_share_pct = 50.0; // 滑杆回中点。
            alloc.armor_enabled = true; // 保留装甲板检测。
            alloc.armor_max_hz = 10.0; // TPU 每秒最多接约 10 帧。
            alloc.armor_nice = 2; // 两路选相同的谦让度。
            alloc.apriltag_enabled = true; // 保留标签校准。
            alloc.apriltag_max_hz = 6.0; // 标签每秒最多检查约 6 帧。
            alloc.apriltag_nice = 2; // 不靠 nice 偏向其中一路。
            break; // 限频让两路之间都有空档。
        case VisionResourcePreset::AprilTagPriority: // 标签多算几帧，装甲板少投帧。
            alloc.armor_share_pct = 20.0; // 滑杆偏向标签端。
            alloc.armor_enabled = true; // 仍保留装甲板输出。
            alloc.armor_max_hz = 4.0; // 增大装甲板两次投递的间隔。
            alloc.armor_nice = 10; // 装甲板多让 CPU 给标签。
            alloc.apriltag_enabled = true; // 持续做标签校准。
            alloc.apriltag_max_hz = 12.0; // 标签比均衡档更频繁地查帧。
            alloc.apriltag_nice = 0; // 标签用普通线程基准优先级。
            break; // 两路保持开启。
        case VisionResourcePreset::AprilTagOnly: // 只让标签检测接新帧。
            alloc.armor_share_pct = 0.0; // 滑杆落在标签一端。
            alloc.armor_enabled = false; // 不再投递装甲板新帧，模型保留。
            alloc.armor_max_hz = 0.0; // 关闭时不设装甲板频率上限。
            alloc.armor_nice = 15; // 留给关闭后的装甲板轮询较少 CPU。
            alloc.apriltag_enabled = true; // 标签任务正常检测。
            alloc.apriltag_max_hz = 0.0; // 标签随相机新帧运行。
            alloc.apriltag_nice = 0; // 标签用普通线程基准优先级。
            break; // 单路标签参数齐了。
        case VisionResourcePreset::Custom: // 单独调用自定义档时，需要一套起始值。
            alloc = MakeVisionAllocationForPreset(VisionResourcePreset::Balanced, auto_flight_policy); // 从两路均衡出发。
            alloc.preset = VisionResourcePreset::Custom; // 回显仍是自定义档。
            break; // 具体参数由调用方再覆盖。
    }
    return alloc; // 返回完整一档，不在这里启停线程。
}

/* ===================== 滑杆换算与启动配置 ===================== */

VisionResourceAllocation MakeVisionAllocationByRatio(double armor_share_pct, // 滑杆位置，不是 CPU 实测占用。
                                                     bool auto_flight_policy) { // 换算时照带自动换档设置。
    if (!std::isfinite(armor_share_pct)) { // 插值不能拿 NaN 或无穷当输入。
        armor_share_pct = 50.0; // 坏值按中点处理。
    }
    const double pct = std::clamp(armor_share_pct, 0.0, 100.0); // 超出滑杆两端的请求按端点处理。

    if (pct <= 2.0) { // 靠标签端的一小段直接关掉装甲板。
        auto a = MakeVisionAllocationForPreset(VisionResourcePreset::AprilTagOnly, auto_flight_policy); // 拿单路标签的开关和节拍。
        a.armor_share_pct = pct; // 回显原滑杆位置，不强行显示成 0。
        return a; // 端点不参与后面的双开插值。
    }
    if (pct >= 98.0) { // 靠装甲板端直接关掉标签。
        auto a = MakeVisionAllocationForPreset(VisionResourcePreset::ArmorOnly, auto_flight_policy); // 用装甲板单开方案。
        a.armor_share_pct = pct; // 保持滑杆实际位置。
        return a; // 端点不按双路限频。
    }
    if (std::abs(pct - 20.0) < 0.5) { // 滑杆接近 20% 时吸附到标签优先档。
        return MakeVisionAllocationForPreset(VisionResourcePreset::AprilTagPriority, auto_flight_policy); // 返回完整预设，不再插值。
    }
    if (std::abs(pct - 50.0) < 0.5) { // 中点附近使用固定的均衡档。
        return MakeVisionAllocationForPreset(VisionResourcePreset::Balanced, auto_flight_policy); // 两路回到已定义的均衡参数。
    }
    if (std::abs(pct - 80.0) < 0.5) { // 80% 附近直接落装甲板优先档。
        return MakeVisionAllocationForPreset(VisionResourcePreset::ArmorPriority, auto_flight_policy); // 此档装甲板不限频。
    }

    VisionResourceAllocation alloc{}; // 中间位置自行算一档，不动控制器。
    alloc.preset = VisionResourcePreset::Custom; // 插出的参数没有固定档名。
    alloc.armor_share_pct = roundOneDecimal(pct); // 滑杆回显保留一位小数。
    alloc.armor_enabled = true; // 不在端点时不关装甲板。
    alloc.apriltag_enabled = true; // 不在端点时不关标签。
    alloc.auto_flight_policy = auto_flight_policy; // 是否由飞控改档原样传入。

    if (pct < 20.0) { // 从标签独占往标签优先走。
        const double t = (pct - 2.0) / 18.0; // 2%～20% 映射到区段 0～1。
        alloc.armor_max_hz = roundOneDecimal(lerp(2.0, 4.0, t)); // 装甲板从每秒两帧逐步加到四帧。
        alloc.armor_nice = static_cast<int>(std::lround(lerp(14.0, 10.0, t))); // 随占比增加，装甲板少让一些 CPU。
        alloc.apriltag_max_hz = roundOneDecimal(lerp(15.0, 12.0, t)); // 标签检测频率小幅退让。
        alloc.apriltag_nice = 0; // 这一段标签始终用普通线程基准。
    } else if (pct < 50.0) { // 从标签优先往均衡走。
        const double t = (pct - 20.0) / 30.0; // 把 20%～50% 映射到 0～1。
        alloc.armor_max_hz = roundOneDecimal(lerp(4.0, 10.0, t)); // 装甲板投递间隔逐步缩短。
        alloc.armor_nice = static_cast<int>(std::lround(lerp(10.0, 2.0, t))); // 装甲板逐步少让，直到和标签相同。
        alloc.apriltag_max_hz = roundOneDecimal(lerp(12.0, 6.0, t)); // 标签逐步降低查帧频率。
        alloc.apriltag_nice = static_cast<int>(std::lround(lerp(0.0, 2.0, t))); // 标签略多让 CPU。
    } else if (pct < 80.0) { // 从均衡往装甲板优先走。
        const double t = (pct - 50.0) / 30.0; // 把 50%～80% 映射到 0～1。
        alloc.armor_max_hz = roundOneDecimal(lerp(10.0, 18.0, t)); // 到不限频前先逐步增加投递上限。
        alloc.armor_nice = static_cast<int>(std::lround(lerp(2.0, 0.0, t))); // 装甲板回到基准 nice。
        alloc.apriltag_max_hz = roundOneDecimal(lerp(6.0, 2.0, t)); // 标签只保留低频检测。
        alloc.apriltag_nice = static_cast<int>(std::lround(lerp(2.0, 10.0, t))); // 标签越来越谦让。
    } else { // 再向装甲板独占靠拢，暂不关标签。
        const double t = (pct - 80.0) / 18.0; // 把 80%～98% 映射到 0～1。
        alloc.armor_max_hz = 0.0; // 这一段装甲板一直不限频。
        alloc.armor_nice = 0; // 这一路保持基准 nice。
        alloc.apriltag_max_hz = roundOneDecimal(lerp(2.0, 1.0, t)); // 标签仍保留每秒约一两帧。
        alloc.apriltag_nice = static_cast<int>(std::lround(lerp(10.0, 15.0, t))); // 接近端点时标签进一步让 CPU。
    }
    return SanitizeVisionAllocation(alloc); // 取整后再按统一范围检查一遍。
}

VisionResourceAllocation MakeDefaultVisionAllocation(bool vision_enabled, // 确认启动时是否启用装甲板模块。
                                                     bool apriltag_enabled, // 确认启动时是否启用标签模块。
                                                     double pre_takeoff_hz) { // 单开标签时使用地面校准频率。
    if (vision_enabled && !apriltag_enabled) { // 只有装甲板模块能用。
        return MakeVisionAllocationForPreset(VisionResourcePreset::ArmorOnly, true); // 单路启动，保留自动换档。
    }
    if (!vision_enabled && apriltag_enabled) { // 只有标签模块能用。
        auto alloc = MakeVisionAllocationForPreset(VisionResourcePreset::AprilTagOnly, true); // 先取单路开关和 nice。
        alloc.apriltag_max_hz = (std::isfinite(pre_takeoff_hz) && pre_takeoff_hz > 0.0) ? pre_takeoff_hz : 10.0; // 没有能用的地面频率就取 10 Hz。
        return SanitizeVisionAllocation(alloc); // 地面频率也不能越过允许范围。
    }
    return MakeVisionAllocationForPreset(VisionResourcePreset::Balanced, true); // 其余走均衡预设，实际可用性另由启动配置决定。
}

VisionResourceAllocation ParseVisionResourceConfigJson(const nlohmann::json& j, // 读取启动配置里的 vision_resource。
                                                       const VisionResourceAllocation& base) { // 未填写的字段从这套默认值继承。
    if (!j.is_object()) { // 这段设置必须是有字段名的 JSON 对象。
        throw std::invalid_argument("vision_resource must be a JSON object"); // 明确指出整段配置格式不对。
    }
    VisionResourceAllocation alloc = base; // 不动调用方的默认配置。
    const bool keep_auto = j.value("auto_flight_policy", base.auto_flight_policy); // 没写自动换档时保留默认行为。

    if (j.contains("preset")) { // 同时给了档名和比例时，先按档名选。
        VisionResourcePreset preset = VisionResourcePreset::Custom; // 接收解析得到的档位。
        const std::string p_str = j.at("preset").get<std::string>(); // 档名必须写成字符串。
        if (!ParseVisionPreset(p_str, preset)) { // 不把拼错的名字悄悄认成自定义。
            throw std::invalid_argument("invalid vision_resource.preset: " + p_str); // 给出错写的名字。
        }
        if (preset != VisionResourcePreset::Custom) { // 固定档先用一整套已定义参数。
            alloc = MakeVisionAllocationForPreset(preset, keep_auto); // 后面的显式字段还能覆盖它。
        } else { // 自定义档沿用 base 的数值。
            alloc.preset = VisionResourcePreset::Custom; // 只标成自定义，等下面填单项。
        }
    } else if (j.contains("armor_share_pct")) { // 没档名才用比例推导整套参数。
        alloc = MakeVisionAllocationByRatio(j.at("armor_share_pct").get<double>(), keep_auto); // 比例按数值读入。
    }

    bool fine_tuned = false; // 记是否手动填过运行参数。
    if (j.contains("armor_share_pct") && j.contains("preset") && // 同时给比例与档名时再判断下行。
        j.at("preset").get<std::string>() == "custom") { // 自定义档允许直接指定回显比例。
        alloc.armor_share_pct = j.at("armor_share_pct").get<double>(); // 这个比例不再反推开关和频率。
    }
    if (j.contains("armor_enabled")) { // 允许独立覆盖装甲板开关。
        alloc.armor_enabled = j.at("armor_enabled").get<bool>(); // 按布尔值读取，不把数字当开关。
        fine_tuned = true; // 已改动运行字段。
    }
    if (j.contains("armor_max_hz")) { // 允许单独改投递频率。
        alloc.armor_max_hz = j.at("armor_max_hz").get<double>(); // 单位 Hz，后面统一裁剪。
        fine_tuned = true; // 已经不完全是自动换算的参数。
    }
    if (j.contains("armor_nice")) { // 允许单独改装甲板谦让度。
        alloc.armor_nice = j.at("armor_nice").get<int>(); // 按目标 nice 读取。
        fine_tuned = true; // 记这是手调字段。
    }
    if (j.contains("apriltag_enabled")) { // 标签可单独开关。
        alloc.apriltag_enabled = j.at("apriltag_enabled").get<bool>(); // 不修改启动时的模块可用性。
        fine_tuned = true; // 标记开关由配置直填。
    }
    if (j.contains("apriltag_max_hz")) { // 标签可单独改查帧节拍。
        alloc.apriltag_max_hz = j.at("apriltag_max_hz").get<double>(); // 单位 Hz，0 表示随新帧跑。
        fine_tuned = true; // 标记这里覆盖了频率。
    }
    if (j.contains("apriltag_nice")) { // 标签也有自己的 nice。
        alloc.apriltag_nice = j.at("apriltag_nice").get<int>(); // 填目标谦让度，后面裁到内核范围。
        fine_tuned = true; // 记下单项覆盖。
    }
    alloc.auto_flight_policy = keep_auto; // 保留最先从 JSON 或 base 选出的自动换档设置。
    if (fine_tuned && !j.contains("preset")) { // 无指定档名的细调不再冒用默认档标签。
        alloc.preset = VisionResourcePreset::Custom; // 回显为自定义。
    }
    return SanitizeVisionAllocation(alloc); // 整份读完后再裁剪，返回可用的启动配置。
}

/* ===================== VisionResourceController 实现 ===================== */

void VisionResourceController::Init(const VisionResourceAllocation& initial, bool armor_available, // 启动分配和装甲板可用性。
                                    bool apriltag_available, const std::string& source) { // 同时写入标签可用性和配置来源。
    std::lock_guard<std::mutex> lock(mutex_); // 不让任务取走一半初始化的快照。
    current_ = SanitizeVisionAllocation(initial); // 写入运行前先把设定裁到有效范围。
    armor_available_ = armor_available; // 记录模块是否已准备好，不随运行期开关改变。
    apriltag_available_ = apriltag_available; // 标签也是只有启动时准备了才可运行。
    revision_ = 1; // 0 是初始化前，首套有效参数从 1 开始。
    source_ = source.empty() ? "config" : source; // 未标来源就按启动配置记。
}

VisionResourceSnapshot VisionResourceController::ApplyPreset(VisionResourcePreset preset, // 飞行状态机可直接给档位。
                                                             bool keep_auto_policy, // true 表示保留旧开关，不表示强制打开。
                                                             const std::string& source) { // 遥测能看到是谁换的档。
    std::lock_guard<std::mutex> lock(mutex_); // 保留旧自动策略和更新新档是一笔操作。
    const bool auto_policy = keep_auto_policy ? current_.auto_flight_policy : false; // 手动换档默认接管自动策略。
    current_ = MakeVisionAllocationForPreset(preset, auto_policy); // 整套替换，避免两路任务拿到混搭参数。
    ++revision_; // 遥测可据此区分前后两次写入。
    source_ = source.empty() ? "flight_mission" : source; // 默认把 C++ 主动换档记为任务策略。
    return VisionResourceSnapshot{current_, armor_available_, apriltag_available_, revision_, source_}; // 在上一把锁内带出写入结果。
}

VisionResourceSnapshot VisionResourceController::ApplyRatio(double armor_share_pct, // 比例由滑杆或飞行策略给出。
                                                            bool keep_auto_policy, // 可选择保留现有自动换档开关。
                                                            const std::string& source) { // 记录本次调参来源。
    std::lock_guard<std::mutex> lock(mutex_); // 查询当前开关时不允许别的线程插入一次写入。
    const bool auto_policy = keep_auto_policy ? current_.auto_flight_policy : false; // 默认手调后先不让飞控自动覆盖。
    current_ = MakeVisionAllocationByRatio(armor_share_pct, auto_policy); // 把滑杆位置换成实际运行参数。
    ++revision_; // 让上位机知道滑杆设定已生效。
    source_ = source.empty() ? "flight_mission" : source; // 没给名字时沿用任务策略来源。
    return VisionResourceSnapshot{current_, armor_available_, apriltag_available_, revision_, source_}; // 版本和参数一起拷出。
}

VisionResourceSnapshot VisionResourceController::ApplyAllocation(const VisionResourceAllocation& alloc, // 调用方已经组好完整参数。
                                                                 const std::string& source) { // 由调用方标明写入来源。
    std::lock_guard<std::mutex> lock(mutex_); // 运行参数、版本和来源一次更新完。
    current_ = SanitizeVisionAllocation(alloc); // 裁掉越界设置再交给线程。
    ++revision_; // 写入整套配置记一个版本。
    source_ = source.empty() ? "flight_mission" : source; // 空字符串也生成一个可识别的来源。
    return VisionResourceSnapshot{current_, armor_available_, apriltag_available_, revision_, source_}; // 回传实际应用的参数。
}

VisionResourceSnapshot VisionResourceController::SetAutoFlightPolicy(bool enabled, // 只交出或收回自动换档权。
                                                                     const std::string& source) { // 给这次设置标来源。
    std::lock_guard<std::mutex> lock(mutex_); // 不与解锁事件的策略写入交错。
    current_.auto_flight_policy = enabled; // 先不动现有的两个任务设定。
    ++revision_; // 开关变化也要回显一个版本。
    source_ = source.empty() ? "flight_mission" : source; // 保持来源字段有意义。
    return VisionResourceSnapshot{current_, armor_available_, apriltag_available_, revision_, source_}; // 用同版本快照确认。
}

std::optional<VisionResourceSnapshot> VisionResourceController::OnFlightArmedChanged( // 由飞控解锁状态变化触发。
    bool armed, double pre_takeoff_hz, double in_flight_hz) { // 分开配置地面和解锁后的标签节拍。
    std::lock_guard<std::mutex> lock(mutex_); // 检查自动开关和写档位之间不能被手调插入。
    if (!current_.auto_flight_policy) { // 手动模式不让飞控状态覆盖当前设定。
        return std::nullopt; // 没有新版本需要回传。
    }

    if (armed) { // 飞控解锁后优先给装甲板，不等检测到离地。
        if (armor_available_ && apriltag_available_) { // 两路都已启动，标签仍能低频纠偏。
            current_ = MakeVisionAllocationForPreset(VisionResourcePreset::ArmorPriority, true); // TPU 不额外限频。
            current_.apriltag_max_hz = std::clamp(in_flight_hz, 0.5, 30.0); // 用飞行设置的 0.5～30 Hz 上限。
        } else if (armor_available_) { // 没有标签模块，就不安排标签检测。
            current_ = MakeVisionAllocationForPreset(VisionResourcePreset::ArmorOnly, true); // 只给装甲板分配。
        } else if (apriltag_available_) { // 只有标签模块也能继续校准。
            current_ = MakeVisionAllocationForPreset(VisionResourcePreset::AprilTagOnly, true); // 不尝试开启不可用的装甲板。
            current_.apriltag_max_hz = std::clamp(in_flight_hz, 0.5, 30.0); // 单开也按飞行频率运行。
        }
        source_ = "auto_armed"; // 记录这次由飞控解锁触发。
    } else { // 飞控上锁后，为下一次起飞留出较高的标签校准频率。
        if (armor_available_ && apriltag_available_) { // 两路可用时限制装甲板提交频率。
            current_ = MakeVisionAllocationForPreset(VisionResourcePreset::Balanced, true); // 先用均衡档，标签频率再单设。
            current_.apriltag_max_hz = std::clamp(pre_takeoff_hz, 1.0, 30.0); // 航向对齐用配置中的 1～30 Hz。
        } else if (apriltag_available_) { // 没有装甲板也可以做起飞前对齐。
            current_ = MakeVisionAllocationForPreset(VisionResourcePreset::AprilTagOnly, true); // 只启用标签检测。
            current_.apriltag_max_hz = std::clamp(pre_takeoff_hz, 1.0, 30.0); // 和双路同样用地面节拍。
        } else if (armor_available_) { // 没有标签模块就不安排起飞校准。
            current_ = MakeVisionAllocationForPreset(VisionResourcePreset::ArmorOnly, true); // 保持装甲板单路运行。
        }
        source_ = "auto_disarmed"; // 记录这次由飞控上锁触发。
    }

    current_ = SanitizeVisionAllocation(current_); // 自动参数也过最后一次范围检查。
    ++revision_; // 自动处理了一次状态变化，发布新版本。
    return VisionResourceSnapshot{current_, armor_available_, apriltag_available_, revision_, source_}; // 让遥测回显换档结果。
}

VisionResourceSnapshot VisionResourceController::Snapshot() const { // 上位机查询走这里，不触发换档。
    std::lock_guard<std::mutex> lock(mutex_); // 配置和版本不能跨两次写入读取。
    return VisionResourceSnapshot{current_, armor_available_, apriltag_available_, revision_, source_}; // 给调用方一份独立快照。
}

VisionResourceAllocation VisionResourceController::Allocation() const { // 两个任务每拍用这里拿运行参数。
    std::lock_guard<std::mutex> lock(mutex_); // 整套读完再放锁。
    return current_; // 只拿开关、帧率和 nice 等策略，不等另一路任务。
}

/* ===================== JSON 命令解析与管道轮询 ===================== */

bool ParseVisionResourceCommandJson(std::string_view line, VisionResourceController& ctrl, // 从输入流取到一条完整的指令行。
                                    VisionResourceSnapshot& out_snap, std::string& out_error) { // 分别返回确认快照和错误原因。
    const auto j = Json::parse(line.begin(), line.end(), nullptr, false); // JSON 语法错时返回 discarded，不因一行坏数据抛出语法异常。
    if (j.is_discarded() || !j.is_object()) { // 只接收带 cmd 字段的对象形式。
        out_error = "invalid JSON command"; // 语法错或输入根不是对象。
        return false; // 不修改运行中的策略。
    }

    const std::string cmd = j.value("cmd", ""); // 没有命令名按不支持处理。
    if (cmd == "get_vision_resource") { // 上位机连接后可先查当前参数。
        out_snap = ctrl.Snapshot(); // 读配置、版本和来源，不改变它们。
        return true; // 查询可以立即回传。
    }
    if (cmd != "set_vision_resource") { // 除查询和设置外，其余命令不归这里管。
        out_error = "unsupported cmd: " + cmd; // 带出收到的命令名方便排查。
        return false; // 不进入设置路径。
    }

    const std::string source = j.value("source", "host_gui"); // 不填来源就记为上位机手调。
    const bool auto_policy = j.value("auto_flight_policy", false); // 手调默认关掉随解锁自动换档。
    VisionResourceAllocation alloc = ctrl.Allocation(); // 从现有运行值开始，没写的单项能被继承。
    alloc.auto_flight_policy = auto_policy; // 先决定这条指令之后谁能自动换档。

    const bool has_custom_fields = // 判断是否绕过单纯的档位或比例设置。
        j.contains("armor_enabled") || j.contains("armor_max_hz") || j.contains("armor_nice") || // 装甲板三个单项任写一个就算。
        j.contains("apriltag_enabled") || j.contains("apriltag_max_hz") || j.contains("apriltag_nice"); // AprilTag 三项也一样。

    if (j.contains("preset")) { // 命令里有档名，先按档位选择起点。
        VisionResourcePreset preset = VisionResourcePreset::Custom; // 接收解析的档位枚举。
        const std::string p_str = j.at("preset").get<std::string>(); // 名称按 JSON 字符串读取。
        if (!ParseVisionPreset(p_str, preset)) { // 只认协议里列出的名称。
            out_error = "invalid preset: " + p_str; // 告诉调用方哪个名字无效。
            return false; // 错档名不能覆盖正在运行的设定。
        }
        if (preset != VisionResourcePreset::Custom && !has_custom_fields) { // 单纯选固定档，不用再覆盖各参数。
            alloc = MakeVisionAllocationForPreset(preset, auto_policy); // 档位决定整套频率、开关、nice。
            out_snap = ctrl.ApplyAllocation(alloc, source); // 应用并带回实际保存的版本。
            return true; // 直接回传档位结果。
        }
        if (preset != VisionResourcePreset::Custom) { // 从某个固定档再改部分字段。
            alloc = MakeVisionAllocationForPreset(preset, auto_policy); // 没覆盖的字段保留固定档设定。
        } else { // 自定义档不重填一套固定参数。
            alloc.preset = VisionResourcePreset::Custom; // 保留已有值作为手调起点。
        }
    } else if (j.contains("armor_share_pct") && !has_custom_fields) { // 没给档位或单项参数，就按滑杆换算。
        if (!j.at("armor_share_pct").is_number()) { // 不能拿字符串等类型当滑杆数值。
            out_error = "armor_share_pct must be numeric"; // 告知具体字段需要数字。
            return false; // 不用坏比例开关任务。
        }
        alloc = MakeVisionAllocationByRatio(j.at("armor_share_pct").get<double>(), auto_policy); // 比例直接派生两路参数。
        out_snap = ctrl.ApplyAllocation(alloc, source); // 写入并取得对应确认快照。
        return true; // 不走自定义字段覆盖。
    }

    if (has_custom_fields && !j.contains("preset")) { // 改了单项但没要求保留档名。
        alloc.preset = VisionResourcePreset::Custom; // 让上位机看到是手调组合。
    }
    try { // 先在本地收齐所有字段，避免类型错只改了半套。
        if (j.contains("armor_share_pct")) { // 细调时比例不再决定其他几个参数。
            alloc.armor_share_pct = j.at("armor_share_pct").get<double>(); // 只更新滑杆回显值。
        }
        if (j.contains("armor_enabled")) { // 有这个字段才换装甲板开关。
            alloc.armor_enabled = j.at("armor_enabled").get<bool>(); // 控制是否继续投递新帧。
        }
        if (j.contains("armor_max_hz")) { // 装甲板限频不跟开关绑定写入。
            alloc.armor_max_hz = j.at("armor_max_hz").get<double>(); // 输入 Hz，写入时统一裁剪。
        }
        if (j.contains("armor_nice")) { // 请求单独调装甲板线程权重。
            alloc.armor_nice = j.at("armor_nice").get<int>(); // 数字越大，线程越谦让。
        }
        if (j.contains("apriltag_enabled")) { // 标签工作也能单独暂停。
            alloc.apriltag_enabled = j.at("apriltag_enabled").get<bool>(); // 只改这一路检测开关。
        }
        if (j.contains("apriltag_max_hz")) { // 允许只调整标签检查周期。
            alloc.apriltag_max_hz = j.at("apriltag_max_hz").get<double>(); // 输入 Hz；0 表示逐新帧检测。
        }
        if (j.contains("apriltag_nice")) { // 标签也能调自己的 CPU 谦让度。
            alloc.apriltag_nice = j.at("apriltag_nice").get<int>(); // 读取目标 nice。
        }
    } catch (const std::exception& exc) { // 细调字段类型不对时放弃本次改动。
        out_error = exc.what(); // 保留解析器的具体报错。
        return false; // 运行策略没动。
    }

    out_snap = ctrl.ApplyAllocation(alloc, source); // 单项都读完后一次写入整套设置。
    return true; // 可以回发当前版本。
}

std::string FormatVisionResourceJsonLine(const VisionResourceSnapshot& snap) { // 把查询或应用的结果写成一条遥测记录。
    const auto& a = snap.allocation; // 后面的策略字段都取同一版本。
    const Json rec{ // 运行设置与模块可用性同时回传。
        {"type", "vision_resource"}, // 供上位机和其他遥测类型区分。
        {"revision", snap.revision}, // 配置写入版本。
        {"source", snap.source}, // 最近一次换档来源。
        {"preset", VisionPresetToString(a.preset)}, // 固定档名或自定义。
        {"armor_share_pct", a.armor_share_pct}, // 装甲板分配滑杆位置。
        {"armor_available", snap.armor_available}, // 装甲板模块是否准备好。
        {"armor_enabled", a.armor_enabled}, // 运行时是否允许接新帧。
        {"armor_max_hz", a.armor_max_hz}, // 装甲板投递上限，Hz。
        {"armor_nice", a.armor_nice}, // 装甲板目标 nice，不是内核实际优先级。
        {"apriltag_available", snap.apriltag_available}, // 标签模块是否准备好。
        {"apriltag_enabled", a.apriltag_enabled}, // 是否继续处理标签帧。
        {"apriltag_max_hz", a.apriltag_max_hz}, // 标签检测上限，Hz。
        {"apriltag_nice", a.apriltag_nice}, // 标签目标 nice。
        {"auto_flight_policy", a.auto_flight_policy}, // 飞控状态变化时是否还能自动换档。
    }; // 一个快照对应一个 JSON 对象。
    return rec.dump() + "\n"; // 管道和录包都按换行拆记录。
}

/* ===================== SSH 输入管道按行轮询 ===================== */

void StdinCommandPoller::Init(int fd, bool require_non_tty) { // 默认只接实验台管道，不读人工键盘输入。
    fd_ = fd; // 借用描述符，不打开或关闭它。
    pending_.clear(); // 换输入时不拼接原输入的半行。
    if (fd_ < 0) { // 负数表示没接入有效描述符。
        active_ = false; // 后续 Poll 什么也不读。
        return; // 无效描述符不用拿来查终端类型。
    }
    if (require_non_tty && ::isatty(fd_) != 0) { // 这端直接连着交互终端，而不是上位机管道。
        active_ = false; // 保留键盘给人工操作。
        return; // 本轮询器不抢读。
    }
    active_ = true; // 下次 Poll 才去检查输入有没有内容。
}

void StdinCommandPoller::Poll( // 由主循环或遥测按拍检查，无数据就立即返回。
    VisionResourceController& ctrl, // 用同一个控制器接查询和设置。
    const std::function<void(const VisionResourceSnapshot&)>& on_response) { // 收齐合法命令后回传状态。
    if (!active_ || fd_ < 0) { // 未接管道、人工终端或读到 EOF 后都不再读。
        return; // 直接放行后续业务。
    }

    for (int round = 0; round < 4; ++round) { // 每拍最多读四块，不让热调长时间霸住循环。
        struct pollfd pfd{fd_, POLLIN, 0}; // 只问这一个输入有没有字节可读。
        const int pr = ::poll(&pfd, 1, 0); // 超时传 0，只查现状，不坐等上位机下一条命令。
        if (pr <= 0) { // 没事件或 poll 出错，本拍不继续读。
            break; // 已积攒的完整行仍可处理。
        }
        if ((pfd.revents & POLLIN) == 0) { // 没可读字节就不要进 read。
            if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) { // 管道断开、输入出错或描述符失效。
                active_ = false; // 下拍起不再轮询这个输入。
            }
            break; // 让出循环，先处理已收到的行。
        }
        std::array<char, 1024> buf{}; // 一次拿最多 1024 字节，指令可跨多次读取。
        const ssize_t n = ::read(fd_, buf.data(), buf.size()); // 确认可读后才拿字节。
        if (n <= 0) { // 读不到任何字节，说明结束或出错。
            active_ = false; // 等重新 Init，避免反复轮询已结束的输入。
            break; // 缓冲中的完整行还可以处理。
        }
        pending_.append(buf.data(), static_cast<std::size_t>(n)); // 只追加实际收到的字节，累积成完整行。
        if (pending_.size() > 16384) { // 防止未分行的数据一直堆缓冲。
            pending_.erase(0, pending_.size() - 4096); // 堆到 16 KiB 以上时丢前部，只留末尾 4 KiB。
        }
    }

    std::size_t pos = 0; // 存当前行的换行位置。
    while ((pos = pending_.find('\n')) != std::string::npos) { // 只拆完整行，末尾半行保留到下拍。
        std::string line = pending_.substr(0, pos); // 拿到指令正文，不带换行。
        pending_.erase(0, pos + 1); // 消费这条命令和它的换行符。
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) { // 兼容 Windows CRLF 和行尾空格。
            line.pop_back(); // 从尾部逐个去掉。
        }
        if (line.empty()) { // 空行不当作控制动作。
            continue; // 跳过后继续找下一行。
        }
        VisionResourceSnapshot snap{}; // 接收查询或参数应用后的完整快照。
        std::string err; // 解析器可写错误原因，这里只回传成功命令。
        if (ParseVisionResourceCommandJson(line, ctrl, snap, err) && on_response) { // 回调存在且命令合法才回传。
            on_response(snap); // 交给主循环写 JSONL，轮询器不直接写日志。
        }
    }
}

}  // namespace onboard
