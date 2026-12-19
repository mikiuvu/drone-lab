/**
 * @file bsp_camera.hpp
 * @brief 主控以相同的接口读取共享内存或 P6 PPM 图像文件，测试也可接入内存帧。
 * @note 这里交付的是只读画板：消费者拿着这张图时，取帧线程不会从缓冲池拿走它覆盖。
 */
#pragma once // 同一编译单元只展开一次相机接口。

#include <cstdint>     // 时间、序号和亮度使用固定宽度整数。
#include <filesystem> // 保存配置中的帧路径。
#include <memory>     // 多个消费者可共用一张图的只读指针。
#include <string>     // 错误消息由调用者传入字符串接收。
#include <vector>     // 灰度向量的有效长度就是像素数。

#ifdef ONBOARD_WITH_VISION // 开启视觉时才需要 PpmImage 和它的外部依赖。
#include "nano_armor_vision/ppm.hpp" // 提供宽高、帧信息及按 RGB 排列的像素缓冲。
#include "nano_armor_vision/vision_worker.hpp" // 提供零拷贝直读帧描述符 ArmorDirectFrame。
#include <optional>                            // 可选的共享内存零拷贝直读句柄。
#endif // ONBOARD_WITH_VISION

namespace onboard { // 相机接口归主控侧使用。

/* ===================== 相机帧源配置与数据结构 ===================== */

/** @brief 取帧位置及查询频率。 */
struct Camera_Init_Config_s {
    std::filesystem::path frame_path; ///< shm:// 开头表示共享内存，否则是 P6 PPM 图像文件。
    uint64_t poll_interval_us{20000}; ///< 两次查新最短间隔，单位 us；默认 20 ms，即最多每秒查 50 次。
};

#ifdef ONBOARD_WITH_VISION // 只有视觉构建才接收实际像素。
/** @brief 同一帧的时间、编号、尺寸和可供消费者选择的像素。 */
struct CameraRawFrame {
    uint64_t local_time_us{0};                                  ///< 本机单调时间，单位 us；优先用采集时间，否则用读取时传入的时间。
    uint64_t sequence{0};                                       ///< 帧号，通常从 1 开始；相机重启后可以重新编号。
    std::shared_ptr<const nano_armor_vision::PpmImage> image{}; ///< 保存宽高等说明；有彩图时，每个像素为红、绿、蓝各 1 字节。
    std::shared_ptr<const std::vector<uint8_t>> gray{};         ///< 可为空；每像素 1 字节亮度，AprilTag 有它就不必逐点把 RGB 算成灰度。
    std::optional<nano_armor_vision::ArmorDirectFrame> direct_rgb{}; ///< 可选：直指共享内存彩图槽，省去中间 900 KiB 拷贝。
};

/** @brief 一次取帧的结果；当前没有新图时可继续做其他工作。 */
enum class CameraPoll {
    Idle,  ///< 本次未交付新图，例如还没到查询时间或相机暂未出图。
    Frame, ///< 已交付一张新图及对应的帧信息。
    Error, ///< 读取或格式校验失败，错误字符串给出原因。
};

/* ===================== 相机帧源接口 ===================== */

/** @brief 约定所有帧源共用的启动、取帧和清理操作。 */
class CameraDevice {
public: // 调用者不需要知道具体用的是哪种帧源。
    virtual ~CameraDevice() = default; // 通过基类指针释放时，也调用具体设备的析构函数。

    /**
     * @brief 配置帧源并准备取帧。
     * @param config 帧源位置及轮询间隔。
     * @param error 配置失败时的说明。
     * @return 配置可用时为 true；共享内存可等相机出图后再接入。
     */
    virtual bool Init(const Camera_Init_Config_s& config, std::string& error) = 0;

    /**
     * @brief 查询一次新图，不等待相机生成下一帧。
     * @param now_us 本机单调时间，单位 us。
     * @param frame 返回新图，只在返回 Frame 时使用。
     * @param error 返回 Error 时的原因。
     */
    virtual CameraPoll Task(uint64_t now_us, CameraRawFrame& frame, std::string& error) = 0;

    /** @brief 停止使用当前帧源并交还持有的资源。 */
    virtual void DeInit() = 0;

    /**
     * @brief 设置共享内存帧源之后要搬哪些像素，可在运行中切换。
     * @param need_rgb 为 true 时搬彩图，供装甲板识别使用。
     * @param need_gray 为 true 时搬灰度图，供 AprilTag 使用。
     * @note 640×480 下只搬灰度可少搬 75% 的像素字节；只搬彩图则省下 300 KiB 灰度拷贝。
     *       默认实现不处理此设置；例如 P6 PPM 文件里只有 RGB。
     */
    virtual void SetReadMask(bool need_rgb, bool need_gray) {
        (void)need_rgb; // 不支持按格式取图的帧源不使用彩图开关。
        (void)need_gray; // 也不使用灰度开关。
    }

    /** @brief 是否支持由视觉任务在推理前按需直读最新彩图（跳过中间整帧拷贝）。 */
    virtual bool SupportsDirectRgbPull() const {
        return false;
    }

    /**
     * @brief 按需直接获取最新彩图引用（使用独立游标，不与灰度 Task 互相干扰）。
     * @note 支持零拷贝的共享内存源会在 frame.direct_rgb 中填入 Seqlock 保护视图。
     */
    virtual CameraPoll PullLatestRgb(uint64_t now_us, CameraRawFrame& frame, std::string& error) {
        (void)now_us;
        (void)frame;
        (void)error;
        return CameraPoll::Idle;
    }
};

/** @brief 创建相机帧源，由 Init 按路径选择共享内存或 P6 PPM 文件。 */
std::unique_ptr<CameraDevice> MakeCameraDevice();
#else // 不编译视觉时，不引入像素类型和取帧接口。
/** @brief 关闭视觉时保留的相机类型，供主控持有统一的设备指针。 */
class CameraDevice {
public: // 关闭视觉后仍允许安全销毁设备指针。
    virtual ~CameraDevice() = default; // 保持基类可通过设备指针释放。
};
#endif // ONBOARD_WITH_VISION

}  // namespace onboard
