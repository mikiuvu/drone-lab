/**
 * @file vision_obs.hpp
 * @brief 在后台识别装甲板，输出像素角点和相对相机、机体的三维位置
 * @note NanoArmorVision 的 VisionWorker 在后台运行 TPU 模型、去掉重复检测框，再用四角点做 PnP。
 *       控制线程只投递共享帧、取已经算完的结果，不等待模型跑完。
 *       相机 RDF：顺着镜头往外看，+X 向画面右，+Y 向画面下，+Z 沿光轴向前。
 *       机体 FLU：+X 指向机头，+Y 指向机身左侧，+Z 指向机身上方，是常用的电控右手系。
 */
#pragma once

#include "bsp/bsp_camera.hpp"

#include <Eigen/Core>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#ifdef ONBOARD_WITH_VISION
#include "nano_armor_vision/vision_worker.hpp"
#endif

namespace onboard {

/* ===================== 视觉模块配置与观测输出结构体 ===================== */

/** @brief 视觉观测模块初始化配置结构体 */
struct Vision_Init_Config_s {
    bool enabled{false};            ///< 是否启用机载 NPU 视觉模块（默认关闭以允许单独运行无相机定位）
    Camera_Init_Config_s camera{};  ///< 相机图像输入源配置
    uint64_t timeout_us{250000};    ///< 视觉观测结果有效时效窗口，单位 us（默认 250 ms）
#ifdef ONBOARD_WITH_VISION
    nano_armor_vision::VisionConfig worker{}; ///< TPU 模型、检测阈值、流水线槽位、相机内参和相机到机体外参
#endif
};

/** @brief 单个装甲板候选框与项目顺序四角像素坐标（左下、左上、右上、右下） */
struct VisionCandidate {
    int class_id{-1};     ///< 装甲板类别索引
    int color_id{-1};     ///< 装甲板颜色索引（0=蓝，1=红，2=白）
    int size{0};          ///< 装甲板尺寸类型（0=小装甲板，1=大装甲板）
    double score{0.0};    ///< 检测置信度 [0, 1]
    std::array<Eigen::Vector2d, 4> corners_px{
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(),
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()}; ///< 原图像素四角坐标（LB, LT, RT, RB）
};

/** @brief 单帧视觉检测与四角点 PnP 位姿观测快照 */
struct VisionObservation {
    uint64_t sequence{0};              ///< 图像帧序号
    uint64_t stamp_us{0};              ///< 帧时间戳（已同步飞控时钟时为飞控 us，否则为本机单调 us）
    bool time_synced{false};           ///< 当前会话是否见过有效的 TIMESYNC 时间，初始化时复位
    bool frame_valid{false};           ///< 库是否收到可读取的帧；不表示该帧识别出了装甲板
    int image_width{0};                ///< 配置的原图宽度，单位 px
    int image_height{0};               ///< 配置的原图高度，单位 px
    std::size_t detection_count{0};    ///< 当前帧筛掉低分框、合并重复框后剩下的候选数
    std::vector<VisionCandidate> candidates{}; ///< 当前帧全部检测候选（用于上位机叠画角点与排错）
    bool pnp_valid{false};             ///< 是否有通过库内质量检查、可输出三维位置的装甲板
    int class_id{-1};                  ///< PnP 选中目标的类别索引（未选中时为 -1）
    int color_id{-1};                  ///< PnP 选中目标的颜色索引（0=蓝，1=红，2=白；未选中为 -1）
    double score{0.0};                 ///< PnP 选中目标的置信度 [0, 1]
    double reprojection_error_px{0.0}; ///< 把估计的装甲板四角画回原图后，与检测角点相差的像素 RMS，px
    std::array<Eigen::Vector2d, 4> corners_px{
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(),
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()}; ///< PnP 选中目标的原图四角像素坐标（LB, LT, RT, RB）
    Eigen::Vector3d camera_rdf_m{Eigen::Vector3d::Zero()}; ///< 相对镜头光心的坐标，m；Z 是沿光轴的深度，不是直线距离
    Eigen::Vector3d body_flu_m{Eigen::Vector3d::Zero()};   ///< 相对机体坐标原点的坐标，m
    double compute_ms{-1.0};           ///< VisionWorker 报告的单帧处理耗时，ms；-1 表示未填写
    double pnp_ms{-1.0};               ///< VisionWorker 报告的选板与 PnP 耗时，ms；-1 表示未填写
    bool used_roi_model{false};        ///< 本帧是否由锁定态小分辨率 ROI 模型产生
    std::array<int, 4> roi_rect{0, 0, 0, 0}; ///< ROI 模型裁剪窗口 [x, y, width, height]，px；全图推理时全零
};

/** @brief 视觉模块单拍轮询状态 */
enum class VisionPoll {
    Disabled, ///< 模块未启用
    Idle,     ///< 本拍无新完成的视觉结果
    Updated,  ///< 收到一帧新的视觉检测/PnP 结果
    Error,    ///< 取帧、单帧处理或后台工作器发生错误
};

/* ===================== 视觉模块实例类 ===================== */

/** @brief 管理相机取帧与异步 NPU VisionWorker 的模块实例 */
class VisionObsInstance {
public:
    /** @brief 接管可选的相机对象；未注入时，内部取帧模式会在 Init 中创建默认相机 */
    explicit VisionObsInstance(std::unique_ptr<CameraDevice> camera = nullptr);
    /** @brief 结束后台处理并释放实例管理的取帧资源 */
    ~VisionObsInstance();
    /** @brief 相机与后台工作器由单个实例拥有，禁止复制 */
    VisionObsInstance(const VisionObsInstance&) = delete;
    /** @brief 不允许把另一个实例的资源和时间戳状态复制进来 */
    VisionObsInstance& operator=(const VisionObsInstance&) = delete;

    /**
     * @brief 初始化装甲板视觉工作器及其取帧模式
     * @param config 模型、相机和观测时效配置
     * @param error 初始化失败时填写原因
     * @param external_camera 为 true 时由调用方供帧，模块不启动内部相机
     * @return 配置停用或初始化成功时为 true；请求启用但无法初始化时为 false
     */
    bool Init(const Vision_Init_Config_s& config, std::string& error, bool external_camera = false);

#ifdef ONBOARD_WITH_VISION
    /**
     * @brief 把图像的共享指针交给后台 TPU 工作器，不复制像素或等待推理
     * @param raw 相机共享帧，含序号和本机单调时间戳
     * @param fc_frame_us 已换算为飞控时间的帧时间戳，单位 us；无有效同步时传 std::nullopt
     * @return 后台邮箱接收该帧时为 true；未启用、空帧或暂时无法投递时为 false
     */
    bool SubmitExternalFrame(const CameraRawFrame& raw, std::optional<uint64_t> fc_frame_us);
    /**
     * @brief 取未过期的已完成结果，不等待正在推理的帧
     * @param local_now_us 当前本机单调时间，us
     * @param fc_frame_us 用于判断结果时效的飞控时间，us；无有效同步时用本机时间
     * @param out 返回 Updated 时填写该帧观测；即使没找到装甲板也会更新
     * @param error 返回 Error 时填写后台错误原因
     * @return 已更新、暂时无结果、停用或故障
     */
    VisionPoll PollCompleted(uint64_t local_now_us, std::optional<uint64_t> fc_frame_us,
                             VisionObservation& out, std::string& error);
    /** @brief 后台工作器当前是否有立即可启动的空闲槽位且无排队帧。 */
    bool ReadyForSubmit() const;
    /** @brief 当前在途（排队或执行中）的帧数。 */
    int InflightCount() const;
    /** @brief 等待直至后台完成一帧推理、被外部唤醒或超时（us）。 */
    bool WaitForCompleted(uint64_t timeout_us);
    /** @brief 立即唤醒正在 WaitForCompleted 中阻塞等待的线程。 */
    void WakeWaiters();
#endif

    /**
     * @brief 内部相机模式尝试取一帧并投递，两种模式均回收已完成的推理结果
     * @param local_now_us  当前本机单调时钟，us
     * @param fc_frame_us   若已完成 TIMESYNC，传入对齐后的飞控时间，us；否则传 std::nullopt
     * @param out           当返回 VisionPoll::Updated 时填入最新视觉观测结果
     * @param error         当返回 VisionPoll::Error 时填入故障原因
     */
    VisionPoll Task(uint64_t local_now_us, std::optional<uint64_t> fc_frame_us,
                    VisionObservation& out, std::string& error);

    /** @brief 读取最近一次成功回收时保存的后台累计完成帧数 */
    uint64_t CompletedCount() const;
    /** @brief 停止工作器；仅在内部取帧模式中关闭相机 */
    void DeInit();

private:
    Vision_Init_Config_s config_{};            ///< 本实例使用的配置副本
    std::atomic<uint64_t> completed_count_{0}; ///< 跨线程可读的最近一次完成帧数快照
#ifdef ONBOARD_WITH_VISION
    std::unique_ptr<CameraDevice> camera_;                  ///< 内部取帧模式使用的相机
    std::unique_ptr<nano_armor_vision::VisionWorker> worker_; ///< 后台推理、结果邮箱和统计的拥有者
    uint64_t last_submit_stamp_{0};                         ///< 上次成功投递的时间戳，us；0 表示尚未投递
    bool time_synced_mode_{false};                          ///< 本次初始化以来是否见过有效的飞控时间
    bool external_camera_{false};                           ///< 是否由调用方供帧
#endif
};

}  // namespace onboard
