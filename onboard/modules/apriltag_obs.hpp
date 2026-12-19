/**
 * @file apriltag_obs.hpp
 * @brief 识别场地上的 AprilTag 方形码，结合飞控姿态为航向校准提供观测
 * @note 相机 RDF（右、下、前）：顺着镜头往外看，+X 向画面右，+Y 向画面下，+Z 沿光轴向前。
 *       机体 FLU（前、左、上）：+X 指向机头，+Y 指向机身左侧，+Z 指向机身上方。
 *       世界 ENU（东、北、上）：场地固定不动，+X 向东，+Y 向北，+Z 竖直朝天。
 *       单目照片中的同一个方块可能对应两种倾斜姿势；用飞控横滚和俯仰给出的朝天方向排除明显翻折的解。
 */
#pragma once

#include "bsp/bsp_camera.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace onboard {

/* ===================== AprilTag 靶标先验与模块配置 ===================== */

/** @brief 一个已测量场地位置和朝向的方形码；正对码面时，靶标 +X 向右、+Y 向上、+Z 从纸面朝读者 */
struct AprilTagLandmark {
    int id{-1};                                              ///< AprilTag 编码 ID
    double size_m{0.16};                                     ///< 黑色方框物理边长，单位 m
    Eigen::Vector3d position_enu_m{Eigen::Vector3d::Zero()}; ///< 靶标中心在世界 ENU 系下的位置，m
    Eigen::Vector3d rpy_enu_rad{Eigen::Vector3d::Zero()};    ///< 靶标系到世界 ENU 的旋转角 [roll, pitch, yaw]，rad；按 Rz·Ry·Rx 组合
};

/** @brief 用来判断哪边朝天的飞控横滚、俯仰快照，不需要飞控先知道航向 */
struct ImuTiltSnapshot {
    bool valid{false};         ///< 是否收到新鲜有效的飞控横滚与俯仰角
    bool grounded{true};       ///< 飞控反馈是否判定未解锁且在地，不单独表示已检测到静止
    bool armed{false};         ///< 飞控当前是否已解锁
    double roll_flu_rad{0.0};  ///< 机体 FLU 横滚，绕 X 轴，rad
    double pitch_flu_rad{0.0}; ///< 机体 FLU 俯仰，绕 Y 轴，rad
};

/** @brief AprilTag 模块初始化参数 */
struct AprilTag_Init_Config_s {
    bool enabled{false};                     ///< 是否启用 AprilTag 姿态校准模块
    std::string family{"tag36h11"};          ///< 标签家族：支持 "tag36h11"（默认）或 "tag25h9"
    float quad_decimate{2.0f};               ///< 先缩小画面再寻找四边形，2.0 表示每条边约缩为一半
    int nthreads{1};                         ///< 检测器内部线程数，默认单线程以减少与控制任务争抢 CPU
    bool refine_edges{true};                 ///< 是否用灰度边缘细调角点，可定位到像素格之间
    int max_hamming{1};                      ///< 允许纠正的最大编码位数；传给底层检测器的值限制在 [0, 2]
    float min_decision_margin{25.0f};        ///< 黑白码格相对判决阈值的最小裕度，越小越难读清
    double max_reprojection_error_px{3.5};   ///< 把估计的四角画回原图后，允许的像素偏差 RMS，px
    double max_imu_rp_error_deg{15.0};       ///< PnP 与飞控各自推算的「朝天」方向允许相差的最大角度，deg
    double default_tag_size_m{0.16};         ///< 未登记 ID 仍可用默认黑框边长估距，m

    int min_white_black_diff{38};          ///< 局部黑白至少要相差多少灰度级才用于找边，[5, 200]
    int min_cluster_pixels{36};            ///< 寻找四边形时保留的最小边缘连通区域像素数，[5, 2000]
    bool roi_tracking{true};               ///< 找到标签后，后续帧优先检查上次标签附近，不复制子图
    double roi_expand_scale{1.8};          ///< 基于上一帧四角框的 ROI 外扩倍率 [1.1..6.0]
    int roi_min_size_px{128};              ///< 小窗计划宽高的最小值，至少 48 px；最终仍裁在图边内
    int roi_max_misses{2};                 ///< 小窗连续找不到合格角点达到此帧数后，下一帧全图重搜
    int roi_full_refresh_frames{15};       ///< 跟踪计数达到此值时插入一次全图巡检，0 表示不定期巡检

    double pre_takeoff_hz{10.0};             ///< 起飞前着地阶段抽帧频率，Hz
    double in_flight_hz{4.0};                ///< 解锁飞行阶段低频纠偏抽帧频率，Hz

    bool enable_pre_takeoff_init{true};      ///< 是否启用起飞前多帧圆均值静态航向初始化
    std::size_t init_frames{5};              ///< 静态校准窗口内要积累的合格观测数，使用时至少取 1
    double init_spread_gate_rad{0.08};       ///< 窗口内任一观测离圆均值允许相差的最大角度，rad
    bool enable_in_flight_fuse{true};        ///< 是否允许对通过检查、未进入起飞前收集分支的帧请求 EKF FuseYaw
    double yaw_sigma_rad{0.05};              ///< 航向观测噪声标准差，rad
    double yaw_gate_rad{0.35};               ///< EKF 航向新息门控阈值，rad
    double yaw_max_step_rad{0.08};           ///< EKF 单次航向更新最大步长，rad

    int width{640};                          ///< 相机内参对应的标定宽度，px
    int height{480};                         ///< 相机内参对应的标定高度，px
    double fx_px{520.0};                     ///< 水平焦距，px；把针孔模型的 X/Z 换成画面横向像素位移
    double fy_px{515.0};                     ///< 垂直焦距，px；把针孔模型的 Y/Z 换成画面纵向像素位移
    double cx_px{319.5};                     ///< 光轴落在标定图上的列坐标，px；640 px 图像中心约为 319.5
    double cy_px{239.5};                     ///< 光轴落在标定图上的行坐标，px；480 px 图像中心约为 239.5
    std::array<double, 5> distortion{0.0, 0.0, 0.0, 0.0, 0.0}; ///< [k1, k2, p1, p2, k3]；让投影补上镜头边缘把直线拍弯的效果
    // 默认正装：相机向前就是机体向前，相机向右是机体向左的反向，向下是机体向上的反向。
    Eigen::Matrix3d camera_to_body_rotation{
        (Eigen::Matrix3d() << 0.0, 0.0, 1.0,
                             -1.0, 0.0, 0.0,
                              0.0,-1.0, 0.0).finished()}; ///< 相机 RDF 到机体 FLU 的旋转；只换方向，不挪原点
    Eigen::Vector3d camera_to_body_translation_m{Eigen::Vector3d::Zero()}; ///< 从机体原点指向相机光心的 FLU 偏移，m

    std::vector<AprilTagLandmark> landmarks{}; ///< 场地已知世界坐标靶标表
};

/* ===================== AprilTag 观测结果结构体 ===================== */

/** @brief 单个检出标签的像素角点摘要（用于上位机叠画全部可见标签） */
struct AprilTagCandidate {
    int tag_id{-1};                 ///< 读出的标签编号
    int hamming{0};                 ///< 译码时纠正的编码位数
    float decision_margin{0.0f};    ///< 码格灰度判决裕度，越大越容易区分黑白
    std::array<Eigen::Vector2d, 4> corners_px{
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(),
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()}; ///< 原图像素角点，按标签正向的左下、右下、右上、左上排列
};

/** @brief 单帧 AprilTag 检测、防翻折选解与航向校准请求快照 */
struct AprilTagObservation {
    uint64_t sequence{0};                      ///< 源图像帧序号
    uint64_t stamp_us{0};                      ///< 源帧时间戳；同步时是飞控开机后的 us，否则为本机时间
    bool time_synced{false};                   ///< stamp_us 是否已与飞控时钟同步
    int image_width{0};                        ///< 完整源图宽度，px
    int image_height{0};                       ///< 完整源图高度，px
    std::size_t detection_count{0};            ///< 画面中检出的标签总数
    std::vector<AprilTagCandidate> candidates{}; ///< 所有解码候选，含未通过位姿质量检查的标签

    bool has_pose{false};                     ///< 是否选出能提供相对位置的 PnP 解
    int tag_id{-1};                            ///< 选中标签的 ID（无选中时为 -1）
    float decision_margin{0.0f};               ///< 选中标签译码裕度
    double reprojection_error_px{0.0};         ///< 选中解投回图像后，四角像素偏差 RMS，px
    double imu_rp_err_deg{0.0};                ///< 选中解与飞控横滚/俯仰各自推算的朝天方向夹角，deg
    bool imu_rp_checked{false};                ///< 本帧有可用于倾角检查的飞控姿态
    std::array<Eigen::Vector2d, 4> corners_px{
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(),
        Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()}; ///< 选中标签的原图角点，左下、右下、右上、左上，px
    Eigen::Vector3d camera_rdf_m{Eigen::Vector3d::Zero()};    ///< 从光心指向标签中心，m；Z 是沿光轴的深度
    Eigen::Vector3d body_flu_m{Eigen::Vector3d::Zero()};      ///< 从机体原点指向标签中心，m
    Eigen::Vector3d world_pos_obs_m{Eigen::Vector3d::Zero()}; ///< 由已知标签减去机体到标签的 ENU 位移所得机体位置，m

    bool known_landmark{false};                ///< 该标签是否已登记世界坐标与朝向
    bool accepted{false};                      ///< 是否通过位姿质量门槛；发校准请求还需要有效 IMU 和同步时间
    bool request_align_yaw{false};             ///< 起飞前多帧圆均值收敛，请求 FcLocTask 执行 AlignYaw
    bool request_fuse_yaw{false};              ///< 飞行中/持续校准通过，请求 FcLocTask 执行 FuseYaw
    double yaw_obs_rad{0.0};                   ///< 本帧反解的世界 ENU 航向角（或圆均值），rad
    std::string calibration_mode{"none"};      ///< 未进入校准、起飞前收集或初始化、持续融合、台架观察或拒绝
    std::string reject_reason{};               ///< 未通过校准门限时的原因说明
    double compute_ms{0.0};                    ///< 从选取检测区域到灰度、检测、PnP 和跟踪窗口更新的总耗时，ms
    bool used_hw_gray{false};                  ///< 是否直接使用相机输出的 Y 平面
    bool roi_used{false};                    ///< 本帧是否采用局部零拷贝 ROI 子图检测
    std::array<int, 4> roi_rect{0, 0, 0, 0}; ///< 本帧在完整图上的检测窗口 [左上 X, 左上 Y, 宽, 高]，px
};

/* ===================== AprilTag 模块实例类 ===================== */

/** @brief 管理单个 AprilTag 检测器、局部跟踪窗口和起飞前航向样本 */
class AprilTagObsInstance {
public:
    /** @brief 构造实例；检测器和码表在 Init 中创建 */
    AprilTagObsInstance();
    /** @brief 释放实例持有的检测资源 */
    ~AprilTagObsInstance();
    /** @brief 检测器只由本实例管理，禁止复制构造 */
    AprilTagObsInstance(const AprilTagObsInstance&) = delete;
    /** @brief 不允许拷贝另一实例正在使用的检测和跟踪状态 */
    AprilTagObsInstance& operator=(const AprilTagObsInstance&) = delete;

    /**
     * @brief 按相机标定和标签表初始化检测器，清除上次的跟踪和校准状态
     * @param config 检测器、相机标定、已知靶标和航向门槛
     * @param error 配置不支持或检测器创建失败时填写原因
     * @return 成功或配置停用时为 true，请求启用但无法初始化时为 false
     */
    bool Init(const AprilTag_Init_Config_s& config, std::string& error);

#ifdef ONBOARD_WITH_VISION
    /**
     * @brief 在视觉任务中处理一帧并给出校准请求；函数在调用线程完成检测，不等待新的相机帧
     * @param image 源图尺寸和可选的紧密排列 RGB8 像素
     * @param sequence 源图序号
     * @param stamp_us 源帧时间，us
     * @param time_synced 源帧是否使用已同步的飞控时间
     * @param imu 飞控倾角与飞行状态快照
     * @param out 本帧检测结果、位姿和校准请求
     * @param error 输入像素缓冲不合法时填写原因
     * @param precomputed_gray 可选的整图 Y 平面，要求每像素一字节、行间无填充；不合格时从 RGB8 提取
     * @return 帧处理结束时为 true，包括无标签或解算被拒绝；未启用、未初始化或输入不合法时为 false
     */
    bool ProcessFrame(const nano_armor_vision::PpmImage& image, uint64_t sequence,
                      uint64_t stamp_us, bool time_synced, const ImuTiltSnapshot& imu,
                      AprilTagObservation& out, std::string& error,
                      const std::vector<uint8_t>* precomputed_gray = nullptr);
#endif

    /** @brief 读取自初始化以来处理完成的图像帧数，不要求检出标签 */
    uint64_t CompletedCount() const { return completed_count_.load(std::memory_order_relaxed); } // 原子读取计数，不锁检测器
    /** @brief 是否已生成本架次的起飞前航向对齐请求 */
    bool PreTakeoffAligned() const { return pre_takeoff_aligned_.load(std::memory_order_relaxed); } // 读取本模块锁存状态
    /** @brief 停止检测并清除跟踪与航向校准状态 */
    void DeInit();

private:
    struct Impl;                                  ///< 隐藏 AprilTag 库对象与可复用缓冲
    std::unique_ptr<Impl> impl_;                   ///< 当前实例持有的检测器实现
    AprilTag_Init_Config_s config_{};              ///< 运行时使用的配置副本
    std::deque<double> init_yaw_window_{};         ///< 最近合格的起飞前航向样本，rad
    bool was_armed_{false};                        ///< 是否已经观察到解锁，用于落地重新上锁时重置
    bool roi_active_{false};                       ///< 是否存在可供下一帧尝试的局部窗口
    std::array<int, 4> next_roi_rect_{0, 0, 0, 0}; ///< 下一帧的全图窗口 [x, y, w, h]，px
    int roi_miss_count_{0};                        ///< 局部窗口内连续丢失标签的计数
    int roi_frames_since_full_{0};                 ///< 上次有匹配角点的全图帧从 1 计起，达到门槛时全图巡检
    std::atomic<bool> pre_takeoff_aligned_{false};  ///< 本架次是否已发起起飞前对齐请求，可跨线程读取
    std::atomic<uint64_t> completed_count_{0};      ///< 已处理帧数，可跨线程读取
};

/**
 * @brief 将单帧 AprilTag 观测转换为上位机读取的 JSONL
 * @param obs 一帧检测、位置和航向状态
 * @return 单行 JSON 和末尾的换行符
 */
std::string FormatAprilTagJsonLine(const AprilTagObservation& obs);

}  // namespace onboard
