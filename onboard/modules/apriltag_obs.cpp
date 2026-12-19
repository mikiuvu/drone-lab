/**
 * @file apriltag_obs.cpp
 * @brief 找到方形码的四角、反推飞机朝向，并按飞行阶段给出航向校准请求
 * @note 先从灰度图找标签，再用已知黑框边长和相机标定求位姿；
 *       同一张照片若能解释成两种倾斜姿势，就拿飞控测得的朝天方向对照。
 */
#include "apriltag_obs.hpp"

#include "platform.h"

#include <nlohmann/json.hpp>

#ifdef ONBOARD_WITH_VISION
#include "apriltag.h"
#include "tag25h9.h"
#include "tag36h11.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace onboard {
namespace {

/* ===================== 角度与旋转换算 ===================== */

constexpr double kPi = 3.14159265358979323846; // 半圈的弧度数，同时用来换算角度显示

/** @brief 将内部弧度换为门限或上位机使用的角度 */
double radToDeg(double rad) {
    return rad * (180.0 / kPi); // π rad 等于 180°
}

#ifdef ONBOARD_WITH_VISION
/** @brief 把角差折回 [-π, π]，保留绕圆周的最短有符号转角 */
double wrapAngle(double rad) {
    while (rad > kPi) { // 正向多转超过半圈时从圆的另一侧表示
        rad -= 2.0 * kPi; // 减一整圈，所指方向不变
    }
    while (rad < -kPi) { // 负向超过半圈也折回
        rad += 2.0 * kPi; // 加一整圈，所指方向不变
    }
    return rad; // 用在航向样本与均值的差值上
}

/** @brief 将靶标的安装角 [roll, pitch, yaw] 转成从靶标到世界 ENU 的旋转 */
Eigen::Matrix3d eulerRpyToMatrix(const Eigen::Vector3d& rpy) {
    return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) * // 最后绕 Z 加上靶标的世界朝向
            Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) * // 再绕 Y 加上俯仰
            Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())) // 矩阵作用到向量时从右往左，先绕 X 横滚
        .toRotationMatrix(); // 只转换方向，靶标中心的 ENU 平移单独处理
}

#endif

}  // namespace

#ifdef ONBOARD_WITH_VISION

/* ===================== 检测器与地标表初始化 ===================== */

/** @brief 保存 AprilTag 库对象、回退使用的灰度缓冲及按 ID 查找的地标表 */
struct AprilTagObsInstance::Impl {
    apriltag_family_t* family{nullptr}; ///< 标签码表，用来把黑白格匹配到 ID
    apriltag_detector_t* detector{nullptr}; ///< 找黑框、细化四角并解码的检测器
    bool is_tag25h9{false}; ///< 释放码表时必须使用与创建配对的函数
    std::vector<uint8_t> gray_buf{}; ///< 没有硬件 Y 平面时重用的整图灰度缓冲
    std::unordered_map<int, AprilTagLandmark> landmarks_by_id{}; ///< 用画面里读到的 ID 查场地位置和安装角

    ~Impl() {
        Reset(); // 释放 C 库持有的资源；之前已清理也可再次调用
    }

    /** @brief 按检测器、码表的依赖顺序回收资源，兼容只初始化成功一半的情况 */
    void Reset() {
        if (detector != nullptr) { // 检测器可能尚未成功创建
            if (family != nullptr) { // 若码表还在，先解绑检测器对它的引用
                apriltag_detector_remove_family(detector, family); // 释放绑定和相应的译码资源
            }
            apriltag_detector_destroy(detector); // 码表解绑后才销毁检测器
            detector = nullptr; // 下次 Reset 不重复释放
        }
        if (family != nullptr) { // 即使检测器创建失败，也可能已分配码表
            if (is_tag25h9) { // 两种家族分别用各自的销毁入口
                tag25h9_destroy(family); // 回收 tag25h9 码表
            } else { // 初始化只接受这两类
                tag36h11_destroy(family); // 回收 tag36h11 码表
            }
            family = nullptr; // 清除所有权，防止重复回收
        }
    }
};

AprilTagObsInstance::AprilTagObsInstance() : impl_(std::make_unique<Impl>()) {} // 仅创建实现容器，不加载码表
AprilTagObsInstance::~AprilTagObsInstance() {
    DeInit(); // 销毁实例前收好 C 库资源和跟踪状态
}

bool AprilTagObsInstance::Init(const AprilTag_Init_Config_s& config, std::string& error) {
    DeInit(); // 重配时不能继续沿用旧码表或旧窗口
    config_ = config; // 本实例留住标定和靶标表的副本
    init_yaw_window_.clear(); // 起飞前航向样本从空窗口开始
    was_armed_ = false; // 新会话还没有看到过解锁
    pre_takeoff_aligned_.store(false, std::memory_order_relaxed); // 允许本架次生成新的对齐请求
    completed_count_.store(0, std::memory_order_relaxed); // 本次初始化独立统计处理帧数

    if (!config_.enabled) { // 配置关闭时不分配检测资源
        return true; // 不妨碍其他定位功能启动
    }
    if (config_.width <= 0 || config_.height <= 0 || config_.fx_px <= 0.0 || config_.fy_px <= 0.0 || // 标定图像和像素焦距必须为正
        !std::isfinite(config_.cx_px) || !std::isfinite(config_.cy_px) || // 光轴在图上的落点必须是有限值
        config_.quad_decimate < 0.5f || config_.nthreads < 1 || config_.default_tag_size_m <= 0.0 || // 限定检测采样、线程和默认黑框尺寸
        config_.min_white_black_diff < 5 || config_.min_white_black_diff > 200 || // 黑白灰度级的最小差值只取可配置范围
        config_.min_cluster_pixels < 5 || config_.min_cluster_pixels > 2000 || // 约束认定为边缘的最小像素簇
        !std::isfinite(config_.roi_expand_scale) || // 不允许无穷或 NaN 参与窗口计算
        config_.roi_expand_scale < 1.1 || config_.roi_expand_scale > 6.0 || // 外扩要留移动余量，也不能任意放大
        config_.roi_min_size_px < 48 || config_.roi_max_misses < 1 || config_.roi_full_refresh_frames < 0) { // 限制最小窗口、丢失次数与全图刷新间隔
        error = "invalid AprilTag camera intrinsics or detector parameters"; // 参数错误不进入检测器
        return false; // 调用方可据此拒绝启动
    }
    if (config_.family != "tag36h11" && config_.family != "tag25h9") { // 码表必须与打印出来的标签家族匹配
        error = "unsupported AprilTag family '" + config_.family + "' (expected tag36h11 or tag25h9)"; // 列出当前支持的家族
        return false; // 不擅自换用另一族，否则同一张纸会读不出或读错 ID
    }

    if (!impl_) { // 检测器和工作缓冲由实现对象持有
        impl_ = std::make_unique<Impl>(); // 需要时补齐实现对象
    }
    impl_->is_tag25h9 = (config_.family == "tag25h9"); // 同时记下以后该用哪个销毁入口
    impl_->family = impl_->is_tag25h9 ? tag25h9_create() : tag36h11_create(); // 建立实际用于识别黑白格的码表
    if (impl_->family == nullptr) { // 无码表时不能把图案识别成 ID
        error = "failed to allocate AprilTag family"; // 区分码表和检测器分配失败
        return false; // 还没有可运行的检测链
    }
    impl_->detector = apriltag_detector_create(); // 分配找角点和译码所需的检测器
    if (impl_->detector == nullptr) { // 码表虽然建好了，检测器没能创建
        impl_->Reset(); // 把刚建的码表还回去，避免半初始化
        error = "failed to allocate AprilTag detector"; // 报告失败阶段
        return false; // 不接收帧
    }
    apriltag_detector_add_family_bits(impl_->detector, impl_->family, std::clamp(config_.max_hamming, 0, 2)); // 让检测器用这个码表，纠错范围限制在 0～2 位
    impl_->detector->quad_decimate = config_.quad_decimate; // 先缩图找黑框，再在输入像素上核验
    impl_->detector->quad_sigma = 0.0f; // 不对输入做高斯滤波，允许只读共享灰度直接传入
    impl_->detector->nthreads = config_.nthreads; // 控制检测器内部并行占用的 CPU 线程数
    impl_->detector->debug = 0; // 不输出检测器的中间调试图
    impl_->detector->refine_edges = config_.refine_edges ? 1 : 0; // 可沿灰度边缘把角点细调到小数像素
    impl_->detector->qtp.min_white_black_diff = config_.min_white_black_diff; // 黑白对比太弱的局部区域不用于找边
    impl_->detector->qtp.min_cluster_pixels = config_.min_cluster_pixels; // 太小的连通边缘簇视作噪声

    impl_->landmarks_by_id.clear(); // 清掉上一份场地标定
    for (const auto& lm : config_.landmarks) { // 把配置表整理成按标签 ID 查找的索引
        impl_->landmarks_by_id[lm.id] = lm; // 同 ID 重复出现时保留最后一项
    }
    return true; // 检测器和场地表已准备好
}

/* ===================== 单帧检测、选解与校准 ===================== */

bool AprilTagObsInstance::ProcessFrame(const nano_armor_vision::PpmImage& image, uint64_t sequence,
                                       uint64_t stamp_us, bool time_synced, const ImuTiltSnapshot& imu,
                                       AprilTagObservation& out, std::string& error,
                                       const std::vector<uint8_t>* precomputed_gray) {
    out = AprilTagObservation{}; // 没检出或被拒绝的帧不能沿用上帧位姿
    out.sequence = sequence; // 保留源帧序号，便于与图像匹配
    out.stamp_us = stamp_us; // 使用采集时间，不用检测结束时间替代
    out.time_synced = time_synced; // 保留这一帧的时钟来源
    out.image_width = image.width; // 输出的是完整图宽，单位 px
    out.image_height = image.height; // 输出的是完整图高，单位 px

    if (!config_.enabled || !impl_ || !impl_->detector) { // 必须先成功初始化且启用
        return false; // 没有检测器时不能处理该帧
    }
    const std::size_t npixels = static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height); // 全图像素数，供缓冲验长
    const bool has_hw_gray = (precomputed_gray != nullptr && precomputed_gray->size() == npixels); // 紧密排列的 Y 平面每像素恰好一字节
    if (image.width <= 0 || image.height <= 0 || (!has_hw_gray && image.rgb.size() != npixels * 3U)) { // 无可用 Y 平面才要求每像素三字节的 RGB
        error = "invalid RGB8 image buffer passed to AprilTag"; // 尺寸或缓冲不对，继续读会越界
        return false; // 输入无效，不计入完成帧数
    }

    const uint64_t begin_us = monotonic_us(); // 用本机单调时钟测本帧计算时间，和帧的曝光时钟分开

    // ROI 就是围住上次标签的一块小窗；只扫小窗，没必要让每一帧都从整张图找方框。
    bool use_roi = config_.roi_tracking && roi_active_; // 只有已锁定跟踪窗口才优先扫局部
    if (use_roi && config_.roi_full_refresh_frames > 0 && // 配成 0 时不开启定期全图巡检
        roi_frames_since_full_ >= config_.roi_full_refresh_frames) { // 达到局部跟踪的巡检间隔
        use_roi = false; // 本帧改查全图，找回移出小窗的标签或新出现的标签
    }
    int roi_x = 0, roi_y = 0, roi_w = image.width, roi_h = image.height; // 默认从原图左上角扫描整幅图
    if (use_roi) { // 上一帧的窗口须裁进当前图，避免尺寸变化造成越界
        roi_x = std::clamp(next_roi_rect_[0], 0, image.width); // 左边界限制在有效列范围内
        roi_y = std::clamp(next_roi_rect_[1], 0, image.height); // 上边界限制在有效行范围内
        roi_w = std::clamp(next_roi_rect_[2], 0, image.width - roi_x); // 宽度不跨过图像右边
        roi_h = std::clamp(next_roi_rect_[3], 0, image.height - roi_y); // 高度不跨过图像下边
        if (roi_w < 48 || roi_h < 48 || (roi_w >= image.width && roi_h >= image.height)) { // 小到不适合检测，或已经等于整图
            use_roi = false; // 统一按全图分支处理
            roi_x = 0; // 还原整图左边界
            roi_y = 0; // 还原整图上边界
            roi_w = image.width; // 恢复全图扫描宽度
            roi_h = image.height; // 恢复全图扫描高度
        }
    }
    out.roi_used = use_roi; // 报告实际使用的范围，不报告计划值
    out.roi_rect = {roi_x, roi_y, roi_w, roi_h}; // 按照全图 [左、上、宽、高] 输出，px

    /* 1. 优先复用相机的 Y 平面；无有效 Y 平面时按 ITU-R BT.601 从 RGB8 提取灰度 */
    out.used_hw_gray = has_hw_gray; // 让上位机区分硬件灰度与 RGB 回退路径
    uint8_t* gray = nullptr; // 两条路最终都提供每像素一字节的全图地址布局
    if (has_hw_gray) { // 优先让检测器直接读取相机输出的亮度
        /* 检测器已禁用高斯滤波，不会修改输入缓冲；C 接口要求非 const 指针 */
        gray = const_cast<uint8_t*>(precomputed_gray->data()); // 借用 Y 平面首地址，不复制像素
    } else { // 无可用 Y 平面，自己从 RGB 算亮度
        impl_->gray_buf.resize(npixels); // 按整图排布，窗口内外使用同一行跨度
        const uint8_t* rgb = image.rgb.data(); // 输入按 R、G、B 三字节排列
        gray = impl_->gray_buf.data(); // 结果写入实例自己的可复用缓冲
        for (int row = roi_y; row < roi_y + roi_h; ++row) { // 只转换检测窗口覆盖的行
            const std::size_t begin = static_cast<std::size_t>(row) * static_cast<std::size_t>(image.width) + // 先跳到原图该行的开头
                                      static_cast<std::size_t>(roi_x); // 再移到检测小窗的左边界
            const std::size_t end = begin + static_cast<std::size_t>(roi_w); // 本行只转换小窗内的像素
            for (std::size_t pixel = begin; pixel < end; ++pixel) { // 使用原图像素下标，不打包子图
                const unsigned red = rgb[pixel * 3U + 0U]; // 第 0 字节是红色亮度分量
                const unsigned green = rgb[pixel * 3U + 1U]; // 第 1 字节是绿色亮度分量
                const unsigned blue = rgb[pixel * 3U + 2U]; // 第 2 字节是蓝色亮度分量
                gray[pixel] = static_cast<uint8_t>((77U * red + 150U * green + 29U * blue) >> 8U); // 按 BT.601 近似加权；右移 8 位相当于除以 256
            }
        }
    }

    // 不拷贝子图。例如在 640×480 灰度图找 224×224 小窗，每行只读 224 个像素；
    // 相邻两行的起点仍差 640 字节，只扫约 16% 的像素面积，实际省下的计算量取决于画面。
    image_u8_t im_header{ // 检测器拿到的是指向原缓冲的小窗视图
        static_cast<int32_t>(roi_w), // 本窗口每行要读的像素数
        static_cast<int32_t>(roi_h), // 本窗口要读的行数
        static_cast<int32_t>(image.width), // stride：从一行起点到下一行起点跨过的字节数
        gray + static_cast<std::size_t>(roi_y) * static_cast<std::size_t>(image.width) + // 先移到小窗所在行
            static_cast<std::size_t>(roi_x), // 再移到小窗左上角；每个灰度像素占一个字节
    };

    /* 2. 从完整图或局部小窗找标签，准备全图坐标下的 PnP 内参 */
    zarray_t* detections = apriltag_detector_detect(impl_->detector, &im_header); // 返回识别出的方框、四角和 ID
    const int det_n = detections ? zarray_size(detections) : 0; // 未返回结果数组时按零个候选处理
    out.detection_count = static_cast<std::size_t>(std::max(0, det_n)); // 统计解出的候选，不限于通过位姿检查者
    out.candidates.reserve(out.detection_count); // 预留叠画全部候选的空间

    // fx、fy 是针孔成像的像素比例尺，cx、cy 是光轴在图上的落点。
    // ROI 只换读取起点；角点会加回全图偏移，因此内参只按整图分辨率缩放，不随 ROI 变化。
    const double sx = static_cast<double>(config_.width) / static_cast<double>(image.width); // 水平方向的标定宽度与输入宽度之比
    const double sy = static_cast<double>(config_.height) / static_cast<double>(image.height); // 垂直方向的标定高度与输入高度之比
    const cv::Matx33d cam_mat( // 把相机中的 X/Z、Y/Z 映射为全图像素 (u, v)
        config_.fx_px / sx, 0.0, config_.cx_px / sx, // u = fx·X/Z + cx（不计畸变时）
        0.0, config_.fy_px / sy, config_.cy_px / sy, // v = fy·Y/Z + cy（向下增大）
        0.0, 0.0, 1.0); // 针孔模型的齐次坐标尾项
    const cv::Matx<double, 1, 5> dist_coeffs( // 让 OpenCV 考虑实际镜头把直线拍弯多少
        config_.distortion[0], config_.distortion[1], config_.distortion[2], // k1、k2 为径向，p1 为切向系数
        config_.distortion[3], config_.distortion[4]); // p2 为另一切向系数，k3 为更高阶的径向系数

    // 飞控用 IMU 估出的横滚、俯仰能告诉我们世界竖直向上在机身内部指向哪里；
    // 这个向量指向重力的反方向，不用知道机头在水平面朝东还是朝北。
    const Eigen::Matrix3d r_tilt_imu = // 从当前机体 FLU 到只剥掉倾角、不含偏航旋转的水平参考系
        imu.valid ? (Eigen::AngleAxisd(imu.pitch_flu_rad, Eigen::Vector3d::UnitY()) * // 先有右侧横滚，再加上绕 Y 的俯仰
                     Eigen::AngleAxisd(imu.roll_flu_rad, Eigen::Vector3d::UnitX())) // 从机体向量开始先绕 X 转横滚角
                        .toRotationMatrix() // 把两次旋转合成矩阵
                  : Eigen::Matrix3d::Identity(); // 无有效倾角时按水平计算，但不能发校准请求
    const Eigen::Vector3d up_flu_imu = r_tilt_imu.transpose() * Eigen::Vector3d::UnitZ(); // 逆转水平系的 +Z，得到「朝天」在机体 FLU 里的分量

    /** @brief 暂存一个 PnP 解的位置、质量和筛选依据 */
    struct EvaluatedSolution {
        bool valid{false}; ///< 是否解出通过深度和正面检查的基本位姿
        bool known_landmark{false}; ///< 是否查得到场地位置和安装朝向
        bool pass_gates{false}; ///< 是否还通过用于航向校准的质量检查
        int tag_id{-1}; ///< 对应的标签编号，未选中时为 -1
        float margin{0.0f}; ///< 码格黑白判决裕度
        double reproj_px{std::numeric_limits<double>::infinity()}; ///< 把四角画回照片后的像素偏差 RMS，px
        double rp_err_deg{0.0}; ///< 视觉和飞控给出的机体内朝天方向夹角，deg
        double yaw_enu_rad{0.0}; ///< 剥掉倾角后的 ENU 航向，rad
        Eigen::Vector3d cam_rdf_m{Eigen::Vector3d::Zero()}; ///< 相机光心到标签中心的 RDF 位移，m
        Eigen::Vector3d body_flu_m{Eigen::Vector3d::Zero()}; ///< 机体原点到标签中心的 FLU 位移，m
        Eigen::Vector3d world_pos_obs_m{Eigen::Vector3d::Zero()}; ///< 反推的机体 ENU 位置，m
        std::array<Eigen::Vector2d, 4> corners{}; ///< 原图像素角点，标签正向左下、右下、右上、左上
        std::string reject_reason{}; ///< 没过质量门槛时供遥测定位原因
    };

    EvaluatedSolution best{}; // 在所有标签、所有解里保留最适合的一项

    for (int idx = 0; idx < det_n; ++idx) { // 一张图可能同时拍到多个标签
        apriltag_detection_t* det = nullptr; // 结果数组中的元素由检测库拥有
        zarray_get(detections, idx, &det); // 借用该标签的检测结果
        if (det == nullptr) { // 无有效记录就没有四角可用
            continue; // 不影响同帧其他标签
        }
        if (use_roi) { // 检测器把小窗左上角当成了 (0, 0)
            det->c[0] += roi_x; // 还原标签中心在全图的列坐标
            det->c[1] += roi_y; // 还原标签中心在全图的行坐标
            for (auto& corner : det->p) { // 每个角点也都还原，才能沿用整图内参
                corner[0] += roi_x; // 全图 X = 窗内 X + 窗左边界
                corner[1] += roi_y; // 全图 Y = 窗内 Y + 窗上边界
            }
        }

        AprilTagCandidate cand{}; // 先记录二维结果，再决定要不要尝试三维解算
        cand.tag_id = det->id; // 标签黑白格读出的数字 ID
        cand.hamming = det->hamming; // 读码时实际纠正了多少位
        cand.decision_margin = det->decision_margin; // 灰度越能分清黑白，裕度越大
        for (int k = 0; k < 4; ++k) { // 对外保留 AprilTag 的左下、右下、右上、左上顺序
            cand.corners_px[static_cast<std::size_t>(k)] = Eigen::Vector2d(det->p[k][0], det->p[k][1]); // 原图像素坐标，X 向右、Y 向下
        }
        out.candidates.push_back(cand); // 上位机可叠画没过后续检查的候选

        if (det->hamming > config_.max_hamming || det->decision_margin < config_.min_decision_margin) { // 纠错太多或黑白格分不清，不做三维解算
            if (!best.valid) { // 没有基本位姿时仍保留一个可说明拒绝原因的标签
                best.tag_id = det->id; // 保留被拒绝的标签编号
                best.margin = det->decision_margin; // 供上位机检查译码质量
                best.corners = cand.corners_px; // 供上位机把拒绝的标签框出来
                best.reject_reason = "low_decision_margin"; // 纠错位数和判决裕度共用这一译码拒绝原因
            }
            continue; // 继续试同帧剩余标签，不把坏角点送进 PnP
        }

        const auto lm_it = impl_->landmarks_by_id.find(det->id); // 按看到的编号查事先测量的场地靶标
        const bool is_known = (lm_it != impl_->landmarks_by_id.end()); // 只有已知靶标才能给飞机提供场地航向
        const double tag_size = is_known ? lm_it->second.size_m : config_.default_tag_size_m; // 用黑框实物边长给单目估距定比例，m
        const double half = 0.5 * tag_size; // 靶标坐标原点取黑框正中心
        const Eigen::Matrix3d r_enu_from_tag = // 把靶标坐标中的方向换成场地 ENU 的方向
            is_known ? eulerRpyToMatrix(lm_it->second.rpy_enu_rad) : Eigen::Matrix3d::Identity(); // 未登记时用单位阵占位，不能据此校准

        /*
         * PnP 把已知边长的方框与照片里测到的四角一一对上：近看更大，
         * 斜看会像梯形，从这些投影变化反推距离和朝向。靶标系 +Z 从码面朝外。
         * IPPE_SQUARE 固定要求左上、右上、右下、左下，和检测器输出的先后顺序相反。
         */
        const std::vector<cv::Point3d> obj_pts{ // 码面上四个角的实物坐标，m；全部在 Z=0
            {-half, +half, 0.0}, // 0：左上
            {+half, +half, 0.0}, // 1：右上
            {+half, -half, 0.0}, // 2：右下
            {-half, -half, 0.0}, // 3：左下
        };
        const std::vector<cv::Point2d> img_pts{ // 照片上对应的四角，必须和实物点严格对齐
            {det->p[3][0], det->p[3][1]}, // 0：左上，对应检测器编号 3
            {det->p[2][0], det->p[2][1]}, // 1：右上，对应检测器编号 2
            {det->p[1][0], det->p[1][1]}, // 2：右下，对应检测器编号 1
            {det->p[0][0], det->p[0][1]}, // 3：左下，对应检测器编号 0
        };

        // 远看墙上的正方形，左倾 15° 和右倾 15° 的照片可能几乎一样。
        // IPPE_SQUARE 可以给出两个解释同一组角点的位姿，不能只看谁把角点画得更准。
        std::vector<cv::Mat> rvecs, tvecs; // 每个解各有一个靶标到相机的旋转向量和一个平移向量
        int n_sols = 0; // 实际返回的解数由 OpenCV 决定
        try { // 几何退化或输入数据问题可以使 OpenCV 抛异常
            n_sols = cv::solvePnPGeneric( // 取平面方块的全部候选解，不在这里选唯一姿态
                obj_pts, img_pts, cam_mat, dist_coeffs, // 实物四角、原图像素四角及镜头成像参数
                rvecs, tvecs, false, cv::SOLVEPNP_IPPE_SQUARE); // 无初始位姿猜测，采用正方形平面解法
        } catch (const cv::Exception&) { // 当前标签求解异常不妨碍处理其他 ID
            n_sols = 0; // 不读取不完整的候选数组
        }

        for (int s_idx = 0; s_idx < n_sols; ++s_idx) { // 独立核对每个候选的深度、朝向和投影
            cv::Mat rvec64, tvec64; // 后续统一以 double 读取旋转和平移
            rvecs[static_cast<std::size_t>(s_idx)].convertTo(rvec64, CV_64F); // 旋转量仍是 OpenCV 的轴角向量
            tvecs[static_cast<std::size_t>(s_idx)].convertTo(tvec64, CV_64F); // 位置单位沿用靶标边长的 m
            const Eigen::Vector3d t_cam( // 标签中心相对光心的相机 RDF 位置，m
                tvec64.at<double>(0), tvec64.at<double>(1), tvec64.at<double>(2)); // 向右、向下、沿光轴向前
            if (!t_cam.allFinite() || t_cam.z() < 0.05 || t_cam.z() > 15.0) { // Z 是沿镜头正前方的深度而非斜距，只接收 0.05～15 m
                continue; // 排除在镜头背后、距离不合理或数值发散的解
            }

            cv::Mat rmat_cv; // 接收旋转向量对应的 3×3 矩阵
            cv::Rodrigues(rvec64, rmat_cv); // 把「绕某个轴转多少」换成从靶标系到相机 RDF 的旋转矩阵
            Eigen::Matrix3d r_cam_from_tag; // 统一到 Eigen，便于后续与机体、场地的旋转相乘
            for (int r = 0; r < 3; ++r) { // 保持 OpenCV 的三行顺序
                for (int c = 0; c < 3; ++c) { // 三列分别对应靶标的 X、Y、Z 轴
                    r_cam_from_tag(r, c) = rmat_cv.at<double>(r, c); // 逐元素复制，不做转置
                }
            }

            /* 正面可见性检查：靶标外法向 (+Z_tag) 必须朝向相机光心 (-t_cam) */
            const Eigen::Vector3d tag_normal_cam = r_cam_from_tag.col(2); // 第三列是码面 +Z 在相机 RDF 中的方向
            if (tag_normal_cam.dot(-t_cam.normalized()) <= 0.05) { // -t_cam 指回镜头；可见的正面应大致朝镜头而非背过去
                continue; // 排除背面或近乎擦边的候选
            }

            std::vector<cv::Point2d> projected; // 存这个候选预计在照片上出现的四个角
            cv::projectPoints(obj_pts, rvec64, tvec64, cam_mat, dist_coeffs, projected); // 用同一套镜头参数把估计方框重新画回原图
            double sq_sum = 0.0; // 累加四个投影点各自偏移的平方，px²
            for (std::size_t p_i = 0; p_i < 4; ++p_i) { // 逐个与实际测到的角点对比
                const double dx = projected[p_i].x - img_pts[p_i].x; // 水平错了多少像素
                const double dy = projected[p_i].y - img_pts[p_i].y; // 垂直错了多少像素
                sq_sum += dx * dx + dy * dy; // 一角的平面偏移长度平方
            }
            const double rms_px = std::sqrt(sq_sum * 0.25); // 四角平方偏移先平均再开方，回到像素；两种倾斜解都可能很小

            const Eigen::Matrix3d r_body_from_tag = config_.camera_to_body_rotation * r_cam_from_tag; // 从右往左：靶标系 → 相机 RDF → 机体 FLU
            const Eigen::Matrix3d r_enu_from_body = r_enu_from_tag * r_body_from_tag.transpose(); // 转置把「靶标→机体」倒过来，再从靶标转到场地 ENU
            const Eigen::Vector3d up_flu_cand = r_enu_from_body.transpose() * Eigen::Vector3d::UnitZ(); // 把 ENU 竖直向上倒转回机体 FLU，得到这个解认为的朝天方向
            const double cos_tilt = std::clamp(up_flu_cand.dot(up_flu_imu), -1.0, 1.0); // 两个单位「朝天」向量的点积是夹角余弦，夹紧可避免反余弦遇到浮点溢界
            const double rp_err_deg = radToDeg(std::acos(cos_tilt)); // 如果翻折解让飞机像是朝另一边歪，两支箭头会差出明显角度

            // 用飞控测得的倾角抹掉视觉旋转里的横滚和俯仰，再看机头在水平面朝哪。
            const Eigen::Matrix3d r_yaw_only = r_enu_from_body * r_tilt_imu.transpose(); // 水平参考系 → 机体 FLU（逆 IMU 倾角）→ 场地 ENU（视觉）；剩下的主要是偏航
            const double yaw_obs = std::atan2(r_yaw_only(1, 0), r_yaw_only(0, 0)); // 取水平机头的北、东分量；从东向北为正，rad

            EvaluatedSolution cand_sol{}; // 给这一解记录位姿和之后比较所需的量
            cand_sol.valid = true; // 已满足有限深度和码面正对镜头的基本要求
            cand_sol.known_landmark = is_known; // 未登记的标签不能给出可校准的绝对航向
            cand_sol.tag_id = det->id; // 位姿关联的是当前标签
            cand_sol.margin = det->decision_margin; // 保留译码质量，供上位机检查
            cand_sol.reproj_px = rms_px; // 像素误差既用作门槛，也用于比较相近的姿态解
            cand_sol.rp_err_deg = rp_err_deg; // 记录朝天方向差角，deg
            cand_sol.yaw_enu_rad = yaw_obs; // 记录去掉倾角后的候选航向，rad
            cand_sol.cam_rdf_m = t_cam; // 保存从镜头到标签的 RDF 位移，m
            cand_sol.body_flu_m = config_.camera_to_body_rotation * t_cam + config_.camera_to_body_translation_m; // 先把光心到标签的箭头转成 FLU，再加机体原点到光心的安装偏移
            if (is_known) { // 已知标签的世界位置才能反推出机体世界位置
                const Eigen::Matrix3d r_body_level = Eigen::AngleAxisd(yaw_obs, Eigen::Vector3d::UnitZ()).toRotationMatrix() * r_tilt_imu; // 机体 FLU → 水平参考系（飞控倾角）→ 场地 ENU（视觉偏航）
                cand_sol.world_pos_obs_m = lm_it->second.position_enu_m - r_body_level * cand_sol.body_flu_m; // 用标签的 ENU 位置减掉机体到标签的 ENU 位移，得到机体位置，m
            }
            cand_sol.corners = cand.corners_px; // 输出采用检测器角点顺序，而不是 IPPE 调换后的顺序

            if (rms_px > config_.max_reprojection_error_px) { // 估计的方框画回去对不上实际四角
                cand_sol.pass_gates = false; // 不把这份姿态送去校准
                cand_sol.reject_reason = "reprojection_error"; // 上位机可看到是哪项门槛挡住
            } else if (!is_known) { // 图像能对上，但缺少场地中的绝对位置和朝向
                cand_sol.pass_gates = false; // 只保留相对位置用于观察
                cand_sol.reject_reason = "unregistered_tag_id"; // 定位所需的 ID 未登记
            } else if (imu.valid && rp_err_deg > config_.max_imu_rp_error_deg) { // 即使像素很准，和飞控的朝天方向对不上也要拒绝
                cand_sol.pass_gates = false; // 典型情况就是平面方块的翻折假解
                cand_sol.reject_reason = "imu_gravity_flip_rejected"; // 报告是倾角检查拒绝了该解
            } else { // 已知地标、投影达标，且在有 IMU 时通过倾角检查
                cand_sol.pass_gates = true; // 无 IMU 时可保留位姿，后面仍不发校准请求
            }

            /* 先选能校准的解，再选已登记标签；明显的倾角差优先于像素误差 */
            const auto better = [&](const EvaluatedSolution& a, const EvaluatedSolution& b) { // a 是新算出的解，b 是当前最佳解
                if (!b.valid) { // 现有记录可能只有拒绝原因、没有位姿
                    return true; // 第一份实际解出的位姿替换占位记录
                }
                if (a.pass_gates != b.pass_gates) { // 一个达标、一个未达标
                    return a.pass_gates; // 优先用过了质量检查的一个
                }
                if (a.known_landmark != b.known_landmark) { // 达标状态相同时，再看是否有场地参考
                    return a.known_landmark; // 优先解释已知靶标
                }
                if (a.known_landmark && imu.valid && // 都有场地与飞控倾角参照
                    std::abs(a.rp_err_deg - b.rp_err_deg) > 5.0) { // 两个解的朝天方向误差相差超过 5°
                    return a.rp_err_deg < b.rp_err_deg; // 选更贴近飞控实际倾角的解
                }
                return a.reproj_px < b.reproj_px; // 倾角区分不开或不可用时，选把四角画得更准的解
            };

            if (better(cand_sol, best)) { // 每份候选按同一优先顺序与当前最佳比较
                best = std::move(cand_sol); // 保留整份位姿及其来源、质量和拒绝原因
            }
        }
    }

    if (detections != nullptr) { // 后续只读复制下来的角点和位姿
        apriltag_detections_destroy(detections); // 连同检测结果数组一起释放，不再引用 det
    }

    /* 3. 用本帧角点规划下一帧的跟踪小窗；跟踪只需要可靠的二维框 */
    const auto* roi_corners = &best.corners; // 有基本位姿时优先跟住选中标签
    if (!best.valid) { // 就算没解出三维位姿，仍可跟踪清晰的二维标签
        const auto fallback = std::find_if(out.candidates.begin(), out.candidates.end(), // 从所有解码候选找一个合格的标签框
                                           [&](const AprilTagCandidate& candidate) { // 跟踪不要求这个 ID 登记在场地表里
            return candidate.hamming <= config_.max_hamming && // 首先确保纠正的位数不超限
                   candidate.decision_margin >= config_.min_decision_margin; // 再确认码格黑白对比足够
        });
        roi_corners = fallback == out.candidates.end() ? nullptr : &fallback->corners_px; // 无合格框就不更新窗口
    }
    if (roi_corners != nullptr && std::all_of(roi_corners->begin(), roi_corners->end(), // 有四角且所有坐标可参与计算才更新
                                              [](const Eigen::Vector2d& corner) { return corner.allFinite(); })) { // NaN 或无穷不能转成窗口坐标
        Eigen::Vector2d min_corner = roi_corners->front(); // 先用第一个角作外接矩形的最小值
        Eigen::Vector2d max_corner = min_corner; // 同一个角也作外接矩形的最大值初值
        for (const auto& corner : *roi_corners) { // 不管标签歪向哪里，用所有角点围成横平竖直的矩形
            min_corner = min_corner.cwiseMin(corner); // 分别找最左的 X 和最上的 Y
            max_corner = max_corner.cwiseMax(corner); // 分别找最右的 X 和最下的 Y
        }
        const Eigen::Vector2d center = 0.5 * min_corner + 0.5 * max_corner; // 围绕本帧标签中心在四周留移动余量
        const double want_w = std::max<double>(config_.roi_min_size_px, // 远处标签很小时也要保持最小扫描宽度
                                               (max_corner.x() - min_corner.x()) * config_.roi_expand_scale); // 按检测框实际宽度向两侧外扩
        const double want_h = std::max<double>(config_.roi_min_size_px, // 远处标签很小时也要保持最小扫描高度
                                               (max_corner.y() - min_corner.y()) * config_.roi_expand_scale); // 按检测框实际高度向上下外扩
        const auto aligned_bounds = [](double midpoint, double wanted, int extent) { // 分别求水平和竖直方向的 [起点, 终点)
            const double span = std::min(wanted, static_cast<double>(extent)); // 窗口不许比整条图像边更长
            const double start = std::clamp(midpoint - 0.5 * span, 0.0, extent - span); // 靠图边时把窗口往内推，不硬保中心
            const int aligned_start = static_cast<int>(std::floor(start)) & ~15; // 向外取到左侧或上侧的 16 像素边界
            const auto end = static_cast<int64_t>(std::ceil(start + span)); // 未对齐的终点向上取整，包含原窗口范围
            const int aligned_end = static_cast<int>(std::min<int64_t>(extent, (end + 15) & ~int64_t{15})); // 右侧或下侧向外对齐到 16，最后裁到图像边
            return std::array<int, 2>{aligned_start, aligned_end}; // 半开区间，两边相减就是像素宽度或高度
        };
        const auto x_bounds = aligned_bounds(center.x(), want_w, image.width); // 依据完整图宽计算左右边
        const auto y_bounds = aligned_bounds(center.y(), want_h, image.height); // 依据完整图高计算上下边
        next_roi_rect_ = {x_bounds[0], y_bounds[0], x_bounds[1] - x_bounds[0], y_bounds[1] - y_bounds[0]}; // 缓存下一帧要看的 [左、上、宽、高]
        roi_active_ = config_.roi_tracking; // 只有跟踪开着，下一帧才会采用这份窗口
        roi_miss_count_ = 0; // 这帧重新找到可跟踪的四角，清空连续丢失计数
        roi_frames_since_full_ = use_roi ? (roi_frames_since_full_ + 1) : 1; // 成功的全图帧从 1 重计，跟踪成功时累加
    } else if (!use_roi || ++roi_miss_count_ >= config_.roi_max_misses) { // 全图未找到或小窗连续丢失达限时放弃旧窗口
        roi_active_ = false; // 下一帧从全图重新找标签
        roi_miss_count_ = 0; // 新一轮全图搜索不沿用旧的丢失次数
        roi_frames_since_full_ = 0; // 没有有效跟踪周期，等待再次锁定
    }

    const uint64_t end_us = monotonic_us(); // 计算时间到检测、位姿与窗口更新结束为止
    out.compute_ms = static_cast<double>(end_us - begin_us) * 1e-3; // 单调时钟差由 us 换成 ms
    completed_count_.fetch_add(1, std::memory_order_relaxed); // 即使没找到标签，检测完的帧也计数

    /* 4. 带着最佳解的质量字段输出结果，再按飞行状态决定是否请求校准 */
    if (!best.valid) { // 整帧没有基本位姿，但可能有可叠画的二维候选
        if (best.tag_id >= 0) { // 有保存的拒绝记录时给出具体原因
            out.tag_id = best.tag_id; // 对应被拒绝的标签
            out.decision_margin = best.margin; // 保留它的码格判决质量
            out.corners_px = best.corners; // 上位机仍能把这块标签画出来
            out.calibration_mode = "rejected"; // 这帧不发航向校准请求
            out.reject_reason = best.reject_reason.empty() ? "pnp_failed" : best.reject_reason; // 优先返回已有的具体原因
        }
        return true; // 没解出来不等于帧输入或检测器出错
    }

    out.has_pose = true; // 标签相对位置可读，不等于已经通过校准门槛
    out.tag_id = best.tag_id; // 下列位置和角点都对应这一个编号
    out.decision_margin = best.margin; // 码格黑白判决裕度
    out.reprojection_error_px = best.reproj_px; // 把四角画回照片后的距离 RMS，px
    out.imu_rp_err_deg = best.rp_err_deg; // 两份朝天方向的夹角，deg
    out.imu_rp_checked = imu.valid; // 没有飞控倾角时，上面的夹角只是与水平假设比较
    out.corners_px = best.corners; // 原图四角，仍用检测器角点顺序
    out.camera_rdf_m = best.cam_rdf_m; // 光心到标签的相机系位移，m
    out.body_flu_m = best.body_flu_m; // 机体原点到标签的机体系位移，m
    out.world_pos_obs_m = best.world_pos_obs_m; // 只有已知地标才计算机体 ENU 位置，m
    out.known_landmark = best.known_landmark; // 标记这个解是否有绝对场地参照
    out.yaw_obs_rad = best.yaw_enu_rad; // 初值是单帧解出的航向，起飞前收敛时用均值覆盖

    if (!best.pass_gates) { // 解出了位置，但没满足航向校准所需的质量或地标条件
        out.accepted = false; // 位置可以查看，但不用于校准航向
        out.calibration_mode = best.known_landmark ? "rejected" : "bench_observe"; // 已登记地标不达标按拒绝处理；未登记只供观察
        out.reject_reason = best.reject_reason; // 指明是像素、地标还是倾角检查未过
        return true; // 帧处理已完成，无校准请求
    }

    out.accepted = true; // 质量过关；是否发请求还要检查时钟与飞控数据

    if (!imu.valid || !time_synced) { // 航向要靠真实倾角，并且要能对上飞控的时间轴
        out.calibration_mode = "bench_observe"; // 只输出位置和角度供观察，不校准
        return true; // 处理成功，但没有条件送定位任务融合
    }

    if (imu.armed) { // 看到一帧已解锁的有效观测，记住这一架次已经开始
        was_armed_ = true; // 后续用来识别落地上锁
    } else if (was_armed_ && imu.grounded) { // 已经解锁过，现在飞控判定落地并上锁
        was_armed_ = false; // 重置架次状态
        init_yaw_window_.clear(); // 下一架次地面朝向可能不同，不再使用旧样本
        pre_takeoff_aligned_.store(false, std::memory_order_relaxed); // 允许重新累积并申请对齐
    }

    if (imu.grounded && !imu.armed && config_.enable_pre_takeoff_init && // 只在未解锁、着地且启用时收集
        !pre_takeoff_aligned_.load(std::memory_order_relaxed)) { // 本架次还未生成对齐请求时继续收集
        init_yaw_window_.push_back(best.yaw_enu_rad); // 只把前面通过质量检查的观测放入窗口
        while (init_yaw_window_.size() > std::max<std::size_t>(1, config_.init_frames)) { // 窗口最多保留设定的帧数，至少为 1
            init_yaw_window_.pop_front(); // 滑动窗口移去最早的角度，允许新观测改善稳定性
        }
        if (init_yaw_window_.size() >= std::max<std::size_t>(1, config_.init_frames)) { // 样本够了才试着给出均值
            // +179° 和 -179° 的机头都近乎朝西，直接加起来除以二却会变成朝东的 0°。
            // 把角度画成单位圆上的箭头 (cos, sin)，相加后再找朝向，就不会被 ±π 的表示跳变骗过。
            double sum_sin = 0.0, sum_cos = 0.0; // 分开累加单位箭头的北向与东向分量
            for (const double y : init_yaw_window_) { // 每个通过检查的角度权重相同
                sum_sin += std::sin(y); // 箭头的北向分量
                sum_cos += std::cos(y); // 箭头的东向分量
            }
            const double mean_yaw = std::atan2(sum_sin, sum_cos); // 所有箭头相加后的方向就是圆均值，rad
            double max_dev = 0.0; // 取窗口里与均值最不一致的样本
            for (const double y : init_yaw_window_) { // 逐个核对，不让偏差过大的样本藏在均值里
                max_dev = std::max(max_dev, std::abs(wrapAngle(y - mean_yaw))); // 角差取沿圆周的近路，例如 +179° 与 -179° 相差 2°
            }
            if (max_dev <= config_.init_spread_gate_rad) { // 所有箭头都指向同一小段角域才认为航向稳定
                out.yaw_obs_rad = mean_yaw; // 用多帧圆均值，而不是某一次抖动的角度
                out.request_align_yaw = true; // 请定位任务以这份航向执行起飞前对齐
                out.calibration_mode = "pre_takeoff_init"; // 遥测显示已生成初始化请求
                pre_takeoff_aligned_.store(true, std::memory_order_relaxed); // 本架次不再重复申请初始化
                return true; // 本帧只发对齐请求，不同时发融合请求
            }
            out.calibration_mode = "pre_takeoff_collecting"; // 窗口够长但样本还没稳定
            out.reject_reason = "init_window_spread"; // 区分角度过散和样本尚未攒够
            return true; // 等下一帧替换最旧样本，不抢先校准
        }
        out.calibration_mode = "pre_takeoff_collecting"; // 样本数未达到窗口长度
        return true; // 继续积累，此时既不初始化也不融合
    }

    if (config_.enable_in_flight_fuse) { // 没有进入起飞前收集分支时可以走持续融合
        out.request_fuse_yaw = true; // 交由定位任务按 EKF 新息门槛和步长限制更新
        out.calibration_mode = "in_flight_fuse"; // 标记这一帧请求的是单帧低频纠偏
    } else { // 持续融合被关闭时仍可输出观测
        out.calibration_mode = "bench_observe"; // 不让这帧改动定位航向
    }
    return true; // 本帧检测与请求分派完毕
}

#else

/* ===================== 无视觉构建的兼容入口 ===================== */

struct AprilTagObsInstance::Impl {}; // 不依赖 AprilTag 和 OpenCV
AprilTagObsInstance::AprilTagObsInstance() = default; // 不分配检测器
AprilTagObsInstance::~AprilTagObsInstance() = default; // 无外部检测资源需要关闭

bool AprilTagObsInstance::Init(const AprilTag_Init_Config_s& config, std::string& error) {
    DeInit(); // 仍清空实例的跟踪与校准状态
    config_ = config; // 保留启用开关以校验构建能力
    if (config_.enabled) { // 无视觉构建不能实际处理标签
        error = "apriltag.enabled requires ONBOARD_WITH_VISION=ON build"; // 指明运行该功能所需的构建选项
        return false; // 不对请求启用但不可用的配置报成功
    }
    return true; // 停用时不需要检测器
}

#endif

/* ===================== 资源回收与观测输出 ===================== */

void AprilTagObsInstance::DeInit() {
#ifdef ONBOARD_WITH_VISION
    if (impl_) { // 配置停用或分配失败时可能没有检测器
        impl_->Reset(); // 回收 C 库对象，保留可复用的实现容器
    }
#endif
    init_yaw_window_.clear(); // 不将旧的航向观测带到下一次启动
    was_armed_ = false; // 清除上一架次的解锁记忆
    pre_takeoff_aligned_.store(false, std::memory_order_relaxed); // 重新启用后可以申请起飞前对齐
    roi_active_ = false; // 重新启用后先从全图搜索
    next_roi_rect_ = {0, 0, 0, 0}; // 无待用的跟踪窗口
    roi_miss_count_ = 0; // 新会话不继承丢失计数
    roi_frames_since_full_ = 0; // 新会话不继承巡检周期
}

std::string FormatAprilTagJsonLine(const AprilTagObservation& obs) {
    using Json = nlohmann::json; // 遥测使用 JSON 对象，最后压成一行
    Json cands = Json::array(); // 无标签时也发送空数组，便于上位机清除旧叠画
    for (const auto& item : obs.candidates) { // 把每个解码标签的像素框发给上位机
        Json corners = Json::array(); // 一个标签对应四个二维点
        for (const auto& pt : item.corners_px) { // 顺序仍是左下、右下、右上、左上
            corners.push_back({pt.x(), pt.y()}); // 每点按 [列, 行]，单位 px
        }
        cands.push_back({ // 候选对象只含解码质量和像素角点
            {"tag_id", item.tag_id}, // 从标签黑白格读出的 ID
            {"hamming", item.hamming}, // 实际纠错位数
            {"decision_margin", item.decision_margin}, // 黑白格的判决裕度
            {"corners_px", std::move(corners)}, // 用源图坐标叠画四边形
        });
    }

    Json rec{ // 固定字段每帧都有，选中的位姿字段按结果补充
        {"type", "apriltag"}, // 与同一 JSONL 流里的定位和装甲板消息区分
        {"sequence", obs.sequence}, // 用源帧号关联原图
        {"time_us", obs.stamp_us}, // 帧时间，不用打印时刻替代
        {"time_sync", obs.time_synced}, // 用来判断 time_us 属于哪个时钟
        {"image_size", {obs.image_width, obs.image_height}}, // 完整图 [宽, 高]，px
        {"hw_gray", obs.used_hw_gray}, // 标记是否借用了 Y 平面
        {"roi_used", obs.roi_used}, // 标记是否只扫描局部小窗
        {"detections", obs.detection_count}, // 全部解码候选数，不是通过校准的数量
        {"candidates", std::move(cands)}, // 供上位机查看所有二维候选
        {"tag_id", obs.tag_id}, // 选中的或解释拒绝原因的标签；无对应标签为 -1
        {"accepted", obs.accepted}, // 位姿是否通过质量检查；更新航向由定位任务执行
        {"calibration_mode", obs.calibration_mode}, // 对齐、融合、收集、观察或拒绝状态
        {"compute_ms", obs.compute_ms}, // 检测到跟踪窗口更新的时间，ms
    };
    if (obs.roi_used) { // 全图扫描不需要单独发送小窗
        rec["roi_rect"] = {obs.roi_rect[0], obs.roi_rect[1], obs.roi_rect[2], obs.roi_rect[3]}; // 全图位置 [左、上、宽、高]，px
    }
    if (!obs.reject_reason.empty()) { // 没有失败原因时省去空字段
        rec["reject_reason"] = obs.reject_reason; // 供上位机展示具体未通过的检查
    }
    if (obs.tag_id >= 0) { // 有选中标签或保留了被拒绝的标签，才输出本组角点
        Json corners = Json::array(); // 单独存放本帧重点显示的四角
        for (const auto& pt : obs.corners_px) { // 保留与 candidates 一致的顺序
            corners.push_back({pt.x(), pt.y()}); // 使用原图 [列, 行]，单位 px
        }
        rec["corners_px"] = std::move(corners); // 上位机可单独突出显示选中的框
        rec["decision_margin"] = obs.decision_margin; // 对应同一个被选标签
    }
    if (obs.has_pose) { // 没有基本位姿就不输出默认的零坐标，避免误当成真实量测
        rec["reprojection_error_px"] = obs.reprojection_error_px; // 四角投影误差，px
        rec["imu_rp_err_deg"] = obs.imu_rp_err_deg; // 两份朝天方向相差多少度
        rec["imu_rp_checked"] = obs.imu_rp_checked; // 区分真实倾角与默认水平假设
        rec["yaw_obs_deg"] = radToDeg(obs.yaw_obs_rad); // 遥测显示用 deg，内部及融合仍用 rad
        rec["camera_rdf_m"] = {obs.camera_rdf_m.x(), obs.camera_rdf_m.y(), obs.camera_rdf_m.z()}; // 从光心到标签，[右、下、前]，m
        rec["body_flu_m"] = {obs.body_flu_m.x(), obs.body_flu_m.y(), obs.body_flu_m.z()}; // 从机体到标签，[前、左、上]，m
        if (obs.known_landmark) { // 只有已登记标签才能反算机体的场地位置
            rec["world_pos_obs_m"] = {obs.world_pos_obs_m.x(), obs.world_pos_obs_m.y(), obs.world_pos_obs_m.z()}; // 机体在场地中的 [东、北、上]，m
        }
    }
    return rec.dump() + "\n"; // JSONL 中每条观测占一行，以换行符结束
}

}  // namespace onboard
