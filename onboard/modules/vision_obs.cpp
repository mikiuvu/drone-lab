/**
 * @file vision_obs.cpp
 * @brief 把相机帧交给后台识别装甲板，并把结果交回定位任务
 * @note 板端测试中，YOLOv8 装甲板视觉链路一帧约 37 ms，放进控制循环会耽误串口和 ToF。
 *       控制线程把共享指针放进后台的帧邮箱，随后按自己的节拍查看结果，不等这一帧算完。
 */
#include "vision_obs.hpp"

#include <cstdio>
#include <exception>
#include <unistd.h>
#include <utility>

namespace onboard {

#ifdef ONBOARD_WITH_VISION

/* ===================== 相机与后台工作器初始化 ===================== */

VisionObsInstance::VisionObsInstance(std::unique_ptr<CameraDevice> camera)
    : camera_(std::move(camera)) {} // 接管调用方提供的相机；空指针留给 Init 处理

VisionObsInstance::~VisionObsInstance() {
    DeInit(); // 先结束后台工作，再按取帧模式关闭相机
}

bool VisionObsInstance::Init(const Vision_Init_Config_s& config, std::string& error, bool external_camera) {
    config_ = config; // 运行时使用自己的配置副本，不依赖调用方对象的寿命
    external_camera_ = external_camera; // 外部供帧时，相机由调用方统一管理
    last_submit_stamp_ = 0; // 新会话没有已投递的帧
    time_synced_mode_ = false; // 重新等待一份有效飞控时间
    completed_count_.store(0, std::memory_order_relaxed); // 计数用于状态读取，不同步其他字段
    if (!config_.enabled) { // 关闭视觉时无需相机或 TPU
        return true; // 允许定位单独运行
    }
    if (!external_camera_) { // 模块自己取帧才需要打开相机
        if (!camera_) { // 注入的相机保持不变
            camera_ = MakeCameraDevice(); // 未注入时使用 BSP 默认实现
        }
        if (!camera_->Init(config_.camera, error)) { // 打开配置的图像输入
            return false; // 取帧初始化失败，保留 BSP 给出的原因
        }
    }
    // 算能运行库加载模型时会往 stdout 写版本横幅；上位机要求 stdout 每行都是 JSON。
    // 临时换掉整个进程的 stdout 文件描述符，让横幅走 stderr，加载完再恢复。
    std::fflush(stdout); // 先把已缓冲的正常日志写回原本的 stdout
    const int saved_stdout = ::dup(STDOUT_FILENO); // 留一份原始出口用于恢复
    if (saved_stdout >= 0) { // 只有保留了原出口才尝试改向
        (void)::dup2(STDERR_FILENO, STDOUT_FILENO); // SDK 仍写 stdout，但内容会走 stderr
    }
    try { // 模型或运行库加载失败可能抛出异常
        worker_ = std::make_unique<nano_armor_vision::VisionWorker>(config_.worker); // 加载模型并建立后台处理链
        std::fflush(stdout); // 已缓冲的版本横幅也要在恢复之前排到 stderr
        if (saved_stdout >= 0) { // 从成功保留的描述符恢复
            (void)::dup2(saved_stdout, STDOUT_FILENO); // 后续 JSONL 回到原 stdout
            ::close(saved_stdout); // 恢复后不再需要副本
        }
    } catch (const std::exception& exc) { // 加载失败也要还原日志出口和相机状态
        std::fflush(stdout); // 先排出加载失败前留下的 SDK 输出
        if (saved_stdout >= 0) { // 仅释放这次成功备份的描述符
            (void)::dup2(saved_stdout, STDOUT_FILENO); // 恢复上位机使用的正常 JSONL 出口
            ::close(saved_stdout); // 释放备份描述符
        }
        if (!external_camera_ && camera_) { // 只回收本次初始化管理的相机
            camera_->DeInit(); // 避免模型失败后相机仍占着设备
        }
        error = std::string("vision worker init failed: ") + exc.what(); // 保留底层加载失败的具体原因
        return false; // 配置请求启用，但工作器没有启动
    }
    return true; // 模型与本模块管理的相机已准备好
}

/* ===================== 共享帧投递与结果回收 ===================== */

bool VisionObsInstance::SubmitExternalFrame(const CameraRawFrame& raw, std::optional<uint64_t> fc_frame_us) {
    if (!config_.enabled || !worker_ || (!raw.image && !raw.direct_rgb.has_value())) { // 模块停用、尚无工作器或没有图像时不能投递
        return false; // 不推进上次成功投递的时间戳
    }
    const bool has_sync = fc_frame_us.has_value() && *fc_frame_us > 0; // 只把大于 0 的飞控时间当作同步输入
    if (has_sync) { // 本次投递收到了有效飞控时间
        time_synced_mode_ = true; // 锁存会话状态，不随某一拍缺失而清零
    }
    uint64_t submit_stamp = has_sync ? *fc_frame_us : raw.local_time_us; // 无同步时退回采集帧的本机时钟
    if (submit_stamp == 0) { // 后台不接收时间戳为 0 的请求
        submit_stamp = 1; // 从最小有效值开始，单位 us
    }
    if (submit_stamp <= last_submit_stamp_) { // 时间源切换或同一微秒多帧可能导致不再递增
        submit_stamp = last_submit_stamp_ + 1; // 向前推一微秒，保证后台邮箱能按时间戳区分帧
    }
    nano_armor_vision::VisionRequest req{}; // 只包好帧引用和追踪信息，不在这里跑模型
    req.stamp = submit_stamp; // 后台用这份时间判断顺序和结果时效
    req.sequence = raw.sequence; // 保留相机帧号，便于对照图像
    if (raw.direct_rgb.has_value()) {
        req.direct_frame = raw.direct_rgb; // 直接从共享内存槽预处理，跳过中间 900 KiB 拷贝
    } else {
        req.image = raw.image; // 共享指针让后台仍可读到该帧，不复制像素
    }
    req.verify_metadata = false; // 内存帧不走磁盘帧文件的元数据核验
    if (worker_->submit(std::move(req))) { // 尝试交给后台邮箱，不等 TPU 完成
        last_submit_stamp_ = submit_stamp; // 只记下确实被邮箱接收的帧
        return true; // 邮箱接收成功，结果在后续轮询中读取
    }
    return false; // 本拍没投进去，后续可以继续提交新帧
}

VisionPoll VisionObsInstance::PollCompleted(uint64_t local_now_us, std::optional<uint64_t> fc_frame_us,
                                            VisionObservation& out, std::string& error) {
    if (!config_.enabled || !worker_) { // 无后台工作器时没有可取的结果
        return VisionPoll::Disabled; // 不刷新输出对象
    }
    const auto stats = worker_->stats(); // 短暂取统计锁；后台致命故障可能没有对应的结果帧
    if (stats.fatal > 0) { // 不把工作器故障当成普通的暂时无结果
        error = "vision worker fatal error: " + stats.fatal_error; // 把后台的具体报错交给调用方
        return VisionPoll::Error; // 出错时不刷新观测
    }

    const bool has_sync = fc_frame_us.has_value() && *fc_frame_us > 0; // 同步时间缺失时用本机时间轮询
    if (has_sync) { // 仅轮询没有投帧的一拍也可能收到同步
        time_synced_mode_ = true; // 记录当前会话已见过飞控时间
    }
    const uint64_t current_stamp = has_sync ? *fc_frame_us : local_now_us; // 选择本拍用于判断结果年龄的时钟
    const uint64_t poll_clock = current_stamp >= last_submit_stamp_ ? current_stamp : last_submit_stamp_; // 防止递增补偿后的帧被误判为来自未来
    auto res = worker_->poll(poll_clock, config_.timeout_us); // 仅尝试取已完成且未过期的结果
    if (!res) { // 后台可能还在算，也可能已丢弃过期结果
        const auto after_stats = worker_->stats(); // 再查一次，捕捉轮询期间发生的致命故障
        if (after_stats.fatal > 0) { // 这不是等待下一拍就能恢复的空结果
            error = "vision worker fatal error: " + after_stats.fatal_error; // 返回工作器自己的失败原因
            return VisionPoll::Error; // 与正常空闲区分
        }
        return VisionPoll::Idle; // 本拍无新结果，不改上次观测
    }
    if (!res->error.empty()) { // 后台处理完这一帧，但没有成功
        if (res->error == "camera_frame_torn") { // 共享槽被相机追平覆盖属于瞬态竞争，跳过该帧不触发故障停机
            completed_count_.store(worker_->stats().completed, std::memory_order_relaxed);
            return VisionPoll::Idle;
        }
        error = "vision inference error: " + res->error; // 保留该帧失败原因
        return VisionPoll::Error; // 不用错误帧覆盖输出
    }

    out = VisionObservation{}; // 每帧从默认值开始，无目标时不带出上一帧的三维位置
    out.sequence = res->sequence; // 使用结果对应的源图序号，不用本拍的帧号
    out.stamp_us = res->stamp; // 保留当时的投递时间，不用推理结束时间替换
    out.time_synced = time_synced_mode_; // 输出当前会话的同步锁存状态
    out.frame_valid = res->frame_valid; // 输入是否合法和检测到目标是两件事
    out.image_width = config_.worker.width; // 像素坐标所用原图宽度
    out.image_height = config_.worker.height; // 像素坐标所用原图高度
    out.detection_count = res->detections.size(); // 包含未被选中做三维解算的二维候选
    out.candidates.reserve(res->detections.size()); // 一次留够叠画全部候选的空间
    for (const auto& det : res->detections) { // 上位机需要每个候选的类别和原图角点
        VisionCandidate item{}; // 每个框有独立的标签、分数和四角
        item.class_id = det.class_id; // 原样保留模型类别编号
        item.color_id = det.color_id; // 原样保留模型颜色编号
        item.size = det.size; // 小板或大板，对应不同的实物尺寸
        item.score = static_cast<double>(det.score); // 给观测接口保存置信度 [0, 1]
        const auto ordered = nano_armor_vision::armorPlateCornersInProjectOrder(det); // 固定为左下、左上、右上、右下
        for (std::size_t k = 0; k < 4; ++k) { // 四个角点都保留为原图像素坐标
            item.corners_px[k] = Eigen::Vector2d(ordered[k].x, ordered[k].y); // 像素 X 向右、Y 向下
        }
        out.candidates.push_back(item); // 二维检测框不依赖它能否解出三维位置
    }
    out.compute_ms = res->compute_ms; // 取这帧后台报告的耗时，ms
    out.used_roi_model = res->used_roi_model; // 记录本帧走全图搜索模型还是锁定态小 ROI 模型
    out.roi_rect = {res->roi_rect.x, res->roi_rect.y, res->roi_rect.width, res->roi_rect.height};
#ifdef NANO_ARMOR_VISION_HAS_PNP
    // PnP 把已知实物宽高的四角与照片里变形的四角对上，靠近大远小和斜看变梯形反推位置。
    out.pnp_ms = res->pnp_ms; // 单独报告这帧选板、求位置的用时，ms
    if (res->pose.pnp_valid) { // 只有通过库内检查的解才有可用的三维位置
        out.pnp_valid = true; // 通知下游本帧可读三维坐标
        out.class_id = res->pose.selected_class_id; // 选中的类别不一定来自列表的第一个框
        out.color_id = res->pose.selected_color_id; // 对应同一块已选装甲板
        out.score = res->pose.selected_score; // 对应选中框的检测置信度
        out.reprojection_error_px = res->pose.pnp.reprojection_error_px; // 把估计的板画回原图，量四角偏移的均方根，px
        out.corners_px = res->pose.pnp.corners; // 用于解算这块板的四个原图角点，px
        out.camera_rdf_m = res->pose.pnp.position_camera_m; // 相对光心：右、下、前，m；Z 是向前的深度
        out.body_flu_m = res->pose.position_body_m; // 库已用相机到机体的旋转和安装偏移换算为前、左、上，m
    }
#endif
    completed_count_.store(worker_->stats().completed, std::memory_order_relaxed); // 快照是累计完成数，可能含已被更新帧替代的结果
    return VisionPoll::Updated; // 一帧结果到齐，即使没有检测到目标也算更新
}

bool VisionObsInstance::ReadyForSubmit() const {
    return config_.enabled && worker_ && worker_->readyForSubmit();
}

int VisionObsInstance::InflightCount() const {
    return (config_.enabled && worker_) ? worker_->inflightCount() : 0;
}

bool VisionObsInstance::WaitForCompleted(uint64_t timeout_us) {
    if (!config_.enabled || !worker_) {
        return false;
    }
    return worker_->waitForCompleted(timeout_us);
}

void VisionObsInstance::WakeWaiters() {
    if (worker_) {
        worker_->wakeWaiters();
    }
}

/* ===================== 周期取帧与资源回收 ===================== */

VisionPoll VisionObsInstance::Task(uint64_t local_now_us, std::optional<uint64_t> fc_frame_us,
                                   VisionObservation& out, std::string& error) {
    if (!config_.enabled || !worker_) { // 停用时既不取帧也不查后台
        return VisionPoll::Disabled; // 留给调用方区分停用和空闲
    }
    if (!external_camera_ && camera_) { // 外部供帧时跳过相机，直接回收后台结果
        CameraRawFrame raw{}; // 每次只接收本拍新到的一帧
        const auto cam_state = camera_->Task(local_now_us, raw, error); // 从内部相机试取一帧
        if (cam_state == CameraPoll::Error) { // 读相机失败，不是暂时没出帧
            return VisionPoll::Error; // 沿用相机填入的错误原因
        }
        if (cam_state == CameraPoll::Frame && raw.image) { // 只有到达完整共享帧才尝试投递
            (void)SubmitExternalFrame(raw, fc_frame_us); // 本拍投不进时不等，继续取后台已完成的帧
        }
    }
    return PollCompleted(local_now_us, fc_frame_us, out, error); // 不要求先提交新帧也能取走之前算完的结果
}

uint64_t VisionObsInstance::CompletedCount() const {
    return completed_count_.load(std::memory_order_relaxed); // 只读原子计数快照，不读取工作器的其他状态
}

void VisionObsInstance::DeInit() {
    if (worker_) {
        worker_->wakeWaiters(); // 先唤醒可能阻塞在完成等待中的线程
    }
    worker_.reset(); // 先结束处理链，让后台释放仍在用的共享帧
    if (!external_camera_ && camera_) { // 外部相机不归该模块管理
        camera_->DeInit(); // 只关闭内部取帧链路
    }
}

#else

/* ===================== 无视觉构建的兼容入口 ===================== */

VisionObsInstance::VisionObsInstance(std::unique_ptr<CameraDevice>) {} // 不保留相机或创建工作器
VisionObsInstance::~VisionObsInstance() = default; // 无视觉资源需要回收

bool VisionObsInstance::Init(const Vision_Init_Config_s& config, std::string& error, bool) {
    config_ = config; // 保存启用开关，检查它与构建选项是否相容
    if (config_.enabled) { // 当前程序没有编入视觉处理链
        error = "vision is enabled in config, but drone-onboard was built with ONBOARD_WITH_VISION=OFF"; // 说明需要哪项构建能力
        return false; // 显式请求视觉时直接报告配置不匹配
    }
    return true; // 关闭视觉时定位可以正常初始化
}

VisionPoll VisionObsInstance::Task(uint64_t, std::optional<uint64_t>, VisionObservation&, std::string&) {
    return VisionPoll::Disabled; // 没有后台处理任务，不填充输出
}

uint64_t VisionObsInstance::CompletedCount() const {
    return 0; // 无视觉构建不会处理任何帧
}

void VisionObsInstance::DeInit() {} // 保留统一生命周期接口，不涉及视觉资源释放

#endif

}  // namespace onboard
