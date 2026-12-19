/**
 * @file main.cpp
 * @brief 解析启动参数，选择配置体检、视觉离线自检、视觉联调或实机多任务运行。
 * @note 这里相当于步兵工程的 main.c 加 freertos.c 入口；板端 Linux 线程负责运行各任务。
 */
#include "app/onboard_app.hpp" // 主控配置、任务和视觉接口。
#include "platform.h" // 单调时钟与毫秒等待。

#include <nlohmann/json.hpp> // JSON 配置及状态数据所用的类型。

#include <algorithm> // 把频率和等待时间夹在有效范围内。
#include <atomic> // 视觉联调线程共用停止与故障开关。
#include <cmath> // 检查频率为有限数，再将周期四舍五入为整数 us。
#include <csignal> // 接收 Ctrl+C、服务停止、管道断开等 Linux 信号。
#include <iostream> // stdout 给上位机读 JSONL，stderr 给人看错误。
#include <mutex> // 不让多路视觉输出把同一行 JSON 打散。
#include <stdexcept> // 接住配置或初始化抛出的标准异常。
#include <string_view> // 查命令行参数时不为每个参数另复制字符串。
#include <unistd.h> // Linux 标准输入的文件描述符。
#include <vector> // 保存待测试图片或 ToF 设备列表。

namespace { // 本文件的运行模式和小工具不对其他文件暴露。

/* ===================== 信号退出标志 ===================== */

volatile std::sig_atomic_t running = 1; // 1 表示继续运行，0 表示收到退出请求。

/** @brief 像急停 EXTI 的回调一样，只通知主循环停下，不在回调里清硬件。 */
void stop(int) {
    running = 0; // 主循环看到 0 后自行退出并回收设备。
}

/* ===================== 视觉频率与离线自检 ===================== */

#ifdef ONBOARD_WITH_VISION // 下面的频率转换只供视觉联调使用。
/** @brief 将每秒处理帧数换成调度周期，单位 us。 */
uint64_t rateToPeriodUs(double hz, uint64_t fallback_us) {
    if (!std::isfinite(hz) || hz <= 0.05) { // 非法或过低的频率不用来做除法。
        return fallback_us; // 由使用方决定默认周期。
    }
    return static_cast<uint64_t>(std::llround(1000000.0 / std::clamp(hz, 0.2, 200.0))); // 一秒有一百万 us，先把频率限制在 0.2～200 Hz。
}
#endif // ONBOARD_WITH_VISION

/** @brief 逐张送入指定的 P6 PPM，离线检查 NPU 及可选 AprilTag，不接飞控或相机。 */
int runVisionSelfTest(onboard::Onboard_Init_Config_s& config,
                      const std::vector<std::filesystem::path>& images) {
    using namespace onboard; // 直接使用主控的帧、设备和日志类型。
#ifdef ONBOARD_WITH_VISION // 有视觉依赖时才实际处理图像。
    config.vision.enabled = true; // 显式自检时即使配置默认关闭，也初始化 NPU 检测。
    config.vision.timeout_us = 5000000; // 自检只接受帧龄不超过 5 秒的结果。

    VisionObsInstance vision; // 负责接收离线图并运行 NPU 后台任务。
    std::string error; // 接收初始化或推理返回的异常说明。
    if (!vision.Init(config.vision, error, /*external_camera=*/true)) { // 图片由入口提供，不由模块自行打开相机。
        std::cerr << "onboard vision self-test init failed: " << error << '\n'; // 先查模型、库路径和标定是否可用。
        return 2; // 视觉设备初始化失败。
    }

    AprilTagObsInstance apriltag; // 标签检测器复用同一张离线图。
    if (config.apriltag.enabled && !apriltag.Init(config.apriltag, error)) { // 配置启用时才加载标签检测器。
        vision.DeInit(); // 标签初始化失败时归还已经启动的 NPU。
        std::cerr << "onboard apriltag self-test init failed: " << error << '\n'; // 提示检查标签和相机标定参数。
        return 2; // 不继续处理图片。
    }

    for (std::size_t idx = 0; idx < images.size() && running; ++idx) { // 按命令行的顺序一张一张自检，可用 Ctrl+C 停止。
        auto parsed = nano_armor_vision::readPpm(images[idx].string()); // 从 P6 文件读出宽、高和 RGB 像素。
        if (!parsed) { // 文件打不开，或内容不是有效 P6。
            apriltag.DeInit(); // 即使标签没启用，也可统一清理。
            vision.DeInit(); // 关闭 NPU 后台工作。
            std::cerr << "onboard vision self-test invalid PPM: " << images[idx].string() << '\n'; // 列出出问题的具体图片。
            return 2; // 停在第一张坏图，避免把失败和后续结果混在一起。
        }
        CameraRawFrame raw{}; // 包装成与实机相机一致的帧类型。
        raw.local_time_us = monotonic_us(); // 此处用本次自检的本机时间，单位 us。
        raw.sequence = parsed->frame_seq ? parsed->frame_seq : (idx + 1); // 文件没写编号时按输入顺序从 1 编号。
        raw.image = std::make_shared<const nano_armor_vision::PpmImage>(std::move(*parsed)); // 移入像素缓冲，两个检测器共用一份只读图。

        if (!vision.SubmitExternalFrame(raw, std::nullopt)) { // 发给 NPU 后台，不提供飞控时钟。
            apriltag.DeInit(); // 不留下已初始化的标签检测器。
            vision.DeInit(); // 归还已打开的视觉资源。
            std::cerr << "onboard vision self-test submit rejected\n"; // 帧未被后台接收。
            return 2; // 不等待一个没有排进去的结果。
        }

        if (config.apriltag.enabled) { // 标签检测在当前线程处理，可与后台 NPU 同时跑。
            AprilTagObservation tag_obs{}; // 接收本帧标签观测。
            std::string tag_err; // 标签处理接口用它返回错误说明。
            if (apriltag.ProcessFrame(*raw.image, raw.sequence, raw.local_time_us, false, // 离线不处于飞行状态。
                                      ImuTiltSnapshot{}, tag_obs, tag_err)) { // 没接飞控，用默认的空 IMU 快照。
                std::cout << FormatAprilTagJsonLine(tag_obs); // 有可发布的观测才输出一行 JSON。
            }
        }

        bool got_result = false; // 区分收到处理结果与等待超时。
        const uint64_t deadline = monotonic_us() + 10000000ULL; // 主线程最多等候 10 秒。
        while (running && monotonic_us() < deadline) { // 收到退出请求或超时就结束等待。
            VisionObservation obs{}; // 放当前 NPU 已完成的观测。
            const auto state = vision.PollCompleted(monotonic_us(), std::nullopt, obs, error); // 自检只使用本机时钟。
            if (state == VisionPoll::Error) { // 后台反馈推理或处理错误。
                apriltag.DeInit(); // 清理本次同时启动的标签模块。
                vision.DeInit(); // 停止 NPU 工作线程。
                std::cerr << "onboard vision self-test error: " << error << '\n'; // 保留具体的错误原因。
                return 2; // 自检失败。
            }
            if (state == VisionPoll::Updated) { // 后台已交回本张图的检测结果。
                std::cout << FormatVisionJsonLine(obs, false); // 打印结果，false 表示此处不在飞行。
                got_result = true; // 允许处理下一张图。
                break; // 本图已经有输出，不再轮询。
            }
            sleep_ms(1); // 让出 1 ms，不在 Linux 上忙等。
        }
        if (!got_result) { // 等待结束但没有拿到结果。
            apriltag.DeInit(); // 先归还标签资源。
            vision.DeInit(); // 再停止 NPU 路径。
            std::cerr << "onboard vision self-test timed out\n"; // 用这条提示报告未等到结果。
            return 2; // 退出而不是把后续图片混进未结束的自检。
        }
    }

    apriltag.DeInit(); // 输入图处理结束，归还标签模块资源。
    vision.DeInit(); // 回收 NPU 与后台线程。
    return 0; // 自检流程未报告故障。
#else // 无视觉版保留命令入口，给出如何启用的提示。
    (void)config; // 这个构建不读取视觉配置。
    (void)images; // 也不尝试读取图片。
    std::cerr << "onboard vision self-test requires ONBOARD_WITH_VISION=ON build\n"; // 需要重新构建带视觉依赖的程序。
    return 2; // 当前二进制不支持自检。
#endif // ONBOARD_WITH_VISION
}

/* ===================== 不接飞控的视觉联调 ===================== */

/** @brief 独立拉取相机帧，启动 NPU 和可选标签线程，从标准输入接收调度指令。 */
int runVisionLive(onboard::Onboard_Init_Config_s& config) {
    using namespace onboard; // 复用实机的相机、任务和视觉组件。
#ifdef ONBOARD_WITH_VISION // 有视觉库才启动联调。
    config.vision.enabled = true; // 选中联调模式就启用 NPU。
    if (config.camera.frame_path.empty()) { // 没有指定统一的帧源。
        config.camera.frame_path = !config.vision.camera.frame_path.empty() // 兼容模块里已有的帧路径。
                                       ? config.vision.camera.frame_path // 先用现有配置。
                                       : std::filesystem::path("shm:///drone_camera_ring"); // 都没填才用默认共享内存。
    }
    if (config.camera.poll_interval_us == 0) { // 没给有效的取图间隔。
        config.camera.poll_interval_us = 6000; // 至少隔 6 ms 查一遍，避免空转。
    }

    auto camera = MakeCameraDevice(); // 取同一个统一相机入口，后续按路径选择实现。
    std::string error; // 接收相机或检测器的初始化错误。
    if (!camera->Init(config.camera, error)) { // 相机配置不合法时，不启动检测线程。
        std::cerr << "onboard vision live camera init failed: " << error << '\n'; // 输出失败原因。
        return 2; // 联调启动失败。
    }
    VisionObsInstance vision; // NPU 路负责彩图检测。
    if (!vision.Init(config.vision, error, /*external_camera=*/true)) { // 从共享相机任务收图，不自己拿相机。
        camera->DeInit(); // NPU 不可用时回收已经打开的帧源。
        std::cerr << "onboard vision live init failed: " << error << '\n'; // 保留模型或运行库报错。
        return 2; // 不进入联调循环。
    }
    AprilTagObsInstance apriltag; // 标签路从同一个相机主题拿图。
    if (config.apriltag.enabled && !apriltag.Init(config.apriltag, error)) { // 只有配置启用才初始化这个检测器。
        vision.DeInit(); // 按相反顺序归还已经启动的资源：先 NPU。
        camera->DeInit(); // 再关闭帧源。
        std::cerr << "onboard apriltag live init failed: " << error << '\n'; // 打印标签初始化原因。
        return 2; // 不让设备半初始化后继续跑。
    }

    VisionResourceController resource_ctrl; // 集中管理两路的开关、限频和 Linux nice。
    const VisionResourceAllocation init_alloc = // 先确定联调起步时采用哪套调度分配。
        config.has_vision_resource // JSON 里是否给了专门的资源配置段。
            ? config.vision_resource // 有就优先采用配置。
            : MakeDefaultVisionAllocation(config.vision.enabled, config.apriltag.enabled, // 否则按启用的检测器给默认分配。
                                          config.apriltag.pre_takeoff_hz); // 不接飞控，使用起飞前的标签频率。
    resource_ctrl.Init(init_alloc, config.vision.enabled, config.apriltag.enabled, // 初始化调度器，并知道哪些检测器在启动时可用。
                       config.has_vision_resource ? "config" : "default"); // 快照中也标明配置来源。

    std::cerr << "onboard: vision-live ready (frame=" << config.camera.frame_path.string() // 终端先显示实际读哪个帧源。
              << ", apriltag=" << (config.apriltag.enabled ? "on" : "off") // 也显示标签检测器是否可用。
              << ", preset=" << VisionPresetToString(init_alloc.preset) << ")\n"; // 方便确认套用了哪个分配预设。

    LatestTopic<CameraRawFrame> camera_topic; // 像长度为 1 的覆盖式队列，两路识别都找最新图。
    std::atomic<bool> live_active{true}; // 采图与识别线程共用的运行开关。
    std::atomic<bool> fatal_fault{false}; // 不可恢复的视觉错误让主循环退出。
    std::mutex io_mutex; // 两路结果及调度快照逐行输出，不相互插字。
    std::string fatal_msg; // 保存退出时要打印的错误详情。

    auto emit_line = [&](const std::string& line) { // 线程统一走这个出口发一整行 JSON。
        std::lock_guard<std::mutex> lock(io_mutex); // 本行写完前其他线程先等一下。
        std::cout << line; // stdout 留给上位机采集。
        std::cout.flush(); // 立即送出，避免管道缓冲把状态攒住。
    };

    emit_line(FormatVisionResourceJsonLine(resource_ctrl.Snapshot())); // 上位机启动后可立即读到当前分配，不用先发一条命令。

    uint64_t armor_seq = 0; // NPU 线程已读到的主题版本，和标签分开追踪。
    uint64_t tag_seq = 0; // 标签线程已读到的主题版本。
    uint64_t last_armor_submit_us = 0; // 上次成功交给 NPU 的时间，单位 us；0 为尚未提交。
    const bool direct_rgb_pull = camera && camera->SupportsDirectRgbPull(); // 共享内存源由 NPU 线程按需零拷贝直读。

    PeriodicTask cam_task; // 采图线程，只负责搬帧到主题。
    PeriodicTask armor_task; // NPU 检测线程，喂图并收回结果。
    PeriodicTask tag_task; // 标签线程，配置关闭时不启动。

    (void)cam_task.Start( // 建立联调模式专用的相机线程。
        RtosTaskConfig::MakeNormal("CamLiveCap", std::max<uint64_t>(2000ULL, config.camera.poll_interval_us), 0), // 普通 Linux 调度，取图周期至少 2 ms。
        [&]() -> bool { // 每次到点做一次取图。
            if (!live_active.load(std::memory_order_acquire) || !running) { // 总开关或急停标志都能让任务收工。
                return false; // 告诉任务包装层不再调用此回调。
            }
            const auto alloc = resource_ctrl.Allocation(); // 每轮重新看资源配置，运行中切换立即生效。
            const bool want_rgb = !direct_rgb_pull && config.vision.enabled && alloc.armor_enabled; // 支持零拷贝直读时采集线程跳过 RGB。
            const bool want_gray = config.apriltag.enabled && alloc.apriltag_enabled; // 标签开着才搬硬件灰度。
            if (!want_rgb && !want_gray) { // 两路都暂停时没有消费者。
                return true; // 本轮跳过，保留线程以便热恢复。
            }
            CameraRawFrame raw{}; // 容纳本次取回的图像引用和帧信息。
            std::string cam_err; // 相机接口可在这里返回诊断。
            camera->SetReadMask(want_rgb, want_gray); // 共享内存只拷上面需要的像素。
            const auto st = camera->Task(monotonic_us(), raw, cam_err); // 按本地时间查一次新图。
            if (st == CameraPoll::Frame && raw.image) { // 至少要获得可用的图像对象才发布。
                camera_topic.Publish(std::move(raw), raw.local_time_us); // 覆盖旧主题值并唤醒等图的线程。
            }
            return true; // 继续下一轮定时取图。
        }); // 相机线程回调结束。

    (void)armor_task.Start( // 建立 NPU 输入和结果处理线程。
        RtosTaskConfig::MakeNormal("ArmorNpuLive", 0, init_alloc.armor_nice), // 周期为 0，由回调等待新帧并自行限频。
        [&]() -> bool { // 一次回调先收结果，再按需提交下一帧。
            if (!live_active.load(std::memory_order_acquire) || !running) { // 收到退出或故障请求。
                return false; // 让线程结束，不再向 NPU 喂图。
            }
            const auto alloc = resource_ctrl.Allocation(); // 每轮读取最新的开关和算力分配。
            armor_task.SetNice(alloc.armor_nice); // 让 Linux 应用热更新后的调度权重。

            auto drain_completed = [&]() -> bool { // 收取当前已经算完的帧，不阻塞等待尚未完成的帧。
                for (int round = 0; round < 4; ++round) { // 单次最多回收四个结果，避免一直卡在收结果这里。
                    VisionObservation obs{}; // 接收一份已完成观测。
                    std::string vis_err; // 区分普通暂时故障和致命错误。
                    const auto st = vision.PollCompleted(monotonic_us(), std::nullopt, obs, vis_err); // 不接飞控，无需转换时间轴。
                    if (st == VisionPoll::Error) { // 先检查 NPU 返回的诊断文本。
                        if (vis_err.find("fatal") != std::string::npos || // 出现 fatal 表示继续工作不可靠。
                            vis_err.find("inference error") != std::string::npos) { // 推理出错也停止联调。
                            { // 把消息写入限制在下面的锁作用域中。
                                std::lock_guard<std::mutex> lock(io_mutex); // 先完整保存故障说明。
                                fatal_msg = vis_err; // 等主线程收完工作线程后再打印。
                            }
                            fatal_fault.store(true, std::memory_order_release); // 通知主线程退出并收尾。
                            live_active.store(false, std::memory_order_release); // 也通知采图和标签线程停止。
                            camera_topic.WakeAll(); // 叫醒睡在主题上的线程，让它们尽快看到停止标志。
                            vision.WakeWaiters();
                            return false; // 当前回调也不再提交新图。
                        }
                        break; // 其他错误先结束本次回收，不宣告全局故障。
                    }
                    if (st == VisionPoll::Updated) { // 已取到一份新结果。
                        emit_line(FormatVisionJsonLine(obs, false)); // 打印 NPU 观测，此处不处于飞行。
                        continue; // 可能还有别的帧已完成，继续取。
                    }
                    break; // 暂无结果，先去处理新图。
                }
                return true; // 不存在需要结束任务的错误。
            };

            if (!drain_completed()) { // 先腾出已经完成的后台槽位。
                return false; // 发生致命错误就退出线程。
            }

            if (!alloc.armor_enabled) { // 资源命令暂停 NPU 时仍要收在途结果。
                armor_seq = camera_topic.Sequence(); // 暂停期间略过已有帧，恢复时只接新图。
                if (vision.InflightCount() > 0) {
                    (void)vision.WaitForCompleted(20000);
                } else {
                    sleep_ms(20);
                }
                return true; // 等后续热命令重新打开。
            }

            if (!vision.ReadyForSubmit()) { // 无空闲槽时直接等 NPU 完成事件唤醒，不提前拷贝排队。
                (void)vision.WaitForCompleted(20000);
                return drain_completed();
            }

            const uint64_t min_interval_us = // 将最大检测帧率换成两次提交至少相隔多久。
                alloc.armor_max_hz > 0.0 ? rateToPeriodUs(alloc.armor_max_hz, 0) : 0ULL; // 0 表示不按时间限频。
            const uint64_t now_before = monotonic_us(); // 用单调时钟判断是否可以提交。
            if (min_interval_us > 0 && last_armor_submit_us != 0 && // 限频打开且已有一次成功提交。
                now_before < last_armor_submit_us + min_interval_us) { // 本帧还没到允许提交的时间。
                const uint64_t rem_us = (last_armor_submit_us + min_interval_us) - now_before; // 算出离下次提交还有多少 us。
                const uint64_t wait_us = std::clamp<uint64_t>(rem_us, 1000ULL, 20000ULL);
                if (vision.InflightCount() > 0) {
                    (void)vision.WaitForCompleted(wait_us);
                    return drain_completed();
                }
                sleep_ms(static_cast<uint32_t>(std::max<uint64_t>(1ULL, wait_us / 1000ULL))); // 让出 CPU，不空转等限频结束。
                return true; // 下一轮再判断能不能提交。
            }

            CameraRawFrame raw{}; // 取一份最新图的只读引用。
            if (direct_rgb_pull) {
                std::string cam_err;
                const auto pull = camera->PullLatestRgb(monotonic_us(), raw, cam_err);
                if (pull == CameraPoll::Frame &&
                    (raw.direct_rgb.has_value() || (raw.image && !raw.image->rgb.empty()))) {
                    if (vision.SubmitExternalFrame(raw, std::nullopt)) {
                        last_armor_submit_us = monotonic_us();
                    }
                } else if (vision.InflightCount() > 0) {
                    (void)vision.WaitForCompleted(1000);
                } else {
                    sleep_ms(1);
                }
            } else {
                if (camera_topic.WaitForNewer(armor_seq, raw, 5000, live_active) && // 等比自己上次更新的主题版本，最多 5 ms。
                    raw.image && !raw.image->rgb.empty()) { // 只有真正带彩色像素的图才能交给 NPU。
                    if (vision.SubmitExternalFrame(raw, std::nullopt)) { // 后台有空位才接收，不堆积老图。
                        last_armor_submit_us = monotonic_us(); // 从真正接收的时刻算下一次限频间隔。
                    }
                }
            }
            return drain_completed(); // 走前再收一次可能已经算完的帧。
        }); // NPU 回调结束。

    if (config.apriltag.enabled) { // 配置启用标签，才为它创建线程。
        const uint64_t init_period = !init_alloc.apriltag_enabled // 初始调度可能先暂停该线程。
                                         ? 50000ULL // 暂停时每 50 ms 看一次是否恢复。
                                         : (init_alloc.apriltag_max_hz > 0.0 // 运行时看是否有最大帧率。
                                                ? rateToPeriodUs(init_alloc.apriltag_max_hz, 100000) // 限频时用配置周期，转换失败回退 100 ms。
                                                : 0ULL); // 0 表示有新图时唤醒，不固定周期。
        (void)tag_task.Start( // 标签检测和 NPU 分开，互不等待对方跑完。
            RtosTaskConfig::MakeNormal("AprilTagLive", init_period, init_alloc.apriltag_nice), // 普通 Linux 线程，可热改周期和 nice。
            [&]() -> bool { // 每轮最多在最新一张图上做检测。
                if (!live_active.load(std::memory_order_acquire) || !running) { // 收到退出或故障请求。
                    return false; // 让标签线程结束。
                }
                const auto alloc = resource_ctrl.Allocation(); // 应用运行时改过的调度参数。
                tag_task.SetNice(alloc.apriltag_nice); // nice 数值越大，普通线程越让出 CPU。

                if (!alloc.apriltag_enabled) { // 暂停检测，但不销毁线程。
                    tag_task.SetPeriodUs(50000); // 每 50 ms 再查是否重新启用。
                    tag_seq = camera_topic.Sequence(); // 略过暂停时已经存在的图。
                    return true; // 回到周期等待。
                }

                CameraRawFrame raw{}; // 持有本轮图像的只读引用。
                if (alloc.apriltag_max_hz <= 0.0) { // 不限频时，有新图就跑。
                    tag_task.SetPeriodUs(0); // 不需要任务包装层额外等一个周期。
                    if (!camera_topic.WaitForNewer(tag_seq, raw, 15000, live_active) || !raw.image) { // 最多等 15 ms，等不到图就先返回。
                        return true; // 下轮继续等图，不退出线程。
                    }
                } else { // 限频时按定时任务运行。
                    tag_task.SetPeriodUs(rateToPeriodUs(alloc.apriltag_max_hz, 100000)); // 用本轮的频率重新计算周期。
                    if (!camera_topic.ReadIfNewer(tag_seq, raw) || !raw.image) { // 点到就查最新，不额外等。
                        return true; // 跳过没有新图的一轮。
                    }
                }

                AprilTagObservation tag_obs{}; // 接收标签检测和位姿观测。
                std::string tag_err; // 供标签处理器填写诊断。
                if (apriltag.ProcessFrame(*raw.image, raw.sequence, raw.local_time_us, false, // 保留相机帧号和时间，联调不进入飞行分支。
                                          ImuTiltSnapshot{}, tag_obs, tag_err, raw.gray.get())) { // 不带飞控姿态；有硬件灰度就直接用。
                    emit_line(FormatAprilTagJsonLine(tag_obs)); // 输出一整行标签结果供上位机显示。
                }
                return true; // 继续等待下一轮。
            }); // 标签任务回调结束。
    }

    StdinCommandPoller stdin_poller; // 运行中接收改开关、帧率和预设的命令。
    stdin_poller.Init(STDIN_FILENO, true); // 只接上位机等非终端的标准输入，不抢读键盘或飞控串口。

    while (running && !fatal_fault.load(std::memory_order_acquire)) { // 主线程处理热指令，直到退出或视觉故障。
        stdin_poller.Poll(resource_ctrl, [&](const VisionResourceSnapshot& snap) { // 命令应用后得到新的调度快照。
            emit_line(FormatVisionResourceJsonLine(snap)); // 回报实际已应用的设置。
            camera_topic.WakeAll(); // 唤醒等图线程，方便它们检查运行状态。
            vision.WakeWaiters();
        }); // 这一轮输入处理完。
        sleep_ms(10); // 不忙等标准输入，每 10 ms 查一次。
    }

    live_active.store(false, std::memory_order_release); // 先让三个线程都能看见联调结束。
    cam_task.RequestStop(); // 请求停止取图。
    armor_task.RequestStop(); // 请求停止喂 NPU。
    tag_task.RequestStop(); // 请求停止标签检测，没启动也可调用。
    camera_topic.WakeAll(); // 通知仍睡在主题条件变量上的线程。
    vision.WakeWaiters();
    cam_task.Join(); // 等相机线程停止使用映射。
    armor_task.Join(); // 等 NPU 调用方退出。
    tag_task.Join(); // 等标签线程交还检测器和图像引用。

    apriltag.DeInit(); // 没有线程再使用，归还标签检测器。
    vision.DeInit(); // 关闭 NPU 和后台工作资源。
    camera->DeInit(); // 最后解除相机的映射或释放文件图板。

    if (fatal_fault.load(std::memory_order_acquire)) { // 区分用户停止和运行故障。
        std::cerr << "onboard vision live error: " << fatal_msg << '\n'; // 等线程收尾后再报出保存的致命错误。
        return 2; // 通知调用脚本联调失败。
    }
    return 0; // 正常停止。
#else // 无视觉版只返回提示。
    (void)config; // 这个构建不使用视觉联调参数。
    std::cerr << "onboard vision live requires ONBOARD_WITH_VISION=ON build\n"; // 需要构建带视觉的程序。
    return 2; // 不启动任何视觉线程。
#endif // ONBOARD_WITH_VISION
}

}  // 结束本文件内的辅助函数。

/* ===================== 参数与运行入口 ===================== */

/** @brief 从左到右读取参数，先处理只需部分设备的模式，再进入实机任务。 */
int main(int argc, char** argv) {
    std::filesystem::path path; // 必须由 --config 指定启动配置。
    std::vector<std::filesystem::path> vision_test_images; // 可重复指定 --vision-self-test，每次添加一张图。
    bool check = false; // 上板前只校验配置和定位地图。
    bool stdout_log = false; // 是否用 stdout 覆盖实机日志路径。
    bool vision_live = false; // 是否只启动相机和视觉联调线程。
    for (int index = 1; index < argc; ++index) { // argv[0] 是程序名，从后面开始处理。
        const std::string_view argument(argv[index]); // 直接查看参数，不复制字符。
        if (argument == "--config" && index + 1 < argc) { // 配置选项后面要带文件名。
            path = argv[++index]; // 取走文件名，下一轮不把它当选项。
        } else if (argument == "--vision-self-test" && index + 1 < argc) { // 离线自检后面必须带一张 P6 PPM。
            vision_test_images.emplace_back(argv[++index]); // 可重复这个选项累加多张图。
        } else if (argument == "--vision-live") { // 不接飞控，仅测试实时视觉。
            vision_live = true; // 读完配置后走联调入口。
        } else if (argument == "--check-config") { // 只做上板前的文件体检。
            check = true; // 读完配置后不创建硬件设备。
        } else if (argument == "--stdout-log") { // 命令行可覆盖实机日志去向。
            stdout_log = true; // 启动实机任务前将日志设备设为标准输出。
        } else if (argument == "--help") { // 查看用法无需准备配置或硬件。
            std::cout << "drone-onboard --config FILE [--check-config] [--stdout-log] [--vision-live] [--vision-self-test IMAGE.ppm ...]\n"; // 打印可用选项。
            return 0; // 正常结束帮助模式。
        } else { // 不认识的选项，或前面要求的值没有提供。
            std::cerr << "Invalid option: " << argument << '\n'; // 告诉调用者哪一项没能识别。
            return 2; // 参数无效，不启动设备。
        }
    }
    if (path.empty()) { // 其余模式都必须先知道配置文件在哪。
        std::cerr << "--config is required\n"; // 明确指出必填选项。
        return 2; // 不猜默认场地、串口或传感器。
    }
    std::signal(SIGINT, stop); // Ctrl+C 像外部急停中断，只将全局运行标志置 0。
    std::signal(SIGTERM, stop); // 服务管理器要求停止时同样走收尾流程。
    std::signal(SIGPIPE, SIG_IGN); // 上位机关闭输出管道时不让 Linux 直接终止进程，保留清理设备的机会。
    try { // 文件、配置或设备相关异常统一转成可见报错。
        using namespace onboard; // 使用主控配置和各设备接口。
        auto config = LoadOnboardConfig(path); // 读取 JSON、整理路径并检查参数。
        if (check) { // 配置体检在打开硬件前完成。
            LocalizationInstance localization; // 单独建立定位模块检查地图与初值能否使用。
            localization.Init(config.localization); // 在这里也触发定位输入校验。
            return 0; // 完成配置体检。
        }
        if (!vision_test_images.empty()) { // 提供了图片就只跑离线视觉。
            return runVisionSelfTest(config, vision_test_images); // 不启动飞控、测距或实时相机任务。
        }
        if (vision_live) { // 只看实时图和视觉结果时走联调分支。
            return runVisionLive(config); // 独立启动相机、识别和热指令监听。
        }
        if (stdout_log) { // 实机日志可临时切到终端或上位机管道。
            config.log = "-"; // 日志模块把短横线解释为标准输出。
        }
        if (!config.sensors.empty()) {
            std::cerr << "onboard: no ToF hardware driver registered. Set \"sensors\": [] or integrate a ToF driver.\n";
            return 2;
        }
        std::vector<std::unique_ptr<TofDevice>> devices;
        OnboardInstance onboard(std::move(devices));
        std::string error; // 收集启动、运行或退出阶段的错误。
        auto result = TaskResult::Fault; // 初始化没走完也应按失败退出。
        try { // 运行中抛异常也要回到下面统一清理。
            if (onboard.OnboardInit(config, &running, error)) { // 搭好设备和任务，并把急停标志交给主控。
                std::cerr << "onboard: rtos tasks ready\n"; // 外设和模块已初始化，准备进入任务运行。
                result = onboard.RunRtos(error); // 像步兵工程启动调度器一样并行跑各任务，直至停止或故障。
            }
        } catch (const std::exception& exception) { // 捕获任务入口或初始化抛出的标准异常。
            error = exception.what(); // 保留错误，但不跳过反初始化。
        }
        const bool stopped = onboard.OnboardDeInit(error); // 无论前面成功还是失败，都兜底停任务、关闭外设并归还独占锁。
        if (!error.empty()) { // 某个阶段留下了可读诊断。
            std::cerr << "onboard: " << error << '\n'; // 让调用者看到具体错误。
        }
        return result == TaskResult::Finished && stopped ? 0 : 2; // 任务正常结束且设备收尾成功，才返回退出码 0。
    } catch (const std::exception& error) { // 例如 JSON 读取失败，尚未进入实机任务路径。
        std::cerr << "onboard: " << error.what() << '\n'; // 保留异常原因供定位。
        return 2; // 配置或启动失败。
    }
}
