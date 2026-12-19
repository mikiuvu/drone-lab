/**
 * @file bsp_camera.cpp
 * @brief 从共享内存或 P6 PPM 文件查找并读取新图像，不等下一帧到来。
 * @note 640×480 共 307,200 个像素。RGB888 的每个像素占红、绿、蓝 3 字节，
 *       全图 921,600 字节（900 KiB）。AprilTag 找黑白方格只需要亮度，
 *       相机 ISP 输出的 NV21 第一平面正好是每点 1 字节的亮度 Y，共 300 KiB，
 *       直接用这部分就省掉 CPU 对 307,200 个像素逐点做 RGB 加权换算。
 */
#include "bsp_camera.hpp" // 对外的帧类型和帧源接口。

#ifdef ONBOARD_WITH_VISION // 只有视觉构建才编译具体的帧源。

#include "bsp/camera_shm.h" // 与相机进程共用同一份共享内存结构和读写规则。

#include <array>      // 固定大小的文件头缓冲和六槽画板池。
#include <atomic>     // 读图线程可看到其他线程设置的两个格式开关。
#include <cctype>     // 从 PPM 文本头识别空白和十进制数字。
#include <cstdlib>    // C 标准库通用接口。
#include <cstring>    // 把提前读到的部分像素拷进图像。
#include <fcntl.h>    // 打开文件和共享对象时使用只读标志。
#include <mutex>      // 保护设备切换以及格式开关的转发。
#include <sys/mman.h> // 打开并映射 Linux 共享内存。
#include <sys/stat.h> // 查询文件是否换过以及共享区够不够大。
#include <unistd.h>   // 读取文件并关闭文件描述符。

namespace onboard { // 主控的相机输入接口和实现。
namespace { // 具体帧源只在本文件使用，由 MakeCameraDevice 统一创建。

/* ===================== P6 PPM 文件解析 ===================== */

/**
 * @brief 把 P6 PPM 文件读进可复用的图像缓冲。
 * @note P6 PPM 是不压缩的图片格式。文件先用纯文本写格式、宽高和最大颜色值，
 *       例如 "P6\n640 480\n255\n"，紧接着就是 900 KiB 的原始 RGB 字节。
 *       普通文件直接读进画板，不必为每一帧新建和撤销一块文件映射。
 * @param path 当前帧的 P6 PPM 文件路径。
 * @param out 装入尺寸、可选帧信息以及原始 RGB 字节的画板。
 * @return 读到完整图像时为 true。
 */
bool readPpmInto(const std::string& path, nano_armor_vision::PpmImage& out) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC); // 不修改源文件，也不把这个文件句柄传给新启动的程序。
    if (fd < 0) { // 文件暂不可读或已被移走。
        return false; // 交给上层决定是否需要报错。
    }

    std::array<char, 512> hdr{}; // 只用一小块栈缓冲看文件开头，可能顺带读到部分像素。
    ssize_t hdr_n = 0; // 已经读到缓冲中的实际字节数。
    while (hdr_n < static_cast<ssize_t>(hdr.size())) { // 系统调用可能没有一次填满，允许接着读。
        const ssize_t r = ::read(fd, hdr.data() + hdr_n, static_cast<std::size_t>(hdr.size() - hdr_n)); // 接着写到缓冲剩余部分。
        if (r <= 0) { // 读到文件末尾或遇到读取错误。
            break; // 不再补读文件头，接下来只检查已收到的字节。
        }
        hdr_n += r; // 把本次成功读到的字节计进去。
        if (hdr_n >= 32) { // 普通头只需十几个字节，已读到 32 字节就先解析。
            break; // 不为填满整个 512 字节缓冲额外读取。
        }
    }
    if (hdr_n < 11 || hdr[0] != 'P' || hdr[1] != '6') { // 检查最小长度和二进制 P6 标记。
        ::close(fd); // 即便格式不对也要归还文件句柄。
        return false; // 不是本接口能处理的 P6 图像。
    }

    for (ssize_t i = 2; i < hdr_n; ++i) { // 跳过 P6 标记，在已读入的整段内容中查找 #。
        if (hdr[static_cast<std::size_t>(i)] == '#') { // 可能是时间或帧号注释，也可能只是像素字节碰巧等于 #。
            ::close(fd); // 通用解析器从头打开文件，这个句柄不再用。
            auto fallback = nano_armor_vision::readPpm(path); // 让通用读取器区分注释和像素，并保留注释中的帧信息。
            if (!fallback) { // 通用读取器也没得到图像。
                return false; // 不交付不完整的输出。
            }
            out.width = fallback->width; // 保留像素列数。
            out.height = fallback->height; // 保留像素行数。
            out.timestamp_us = fallback->timestamp_us; // 文件注释含有时间时，保留原始 us 值。
            out.frame_seq = fallback->frame_seq; // 文件注释含有帧号时，保留它以便上层对齐。
            out.rgb = std::move(fallback->rgb); // 把现成的彩色缓冲接过来，不再逐字节复制。
            return true; // 通用解析路径已读完图。
        }
    }

    const char* cur = hdr.data() + 2; // 普通头从 P6 后开始依次读宽、高和最大颜色值。
    const char* end = hdr.data() + hdr_n; // 只访问系统调用确实读到的范围。
    auto skip_ws = [&]() { // 用来跳过文本数字之前的空格、换行等分隔字符。
        while (cur < end && std::isspace(static_cast<unsigned char>(*cur))) { // 先确认没越界，再按字节检查空白。
            ++cur; // 向后找数字的开头。
        }
    };
    auto parse_pos_int = [&](int& val) -> bool { // 读一个十进制正整数，光标停在它后面。
        skip_ws(); // 宽、高和最大颜色值之间可以用空格或换行分隔。
        if (cur >= end || !std::isdigit(static_cast<unsigned char>(*cur))) { // 每个字段都要至少读到一位数字。
            return false; // 文本头没读全，或此处不是普通数字。
        }
        int v = 0; // 从左到右累计十进制值。
        while (cur < end && std::isdigit(static_cast<unsigned char>(*cur))) { // 只吃当前字段里的连续数字。
            v = v * 10 + (*cur - '0'); // 比如读到 64 后再读到 0，就得到 640。
            ++cur; // 下一个字符可能是下一位数字，也可能是分隔符。
        }
        val = v; // 把这个字段写回给宽、高或最大值。
        return v > 0; // 0 不能作为宽、高或最大颜色值。
    };

    int width = 0, height = 0, maxval = 0; // 宽和高以像素计；最大颜色值 255 表示每通道用 1 字节。
    if (!parse_pos_int(width) || !parse_pos_int(height) || !parse_pos_int(maxval) || // 普通头必须读出三个数字。
        maxval != 255 || cur >= end || !std::isspace(static_cast<unsigned char>(*cur))) { // 只直接处理 8 位通道且有像素分隔符的 P6。
        ::close(fd); // 通用读取器会重新打开文件。
        auto fallback = nano_armor_vision::readPpm(path); // 不按普通头猜其他写法，交给已有的读取器判断。
        if (!fallback) { // 两条读取路径都没能识别这张图。
            return false; // 不交付图像。
        }
        out = std::move(*fallback); // 转交完整图像及附带说明。
        return true; // 通用读取器已经读完，不用再补像素。
    }
    ++cur; // 只跳过最大值后的一个分隔字节，下一字节即使像空格也是像素。

    const std::size_t body_bytes = // 计算原始像素区需要的字节数。
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3U; // 像素点数乘以红、绿、蓝各 1 字节。
    out.width = width; // 一行的像素数供后续使用。
    out.height = height; // 图像的总行数供后续使用。
    out.timestamp_us = 0; // 普通头没有时间，上层会用本次轮询时间。
    out.frame_seq = 0; // 普通头没有编号，上层自行计数。
    out.rgb.resize(body_bytes); // 调整画板的有效长度，原有容量够用时不重新分配。

    const std::size_t already = static_cast<std::size_t>(end - cur); // 读文本头时顺带读入的像素字节。
    if (already > body_bytes) { // 如果读到的正文比宽高要求的还多，就不是期望的单帧。
        ::close(fd); // 停止读取并释放文件句柄。
        return false; // 不向像素缓冲拷入超过容量的内容。
    }
    if (already > 0) { // 文件短读有可能刚好只返回了文本头。
        std::memcpy(out.rgb.data(), cur, already); // 把跟着文本头一起读进来的像素放到画板开头。
    }
    std::size_t offset = already; // 之后从前面已经保存的字节后继续写。
    while (offset < body_bytes) { // 用实际读入长度判断图像是否已齐。
        const ssize_t n = ::read(fd, out.rgb.data() + offset, body_bytes - offset); // 剩余像素直接读进画板，不另建一份副本。
        if (n <= 0) { // 像素没读完就遇到文件末尾或系统读取错误。
            ::close(fd); // 半帧退出时也要关文件。
            return false; // 不把半帧交给识别线程。
        }
        offset += static_cast<std::size_t>(n); // 系统可能分几次给出全部字节，从实际进度继续。
    }
    ::close(fd); // 图已在自己的缓冲中，不再依赖文件句柄。
    return true; // 收齐宽高要求的全部像素。
}

/* ===================== 从 P6 PPM 文件取帧 ===================== */

/** @brief 按文件身份和修改时间查找新图，复用六块 RGB 画板。 */
class FileCameraDevice final : public CameraDevice {
public: // 通过统一的相机接口供主控调用。
    /** @brief 记住文件路径，并清除上一次使用留下的查帧状态。 */
    bool Init(const Camera_Init_Config_s& config, std::string& error) override {
        if (config.frame_path.empty()) { // 开启视觉但没有指定取图位置时，不能启动文件帧源。
            error = "camera frame_path must not be empty when vision is enabled"; // 报出缺少的配置项。
            return false; // 不让轮询一直尝试打开空路径。
        }
        config_ = config; // 保存路径和查新间隔。
        path_str_ = config_.frame_path.string(); // 提前转成 Linux 文件接口要用的字符串。
        last_poll_us_ = 0; // 首次轮询无需等待。
        last_sequence_ = 0; // 首张无编号图片将由本地从 1 开始计数。
        consecutive_parse_failures_ = 0; // 不把旧帧源的失败累计到这里。
        has_stamp_ = false; // 还没有成功读过任何文件版本。
        last_ino_ = 0; // 清掉上一次成功读取的文件编号。
        last_mtime_sec_ = 0; // 清掉旧修改时间的整秒部分。
        last_mtime_nsec_ = 0; // 清掉旧修改时间的纳秒部分。
        return true; // 允许生产者之后才写出第一张图。
    }

    /** @brief 只有磁盘上出现不同版本的图片时才读入像素。 */
    CameraPoll Task(uint64_t now_us, CameraRawFrame& frame, std::string& error) override {
        if (last_poll_us_ != 0 && now_us >= last_poll_us_ && // 初次或时间回退时直接查新。
            now_us - last_poll_us_ < config_.poll_interval_us) { // 正常情况下按配置限制检查频率。
            return CameraPoll::Idle; // 间隔还没到，不查询文件。
        }
        last_poll_us_ = now_us; // 记下本次检查时间，找不到文件也要限频。

        struct stat st{}; // 先查文件身份、大小和修改时间，不急着把整张图读进来。
        if (::stat(path_str_.c_str(), &st) != 0 || st.st_size <= 16) { // 文件尚未就绪，或小得不像预期的图像帧。
            return CameraPoll::Idle; // 下次轮询再查看。
        }
        if (has_stamp_ && st.st_ino == last_ino_ && // 先比较文件编号；相机用 rename 换文件时，路径相同但编号可能不同。
            st.st_mtim.tv_sec == last_mtime_sec_ && // 同一个文件也可能被更新，继续比较修改时间的秒数。
            st.st_mtim.tv_nsec == last_mtime_nsec_) { // 再看纳秒部分，才能找出一秒内的多张新图。
            return CameraPoll::Idle; // 仍是已读过的那张图。
        }

        std::shared_ptr<nano_armor_vision::PpmImage> target_buf; // 先找一块没人拿着的画板。
        for (auto& slot : pool_) { // 六个槽按需建立，不必开机一次分配六张大图。
            if (!slot) { // 这个槽还没准备过画板。
                slot = std::make_shared<nano_armor_vision::PpmImage>(); // 第一次使用才创建图像对象。
                target_buf = slot; // 本次使用新画板取图。
                break; // 找到一个就够了。
            }
            if (slot.use_count() == 1) { // 只剩池子持有，说明装甲板和 AprilTag 等消费者都放手了。
                target_buf = slot; // 直接在旧画板上装新图，不重新分配原有容量。
                break; // 不碰其他可能仍在使用的画板。
            }
        }
        if (!target_buf) { // 所有池内画板都还有消费者。
            target_buf = std::make_shared<nano_armor_vision::PpmImage>(); // 临时另借一块，不覆盖在用的图，也不用等消费者。
        }

        if (!readPpmInto(path_str_, *target_buf)) { // 文件可能正在切换，也可能真的不是有效 P6。
            if (++consecutive_parse_failures_ >= 3) { // 有短暂失败先重试，连续三次及以上才报错。
                error = "invalid P6 PPM camera frame: " + path_str_; // 带上路径，方便找到异常文件。
                return CameraPoll::Error; // 交给上层记录持续故障。
            }
            return CameraPoll::Idle; // 尚未到报错门限，保留上次成功的文件标记。
        }

        consecutive_parse_failures_ = 0; // 成功一次就重新计算连续失败次数。
        has_stamp_ = true; // 下次起可以用文件编号和时间判重。
        last_ino_ = st.st_ino; // 记住刚检查到的文件编号。
        last_mtime_sec_ = st.st_mtim.tv_sec; // 保存修改时间的秒部分。
        last_mtime_nsec_ = st.st_mtim.tv_nsec; // 保存修改时间的纳秒部分。
        ++last_sequence_; // 本地每成功交出一张图就计一次。

        frame.local_time_us = target_buf->timestamp_us ? target_buf->timestamp_us : now_us; // 首选文件内的 us 时间，没有就用当前轮询时间。
        frame.sequence = target_buf->frame_seq ? target_buf->frame_seq : last_sequence_; // 文件有编号则沿用，否则用本地递增编号。
        frame.image = std::move(target_buf); // 消费者共享这一份只读彩色画板。
        frame.gray.reset(); // P6 文件没有硬件灰度，清掉输出上一次可能带过来的灰度指针。
        return CameraPoll::Frame; // 可使用本次输出。
    }

    /** @brief 释放设备持有的画板，当其他消费者放手后才真正释放其内存。 */
    void DeInit() override {
        has_stamp_ = false; // 再次使用时不沿用旧文件身份。
        consecutive_parse_failures_ = 0; // 不把旧错误带进下一次启动。
        for (auto& slot : pool_) { // 归还所有池内图像，不会提前释放消费者还拿着的图。
            slot.reset(); // 这里只放掉池子自己的引用。
        }
    }

private: // 以下状态由轮询设备自己维护。
    Camera_Init_Config_s config_{}; ///< 取图路径与查询间隔。
    std::string path_str_{}; ///< 传给 Linux 文件接口的路径字符串。
    uint64_t last_poll_us_{0}; ///< 上次检查时间，单位 us；0 表示尚未检查。
    uint64_t last_sequence_{0}; ///< 本地成功取图次数，没有文件帧号时用它。
    unsigned consecutive_parse_failures_{0}; ///< 连续解析失败次数。
    bool has_stamp_{false}; ///< 是否有一次成功取图留下的文件身份。
    ino_t last_ino_{0}; ///< 上次成功读取时 Linux 给出的文件编号。
    time_t last_mtime_sec_{0}; ///< 上次文件修改时间的秒部分。
    long last_mtime_nsec_{0}; ///< 上次文件修改时间的纳秒部分。
    std::array<std::shared_ptr<nano_armor_vision::PpmImage>, 6> pool_{}; ///< 本进程的六块彩色画板，与共享区的四个槽无关。
};

/* ===================== 从 /dev/shm 取帧 ===================== */

/** @brief 只读查看相机发布的共享区，把需要的像素搬到主控自己的画板。 */
class ShmCameraDevice final : public CameraDevice {
public: // 和文件帧源共用操作入口。
    /** @brief 共享内存映射 RAII 托管体，确保后台直读完成前不会提前 munmap。 */
    struct ShmMapping {
        DroneCameraShmRing* ring{nullptr};
        ~ShmMapping() {
            if (ring) {
                ::munmap(ring, sizeof(DroneCameraShmRing));
            }
        }
    };

    /** @brief 对象离开时兜底解除映射。 */
    ~ShmCameraDevice() override {
        Detach(); // 设备已清理时也可安全调用。
    }

    /** @brief 整理共享对象名，初始化读端状态并尝试接入。 */
    bool Init(const Camera_Init_Config_s& config, std::string& error) override {
        const std::string path = config.frame_path.string(); // 先保留原配置，出错时也能显示原样。
        if (!drone_cam_shm_normalize_name(path.c_str(), shm_name_, sizeof(shm_name_))) { // 把 shm:// 写法转成 shm_open 接受的 /名称。
            error = "invalid camera shared memory name: " + path; // 提醒检查配置里填写的对象名。
            return false; // 名称不合法，重试打开也不会成功。
        }
        DeInit(); // 先释放上一次使用的映射与缓冲池。
        config_ = config; // 记住本次轮询参数。
        last_poll_us_ = 0; // 第一轮可以直接找图。
        last_session_id_ = 0; // 没有接收过任何相机会话。
        last_frame_seq_ = 0; // 没有拿过有效帧。
        consecutive_corrupt_ = 0; // 清除旧的连续错误计数。
        rgb_last_session_id_ = 0; // 独立直读游标同样归零。
        rgb_last_frame_seq_ = 0;
        rgb_consecutive_corrupt_ = 0;
        need_rgb_.store(true, std::memory_order_relaxed); // 初始化时默认接收彩图；这里只传开关，不发布像素。
        need_gray_.store(true, std::memory_order_relaxed); // 初始化时也接收灰度，之后由模块开关重新指定。
        TryAttach(); // 如果相机已经创建对象，就提前接上。
        return true; // 相机若稍后启动，取帧时还会重新尝试接入。
    }

    bool SupportsDirectRgbPull() const override {
        return true;
    }

    /** @brief 直接查看共享内存最新彩图槽并返回零拷贝视图，不在本线程拷贝 900 KiB 像素。 */
    CameraPoll PullLatestRgb(uint64_t now_us, CameraRawFrame& frame, std::string& error) override {
        auto mapping = AcquireMapping();
        if (!mapping) {
            return CameraPoll::Idle;
        }
        DroneCameraShmSlotRef ref{};
        const int result = drone_cam_shm_peek_latest_rgb(
            mapping->ring, rgb_last_session_id_, rgb_last_frame_seq_, &ref);
        if (result == 0) {
            rgb_consecutive_corrupt_ = 0;
            return CameraPoll::Idle;
        }
        if (result < 0) {
            Detach();
            if (++rgb_consecutive_corrupt_ >= 3) {
                error = "invalid camera shared memory header: " + std::string(shm_name_);
                return CameraPoll::Error;
            }
            return CameraPoll::Idle;
        }
        rgb_consecutive_corrupt_ = 0;
        rgb_last_session_id_ = ref.session_id;
        rgb_last_frame_seq_ = ref.frame_seq;

        frame.local_time_us = ref.timestamp_us ? ref.timestamp_us : now_us;
        frame.sequence = ref.frame_seq;
        frame.image.reset();
        frame.gray.reset();

        nano_armor_vision::ArmorDirectFrame direct{};
        const auto layout = (ref.flags & DRONE_CAM_SLOT_FLAG_HAS_RGB_PLANAR) != 0U
                                ? nano_armor_vision::ArmorPixelLayout::kRgbPlanar
                                : nano_armor_vision::ArmorPixelLayout::kRgbPacked;
        direct.image = nano_armor_vision::ArmorImage{
            mapping->ring->slots[ref.slot_idx].rgb,
            static_cast<int>(ref.width),
            static_cast<int>(ref.height),
            layout,
        };
        direct.rgb_bytes = static_cast<std::size_t>(ref.width) * ref.height * 3U;
        direct.owner = mapping;
        direct.validate_before_read = [mapping, ref]() -> bool {
            return drone_cam_shm_slot_still_valid(mapping->ring, &ref);
        };
        direct.validate_after_read = [mapping, ref]() -> bool {
            return drone_cam_shm_slot_still_valid(mapping->ring, &ref);
        };
        frame.direct_rgb = std::move(direct);
        return CameraPoll::Frame;
    }

    /** @brief 保存当前需要的两路图像，轮询时分别读取开关。 */
    void SetReadMask(bool need_rgb, bool need_gray) override {
        need_rgb_.store(need_rgb, std::memory_order_relaxed); // 只改变是否搬彩图，不控制相机写图。
        need_gray_.store(need_gray, std::memory_order_relaxed); // 灰度也独立选择；像素的读写顺序由槽标记保证。
    }

    /** @brief 按需搬运有效像素，再把同一帧的只读画板交给识别线程。 */
    CameraPoll Task(uint64_t now_us, CameraRawFrame& frame, std::string& error) override {
        const bool want_rgb = need_rgb_.load(std::memory_order_relaxed); // 本次取帧用这个彩图开关，不在拷到一半时改主意。
        const bool want_gray = need_gray_.load(std::memory_order_relaxed); // 同样记下本轮需要哪一路灰度。
        if (!want_rgb && !want_gray) { // 两个消费者都不需要图。
            return CameraPoll::Idle; // 本轮不映射、不搬运。
        }
        if (last_poll_us_ != 0 && now_us >= last_poll_us_ && // 初次或时间回退不做间隔限制。
            now_us - last_poll_us_ < config_.poll_interval_us) { // 避免在线程每次醒来时都检查共享区。
            return CameraPoll::Idle; // 还没到下次取图时间。
        }
        last_poll_us_ = now_us; // 接入失败也按这个时间限制重试频率。

        auto mapping = AcquireMapping();
        if (!mapping) { // 相机尚未启动，或上次错误导致映射已经释放。
            return CameraPoll::Idle; // 等下一轮轮询，不阻塞等相机。
        }

        auto rgb_buf = AcquireBuffer(rgb_pool_); // 不要彩图时也需要这个对象保存宽高与时间。
        if (want_rgb) { // 读帧前还不知道宽高，先按最大槽容量准备。
            rgb_buf->rgb.resize(DRONE_CAM_SHM_RGB_BYTES); // 最大 900 KiB，画板已有容量时原地复用。
        } else { // 只跑 AprilTag 时不让下游看到旧彩图。
            rgb_buf->rgb.clear(); // 清有效长度，底下的容量可等彩图再次启用时复用。
        }
        std::shared_ptr<std::vector<uint8_t>> gray_buf; // 灰度有独立的画板池，不借用彩图。
        if (want_gray) { // 只跑装甲板时不用取灰度画板。
            gray_buf = AcquireBuffer(gray_pool_); // 从没人用的灰度画板中取一份。
            gray_buf->resize(DRONE_CAM_SHM_GRAY_BYTES); // 按最大 300 KiB 容量为复制做准备。
        }

        DroneCameraShmReadMeta meta{}; // 成功以后才使用这份帧说明。
        const int result = drone_cam_shm_try_read_latest( // 前后核对两次槽标记，拒收复制中途被覆盖的图。
            mapping->ring, last_session_id_, last_frame_seq_, // 只有同一相机会话才按旧帧号查重。
            want_rgb ? rgb_buf->rgb.data() : nullptr, rgb_buf->rgb.size(), // 传空指针就不拷贝 900 KiB 的最大彩图。
            want_gray ? gray_buf->data() : nullptr, want_gray ? gray_buf->size() : 0U, &meta); // 未请求灰度就不访问灰度画板。
        if (result == 0) { // 暂无新帧或复制时遇到槽覆盖，不算协议损坏。
            consecutive_corrupt_ = 0; // 打断连续出错的计数。
            return CameraPoll::Idle; // 放手画板，下次还能复用。
        }
        if (result < 0) { // 共享结构、尺寸或拷贝参数不合法。
            Detach(); // 下一轮重新打开对象，避免一直在坏映射上读。
            if (++consecutive_corrupt_ >= 3) { // 连续三次都不对才向上层报错。
                error = "invalid camera shared memory header: " + std::string(shm_name_); // 报出坏共享对象的名称。
                return CameraPoll::Error; // 由主控记录持续故障。
            }
            return CameraPoll::Idle; // 给相机留下恢复的机会。
        }

        consecutive_corrupt_ = 0; // 已读到完整槽，清掉过去的错误次数。
        last_session_id_ = meta.session_id; // 记住本次相机会话，重启后接受从 1 开始的编号。
        last_frame_seq_ = meta.frame_seq; // 即使下面因缺灰度而不交付，也不重复读同一槽。
        if (!want_rgb && want_gray && (meta.flags & DRONE_CAM_SLOT_FLAG_HAS_GRAY) == 0 && // 只需要灰度，但这张没有灰度。
            (meta.flags & DRONE_CAM_SLOT_FLAG_HAS_RGB) != 0) { // 相机只给了本轮不取的彩图。
            return CameraPoll::Idle; // 不交出不能供灰度消费者使用的图。
        }
        rgb_buf->width = static_cast<int>(meta.width); // 下游需要据此找每行的开头。
        rgb_buf->height = static_cast<int>(meta.height); // 下游也要知道有多少行。
        rgb_buf->timestamp_us = meta.timestamp_us; // 保存相机提供的原始 us 时间。
        rgb_buf->frame_seq = meta.frame_seq; // 图像对象保留相机端帧号。
        rgb_buf->rgb_planar = (meta.flags & DRONE_CAM_SLOT_FLAG_HAS_RGB_PLANAR) != 0U; // 透传平面布局标记给下游预处理。
        const std::size_t pixel_count = static_cast<std::size_t>(meta.width) * meta.height; // 有效像素数以实际尺寸为准。
        if (want_rgb && (meta.flags & DRONE_CAM_SLOT_FLAG_HAS_RGB) != 0) { // 只公开既需要又成功搬到本地的彩图。
            rgb_buf->rgb.resize(pixel_count * 3U); // 缩到本帧所需字节，不把缓冲尾部算成像素。
        } else { // 没请求彩图，或者这个槽没有提供它。
            rgb_buf->rgb.clear(); // 保留帧说明，彩图长度设为 0。
            rgb_buf->rgb_planar = false;
        }
        frame.local_time_us = meta.timestamp_us ? meta.timestamp_us : now_us; // 有采集时间就沿用，否则用本次轮询的 us 时间。
        frame.sequence = meta.frame_seq; // 给消费者统一的帧号。
        frame.image = std::move(rgb_buf); // 转交画板的只读引用，不再复制像素。
        frame.direct_rgb.reset();
        if (want_gray && (meta.flags & DRONE_CAM_SLOT_FLAG_HAS_GRAY) != 0) { // 确实取到硬件亮度才让下游使用。
            gray_buf->resize(pixel_count); // 灰度每点 1 字节，缩到实际像素数。
            frame.gray = std::move(gray_buf); // AprilTag 可直接看这块亮度图。
        } else { // 这次取帧没有可交付的灰度图。
            frame.gray.reset(); // 清掉输出中上次可能留下的灰度引用。
        }
        return CameraPoll::Frame; // 上层现在可使用完整输出。
    }

    /** @brief 解除共享内存映射，放掉池子持有的所有画板。 */
    void DeInit() override {
        Detach(); // 不再访问相机进程的公共画板。
        rgb_pool_.fill(nullptr); // 只放下本设备对 RGB 画板的引用。
        gray_pool_.fill(nullptr); // 消费者仍持有的灰度图会在最后一个引用释放时销毁。
    }

private: // 管理一个映射与两个互不影响的画板池。
    /**
     * @brief 在六个槽里找一块空闲画板；彩图和灰度都用同一套规则。
     * @note 按需创建而不是每帧 malloc 约 900 KiB 再释放，减少堆管理和新内存页的开销。
     *       画板容量够用、池内总有空闲槽时，稳态可不分配新内存；全忙时另外分配一块。
     */
    template <typename Buffer> // 图像对象和灰度向量用同样的引用计数判断是否有人在用。
    static std::shared_ptr<Buffer> AcquireBuffer(std::array<std::shared_ptr<Buffer>, 6>& pool) {
        for (auto& slot : pool) { // 逐个找空闲槽，不等别人还图。
            if (!slot) { // 槽自启动以来未使用，尚没有实际的对象。
                slot = std::make_shared<Buffer>(); // 第一次用到它才分配。
            }
            if (slot.use_count() == 1) { // 只剩池子持有；装甲板和 AprilTag 都没拿着这一份。
                return slot; // 可以在它上面改写下一帧。
            }
        }
        return std::make_shared<Buffer>(); // 池内全忙，借一块临时画板，避免覆盖消费者的图。
    }

    /** @brief 获取当前共享内存映射；尚未接入时加锁尝试打开。 */
    std::shared_ptr<const ShmMapping> AcquireMapping() {
        std::lock_guard<std::mutex> lock(mapping_mutex_);
        if (!mapping_) {
            TryAttachLocked();
        }
        return mapping_;
    }

    bool TryAttach() {
        std::lock_guard<std::mutex> lock(mapping_mutex_);
        return TryAttachLocked();
    }

    /** @brief 读端只映射相机已创建且大小足够的共享区（调用方须持有 mapping_mutex_）。 */
    bool TryAttachLocked() {
        const int fd = ::shm_open(shm_name_, O_RDONLY, 0); // 只打开，不替相机创建或清空共享对象。
        if (fd < 0) { // 对象可能还没建好，或当前用户没有权限读取。
            return false; // 本轮不接入。
        }
        struct stat st{}; // 查询已经打开的对象，避免用另一次名称查找判定大小。
        if (::fstat(fd, &st) != 0 || st.st_size < static_cast<off_t>(sizeof(DroneCameraShmRing))) { // 不映射一个还没扩到完整结构大小的对象。
            ::close(fd); // 对象不合格，不做映射，直接归还句柄。
            return false; // 让下一次轮询重新检查。
        }
        void* mapping = ::mmap(nullptr, sizeof(DroneCameraShmRing), PROT_READ, MAP_SHARED, fd, 0); // 把同一块内存映到主控地址空间，不另外复制一份。
        ::close(fd); // 映射本身会保住对应内存，文件句柄可以关闭。
        if (mapping == MAP_FAILED) { // mmap 失败返回特殊地址，不是空指针。
            return false; // 不把失败地址保存为共享区。
        }
        auto holder = std::make_shared<ShmMapping>();
        holder->ring = static_cast<DroneCameraShmRing*>(mapping); // 之后按约定结构解释映射内容。
        mapping_ = std::move(holder);
        return true; // 映射已好，帧协议和新图由读帧时检查。
    }

    /** @brief 把共享区从本进程地址空间移除，不删除相机的对象。 */
    void Detach() {
        std::shared_ptr<const ShmMapping> old;
        {
            std::lock_guard<std::mutex> lock(mapping_mutex_);
            old = std::move(mapping_);
        }
        // old 离开作用域时若无在途直读帧，自动解除映射。
    }

    Camera_Init_Config_s config_{}; ///< 共享对象的配置路径及轮询间隔。
    char shm_name_[257]{}; ///< 1 字节斜杠、最多 255 字节名称、1 字节 NUL。
    std::mutex mapping_mutex_; ///< 保护 mapping_ 的接入与替换，不在复制像素期间持锁。
    std::shared_ptr<const ShmMapping> mapping_; ///< 引用计数托管的共享区映射，未接入时为空。
    uint64_t last_poll_us_{0}; ///< 上次查帧时间，单位 us；0 表示还没查过。
    uint64_t last_session_id_{0}; ///< 上次读稳的相机会话号，0 表示没读过。
    uint64_t last_frame_seq_{0}; ///< 上次读稳的帧号，只有会话相同才拿来判重。
    unsigned consecutive_corrupt_{0}; ///< 连续协议或缓冲错误次数，达到 3 次时报错。
    uint64_t rgb_last_session_id_{0}; ///< 彩图直读独立游标的会话号。
    uint64_t rgb_last_frame_seq_{0}; ///< 彩图直读独立游标的帧号。
    unsigned rgb_consecutive_corrupt_{0}; ///< 彩图直读连续协议错误次数。
    std::atomic<bool> need_rgb_{true}; ///< 运行中是否需要搬彩图，true 为需要。
    std::atomic<bool> need_gray_{true}; ///< 运行中是否需要搬灰度，true 为需要。
    std::array<std::shared_ptr<nano_armor_vision::PpmImage>, 6> rgb_pool_{}; ///< 六个可回收的彩图画板，也保存帧说明。
    std::array<std::shared_ptr<std::vector<uint8_t>>, 6> gray_pool_{}; ///< 六个可回收的灰度画板，每个像素 1 字节。
};

/* ===================== 按路径选择帧源 ===================== */

/** @brief 根据配置选帧源，让调用方不用区分文件图和共享内存图。 */
class AutoCameraDevice final : public CameraDevice {
public: // 对上层保持统一的相机接口。
    /** @brief 按路径格式选择实现，再恢复上层设置的读图开关。 */
    bool Init(const Camera_Init_Config_s& config, std::string& error) override {
        DeInit(); // 清掉旧设备；它自己要加锁，因此在本次加锁前调用。
        const std::lock_guard<std::mutex> lock(device_mutex_); // 选择设备期间不让格式开关转发到未初始化的设备。
        if (config.frame_path.string().rfind(DRONE_CAM_SHM_URI_PREFIX, 0) == 0) { // 只看路径最开头是否为 shm://。
            device_ = std::make_unique<ShmCameraDevice>(); // 从 Linux 共享内存读。
        } else { // 其他路径都按普通帧文件解释。
            device_ = std::make_unique<FileCameraDevice>(); // 从 P6 PPM 文件读。
        }
        if (!device_->Init(config, error)) { // 路径等配置还是由对应设备检查。
            device_.reset(); // 失败后不保留不能取图的设备。
            return false; // 错误原因已由具体帧源写入。
        }
        device_->SetReadMask(need_rgb_.load(std::memory_order_relaxed), // 新设备采用调用方此前设定的彩图开关。
                             need_gray_.load(std::memory_order_relaxed)); // 灰度开关也照旧，文件源可忽略。
        return true; // 之后可用同一个 Task 入口取帧。
    }

    /** @brief 记住格式需求，并同步给当前帧源。 */
    void SetReadMask(bool need_rgb, bool need_gray) override {
        const std::lock_guard<std::mutex> lock(device_mutex_); // 转发期间不要把设备换掉或释放。
        need_rgb_.store(need_rgb, std::memory_order_relaxed); // 即使当前还没设备，也保留彩图需求。
        need_gray_.store(need_gray, std::memory_order_relaxed); // 下一次初始化同样继承灰度需求。
        if (device_) { // 有可用设备时立即转发。
            device_->SetReadMask(need_rgb, need_gray); // 共享内存源下一次取帧按需搬运。
        }
    }

    /** @brief 由取帧线程调用，设备的初始化与关闭由上层安排在其运行前后。 */
    CameraPoll Task(uint64_t now_us, CameraRawFrame& frame, std::string& error) override {
        return device_ ? device_->Task(now_us, frame, error) : CameraPoll::Idle; // 还没选好设备就不交付新图。
    }

    bool SupportsDirectRgbPull() const override {
        return device_ && device_->SupportsDirectRgbPull();
    }

    CameraPoll PullLatestRgb(uint64_t now_us, CameraRawFrame& frame, std::string& error) override {
        return device_ ? device_->PullLatestRgb(now_us, frame, error) : CameraPoll::Idle;
    }

    /** @brief 让当前实现释放持有的资源，再销毁设备。 */
    void DeInit() override {
        const std::lock_guard<std::mutex> lock(device_mutex_); // 清理期间不向旧设备转发格式开关。
        if (device_) { // 未成功初始化也可以直接走清理入口。
            device_->DeInit(); // 先归还文件帧源或共享帧源所持资源。
            device_.reset(); // 再销毁具体对象。
        }
    }

private: // 保留当前设备和切换设备时要沿用的设置。
    std::mutex device_mutex_; ///< 在初始化、关闭和转发读取开关时保护设备指针。
    std::atomic<bool> need_rgb_{true}; ///< 是否需要彩图，默认需要。
    std::atomic<bool> need_gray_{true}; ///< 是否需要灰度，默认需要。
    std::unique_ptr<CameraDevice> device_; ///< 只持有一个当前帧源，失败或关闭后为空。
};

}  // 结束仅供本文件使用的帧源实现。

std::unique_ptr<CameraDevice> MakeCameraDevice() {
    return std::make_unique<AutoCameraDevice>(); // 先交给上层一个统一入口，实际帧源到 Init 才按路径选。
}

}  // 结束 onboard 命名空间。

#endif // ONBOARD_WITH_VISION
