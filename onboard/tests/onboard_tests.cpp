/**
 * @file onboard_tests.cpp
 * @brief 在电脑上验证机载主控的对时、定位、串口、相机和任务调度。
 * @note 伪终端代替飞控串口，内存帧代替测距和相机实物；主控仍走正常的解包、换轴、融合和退出路径。
 */
#include "app/onboard_app.hpp"  // 测试直接驱动主控实例，而不是另写一套主循环。
#include "bsp/camera_shm.h"  // 用实际的相机共享内存读写协议造帧。
#include "modules/localization/terrain.hpp"  // 验证地图存盘、加载和射线查询。
#include "platform.h"  // 用和主控相同的单调时钟与等待接口。
#include <nlohmann/json.hpp>  // 生成和检查测试配置及输出记录。

#if defined(ONBOARD_WITH_VISION) && defined(MOCK_CVIRUNTIME_PATH)  // 视觉集成测试需要视觉后端和可注入张量的假 NPU。
#include "apriltag.h"  // 从真实标签字典生成检测样图。
#include "tag36h11.h"  // 布置和主控识别器一致的标签家族。
#include <opencv2/calib3d.hpp>  // 把已知三维角点按相机投影到像面。
#include <opencv2/imgproc.hpp>  // 透视变换标签位图，生成模拟相机帧。
#include <nlohmann/json.hpp>  // 组装视觉测试参数并读取输出。
#include <sys/mman.h>  // 建立测试相机的共享内存映射。
#include <new>  // 在映射缓冲区中原位构造共享内存对象。
#endif  // 不启用视觉时仍可运行基础链路测试。

#include <fcntl.h>  // 把伪串口主端设为非阻塞。
#include <pty.h>  // 用 openpty 在电脑上接出一对虚拟串口端点。
#include <unistd.h>  // 读写端点和回收临时文件。

#include <algorithm>  // 拷贝造好的像素数据和测试样本。
#include <cassert>  // 一旦和预期不符，立即停在失败的断言。
#include <cmath>  // 比较浮点误差并检查无效的 NaN 速度。
#include <fstream>  // 写临时模型、配置及日志输入。
#include <memory>  // 测试设备交给主控持有，图像用共享所有权传递。

namespace {  // 测试夹具不对外提供链接符号。

using namespace onboard;  // 直接使用被测的主控接口和消息类型。

/* ===================== 相机共享内存传帧 ===================== */

void testCameraShmProtocol() {  // 分别验证名称、写入中保护、读帧去重和生产者重启。
    char normalized_name[64]{};  // 接收可直接交给 POSIX 共享内存接口的名称。
    for (const char* name : {"shm:///drone_camera_ring", "shm://drone_camera_ring",  // 两种 URL 写法均来自上层配置。
                             "/drone_camera_ring", "drone_camera_ring"}) {  // 也接受带或不带前导斜杠的名字。
        assert(drone_cam_shm_normalize_name(name, normalized_name, sizeof(normalized_name)));  // 四种写法都合法。
        assert(std::string(normalized_name) == "/drone_camera_ring");  // 配置写法不同也应打开同一块内存。
    }
    for (const char* name : {"", "/bad/slash", ".", ".."}) {  // 空名、目录路径和相对目录不是共享区名字。
        assert(!drone_cam_shm_normalize_name(name, normalized_name, sizeof(normalized_name)));  // 让非法配置在打开前报错。
    }

    constexpr uint32_t kWidth = 64;  // 测试小图宽度，px。
    constexpr uint32_t kHeight = 48;  // 测试小图高度，px。
    constexpr uint32_t kFlags = DRONE_CAM_SLOT_FLAG_HAS_RGB | DRONE_CAM_SLOT_FLAG_HAS_GRAY;  // 同一帧同时发布彩色和灰度。
    constexpr uint64_t kOldSession = 1001;  // 模拟相机第一次启动的会话号。
    constexpr uint64_t kNewSession = 2002;  // 重启后帧号可从 1 开始，但会话号要变。
    std::array<uint8_t, kWidth * kHeight * 3U> rgb{};  // RGB 每个像素三个字节。
    std::array<uint8_t, kWidth * kHeight> gray{};  // 灰度每个像素只有一个字节。
    for (std::size_t index = 0; index < rgb.size(); ++index) {  // 用变化的字节而不是全黑图，才容易抓出拷贝错位。
        rgb[index] = static_cast<uint8_t>(index * 7U + 19U);  // 彩色缓冲使用自己的测试花样。
    }
    for (std::size_t index = 0; index < gray.size(); ++index) {  // 灰度单独填充，防止误把彩图数据用作灰度。
        gray[index] = static_cast<uint8_t>(index * 11U + 23U);  // 令灰度花样与彩图不同。
    }

    const auto ring = std::make_unique<DroneCameraShmRing>();  // 直接在堆上放环形缓冲，不需要启动相机进程。
    drone_cam_shm_init_ring(ring.get(), kOldSession);  // 模拟第一轮生产者上线。
    decltype(rgb) rgb_read{};  // 彩色读回缓冲与写入图等大。
    decltype(gray) gray_read{};  // 灰度读回缓冲与写入图等大。
    DroneCameraShmReadMeta meta{};  // 接收已提交帧的会话、时间和尺寸。
    const auto read_latest = [&](uint64_t last_session, uint64_t last_frame) {  // 模拟消费者带着已读会话号和帧号查新。
        return drone_cam_shm_try_read_latest(ring.get(), last_session, last_frame,  // 仍调用生产环境的读帧函数。
                                            rgb_read.data(), rgb_read.size(),  // 传入彩色目的地和可写容量。
                                            gray_read.data(), gray_read.size(), &meta);  // 灰度和元数据必须来自同一帧。
    };  // 每次查新沿用相同的消费者缓冲。
    assert(read_latest(0, 0) == 0);  // 刚初始化但没发布时不能读到一张空白假帧。

    uint32_t first_slot_index = 0;  // 记录第 1 帧的槽号，供覆盖场景比较。
    auto* first_slot = drone_cam_shm_write_begin(ring.get(), 1, &first_slot_index);  // 先把槽置为正在写入。
    std::copy(rgb.begin(), rgb.end(), first_slot->rgb);  // 模拟采集端拷贝同帧 RGB。
    std::copy(gray.begin(), gray.end(), first_slot->gray);  // 模拟采集端同时写入硬件灰度。
    drone_cam_shm_write_commit(ring.get(), first_slot_index, 1, 10000, kWidth, kHeight, kFlags);  // 所有像素写好后再发布，采集时间为 10 ms。
    assert(read_latest(0, 0) == 1);  // 未读过的消费者应收到一帧。
    assert(meta.session_id == kOldSession && meta.frame_seq == 1 && meta.timestamp_us == 10000);  // 核对时间戳和发布者身份。
    assert(meta.width == kWidth && meta.height == kHeight && meta.flags == kFlags);  // 读者能用正确尺寸和色彩格式解释像素。
    assert(rgb_read == rgb && gray_read == gray);  // 两个缓冲逐字节一致，不能串槽或少拷。
    assert(read_latest(meta.session_id, meta.frame_seq) == 0);  // 同会话同帧再读不应进二次处理。

    /* 第 5 帧覆盖第 1 帧的槽，提交前读者不能拿到该槽。 */
    uint32_t overwrite_slot_index = 0;  // 接收环形回卷分配的槽号。
    auto* overwrite_slot = drone_cam_shm_write_begin(ring.get(), 5, &overwrite_slot_index);  // Seqlock 序号变成奇数，表示槽没写完。
    assert(overwrite_slot_index == first_slot_index);  // 必须撞上仍被发布指针指着的旧槽，才测得到撕裂风险。
    overwrite_slot->rgb[0] ^= 0xffU;  // 先改一个字节，特意留出新旧数据混在一起的时刻。
    assert(read_latest(kOldSession, 0) == 0);  // 即使消费者没看过旧帧，也不能拿走奇数写状态的半张图。
    drone_cam_shm_write_commit(ring.get(), overwrite_slot_index, 5, 50000, kWidth, kHeight, kFlags);  // 写完成后发布第 5 帧，序号恢复偶数。
    assert(read_latest(kOldSession, 1) == 1);  // 提交完后第 1 帧的读者可以看到第 5 帧。
    assert(meta.frame_seq == 5 && rgb_read[0] == static_cast<uint8_t>(rgb[0] ^ 0xffU));  // 帧号和改动的像素都得对应新提交。

    drone_cam_shm_init_ring(ring.get(), kNewSession);  // 模拟进程重启并换掉 session_id。
    uint32_t restart_slot_index = 0;  // 新会话由写侧重新分槽。
    auto* restart_slot = drone_cam_shm_write_begin(ring.get(), 1, &restart_slot_index);  // 重启后帧号从 1 起，不沿用旧计数。
    std::copy(rgb.begin(), rgb.end(), restart_slot->rgb);  // 新会话先写入这张图的彩色像素。
    std::copy(gray.begin(), gray.end(), restart_slot->gray);  // 同一帧的灰度也必须就绪。
    drone_cam_shm_write_commit(ring.get(), restart_slot_index, 1, 20000, kWidth, kHeight, kFlags);  // 以新会话的元数据发布。
    assert(read_latest(kOldSession, 5) == 1);  // 旧消费者记住了第 5 帧，仍要认出新会话第 1 帧。
    assert(meta.session_id == kNewSession && meta.frame_seq == 1);  // 回传新的会话标识，后续才能按新帧号去重。
}

/* ===================== 时钟、坐标和地图单元测试 ===================== */

void testTimesync() {  // 不等真实串口计时，直接喂几个纳秒时刻验证对时防线。
    TimesyncFilter time;  // 新实例没有来自历史链路的偏差。
    time.Request(1000000000);  // Nano 在本机 1 s 发探测包。
    assert(!time.Accept(502000000, 999999999, 1004000000));  // ts1 差 1 ns 也不是这次探测的应答。
    assert(time.Accept(502000000, 1000000000, 1004000000));  // 正确回包给出飞控时刻 502 ms，Nano 在 1004 ms 收包。
    assert(time.BestRttNs(1004000000) == 4000000);  // 本机收发相减应为 4 ms。
    assert(time.ToRemoteUs(1004000000, 1004000000) == 504000);  // 往返中点 1002 ms 对应飞控 502 ms，所以 1004 ms 映到 504 ms。
    time.Request(2000000000);  // 再发一次探测，模拟链路开始积压。
    assert(!time.Accept(1520000000, 2000000000, 2020000001));  // 20 ms 多 1 ns，触发 RTT 上限。
    assert(!time.ToRemoteUs(7000000000, 7000000000));  // 到本机 7 s 时首个样本已过 5 s，不再借它换算。
}

void testOdometryTransform() {  // 给三个轴不同的值，抓出换轴、取反和协方差打包错误。
    Estimate estimate;  // 默认姿态为单位四元数，FLU 与 ENU 轴暂时重合。
    estimate.time_us = 42;  // 造一个已有的飞控时间戳，us。
    estimate.position_m = {1, 2, 3};  // 东 1 m、北 2 m、上 3 m。
    estimate.velocity_mps = {4, 5, 6};  // 单位姿态下对应机体前 4、左 5、上 6 m/s。
    estimate.xy_valid = true;  // 首帧水平定位可信，允许更新位置缓存。
    estimate.z_valid = true;  // 首帧高度也有参考。
    estimate.covariance(0, 0) = 7;  // 让东向位置方差与北向不同，换错轴就能看出来。
    estimate.covariance(1, 1) = 8;  // 北向位置的方差为 8 m²。
    estimate.covariance(0, 2) = estimate.covariance(2, 0) = 0.25;  // 构造东与天的对称交叉项，换成东与地时应变负。
    estimate.covariance(4, 5) = estimate.covariance(5, 4) = 0.4;  // 构造前与左的速度交叉项，换成前与右时应变负。
    Eigen::Vector2d last_position = Eigen::Vector2d::Zero();  // 模拟回传实例初次启动，尚无可信水平位置。
    const auto valid = MakeOdometry(estimate, last_position);  // 生成正常定位包，同时留住本帧水平位置。
    assert(valid.frame_id == MAV_FRAME_LOCAL_FRD && valid.child_frame_id == MAV_FRAME_BODY_FRD);  // 位置用固定局部系，速度用随飞机转动的机体系。
    assert(valid.x == 2 && valid.y == 1 && valid.z == -3);  // 世界轴交换东、北并把向上改成向下。
    assert(valid.vx == 4 && valid.vy == -5 && valid.vz == -6);  // 机体前轴不变，左和上取反变成右和下。
    assert(valid.pose_covariance[0] == 8 && valid.pose_covariance[6] == 7);  // 上三角数组的两个水平对角项应跟着东、北互换。
    assert(valid.pose_covariance[7] == -0.25F && valid.velocity_covariance[1] == -0.4F);  // 确认位置与速度各自的交叉项都取了反号。
    assert(std::abs(valid.q[0] - std::sqrt(0.5)) < 1e-6);  // 初始单位姿态换轴后成为绕 Z 的四分之一圈，先检查标量部。
    assert(std::abs(valid.q[3] - std::sqrt(0.5)) < 1e-6);  // 再核对 Z 分量和转动方向。
    estimate.xy_valid = false;  // 模拟水平参考丢失，但高度仍可用。
    estimate.position_m += Eigen::Vector3d::Ones();  // 故意继续改变三个轴，区分冻结的水平和仍应更新的高度。
    const auto partial = MakeOdometry(estimate, last_position);  // 用已有的可信水平位置生成降级包。
    assert(partial.x == 2 && partial.y == 1 && partial.z == -4);  // 水平位置保持，地向高度更新为 -4 m。
    assert(partial.pose_covariance[0] == 10000 && partial.pose_covariance[6] == 10000);  // 放大水平位置方差，提醒飞控不要信这两个量。
    assert(std::isnan(partial.vx) && std::isnan(partial.vy) && std::isnan(partial.vz));  // 没有水平定位或光流参考时速度未知，而不是零速。
}

void testTerrainCompactRoundTrip() {  // 看地图写入紧凑二进制后，三角面和射线几何是否还对。
    using TerrainMap = onboard::localization::TerrainMap;  // 直接测试定位使用的地图实现。
    const TerrainMap::Triangle floor{{{-1, -1, 0}, {1, -1, 0}, {0, 1, 0}}};  // 在 z=0 放一块顶点绕向给出上法线的地板。
    const TerrainMap map({floor});  // 场景只有地板，没有墙和天花板干扰。
    std::array<char, 64> path{"/tmp/drone-onboard-map-XXXXXX"};  // 临时路径承载实际 .rmtmap 二进制内容。
    const int fd = mkstemp(path.data());  // 系统选择唯一文件名，防止并行测试互相覆盖。
    assert(fd >= 0);  // 没有可写临时文件就无法进行落盘测试。
    close(fd);  // 创建时的描述符不再需要，地图接口自己打开文件。
    assert(map.saveCompact(path.data()));  // 验证紧凑格式写入成功。
    const auto imported = TerrainMap::load(path.data());  // 读回时用实际地图加载器识别文件内容。
    assert(unlink(path.data()) == 0);  // 地图已在内存，立即回收临时文件。

    TerrainMap::Hit hit;  // 接收深度、交点和法线三项几何结果。
    assert(imported->triangleCount() == 1);  // 保存和读回不能丢面或多造面。
    assert(imported->raycast({0, 0, 2}, {0, 0, -1}, 3, hit));  // 在地板上方 2 m 向下打一条 3 m 的测距射线，应当打中。
    assert(hit.depth_m == 2 && hit.point.isZero() && hit.normal == Eigen::Vector3d::UnitZ());  // 对地距离 2 m，命中原点，法线朝上。
    assert(!imported->raycast({0, 0, 2}, {0, 0, 1}, 3, hit));  // 同一位置向天空测距不能报地板命中。
}

/* ===================== 驱动替身与伪终端 ===================== */

class FakeTof final : public TofDevice {  // 同一个接口换成内存数据，阵列仍走正式处理路径。
public:  // 测试可以外部触发故障，也能检查停机是否走到设备。
    bool Init(const Tof_Init_Config_s&, const volatile std::sig_atomic_t*, std::string&) override {
        return true;  // 直接模拟启动完成。
    }

    TofPoll Task(TofRawFrame& frame, std::string& error) override {  // 正常时每拍可给一帧，拨开关即可造故障。
        if (fail) {  // 模拟传感器在运行中突然读不了。
            error = "test ToF fault";
            return TofPoll::Error;  // 本拍不生成新观测。
        }
        frame.local_time_us = monotonic_us();  // 标记实际测试运行的板端采样时间。
        frame.distance_mm.fill(1000);  // 默认每格都有 1000 mm，方便核对转米。
        frame.status.fill(0);  // 默认回波状态不合格，单有正距离也不算有效。
        frame.status[0] = 1;
        frame.status[1] = 1;
        frame.distance_mm[1] = -1;  // 造出状态合格却非正距离的反例。
        frame.status[2] = 1;
        return TofPoll::Frame;  // 整帧可读，像素有效性留给阵列层判断。
    }

    bool DeInit(std::string&) override {  // 假设备不接总线，但必须能看出上层有没有调用停机。
        stopped = true;  // 留下已回收标记给集成测试断言。
        return true;  // 模拟设备正常释放。
    }

    bool fail{false};     ///< 测试置位后，下一拍模拟测距错误。
    bool stopped{false};  ///< 设备的停机入口已执行。
};

void testTofArray() {
    for (const std::size_t sensor_count : {0U, 1U, 4U}) {
        std::vector<std::unique_ptr<TofDevice>> devices;
        for (std::size_t index = 0; index < sensor_count; ++index) {
            devices.push_back(std::make_unique<FakeTof>());
        }
        TofArrayInstance array(std::move(devices));
        std::string error;
        const std::vector<Tof_Init_Config_s> config(sensor_count);
        assert(array.Init(config, nullptr, 123, error));
        std::vector<TofObservation> frames(1);
        std::size_t count = frames.size();
        assert(array.Task(124, frames, count, error) == (sensor_count ? TofPoll::Frame : TofPoll::Idle));
        assert(count == sensor_count && frames.size() == sensor_count);
        for (std::size_t index = 0; index < frames.size(); ++index) {
            const auto& frame = frames[index].frame;
            assert(frame.sensor_index == static_cast<int>(index));
            assert(frame.distance_m[0] == 1.0 && frame.valid[0]);
            assert(!frame.valid[1] && frame.valid[2] && !frame.valid[3]);
        }
        assert(array.DeInit(error));
    }
}

void testTofConfig() {
    using Json = nlohmann::json;
    std::array<char, 64> path{"/tmp/drone-onboard-config-XXXXXX"};
    const int fd = mkstemp(path.data());
    assert(fd >= 0);
    close(fd);

    Json input{{"fc", {{"device", "/dev/ttyS1"}}}, {"initial_position_m", {0, 0, 1}}};
    const auto load = [&]() {
        std::ofstream file(path.data());
        file << input;
        file.close();
        assert(file);
        return LoadOnboardConfig(path.data());
    };

    const auto omitted = load();
    assert(omitted.sensors.empty() && omitted.localization.mounts.empty());
    input["sensors"] = Json::array();
    const auto empty = load();
    assert(empty.sensors.empty() && empty.localization.mounts.empty());

    input["sensors"] = Json::array({
        Json::object(),
        {{"bus", "tof-a"}, {"frequency_hz", 60}},
        {{"device", "tof-b"}, {"bus", "legacy"}, {"valid_status", {2, 255}}},
        {{"device", "tof-c"}, {"mount", {{"translation_m", {0.1, 0.2, 0.3}}}}},
    });
    const auto config = load();
    assert(config.sensors.size() == 4 && config.localization.mounts.size() == 4);
    assert(config.sensors[0].device.empty() && config.sensors[0].frequency_hz == 10);
    assert(config.sensors[0].valid_status == std::vector<uint8_t>{1});
    assert(config.sensors[1].device == "tof-a" && config.sensors[1].frequency_hz == 60);
    assert(config.sensors[2].device == "tof-b");
    assert((config.sensors[2].valid_status == std::vector<uint8_t>{2, 255}));
    assert(config.localization.mounts[3].translation_m == Eigen::Vector3d(0.1, 0.2, 0.3));

    for (const int frequency : {0, -1}) {
        input["sensors"][0]["frequency_hz"] = frequency;
        bool rejected = false;
        try {
            load();
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        assert(rejected);
    }
    assert(unlink(path.data()) == 0);
}

void testLocalizationTofCount() {
    Localization_Init_Config_s config;
    config.initial_position_m.z() = 1.0;
    config.walls.push_back({{1.25, -3.0}, {1.25, 3.0}, 0.0, 2.0});
    LocalizationInstance localization;
    localization.Init(config);
    constexpr uint64_t time_us = 100000;
    TofFrame frame;
    frame.time_us = time_us;
    frame.sensor_index = 0;
    frame.distance_m.fill(1.0);
    frame.valid.fill(1);
    localization.FuseTof(frame);
    localization.FuseHeight(time_us, 1.2);
    const auto without_tof = localization.Task(time_us);
    assert(without_tof.initialized && without_tof.z_valid && !without_tof.xy_valid);
    assert(without_tof.position_m == Eigen::Vector3d(0.0, 0.0, 1.2));

    config.mounts.resize(4);
    config.mounts[3].translation_m.x() = 0.1;
    localization.Init(config);
    frame.sensor_index = 3;
    localization.FuseTof(frame);
    const auto with_tof = localization.Task(time_us);
    assert(std::abs(with_tof.position_m.x() - 0.15) < 0.02);
    localization.FuseTof(frame);
    assert(localization.Task(time_us).covariance == with_tof.covariance);
}

class FlightPeer {  // Linux 在内存里接一根虚拟串口线，一头给主控，另一头由测试扮 PX4。
public:  // 测试从飞控端发包、查上行回包，也能直接拔掉这端。
    FlightPeer() {  // 先搭虚拟串口和锁文件，再把路径交给主控。
        int slave;  // 从端由主控以后按设备路径打开。
        std::array<char, 128> device{};  // 存放系统分配的从端设备名。
        assert(openpty(&master, &slave, device.data(), nullptr, nullptr) == 0);  // 主从端互通，主控仍走真实的串口读写代码。
        close(slave);  // 关闭测试手里的从端句柄，让主控负责持有和配置它。
        name = device.data();  // 保存路径给主控打开。
        assert(fcntl(master, F_SETFL, O_NONBLOCK) == 0);  // 假飞控没读到数据时不能挂住测试线程。
        std::array<char, 64> lock{"/tmp/drone-onboard-test-XXXXXX"};  // 每条虚拟串口用单独锁路径。
        const int lock_fd = mkstemp(lock.data());  // 申请唯一文件名，避免不同试例争同一把锁。
        assert(lock_fd >= 0);  // 锁路径必须能正常创建。
        close(lock_fd);  // 主控打开并加锁，测试只保留路径。
        lock_path = lock.data();  // 析构时按此路径回收临时文件。
    }

    ~FlightPeer() {  // 让每个串口用例都自行收尾。
        HangUp();  // 即使提前模拟过断线也可再次调用。
        unlink(lock_path.c_str());  // 去掉这一用例独占的锁文件。
    }

    void HangUp() {  // 关闭主端，主控从端可以读到挂断。
        if (master >= 0) {  // 防止析构再关闭已回收的描述符编号。
            close(master);  // 模拟飞控串口被拔掉。
            master = -1;  // 标记端点不再可读写。
        }
    }

    void Send(const mavlink_message_t& message) const {  // 在虚拟飞控侧往线路注入 MAVLink 帧。
        std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};  // 按整帧最大长度留空间。
        const auto size = mavlink_msg_to_send_buffer(bytes.data(), &message);  // 编成含帧头和 CRC 的线路数据。
        assert(write(master, bytes.data(), size) == size);  // 夹具必须写全，才不会把短写误判成主控解包错误。
    }

    void Heartbeat(bool armed = false) const {  // 假 PX4 的心跳可切换解锁状态，其余字段保持一致。
        mavlink_message_t message{};  // 用协议库封装成实际可收的心跳。
        mavlink_msg_heartbeat_pack(1, 1, &message, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4,  // 来自系统 1、组件 1 的 PX4 四旋翼。
            armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0, 0, MAV_STATE_ACTIVE);  // 仅在指定解锁时置位，默认模拟未解锁。
        Send(message);  // 主控按普通串口数据收到，不直接给它写状态。
    }

    std::vector<mavlink_message_t> Read() {  // 从飞控端观察主控真的发出了哪些协议帧。
        std::vector<mavlink_message_t> messages;  // 一次非阻塞读取可能切出多帧。
        std::array<uint8_t, 2048> input{};  // 一批线路字节，和协议帧边界无关。
        const auto size = read(master, input.data(), input.size());  // 暂无数据时返回负值或零，循环自然不进入。
        for (ssize_t index = 0; index < size; ++index) {  // 保持串口字节原始顺序。
            mavlink_message_t message;  // 每次只在拼出整帧时访问它。
            if (mavlink_frame_char_buffer(&buffer, &status, input[index], &message, nullptr) == MAVLINK_FRAMING_OK) {  // 用协议解析器重组并校验。
                messages.push_back(message);  // 测试断言只看通过 CRC 的消息。
            }
        }
        return messages;  // 半帧状态仍保留，留给下一次读取续拼。
    }

    int master;                      ///< 伪终端飞控侧描述符，-1 表示已挂断。
    std::string name;                ///< 主控打开的伪终端从设备路径。
    std::string lock_path;           ///< 当前测试使用的临时串口锁文件。
    mavlink_message_t buffer{};      ///< 跨读取保存的半帧。
    mavlink_status_t status{};       ///< 飞控侧解包进度及 CRC 状态。
};

enum class StopReason { Hangup, Sensor, Signal };  // 分别模拟串口掉线、测距故障和退出信号。

void testFlightLink(StopReason reason) {  // 先跑通握手、对时和回传，再分别切断三种退出路径。
    FlightPeer peer;  // 虚拟 PX4 持有伪串口主端。
    Onboard_Init_Config_s config;  // 用与实机相同的配置接口组装主控。
    config.flight_controller.serial.device = peer.name;  // 让真实串口驱动打开伪终端从端。
    config.flight_controller.serial.lock_path = peer.lock_path;  // 使用测试自己的锁文件，不碰实机设备锁。
    config.localization.initial_position_m = {1, 2, 3};  // 设 ENU 起始位置，高度 3 m 供回包核对。
    config.sensors.push_back(Tof_Init_Config_s{});  // 一份测距配置对应一颗替身设备。
    config.localization.mounts.push_back(config.sensors.back().mount);
    config.log.clear();  // 本用例只检查线上的帧，不需要录日志。
    auto sensor = std::make_unique<FakeTof>();  // 用内存帧提供测距数据。
    auto* sensor_state = sensor.get();  // 主控接管对象后，测试仍能注入故障并检查停机标记。
    std::vector<std::unique_ptr<TofDevice>> devices;  // 按配置顺序提供驱动。
    devices.push_back(std::move(sensor));  // 移交假测距器，不再由局部智能指针持有。
    OnboardInstance app(std::move(devices));  // 装配真实主控和假的硬件边界。
    volatile std::sig_atomic_t running = 1;  // 模拟正常运行，清零等同 Ctrl+C 处理器置退出标志。
    std::string error;  // 用于区别故障退出和正常信号退出。
    assert(app.OnboardInit(config, &running, error));  // 主控应成功打开虚拟串口并启动替身传感器。
    peer.Heartbeat();  // 模拟未解锁的 PX4 报到，触发主控识别对端。
    unsigned intervals = 0;  // 统计主控发出的遥测周期配置命令。
    bool synchronized = false;  // 假飞控回过对时包后再开始发观测。
    bool received_odometry = false;  // 收到实际 ODOMETRY 才确认整条路径打通。
    const auto offset_ns = 500000000 - static_cast<int64_t>(monotonic_us()) * 1000;  // 把当前假飞控的开机时刻标成 0.5 s，和本机时钟错开。
    const auto deadline = monotonic_us() + 2000000;  // 两秒没走通就结束等待，防止测试挂死。
    while (monotonic_us() < deadline && !received_odometry) {  // 手动给主循环打节拍，同时在飞控端应答。
        assert(app.OnboardTask(error) == TaskResult::Running);  // 注入故障前每拍都应保持运行。
        for (const auto& message : peer.Read()) {  // 检查真实串口上行，不读取主控内部的发送变量。
            assert(message.sysid == 200 && message.compid == 191);  // Nano 应使用配置好的机载身份。
            if (message.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {  // 第一次从心跳识别 PX4 后应配置推送节拍。
                mavlink_command_long_t command;  // 存放解包后的命令号和参数。
                mavlink_msg_command_long_decode(&message, &command);  // 从实际字节帧还原上行命令。
                assert(command.command == MAV_CMD_SET_MESSAGE_INTERVAL);  // 链路初始化应发消息周期设置，不发飞行控制命令。
                ++intervals;  // 完成握手应累计三条遥测周期设置。
            } else if (message.msgid == MAVLINK_MSG_ID_TIMESYNC) {  // 用同一虚拟线路回复板端探测。
                mavlink_timesync_t request{};  // 读取 Nano 发出的 ns 时刻。
                mavlink_msg_timesync_decode(&message, &request);  // 回包须使用它原来的 ts1。
                assert(request.tc1 == 0);  // 主动探测的 tc1 为零，不是应答。
                mavlink_message_t response{};  // 构造来自假 PX4 的定向回包。
                mavlink_msg_timesync_pack(1, 1, &response, request.ts1 + offset_ns, request.ts1, 200, 191);  // 写入偏移后的飞控时间，并退回原请求时刻。
                peer.Send(response);  // 往主控串口喂真实协议帧。
                synchronized = true;  // 下一轮可以按假飞控时间轴送观测。
            } else if (message.msgid == MAVLINK_MSG_ID_ODOMETRY) {  // 主控处理着地、IMU 和本机观测后回传定位结果。
                mavlink_odometry_t odometry;  // 查看实际发给飞控的坐标与质量。
                mavlink_msg_odometry_decode(&message, &odometry);  // 不直接测试内部估计量，核对整个编码链路。
                assert(odometry.frame_id == MAV_FRAME_LOCAL_FRD);  // 世界位置和姿态使用固定局部系。
                assert(odometry.child_frame_id == MAV_FRAME_BODY_FRD);  // 速度按机体前、右、下表达。
                assert(odometry.quality == 80 && std::abs(odometry.z + 3) < 0.01);  // 只有高度可用，向地坐标应约 -3 m。
                assert(odometry.pose_covariance[0] == 10000 && std::isnan(odometry.vx));  // 不可信的水平位置和速度不能装成高质量输出。
                received_odometry = true;  // 握手、对时、定位和回包已串起来。
            } else {  // 除上述消息外只允许主控自己的周期心跳。
                assert(message.msgid == MAVLINK_MSG_ID_HEARTBEAT);  // 其他意外上行立即报断言。
            }
        }
        if (synchronized) {  // 用相互一致的着地、姿态和 IMU 量测模拟飞机停在台架上。
            const auto sample_us = static_cast<uint64_t>(  // 飞控的高分辨率 IMU 时间用 us。
                static_cast<int64_t>(monotonic_us()) + offset_ns / 1000);  // 从同一偏移量算飞控时刻，避免报时间异常。
            mavlink_message_t message{};  // 每个载荷编码后先写出，再复用消息变量。
            mavlink_msg_extended_sys_state_pack(1, 1, &message, MAV_VTOL_STATE_UNDEFINED,  // 本用例不需要垂直起降模式。
                                                MAV_LANDED_STATE_ON_GROUND);  // 主控必须有明确着地消息才允许台架回传。
            peer.Send(message);  // 把着地反馈排在姿态和 IMU 之前。
            mavlink_msg_attitude_pack(1, 1, &message, static_cast<uint32_t>(sample_us / 1000),  // 姿态消息的开机时间用 ms。
                                       0, 0, 1.57079632679F, 0, 0, 0);  // 水平朝东，PX4 的 NED 偏航为 π/2，三个轴都不转。
            peer.Send(message);  // 给随后的 IMU 一条新鲜姿态参考。
            mavlink_highres_imu_t imu{};  // 未赋的角速度和水平比力保持零。
            imu.time_usec = sample_us;  // IMU 样本与姿态来自同一飞控时钟。
            imu.zacc = -9.80665F;  // 静止比力向上，FRD 的下轴读数为 -1 g。
            imu.abs_pressure = 1013.25F;  // 给一组可用的气压参考，hPa。
            imu.fields_updated = HIGHRES_IMU_UPDATED_ABS_PRESSURE | 0x3f;  // 更新气压以及三轴加速度、三轴陀螺。
            mavlink_msg_highres_imu_encode(1, 1, &message, &imu);  // 以合格 PX4 组件身份打包。
            peer.Send(message);  // 触发主控惯性预测和气压融合。
        }
        sleep_ms(2);  // 给下一轮收包和融合留间隔，不忙等。
    }
    assert(intervals == 3 && synchronized && received_odometry);  // 三条配置、对时往返和降级里程计缺一不可。
    peer.Heartbeat(true);  // 模拟飞控解锁，台架输出应马上收住。
    sleep_ms(2);  // 让解锁字节到达虚拟串口。
    const auto armed_deadline = monotonic_us() + 45000;  // 用 45 ms 的窗口观察后续上行是否夹带里程计。
    do {  // 至少驱动一拍，让主控吃到解锁心跳。
        assert(app.OnboardTask(error) == TaskResult::Running);  // 解锁只禁止台架数据，不代表主控要停。
        for (const auto& message : peer.Read()) {  // 观察整个窗口内从串口发出的消息。
            assert(message.msgid == MAVLINK_MSG_ID_HEARTBEAT ||  // 心跳应继续维持链路。
                   message.msgid == MAVLINK_MSG_ID_TIMESYNC);  // 对时可继续，但不应再收到 ODOMETRY。
        }
        sleep_ms(2);  // 重复覆盖多个任务周期。
    } while (monotonic_us() < armed_deadline);  // 在固定时间内持续确认没有越过回传门禁。
    if (reason == StopReason::Hangup) {  // 第一条退出路径，从驱动层制造物理断线等价事件。
        peer.HangUp();  // 关掉飞控端，主控实际读到挂断。
    } else if (reason == StopReason::Sensor) {  // 第二条退出路径，链路没断但测距器坏了。
        sensor_state->fail = true;  // 下一拍返回测距故障。
    } else {  // 第三条是正常退出，不制造硬件错误。
        running = 0;  // 模拟 Ctrl+C 的处理器清零运行标志。
    }
    const bool signal = reason == StopReason::Signal;  // 正常信号与设备故障的终态应不同。
    assert(app.OnboardTask(error) == (signal ? TaskResult::Finished : TaskResult::Fault));  // Ctrl+C 正常结束，另外两种必须明确报 Fault。
    assert(error.empty() == signal);  // 正常结束不留故障；出错要给上层可查的诊断。
    assert(app.OnboardDeInit(error) && sensor_state->stopped);  // 三条路径都必须清理主控并真正调用设备停机。
}

#if defined(ONBOARD_WITH_VISION) && defined(MOCK_CVIRUNTIME_PATH)  // 以下用内存图像和假张量跑视觉联合测试。
/* ===================== NPU 视觉 + PnP + 串口联合闭环测试 ===================== */

class FakeCamera final : public CameraDevice {  // 用一张内存图替代相机，让视觉线程能走完一次取帧和推理。
public:  // 对主控仍呈现普通相机接口。
    bool Init(const Camera_Init_Config_s&, std::string&) override {  // 图像内容固定，不依赖配置里的帧源路径。
        auto img = std::make_shared<nano_armor_vision::PpmImage>();  // 像素缓冲由发布者与消费者共同持有。
        img->width = 640;  // 造图宽度，和测试标定一致，px。
        img->height = 480;  // 造图高度，和测试标定一致，px。
        img->rgb.assign(640u * 480u * 3u, 64);  // 模型输出另行注入，像素只需是一张尺寸正确的有效彩图。
        image_ = std::move(img);  // 后续窄接口只发布只读图。
        emitted_ = false;  // 每次重新启动都能再发一帧。
        return true;  // 内存图就绪，无需等待摄像头。
    }

    CameraPoll Task(uint64_t now_us, CameraRawFrame& frame, std::string&) override {  // 只提供一次新图，便于把结果和输入唯一对应。
        if (emitted_) {  // 发布过就不再把旧图当新图。
            return CameraPoll::Idle;  // 主循环仍可继续处理串口和测距。
        }
        emitted_ = true;  // 这次发布后，后续轮询应继续空闲。
        frame.local_time_us = now_us;  // 直接把轮询时刻当采样时刻，us。
        frame.sequence = 1;  // 一次启动只有第一帧。
        frame.image = image_;  // 共享只读缓冲，不重复搬像素。
        return CameraPoll::Frame;  // 通知主控可投递给视觉任务。
    }

    void DeInit() override {}  // 没有打开设备，内存图由智能指针管理。

private:  // 单帧夹具只保存图和发布标记。
    std::shared_ptr<const nano_armor_vision::PpmImage> image_{};  ///< 替身发布的静态 RGB 图。
    bool emitted_{false};  ///< 这次启动是否已经发过图。
};

void testVisionIntegrationAndFault() {  // 从可计算真值的四角点喂入假 NPU，再测推理故障是否传到主控。
    using namespace nano_armor_vision;  // 用实际模型布局、颜色标签和标定参数。

    const std::array<Eigen::Vector3d, 4> small_plate{  // 定义以小板中心为原点的 135×55 mm 共面四角。
        Eigen::Vector3d(-0.0675, 0.0275, 0.0),  // 左下，单位 m。
        Eigen::Vector3d(-0.0675, -0.0275, 0.0),  // 左上，单位 m。
        Eigen::Vector3d(0.0675, -0.0275, 0.0),  // 右上，单位 m。
        Eigen::Vector3d(0.0675, 0.0275, 0.0),  // 右下，单位 m。
    };
    const std::array<Eigen::Vector3d, 4> large_plate{  // 同时配置 225×55 mm 大板，让选错模板时能测出距离偏差。
        Eigen::Vector3d(-0.1125, 0.0275, 0.0),  // 大板左下，单位 m。
        Eigen::Vector3d(-0.1125, -0.0275, 0.0),  // 大板左上，单位 m。
        Eigen::Vector3d(0.1125, -0.0275, 0.0),  // 大板右上，单位 m。
        Eigen::Vector3d(0.1125, 0.0275, 0.0),  // 大板右下，单位 m。
    };

    const Eigen::Vector3d expected_cam_m(0.04, -0.03, 0.85);  // 给板中心一个已知相机坐标，右、下、前各轴单位 m。
    Eigen::Matrix3d cam_to_body_rot;  // 相机 RDF 换到机身 FLU 的安装旋转。
    cam_to_body_rot << 0.0, 0.0, 1.0,  // 相机光轴向前就是机体前向。
                      -1.0, 0.0, 0.0,  // 相机右向反号得到机体左向。
                       0.0, -1.0, 0.0;  // 相机下向反号得到机体上向。
    const Eigen::Vector3d cam_to_body_trans(0.06, 0.01, -0.02);  // 相机安装点不在机体原点，故意加三轴平移，m。
    const Eigen::Vector3d expected_body_m = cam_to_body_rot * expected_cam_m + cam_to_body_trans;  // 手算机体系真值，检查是否漏掉安装平移或换轴。

    const cv::Matx33d cam_mat(520.0, 0.0, 319.5, 0.0, 515.0, 239.5, 0.0, 0.0, 1.0);  // 用非等焦距和明确主点造测试图像坐标，单位 px。
    const cv::Matx<double, 1, 5> dist_coeffs(0.0, 0.0, 0.0, 0.0, 0.0);  // 先排除镜头畸变，专测解码和 PnP。
    std::vector<cv::Point3d> obj_pts;  // 存放 OpenCV 所需的三维板角点。
    for (const auto& pt : small_plate) {  // 按定位模板的顺序投影小板。
        obj_pts.emplace_back(pt.x(), pt.y(), pt.z());  // 逐轴转成 OpenCV 的点类型，不改数值或顺序。
    }
    std::vector<cv::Point2d> img_pts;  // 接收供网络输出使用的真实像素位置。
    cv::projectPoints(obj_pts, cv::Vec3d(0.0, 0.0, 0.0),  // 目标板正对镜头，不绕中心转。
                      cv::Vec3d(expected_cam_m.x(), expected_cam_m.y(), expected_cam_m.z()),  // 平移真值用于生成可逆的视角。
                      cam_mat, dist_coeffs, img_pts);  // 先正向投影，生产代码再反解同一个三维位置。

    /* 按 v8-21 布局编码候选框（项目点序 LB,LT,RT,RB 对应原始输出角点序 1,0,3,2） */
    constexpr std::size_t stride = kArmorCandidateCount;  // YOLOv8 输出按特征排通道，跨一通道要跳过全部候选。
    constexpr std::array<int, 4> proj_to_raw{1, 0, 3, 2};  // 小板几何角点顺序转回网络的原始顺序。
    std::vector<float> tensor(static_cast<std::size_t>(kArmorFeatureCount) * stride, 0.0F);  // 零填所有字段，只让候选 0 有分数。
    tensor[0u * stride + 0u] = 1.0F;       // 候选 0 的颜色通道选蓝。
    tensor[(4u + 3u) * stride + 0u] = 0.92F; // 3 号类别分数 0.92，足以通过筛选。
    for (int i = 0; i < 4; ++i) {  // 把四个投影点逐个写入假检测结果。
        const auto raw_idx = static_cast<std::size_t>(proj_to_raw[i]);  // 不混淆 PnP 模板编号和模型编号。
        tensor[(13u + raw_idx * 2u) * stride + 0u] = static_cast<float>(img_pts[i].x);  // 第 13 通道起交错存每个角的像素 x。
        tensor[(13u + raw_idx * 2u + 1u) * stride + 0u] = static_cast<float>(img_pts[i].y);  // 相邻通道写同一个角的像素 y。
    }

    std::array<char, 64> tensor_tmpl{"/tmp/drone-onboard-tensor-XXXXXX"};  // 用临时文件把张量交给假推理库。
    const int tfd = mkstemp(tensor_tmpl.data());  // 申请本次测试独占的模型输入文件名。
    assert(tfd >= 0);  // 无写入路径时止步于夹具错误。
    close(tfd);  // 接下来由二进制输出流打开文件。
    const std::string tensor_path = std::string(tensor_tmpl.data());  // 保留给假模型配置和结束后的清理。
    {  // 离开作用域就关闭并刷出张量文件，推理线程之后再读。
        std::ofstream out(tensor_path, std::ios::binary | std::ios::trunc);  // 直接写 float 字节，不做文本格式化。
        out.write(reinterpret_cast<const char*>(tensor.data()),  // 以字节视图交给输出流。
                  static_cast<std::streamsize>(tensor.size() * sizeof(float)));  // 假库按完整张量大小读取。
        assert(out.good());  // 写入失败不应误报成 PnP 失败。
    }

    std::array<char, 64> log_tmpl{"/tmp/drone-onboard-vislog-XXXXXX"};  // 单独留一份真实主控的 JSONL 输出。
    const int lfd = mkstemp(log_tmpl.data());  // 日志与其他试例隔离。
    assert(lfd >= 0);  // 确认可以创建日志。
    close(lfd);  // 之后交给主控日志接口打开。
    const std::string log_path = std::string(log_tmpl.data());  // 测试只通过实际输出观察视觉结果。

    /* 1. 验证正常 NPU 推理 + IPPE PnP + JSONL 输出与串口并发运行 */
    {  // 正常用例的设备和串口独立于下面的故障用例。
        FlightPeer peer;  // 飞控端仍发真实 MAVLink 字节。
        Onboard_Init_Config_s config;  // 基础链路和视觉共用一个主控实例。
        config.flight_controller.serial.device = peer.name;  // 打开虚拟串口从端。
        config.flight_controller.serial.lock_path = peer.lock_path;  // 本用例使用独立设备锁。
        config.localization.initial_position_m = {1.0, 2.0, 0.3};  // 给定位模块确定的初始 ENU 位置，m。
        config.sensors.push_back(Tof_Init_Config_s{});  // 配一颗假测距器，让主控仍处理完整硬件列表。
        config.localization.mounts.push_back(config.sensors.back().mount);
        config.log = log_path;  // 从真实 JSONL 输出采集视觉检查项。

        config.vision.enabled = true;  // 取到图后实际启动视觉路径。
        config.vision.timeout_us = 2000000;  // 单帧替身最多容许 2 s 不出新图。
        auto& wcfg = config.vision.worker;  // 单独配置视觉工作线程的模型和标定。
        wcfg.model_path = "tensor-file:" + tensor_path;  // 假 NPU 读取已造好的候选输出。
        wcfg.library_path = MOCK_CVIRUNTIME_PATH;  // 只替代硬件推理库，不跳过实际解码和 PnP。
        wcfg.width = 640;  // 推理画面宽度与四角点投影一致，px。
        wcfg.height = 480;  // 推理画面高度与投影一致，px。
        wcfg.decode.my_color = ArmorSelfColor::kRed; // 己方设为红色，蓝色候选应留下。
        wcfg.enable_pnp = true;  // 四角点必须反解成三维位置。
        wcfg.calibration.width = 640;  // 标定原图宽度与替身图一致，不需要缩放内参。
        wcfg.calibration.height = 480;  // 标定原图高度同样保持一致。
        wcfg.calibration.fx_px = 520.0;  // 使用造图时的横向焦距，px。
        wcfg.calibration.fy_px = 515.0;  // 使用造图时的纵向焦距，px。
        wcfg.calibration.cx_px = 319.5;  // 给出原图光心横坐标，px。
        wcfg.calibration.cy_px = 239.5;  // 给出原图光心纵坐标，px。
        wcfg.calibration.small_object_points_m = small_plate;  // 小板是本次投影实际使用的模板。
        wcfg.calibration.large_object_points_m = large_plate;  // 大板模板也存在，但不应被选中。
        wcfg.calibration.object_points_definition = "plate center";  // 角点坐标以板中心为原点，反解目标也是板中心。
        wcfg.calibration.camera_to_body_rotation = cam_to_body_rot;  // 相机右下前换到机体前左上。
        wcfg.calibration.camera_to_body_translation_m = cam_to_body_trans;  // 叠加相机安装位置，单位 m。

        auto sensor = std::make_unique<FakeTof>();  // 用内存帧提供测距数据。
        auto* sensor_state = sensor.get();  // 结束后仍可验证替身停机。
        std::vector<std::unique_ptr<TofDevice>> devices;  // 和装机时一样传入设备列表。
        devices.push_back(std::move(sensor));  // 把测距器所有权交给主控。
        OnboardInstance app(std::move(devices), std::make_unique<FakeCamera>());  // 保留完整的软件链路，只替换硬件。

        volatile std::sig_atomic_t running = 1;  // 正常用例由测试主动结束。
        std::string error;  // 初始化或执行失败时保留诊断。
        assert(app.OnboardInit(config, &running, error));  // 模型、虚拟串口和替身驱动均应准备好。
        peer.Heartbeat();  // 飞控初次报到。

        bool got_vision_record = false;  // 以实际日志出现有效视觉结果为通过条件。
        const auto deadline = monotonic_us() + 3000000;  // 异步视觉线程最多等待 3 s。
        while (monotonic_us() < deadline && !got_vision_record) {  // 主控持续轮询，不阻塞在等视觉的位置。
            assert(app.OnboardTask(error) == TaskResult::Running);  // 正常候选解码期间主循环不能报错。
            peer.Heartbeat();  // 持续刷新飞控在线状态。
            std::ifstream log_in(log_path);  // 每拍重新查看主控已写出的记录。
            for (std::string line; std::getline(log_in, line);) {  // JSONL 一行一个独立事件。
                if (line.empty()) continue;  // 无事件行不需要解析。
                const auto rec = nlohmann::json::parse(line);  // 输出必须是消费者能读取的真实 JSON。
                if (rec.value("type", "") == "vision") {  // 串口和测距日志不是本段检查目标。
                    assert(rec.at("pnp_valid").get<bool>());  // 四个角必须足以求出有效姿态和位置。
                    assert(rec.at("class_id").get<int>() == 3);  // 特征第 3 类要正确解回。
                    assert(rec.at("color_id").get<int>() == 0);  // 候选蓝色在协议里是 0。
                    assert(rec.at("corners_px").size() == 4);  // 模型的四个角点都要送到输出。
                    assert(rec.at("candidates").size() == 1);  // 全零背景候选不能被识别成目标。
                    assert(rec.at("image_size").at(0).get<int>() == 640);  // 记录保留原图宽度，便于按像素绘图。
                    const auto body = rec.at("body_flu_m");  // 核对最终机体系坐标，而不止相机坐标。
                    const Eigen::Vector3d actual_body(body.at(0).get<double>(),  // FLU 前向分量，m。
                                                      body.at(1).get<double>(),  // FLU 左向分量，m。
                                                      body.at(2).get<double>());  // FLU 上向分量，m。
                    assert((actual_body - expected_body_m).norm() < 0.01);  // 三维误差必须小于 1 cm，能查出板尺寸和安装外参错误。
                    got_vision_record = true;  // 真实回调已走到日志出口。
                    break;  // 这一条已足以核对视觉结果。
                }
            }
            sleep_ms(2);  // 给后台工作线程运行时间。
        }
        assert(got_vision_record);  // 超时没拿到结果同样算失败。
        running = 0;  // 模拟正常退出，不再提交新图。
        assert(app.OnboardTask(error) == TaskResult::Finished);  // 主控应识别停机请求。
        assert(app.OnboardDeInit(error) && sensor_state->stopped);  // 正常路径也必须退出工作线程并停测距。
    }

    /* 2. 验证 NPU 前向致命异常时主控检测故障并安全释放硬件 */
    {  // 另起一套夹具，不让前一个用例遗留的日志或状态影响故障判断。
        FlightPeer peer;  // 串口保持正常，排除飞控链路故障。
        Onboard_Init_Config_s config;  // 故障只从视觉前向推理注入。
        config.flight_controller.serial.device = peer.name;  // 使用新建的虚拟串口。
        config.flight_controller.serial.lock_path = peer.lock_path;  // 设备锁也与正常用例隔离。
        config.localization.initial_position_m = {1.0, 2.0, 0.3};  // 仍给主控有效初始位置。
        config.sensors.push_back(Tof_Init_Config_s{});  // 测距器保持正常。
        config.localization.mounts.push_back(config.sensors.back().mount);
        config.log.clear();  // 用主控返回的错误诊断，不分析日志。

        config.vision.enabled = true;  // 必须实际进入视觉路径才触发故障。
        auto& wcfg = config.vision.worker;  // 只配足够到达前向推理的参数。
        wcfg.model_path = "detector-forward-fail";  // 假推理库认这个名字，初始化成功但前向返回故障。
        wcfg.library_path = MOCK_CVIRUNTIME_PATH;  // 从替身库稳定注入错误，不依赖真 NPU。
        wcfg.width = 640;  // 保持图像宽度和假相机相同。
        wcfg.height = 480;  // 保持图像高度和假相机相同。
        wcfg.decode.my_color = ArmorSelfColor::kBoth;  // 颜色选择不应影响推理报错传播。
        wcfg.enable_pnp = false;  // 不需要 PnP，排除标定引起的启动或解算错误。

        auto sensor = std::make_unique<FakeTof>();  // 提供独立的正常测距替身。
        auto* sensor_state = sensor.get();  // 测试保留停机标记的读取权。
        std::vector<std::unique_ptr<TofDevice>> devices;  // 配置和设备仍一一对应。
        devices.push_back(std::move(sensor));  // 主控负责设备生命周期。
        OnboardInstance app(std::move(devices), std::make_unique<FakeCamera>());  // 假相机发一张图就能触发失败的前向推理。

        volatile std::sig_atomic_t running = 1;  // 不主动停机，等工作线程自己报错。
        std::string error;  // 接收从视觉线程一路传出的错误。
        assert(app.OnboardInit(config, &running, error));  // 必须先正常启动，才能证明测到的是运行期故障。
        peer.Heartbeat();  // 保持已握手的 PX4 链路。

        TaskResult status = TaskResult::Running;  // 记录主循环何时由运行切成故障。
        const auto deadline = monotonic_us() + 3000000;  // 给异步推理故障最长 3 s 传回主控。
        while (monotonic_us() < deadline && status == TaskResult::Running) {  // 持续轮询直到主控看见异常。
            status = app.OnboardTask(error);  // 不手动调用报错，走正式线程状态检查。
            peer.Heartbeat();  // 持续排除心跳掉线导致的 Fault。
            sleep_ms(2);  // 给视觉工作线程让出运行时间。
        }
        assert(status == TaskResult::Fault);  // 视觉致命故障不能被吞掉，也不是正常退出。
        assert(error.find("vision inference error") != std::string::npos);  // 错误必须指向推理，而非其他子系统。
        assert(app.OnboardDeInit(error) && sensor_state->stopped);  // 某个工作线程故障后，其他正常设备也必须停掉。
    }

    unlink(tensor_path.c_str());  // 假模型已退场，删除测试张量文件。
    unlink(log_path.c_str());  // 视觉断言完成后回收临时日志。
}

class MultiFrameCamera final : public CameraDevice {  // 把同一幅内存场景按节拍发成新帧，供并发闭环跑多拍。
public:  // 主控仍从相机接口看到带时刻和递增编号的图像。
    explicit MultiFrameCamera(std::shared_ptr<const nano_armor_vision::PpmImage> image)  // 测试预先做好标签场景。
        : image_(std::move(image)) {}  // 共享图像，不为每一帧复制像素。

    bool Init(const Camera_Init_Config_s&, std::string&) override {  // 重新启动时把帧号和发图计时清零。
        seq_ = 0;  // 第一帧的编号应为 1。
        last_emit_us_ = 0;  // 允许启动后第一次轮询直接发图。
        return true;  // 无须等待实际摄像头。
    }

    CameraPoll Task(uint64_t now_us, CameraRawFrame& frame, std::string&) override {  // 主控可能高频查询，但相机按相对慢的节拍生产。
        if (last_emit_us_ != 0 && now_us - last_emit_us_ < 25000) {  // 两帧至少间隔 25 ms，约 40 Hz。
            return CameraPoll::Idle;  // 没到节拍就继续做别的任务。
        }
        last_emit_us_ = now_us;  // 记录发图时刻，作为下一帧最短间隔起点。
        frame.local_time_us = now_us;  // 本机采样时间随每帧更新，us。
        frame.sequence = ++seq_;  // 内容虽相同，编号递增使其被识别为新图。
        frame.image = image_;  // 多个消费者可共用这幅只读场景。
        return CameraPoll::Frame;  // 保留真实相机的就绪语义。
    }

    void DeInit() override {}  // 内存图由智能指针释放，不占相机描述符。

private:  // 只保存一幅图与发图计数。
    std::shared_ptr<const nano_armor_vision::PpmImage> image_{};  ///< 用于每帧的只读相机视图。
    uint64_t seq_{0};  ///< 已发图的帧号。
    uint64_t last_emit_us_{0};  ///< 最近发图的本机时刻，us。
};

/* ===================== 共享内存相机与标签观测 ===================== */

void testShmCameraDeviceAndHwGrayAprilTag() {  // 用真实 POSIX 共享内存模拟相机晚启动、重启及灰度旁路。
    constexpr int kWidth = 640;  // 造图宽度，px。
    constexpr int kHeight = 480;  // 造图高度，px。
    constexpr std::size_t kPixels = 640U * 480U;  // 灰度字节数，也是帧的像素数。
    constexpr uint32_t kFlags = DRONE_CAM_SLOT_FLAG_HAS_RGB | DRONE_CAM_SLOT_FLAG_HAS_GRAY;  // 生产者同帧提供 RGB 和硬件灰度。
    const std::string name = "/drone_ut_shm_" + std::to_string(::getpid());  // 用进程号隔离并行测试。

    const auto camera = MakeCameraDevice();  // 不换相机驱动，实际从共享区读帧。
    Camera_Init_Config_s camera_config{};  // 用帧路径决定选哪个后端。
    camera_config.frame_path = "shm://" + name;  // 强制走共享内存分支。
    camera_config.poll_interval_us = 1000;  // 允许每隔 1 ms 查询一张新图。
    std::string error;  // 用于报告初始化和取帧问题。
    CameraRawFrame frame{};  // 暂存首次发布的完整相机观测。
    assert(camera->Init(camera_config, error));  // 生产者还没建共享区时消费者也应能初始化。
    assert(camera->Task(1000, frame, error) == CameraPoll::Idle);  // 等相机启动不是故障，也不能凭空出图。

    apriltag_family_t* family = tag36h11_create();  // 使用真实标签家族，不手画一块无法解码的黑白图。
    assert(family != nullptr);  // 确认标签字典已创建。
    image_u8_t* tag = apriltag_to_image(family, 0);  // 输出 ID 0 的黑白格图案。
    assert(tag != nullptr);  // 生成失败时不能访问像素。
    cv::Mat gray(kHeight, kWidth, CV_8UC1, cv::Scalar(255));  // 在纯白场景上放一个标签，背景不产生其他图案。
    cv::Mat tag_region = gray(cv::Rect(236, 124, 200, 200));  // 标签区域靠近画面中心，尺寸 200×200 px。
    const cv::Mat tag_pixels(tag->height, tag->width, CV_8UC1, tag->buf,  // 只包装标签原有像素，不另分配缓冲。
                             static_cast<std::size_t>(tag->stride));  // 每行跨度按标签库提供的值，不假定行尾无填充。
    cv::resize(tag_pixels, tag_region, tag_region.size(), 0.0, 0.0, cv::INTER_NEAREST);  // 最近邻放大保留黑白格边界。
    image_u8_destroy(tag);  // 缩放已写入画布，原始标签像素可以释放。
    tag36h11_destroy(family);  // 后续检测器初始化时会自己创建字典。
    cv::Mat rgb;  // 构造与灰度像素等价的彩图作为对照。
    cv::cvtColor(gray, rgb, cv::COLOR_GRAY2RGB);  // 三个颜色通道同亮度，软件转灰应得到相同场景。

    const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);  // 像采集进程一样独占创建可写共享区。
    assert(fd >= 0);  // 不能复用遗留的同名缓冲。
    void* mapping = ::ftruncate(fd, sizeof(DroneCameraShmRing)) == 0  // 先扩成协议规定的整个环形区尺寸。
        ? ::mmap(nullptr, sizeof(DroneCameraShmRing), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0)  // 映射后写入才能被相机驱动看到。
        : MAP_FAILED;  // 扩容失败不尝试访问不足长度的映射。
    const int close_result = ::close(fd);  // 映射成功后由映射持有，无须继续开着描述符。
    if (mapping == MAP_FAILED) {  // 启动失败也回收测试自己创建的名字。
        ::shm_unlink(name.c_str());  // 避免夹具失败留下下一次无法打开的文件。
    }
    assert(mapping != MAP_FAILED && close_result == 0);  // 只有映射完整且描述符已关闭才继续填图。
    auto* ring = ::new (mapping) DroneCameraShmRing;  // 直接在映射位置构造环，不把另一个堆对象误当共享区。
    const auto write_first_frame = [&](uint64_t session, uint64_t timestamp_us) {  // 每轮重启都发第 1 帧，变化的是会话和时间。
        drone_cam_shm_init_ring(ring, session);  // 模拟相机端初始化新会话。
        uint32_t slot_index = 0;  // 接收本次写入的槽号。
        auto* slot = drone_cam_shm_write_begin(ring, 1, &slot_index);  // 写完前消费者不能读走这个槽。
        std::copy_n(rgb.data, kPixels * 3U, slot->rgb);  // 发布供装甲板等彩色消费者使用的彩图。
        std::copy_n(gray.data, kPixels, slot->gray);  // 发布采集端现成的单通道灰度。
        drone_cam_shm_write_commit(ring, slot_index, 1, timestamp_us, kWidth, kHeight, kFlags);  // 像素和元数据同时生效。
    };  // 第一次启动和重启共用发布代码。

    write_first_frame(1001, 2000);  // 原先还没上线的相机开始提供第 1 帧。
    const auto first_poll = camera->Task(2000, frame, error);  // 驱动应在下一拍连上共享内存。
    CameraRawFrame restarted_frame{};  // 保留两份输出，才能分别核对时间和帧号。
    write_first_frame(2002, 3000);  // 会话号变了，帧号仍从 1 开始。
    const auto restart_poll = camera->Task(3000, restarted_frame, error);  // 消费者不能把新会话第 1 帧判为重复。
    camera->DeInit();  // 先关闭消费者映射，再回收生产者端。
    const int unmap_result = ::munmap(mapping, sizeof(DroneCameraShmRing));  // 释放本用例写侧的映射。
    const int unlink_result = ::shm_unlink(name.c_str());  // 删除系统中的共享区名字。

    assert(unmap_result == 0 && unlink_result == 0);  // 临时资源必须完整收回。
    assert(first_poll == CameraPoll::Frame && frame.sequence == 1 && frame.local_time_us == 2000);  // 第一次发现生产者时要交付第 1 帧及原时间戳。
    assert(frame.image != nullptr && frame.gray != nullptr && frame.gray->size() == kPixels);  // 相机未裁掉任何一种启用的格式。
    assert(std::equal(frame.gray->begin(), frame.gray->end(), gray.data));  // 驱动交付的灰度内容和写入的逐字节一致。
    assert(restart_poll == CameraPoll::Frame && restarted_frame.sequence == 1 &&  // 序号相同不代表仍是同一帧。
           restarted_frame.local_time_us == 3000);  // 用新采集时间证明完成了重连续读。

    AprilTag_Init_Config_s apriltag_config{};  // 让同一检测器比较软件转灰和现成灰度。
    apriltag_config.enabled = true;  // 必须实际进入标签解码。
    apriltag_config.fy_px = apriltag_config.fx_px;  // 这幅无透视的正方形标签使用等焦距。
    AprilTagLandmark landmark{};  // 只有一个可匹配的地图锚点。
    landmark.id = 0;  // 字典 ID 要与生成的标签一致。
    constexpr double kHalfPi = 1.5707963267948966;  // 用直角将标签安装到竖直墙面，单位 rad。
    landmark.rpy_enu_rad = {kHalfPi, 0.0, -kHalfPi};  // 设置固定的标签世界朝向。
    apriltag_config.landmarks.push_back(landmark);  // 检测到 ID 0 后有已知世界位姿可供反解。

    AprilTagObsInstance apriltag;  // 实际 AprilTag 工作实例。
    assert(apriltag.Init(apriltag_config, error));  // 确认标定和锚点有效。
    AprilTagObservation obs_rgb{};  // 存放走软件转灰的解算结果。
    AprilTagObservation obs_hw{};  // 存放直接使用硬件灰度的解算结果。
    const ImuTiltSnapshot imu{};  // 这段只比较两种像素路径，不提供倾角参考。
    assert(apriltag.ProcessFrame(*frame.image, frame.sequence, frame.local_time_us,  // 同一张图和同一时间喂两次。
                                 false, imu, obs_rgb, error, nullptr));  // 不传灰度指针则从 RGB 转灰。
    assert(apriltag.ProcessFrame(*frame.image, frame.sequence, frame.local_time_us,  // 第二次保持所有几何输入不变。
                                 false, imu, obs_hw, error, frame.gray.get()));  // 传入现成灰度，直接给检测器看。
    assert(!obs_rgb.used_hw_gray && obs_hw.used_hw_gray);  // 两次必须真正经过不同灰度路径。
    assert(nlohmann::json::parse(FormatAprilTagJsonLine(obs_hw)).at("hw_gray").get<bool>());  // 日志也应标出硬件灰度，便于现场定位负载。
    assert(obs_rgb.tag_id == 0 && obs_rgb.accepted && obs_hw.tag_id == 0 && obs_hw.accepted);  // 两种路径都应识别并接纳同一个锚点。
    assert(std::abs(obs_rgb.yaw_obs_rad - obs_hw.yaw_obs_rad) < 1e-4);  // 省去转灰不能改变解出的航向，容差 rad。
    assert((obs_rgb.camera_rdf_m - obs_hw.camera_rdf_m).norm() < 1e-3);  // 相机右、下、前三轴位置应在 1 mm 内一致。
}

/* ===================== 标签 ROI 跟踪与重搜 ===================== */

struct AprilTagTestFrame {  // 同一场景同时保留两种颜色表示，供取帧和检测测试重用。
    nano_armor_vision::PpmImage image;  ///< 原图尺寸与 RGB 像素。
    std::vector<uint8_t> gray;  ///< 对应原图的 8 位单通道亮度。
};

AprilTagTestFrame makeAprilTagTestFrame(const cv::Rect& tag_bounds) {  // 把同一个标签放到指定像素区域，精确控制它是否还在旧窗口里。
    AprilTagTestFrame frame{};  // 同时构造彩色和灰度版本。
    frame.image.width = 640;  // 用实际协议测试的图宽，px。
    frame.image.height = 480;  // 用实际协议测试的图高，px。
    const std::size_t pixel_count = 640U * 480U;  // 灰度缓冲的字节数。
    frame.gray.assign(pixel_count, 255U);  // 纯白背景不会混入新的标记。
    frame.image.rgb.resize(pixel_count * 3U);  // 为三个颜色通道一次分配到位。

    apriltag_family_t* family = tag36h11_create();  // 按实际标签家族生成图案。
    assert(family != nullptr);  // 标签字典申请失败时停止构图。
    image_u8_t* tag = apriltag_to_image(family, 0);  // 全部 ROI 用例固定识别 ID 0。
    assert(tag != nullptr);  // 没有标签像素就无法测试跟踪。
    cv::Mat gray(frame.image.height, frame.image.width, CV_8UC1, frame.gray.data());  // 用 Mat 包装灰度缓冲，写画布即更新输出。
    cv::Mat tag_region = gray(tag_bounds);  // 选一块共享原像素的子视图，不另外复制白底。
    const cv::Mat tag_pixels(tag->height, tag->width, CV_8UC1, tag->buf,  // 用标签库原始缓冲作为缩放源。
                             static_cast<std::size_t>(tag->stride));  // 行跨度带上可能存在的填充。
    cv::resize(tag_pixels, tag_region, tag_region.size(), 0.0, 0.0, cv::INTER_NEAREST);  // 最近邻放大后仍是整齐黑白格。
    image_u8_destroy(tag);  // 画布已写好，释放原始小图。
    tag36h11_destroy(family);  // 下一次造图可以重新建立字典。

    cv::Mat rgb(frame.image.height, frame.image.width, CV_8UC3, frame.image.rgb.data());  // 直接写进输出的彩图空间。
    cv::cvtColor(gray, rgb, cv::COLOR_GRAY2RGB);  // 两个版本保持同一亮度几何。
    return frame;  // 调用者按需要选择灰度直通或彩色路径。
}

AprilTag_Init_Config_s makeAprilTagRoiTestConfig() {  // 共用一组能在几帧内测到跟踪、刷新和重找的配置。
    AprilTag_Init_Config_s config{};  // 未涉及的检测参数用正常默认值。
    config.enabled = true;  // 确保处理真实标签而非空跑。
    config.fy_px = config.fx_px;  // 方形正视标签使用横纵相同的焦距。
    config.roi_tracking = true;  // 找到标记后允许下一帧只在邻近区域搜索。
    config.roi_expand_scale = 1.8;  // 比上一帧标签框扩大 1.8 倍，给小幅位移留余地。
    config.roi_min_size_px = 128;  // 窗口最小尺度为 128 px，防止裁得太紧。
    config.roi_max_misses = 2;  // 局部连续丢两帧后，下一帧全图重搜。
    config.roi_full_refresh_frames = 4;  // 即使一直跟着，满 4 帧也回全图校验一次。
    AprilTagLandmark landmark{};  // 只要一个世界锚点就能检查 ID 与姿态。
    landmark.id = 0;  // 和合成位图的编号一致。
    constexpr double kHalfPi = 1.5707963267948966;  // 90° 墙面旋转用 rad 表示。
    landmark.rpy_enu_rad = {kHalfPi, 0.0, -kHalfPi};  // 给标签面一个固定的世界方向。
    config.landmarks.push_back(landmark);  // 把 ID 0 登记成可参与解算的锚点。
    return config;  // 重搜测试可单独覆盖周期刷新设置。
}

AprilTagObservation observeAprilTagTestFrame(AprilTagObsInstance& detector,  // 同一检测器跨帧保留 ROI 跟踪状态。
                                              const AprilTagTestFrame& frame, uint64_t sequence) {  // 每次调用明确指定场景和帧号。
    AprilTagObservation observation{};  // 接收本帧检测、位置和 ROI 诊断。
    std::string error;  // 分开表示处理失败和本帧没找到标记。
    assert(detector.ProcessFrame(frame.image, sequence, sequence * 20000U, false, ImuTiltSnapshot{},  // 模拟 20 ms 一帧，不在这里做起飞前初始化。
                                 observation, error, &frame.gray));  // 给原图灰度，检测器可用窗口视图而非拷贝和重新转灰。
    return observation;  // 调用方按测试阶段检查是否命中和回到全图。
}

void testAprilTagRoiTrackingAndRefresh() {  // 看首帧搜全图，之后只看窗口，定期再搜整张图。
    const auto frame = makeAprilTagTestFrame(cv::Rect(236, 124, 200, 200));  // 标签固定在中间附近，ROI 不应因运动丢失。
    const auto config = makeAprilTagRoiTestConfig();  // 保留每隔 4 帧强制全图更新的规则。
    AprilTagObsInstance detector;  // 持有跨帧的标签位置和窗口。
    std::string error;  // 诊断检测器配置失败。
    assert(detector.Init(config, error));  // 确认启用跟踪且锚点可用。

    const auto obs1 = observeAprilTagTestFrame(detector, frame, 1);  // 第一帧没有位置先验。
    assert(!obs1.roi_used && obs1.tag_id == 0 && obs1.accepted);  // 先在整幅图里找到并接纳标签。
    const auto obs2 = observeAprilTagTestFrame(detector, frame, 2);  // 第二帧应从上一帧位置缩小搜索。
    assert(obs2.roi_used && obs2.used_hw_gray && obs2.tag_id == 0 && obs2.accepted);  // 局部窗口仍直接用现成灰度并得到同一个标记。
    assert(obs2.roi_rect[2] < frame.image.width && obs2.roi_rect[3] < frame.image.height);  // 窗口实际小于原图，不能假跟踪。
    assert(obs2.roi_rect[0] % 16 == 0 && obs2.roi_rect[1] % 16 == 0);  // 窗口偏移保持 16 像素对齐。
    const auto json = nlohmann::json::parse(FormatAprilTagJsonLine(obs2));  // 从主控真实日志格式读取 ROI 诊断。
    assert(json.at("roi_used").get<bool>());  // 日志要区分局部检测和全图。
    assert(json.at("roi_rect") == nlohmann::json(obs2.roi_rect));  // 能用日志窗口与原图叠加对照。
    for (std::size_t index = 0; index < obs1.corners_px.size(); ++index) {  // 四个角都要加回裁剪偏移。
        assert((obs2.corners_px[index] - obs1.corners_px[index]).norm() < 0.5);  // 全局角点和整图检测最多差半个像素。
    }
    assert(std::abs(obs2.yaw_obs_rad - obs1.yaw_obs_rad) < 1e-3);  // 局部搜索不能改变反解航向，容差 rad。
    assert((obs2.camera_rdf_m - obs1.camera_rdf_m).norm() < 1e-3);  // 相机位置结果也应在 1 mm 内相同。

    for (uint64_t sequence : {3U, 4U}) {  // 强制刷新前仍处于连续追踪区间。
        const auto tracked = observeAprilTagTestFrame(detector, frame, sequence);  // 帧号更新但物体不移动。
        assert(tracked.roi_used && tracked.tag_id == 0);  // 中间两帧继续在窗口内跟踪。
    }
    const auto obs5 = observeAprilTagTestFrame(detector, frame, 5);  // 距首次全图检测正好 4 帧。
    assert(!obs5.roi_used && obs5.tag_id == 0);  // 即使还在追踪，也应定时全图刷新。
    const auto obs6 = observeAprilTagTestFrame(detector, frame, 6);  // 刷新结果又可作为新先验。
    assert(obs6.roi_used && obs6.tag_id == 0);  // 刷新不是永久关闭 ROI。
}

void testAprilTagRoiReacquisition() {  // 模拟标签突然移出窗口，确认不会一直困在旧位置。
    const auto left_frame = makeAprilTagTestFrame(cv::Rect(64, 88, 160, 160));  // 开始时标签在图像左侧。
    const auto right_frame = makeAprilTagTestFrame(cv::Rect(416, 192, 160, 160));  // 后续同一 ID 跳到右侧，完全离开旧窗口。
    auto config = makeAprilTagRoiTestConfig();  // 使用连续丢两次后重搜的配置。
    config.roi_full_refresh_frames = 0;  // 关掉定期刷新，证明回到全图是丢帧触发。
    AprilTagObsInstance detector;  // 全程保留同一份跟踪状态。
    std::string error;  // 接收初始化诊断。
    assert(detector.Init(config, error));  // 准备好识别与局部搜索。

    const auto initial = observeAprilTagTestFrame(detector, left_frame, 1);  // 用全图建立左侧位置先验。
    assert(!initial.roi_used && initial.tag_id == 0);  // 第一帧没有窗口也能识别。
    const auto tracked_left = observeAprilTagTestFrame(detector, left_frame, 2);  // 第二帧形成旧 ROI 的基准。
    assert(tracked_left.roi_used && tracked_left.tag_id == 0);  // 先确认旧窗口确实曾跟踪成功。

    for (uint64_t sequence : {3U, 4U}) {  // 让旧窗口连续丢两帧。
        const auto missed = observeAprilTagTestFrame(detector, right_frame, sequence);  // 标签已不在检测器眼前的裁剪区。
        assert(missed.roi_used && missed.roi_rect == tracked_left.roi_rect);  // 还没达回退条件时仍在旧窗口内找。
        assert(missed.detection_count == 0);  // 不能用历史命中伪装成本帧找到目标。
    }
    const auto recovered = observeAprilTagTestFrame(detector, right_frame, 5);  // 达丢失次数阈值后的第一帧。
    assert(!recovered.roi_used && recovered.detection_count == 1 && recovered.tag_id == 0);  // 转全图并在右侧重新识别。
    const auto tracked_right = observeAprilTagTestFrame(detector, right_frame, 6);  // 新位置成为下一帧跟踪先验。
    assert(tracked_right.roi_used && tracked_right.tag_id == 0);  // 恢复局部搜索后仍能命中。
    assert(tracked_right.roi_rect[0] > tracked_left.roi_rect[0] + tracked_left.roi_rect[2]);  // 新窗口已完全移到旧窗口右边。
    for (const auto& corner : tracked_right.corners_px) {  // 检查返回的角点已经转回原图坐标。
        assert(corner.x() >= tracked_right.roi_rect[0] &&  // 像素 x 不越过窗口左边界。
               corner.x() < tracked_right.roi_rect[0] + tracked_right.roi_rect[2]);  // 也不越过右边界。
        assert(corner.y() >= tracked_right.roi_rect[1] &&  // 像素 y 不越过窗口上边界。
               corner.y() < tracked_right.roi_rect[1] + tracked_right.roi_rect[3]);  // 也不越过下边界。
    }
}

void testShmCameraReadMaskAndGrayOnlyAprilTag() {  // 同时发布两种格式，但按消费者需求只搬一种像素。
    const auto fixture = makeAprilTagTestFrame(cv::Rect(236, 124, 200, 200));  // 两种格式包含同一个可检测的标签。
    const std::string name = "/drone_ut_shm_mask_" + std::to_string(::getpid());  // 与其他共享内存试例隔离。
    const auto camera = MakeCameraDevice();  // 用实际相机驱动验证读掩码。
    Camera_Init_Config_s camera_config{};  // 不需要文件输入或真相机。
    camera_config.frame_path = "shm://" + name;  // 走共享内存后端。
    camera_config.poll_interval_us = 1000;  // 本测试的两次发图间隔为 1 ms。
    std::string error;  // 保存相机和检测器错误。
    assert(camera->Init(camera_config, error));  // 驱动可在生产者上线前准备好读侧。

    const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);  // 测试进程代相机创建写侧对象。
    assert(fd >= 0);  // 避免沿用已有的同名对象。
    void* mapping = ::ftruncate(fd, sizeof(DroneCameraShmRing)) == 0  // 保证内存实际有完整的帧环容量。
        ? ::mmap(nullptr, sizeof(DroneCameraShmRing), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0)  // 生产者和被测驱动同时访问同一个对象。
        : MAP_FAILED;  // 长度校验失败不能继续映射。
    const int close_result = ::close(fd);  // 映射持有映射区，描述符不再需要。
    if (mapping == MAP_FAILED) {  // 初始化出错时先还掉系统名字。
        ::shm_unlink(name.c_str());  // 防止后续同 PID 的用例打不开新对象。
    }
    assert(mapping != MAP_FAILED && close_result == 0);  // 确认测试帧源已经能安全发布。
    auto* ring = ::new (mapping) DroneCameraShmRing;  // 环形对象本身位于共享区。
    drone_cam_shm_init_ring(ring, 1001);  // 整个测试保持同一会话，专测格式切换。
    const auto write_frame = [&](uint64_t sequence, uint64_t stamp_us) {  // 每次写两种格式，以证明是读侧选择少搬。
        uint32_t slot_index = 0;  // 接收帧编号对应的槽号。
        auto* slot = drone_cam_shm_write_begin(ring, sequence, &slot_index);  // 暂时锁住正在写的槽。
        std::copy(fixture.image.rgb.begin(), fixture.image.rgb.end(), slot->rgb);  // 彩色数据完整可用。
        std::copy(fixture.gray.begin(), fixture.gray.end(), slot->gray);  // 灰度也完整可用。
        drone_cam_shm_write_commit(ring, slot_index, sequence, stamp_us,  // 发布本帧编号和采样时间。
                                   fixture.image.width, fixture.image.height,  // 交付原始宽高，单位 px。
                                   DRONE_CAM_SLOT_FLAG_HAS_RGB | DRONE_CAM_SLOT_FLAG_HAS_GRAY);  // 两个格式都在共享区。
    };  // 只改变订阅掩码，不改变相机端发布内容。

    CameraRawFrame frame{};  // 两次读取复用同一个输出对象。
    camera->SetReadMask(false, true);  // 只有标签任务要像素，不拷贝三通道 RGB。
    write_frame(1, 1000);  // 第 1 帧按灰度需求读。
    const auto gray_poll = camera->Task(1000, frame, error);  // 驱动应从完整输入只取亮度。
    const CameraRawFrame gray_frame = frame;  // 持有第 1 帧共享指针，切换后仍要能用于检测。
    camera->SetReadMask(true, false);  // 改成只有彩色消费者，跳过灰度拷贝。
    write_frame(2, 2000);  // 发布新的序号，让下一次查新真正有另一帧。
    const auto rgb_poll = camera->Task(2000, frame, error);  // 不重新初始化也应按新掩码取帧。
    camera->DeInit();  // 关驱动后帧对象仍自行持有已经取出的像素。
    const int unmap_result = ::munmap(mapping, sizeof(DroneCameraShmRing));  // 回收生产者端映射。
    const int unlink_result = ::shm_unlink(name.c_str());  // 清掉测试使用的名称。

    assert(unmap_result == 0 && unlink_result == 0);  // 两端试验不留下共享区。
    assert(gray_poll == CameraPoll::Frame && gray_frame.sequence == 1);  // 仅读灰度也必须交付有效的第 1 帧。
    assert(gray_frame.image != nullptr && gray_frame.image->width == 640 &&  // 不拿彩图也得保留画面尺寸元数据。
           gray_frame.image->height == 480 && gray_frame.image->rgb.empty());  // 确认真没交付 RGB 像素。
    assert(gray_frame.gray != nullptr && gray_frame.gray->size() == 640U * 480U);  // 灰度每个像素恰好占一字节。
    assert(*gray_frame.gray == fixture.gray);  // 只读灰度模式仍保留完整原图数据。
    assert(rgb_poll == CameraPoll::Frame && frame.sequence == 2);  // 热切换后读到第 2 帧，而非缓存灰度帧。
    assert(frame.image != nullptr && frame.image->rgb.size() == 640U * 480U * 3U);  // 彩色帧完整保留三个通道。
    assert(frame.gray == nullptr && frame.image->rgb == fixture.image.rgb);  // 没有灰度指针，RGB 内容也不能因此被破坏。

    const auto config = makeAprilTagRoiTestConfig();  // 用正常标签配置消费只读到灰度的第 1 帧。
    AprilTagObsInstance detector;  // 启动真实标签检测和解算。
    assert(detector.Init(config, error));  // 灰度路线使用相同标定和锚点表。
    AprilTagObservation observation{};  // 接收不依赖 RGB 像素的标签结果。
    assert(detector.ProcessFrame(*gray_frame.image, gray_frame.sequence, gray_frame.local_time_us,  // image 中只有尺寸，没有彩图。
                                 false, ImuTiltSnapshot{}, observation, error, gray_frame.gray.get()));  // 把现成灰度作为检测输入。
    assert(observation.used_hw_gray && observation.tag_id == 0 && observation.accepted);  // 证明跳过 RGB 后仍能成功解码和接纳。
}

void testShmDirectPlanarPullAndTearRecovery() {  // 验证零拷贝三平面直读、与灰度游标解耦以及 Seqlock 撕裂恢复。
    using namespace nano_armor_vision;
    const std::string name = "/drone_ut_shm_direct_" + std::to_string(::getpid());
    const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    assert(fd >= 0);
    void* mapping = ::ftruncate(fd, sizeof(DroneCameraShmRing)) == 0
        ? ::mmap(nullptr, sizeof(DroneCameraShmRing), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0)
        : MAP_FAILED;
    const int close_result = ::close(fd);
    if (mapping == MAP_FAILED) {
        ::shm_unlink(name.c_str());
    }
    assert(mapping != MAP_FAILED && close_result == 0);
    auto* ring = ::new (mapping) DroneCameraShmRing;
    drone_cam_shm_init_ring(ring, 2026);

    const auto camera = MakeCameraDevice();
    Camera_Init_Config_s cam_cfg{};
    cam_cfg.frame_path = "shm://" + name;
    cam_cfg.poll_interval_us = 1000;
    std::string error;
    assert(camera->Init(cam_cfg, error));
    assert(camera->SupportsDirectRgbPull());

    // 写第 1 帧三平面 RGB888 + 灰度。
    uint32_t slot_idx = 0;
    auto* slot = drone_cam_shm_write_begin(ring, 1, &slot_idx);
    std::fill_n(slot->rgb, 640U * 480U * 3U, static_cast<uint8_t>(64));
    std::fill_n(slot->gray, 640U * 480U, static_cast<uint8_t>(128));
    drone_cam_shm_write_commit(
        ring, slot_idx, 1, 50000, 640, 480,
        DRONE_CAM_SLOT_FLAG_HAS_RGB | DRONE_CAM_SLOT_FLAG_HAS_GRAY | DRONE_CAM_SLOT_FLAG_HAS_RGB_PLANAR);

    // 1) 直读彩图使用独立游标，不推进灰度 Task 游标。
    CameraRawFrame direct_frame{};
    assert(camera->PullLatestRgb(50000, direct_frame, error) == CameraPoll::Frame);
    assert(direct_frame.sequence == 1 && !direct_frame.image && direct_frame.direct_rgb.has_value());
    assert(direct_frame.direct_rgb->image.layout == ArmorPixelLayout::kRgbPlanar);
    assert(direct_frame.direct_rgb->validate_before_read && direct_frame.direct_rgb->validate_before_read());
    assert(camera->PullLatestRgb(51000, direct_frame, error) == CameraPoll::Idle);

    camera->SetReadMask(false, true);
    CameraRawFrame gray_only{};
    assert(camera->Task(50000, gray_only, error) == CameraPoll::Frame);
    assert(gray_only.sequence == 1 && gray_only.gray != nullptr && gray_only.image->rgb.empty());

    // 2) 接入 VisionObsInstance：先构造一个被写端覆盖的过期凭证，确认返回 Idle 而非 Error。
    std::array<char, 64> tensor_tmpl{"/tmp/drone-onboard-direct-XXXXXX"};
    const int tfd = mkstemp(tensor_tmpl.data());
    assert(tfd >= 0);
    close(tfd);
    const std::string tensor_path = std::string(tensor_tmpl.data());
    std::vector<float> tensor(static_cast<std::size_t>(kArmorFeatureCount) * kArmorCandidateCount, 0.0F);
    {
        std::ofstream out(tensor_path, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(tensor.data()),
                  static_cast<std::streamsize>(tensor.size() * sizeof(float)));
        assert(out.good());
    }

    Vision_Init_Config_s vis_cfg{};
    vis_cfg.enabled = true;
    vis_cfg.timeout_us = 1000000;
    vis_cfg.worker.model_path = "tensor-file:" + tensor_path;
    vis_cfg.worker.library_path = MOCK_CVIRUNTIME_PATH;
    vis_cfg.worker.width = 640;
    vis_cfg.worker.height = 480;
    vis_cfg.worker.decode.my_color = ArmorSelfColor::kRed;
    vis_cfg.worker.enable_pnp = false;
    VisionObsInstance vision;
    assert(vision.Init(vis_cfg, error, true));
    assert(vision.ReadyForSubmit());

    // 先用正常第 1 帧验证零拷贝推理与完成事件唤醒。
    assert(vision.SubmitExternalFrame(direct_frame, std::nullopt));
    assert(vision.WaitForCompleted(1000000));
    VisionObservation obs{};
    assert(vision.PollCompleted(55000, std::nullopt, obs, error) == VisionPoll::Updated);
    assert(obs.sequence == 1 && vision.ReadyForSubmit());

    // 制造第 2 帧凭证后，在提交前原地改写同槽（第 6 帧复用同一槽），触发 camera_frame_torn 瞬态跳过。
    auto* slot2 = drone_cam_shm_write_begin(ring, 2, &slot_idx);
    std::fill_n(slot2->rgb, 640U * 480U * 3U, static_cast<uint8_t>(70));
    drone_cam_shm_write_commit(ring, slot_idx, 2, 60000, 640, 480,
                               DRONE_CAM_SLOT_FLAG_HAS_RGB | DRONE_CAM_SLOT_FLAG_HAS_RGB_PLANAR);
    CameraRawFrame torn_frame{};
    assert(camera->PullLatestRgb(60000, torn_frame, error) == CameraPoll::Frame);
    uint32_t overwrite_idx = 0;
    (void)drone_cam_shm_write_begin(ring, 6, &overwrite_idx);
    assert(overwrite_idx == slot_idx);
    drone_cam_shm_write_commit(ring, overwrite_idx, 6, 70000, 640, 480,
                               DRONE_CAM_SLOT_FLAG_HAS_RGB | DRONE_CAM_SLOT_FLAG_HAS_RGB_PLANAR);
    assert(!torn_frame.direct_rgb->validate_before_read());
    assert(vision.SubmitExternalFrame(torn_frame, std::nullopt));
    assert(vision.WaitForCompleted(1000000));
    assert(vision.PollCompleted(75000, std::nullopt, obs, error) == VisionPoll::Idle);
    assert(vision.ReadyForSubmit());

    // 紧接着拉第 6 帧并在关闭相机后仍可安全推理（ShmMapping shared_ptr 保活）。
    CameraRawFrame frame6{};
    assert(camera->PullLatestRgb(75000, frame6, error) == CameraPoll::Frame);
    assert(frame6.sequence == 6);
    camera->DeInit();
    assert(vision.SubmitExternalFrame(frame6, std::nullopt));
    assert(vision.WaitForCompleted(1000000));
    assert(vision.PollCompleted(80000, std::nullopt, obs, error) == VisionPoll::Updated);
    assert(obs.sequence == 6);

    vision.DeInit();
    std::remove(tensor_path.c_str());
    assert(::munmap(mapping, sizeof(DroneCameraShmRing)) == 0);
    assert(::shm_unlink(name.c_str()) == 0);
}

void testDualModelRoiVisionIntegration() {  // 验证双模型锁定态动态 ROI 在机载视觉模块与遥测链路中闭环。
    const std::string full_tensor_path = "/tmp/onboard_dual_full_" + std::to_string(::getpid()) + ".f32";
    const std::string roi_tensor_path = "/tmp/onboard_dual_roi_" + std::to_string(::getpid()) + ".f32";

    const Eigen::Vector3d target_cam(0.02, -0.01, 1.20);
    const std::array<Eigen::Vector3d, 4> small_plate{
        Eigen::Vector3d(-0.0675, 0.0275, 0.0), Eigen::Vector3d(-0.0675, -0.0275, 0.0),
        Eigen::Vector3d(0.0675, -0.0275, 0.0), Eigen::Vector3d(0.0675, 0.0275, 0.0)};
    std::array<std::array<double, 2>, 4> proj{};
    for (int i = 0; i < 4; ++i) {
        const Eigen::Vector3d pt = target_cam + small_plate[i];
        proj[i] = {520.0 * pt.x() / pt.z() + 319.5, 515.0 * pt.y() / pt.z() + 239.5};
    }
    double min_x = 1e9, min_y = 1e9, max_x = -1e9, max_y = -1e9;
    for (const auto& p : proj) {
        min_x = std::min(min_x, p[0]);
        min_y = std::min(min_y, p[1]);
        max_x = std::max(max_x, p[0]);
        max_y = std::max(max_y, p[1]);
    }
    const int rx = std::clamp(static_cast<int>(std::lround(0.5 * (min_x + max_x) - 128.0)), 0, 640 - 256);
    const int ry = std::clamp(static_cast<int>(std::lround(0.5 * (min_y + max_y) - 128.0)), 0, 480 - 256);

    auto writeCandTensor = [](const std::string& path, std::size_t stride,
                              const std::array<std::array<double, 2>, 4>& pts, double dx, double dy) {
        std::vector<float> tensor(21u * stride, 0.0f);
        tensor[0u * stride + 0u] = 1.0f;  // 蓝色
        tensor[(4u + 3u) * stride + 0u] = 0.92f;  // 3号步兵
        constexpr std::array<int, 4> kProjToRaw{1, 0, 3, 2};
        for (int p = 0; p < 4; ++p) {
            const auto raw = static_cast<std::size_t>(kProjToRaw[p]);
            tensor[(13u + raw * 2u) * stride + 0u] = static_cast<float>(pts[p][0] - dx);
            tensor[(13u + raw * 2u + 1u) * stride + 0u] = static_cast<float>(pts[p][1] - dy);
        }
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(tensor.data()),
                  static_cast<std::streamsize>(tensor.size() * sizeof(float)));
        assert(out.good());
    };
    writeCandTensor(full_tensor_path, 6300u, proj, 0.0, 0.0);
    writeCandTensor(roi_tensor_path, 1344u, proj, static_cast<double>(rx), static_cast<double>(ry));

    Vision_Init_Config_s cfg{};
    cfg.enabled = true;
    cfg.timeout_us = 250000;
    cfg.worker.model_path = "tensor-file:" + full_tensor_path;
    cfg.worker.library_path = MOCK_CVIRUNTIME_PATH;
    cfg.worker.width = 640;
    cfg.worker.height = 480;
    cfg.worker.decode.my_color = nano_armor_vision::ArmorSelfColor::kBoth;
    cfg.worker.enable_pnp = true;
    cfg.worker.calibration.width = 640;
    cfg.worker.calibration.height = 480;
    cfg.worker.calibration.fx_px = 520.0;
    cfg.worker.calibration.fy_px = 515.0;
    cfg.worker.calibration.cx_px = 319.5;
    cfg.worker.calibration.cy_px = 239.5;
    cfg.worker.calibration.distortion = {0.0, 0.0, 0.0, 0.0, 0.0};
    cfg.worker.calibration.small_object_points_m = small_plate;
    cfg.worker.calibration.large_object_points_m = small_plate;
    cfg.worker.calibration.object_points_definition = "plate center";
    cfg.worker.calibration.camera_to_body_rotation << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    cfg.worker.calibration.camera_to_body_translation_m = Eigen::Vector3d(0.05, 0.0, 0.0);
    cfg.worker.roi_tracker.enabled = true;
    cfg.worker.roi_tracker.model_path = "roi256-tensor-file:" + roi_tensor_path;
    cfg.worker.roi_tracker.full_refresh_frames = 2;

    VisionObsInstance vision;
    std::string error;
    assert(vision.Init(cfg, error, /*use_external_frames=*/true));

    auto img = std::make_shared<nano_armor_vision::PpmImage>();
    img->width = 640;
    img->height = 480;
    img->rgb_planar = true;
    img->rgb.assign(640u * 480u * 3u, 55);

    auto step = [&](uint64_t seq, uint64_t ts) {
        CameraRawFrame raw{};
        raw.sequence = seq;
        raw.local_time_us = ts;
        raw.image = img;
        assert(vision.SubmitExternalFrame(raw, std::nullopt));
        assert(vision.WaitForCompleted(1000000));
        VisionObservation obs{};
        assert(vision.PollCompleted(ts + 1000, std::nullopt, obs, error) == VisionPoll::Updated);
        return obs;
    };

    const auto o1 = step(1, 100000);
    assert(!o1.used_roi_model && o1.pnp_valid);
    assert((o1.camera_rdf_m - target_cam).norm() < 1e-3);

    const auto o2 = step(2, 133000);
    assert(o2.used_roi_model && o2.pnp_valid);
    assert(o2.roi_rect[0] == rx && o2.roi_rect[1] == ry && o2.roi_rect[2] == 256 && o2.roi_rect[3] == 256);
    assert((o2.camera_rdf_m - target_cam).norm() < 1e-3);

    const auto line = FormatVisionJsonLine(o2);
    const auto parsed = nlohmann::json::parse(line);
    assert(parsed.at("used_roi_model").get<bool>());
    assert(parsed.at("roi_rect") == nlohmann::json::array({rx, ry, 256, 256}));

    vision.DeInit();
    std::remove(full_tensor_path.c_str());
    std::remove(roi_tensor_path.c_str());
}

/* ===================== 标签解算与多任务航向闭环 ===================== */

void testAprilTagAndRtosClosedLoop() {  // 从已知机身位姿合成相机图，再看观测能不能把错误航向拉回真值。
    constexpr double kPiVal = 3.14159265358979323846;  // 构造墙面直角姿态，计算用 rad。

    /* 1. 使用官方 tag36h11 位图结合透视投影合成真实三维几何一致的 640x480 相机图像 */
    apriltag_family_t* tf = tag36h11_create();  // 位图数据来自检测器实际使用的字典。
    assert(tf != nullptr);  // 字典没建好时不能取图。
    image_u8_t* tag_im = apriltag_to_image(tf, 0);  // 生成唯一配置到世界地图中的 ID 0。
    assert(tag_im != nullptr && tag_im->width == 10);  // 确认边框也包含在十格宽的源位图里。

    constexpr int kCellPx = 32;  // 每个码元先展开到 32×32 px，方便后续透视采样。
    cv::Mat tag_hi(tag_im->height * kCellPx, tag_im->width * kCellPx, CV_8UC1);  // 放大的单通道标签含完整边框。
    for (int r = 0; r < tag_hi.rows; ++r) {  // 逐行填满高分辨率画板。
        for (int c = 0; c < tag_hi.cols; ++c) {  // 同一码元中的列使用相同亮度。
            tag_hi.at<uint8_t>(r, c) =  // 放大时保留格子的锐利黑白边。
                tag_im->buf[(r / kCellPx) * tag_im->stride + (c / kCellPx)];  // 从高分辨率像素坐标反查原始码元，考虑源图行跨度。
        }
    }
    image_u8_destroy(tag_im);  // 放大图已持有像素，释放字典生成的小图。
    tag36h11_destroy(tf);  // 构图不再用原字典，检测端另建自己的。

    AprilTagLandmark landmark{};  // 把图案固定到一个已知的世界锚点。
    landmark.id = 0;  // 和字典中生成的标记相符。
    landmark.size_m = 0.24;  // 可见标签边框的物理边长是 24 cm。
    landmark.position_enu_m = {2.4, 1.0, 0.5};  // 标签中心在 ENU 的东 2.4、北 1、高 0.5 m。
    landmark.rpy_enu_rad = {0.5 * kPiVal, 0.0, -0.5 * kPiVal}; // 东墙竖直贴放，正面朝西，即 ENU 的 -X。

    const Eigen::Vector3d true_drone_pos(1.2, 1.0, 0.5);  // 机体在标签西侧 1.2 m，与标签中心等高。
    const double true_roll = 0.0;  // 真值不侧倾，给错误 IMU 一个清楚的对照。
    const double true_pitch = 0.04;  // 故意略有俯仰，避免纯正视的特例。
    const double true_yaw = 0.26; // ENU 航向约 +14.9°，与错误初始航向不同。

    Eigen::Matrix3d cam_to_body_rot;  // 从相机右、下、前转到机身前、左、上。
    cam_to_body_rot << 0.0, 0.0, 1.0,  // 光轴对应机身前。
                      -1.0, 0.0, 0.0,  // 相机右向取反对应机身左。
                       0.0,-1.0, 0.0;  // 相机下向取反对应机身上。
    const Eigen::Vector3d cam_to_body_trans(0.05, 0.0, 0.0);  // 镜头在机体原点前 5 cm。

    const Eigen::Matrix3d r_enu_from_tag =  // 标签自身的角点需要转到 ENU 世界。
        (Eigen::AngleAxisd(landmark.rpy_enu_rad.z(), Eigen::Vector3d::UnitZ()) *  // 航向绕 ENU 上轴。
         Eigen::AngleAxisd(landmark.rpy_enu_rad.y(), Eigen::Vector3d::UnitY()) *  // 按 Z-Y-X 姿态顺序组合俯仰。
         Eigen::AngleAxisd(landmark.rpy_enu_rad.x(), Eigen::Vector3d::UnitX()))  // 右侧先作用，横滚把标签面转立。
            .toRotationMatrix();  // 得到可直接乘三维角点的矩阵。
    const Eigen::Matrix3d r_enu_from_body =  // 机体到世界的真值姿态，用于模拟相机眼中所见。
        (Eigen::AngleAxisd(true_yaw, Eigen::Vector3d::UnitZ()) *  // 加入 ENU 真值航向。
         Eigen::AngleAxisd(true_pitch, Eigen::Vector3d::UnitY()) *  // 镜头的俯仰由机体姿态带入。
         Eigen::AngleAxisd(true_roll, Eigen::Vector3d::UnitX()))  // 同样采用 Z-Y-X 组合约定。
            .toRotationMatrix();  // 投影时用其转置逆旋转回机体。

    const double half = 0.5 * landmark.size_m;  // 四角距标签中心半边长，m。
    const std::array<Eigen::Vector3d, 4> corners_tag{  // 按与源图四角一致的环绕顺序填写。
        Eigen::Vector3d(-half, +half, 0.0),  // 标签左上角，在本地平面 z=0。
        Eigen::Vector3d(+half, +half, 0.0),  // 标签右上角。
        Eigen::Vector3d(+half, -half, 0.0),  // 标签右下角。
        Eigen::Vector3d(-half, -half, 0.0),  // 标签左下角。
    };
    const double fx = 520.0, fy = 515.0, cx = 319.5, cy = 239.5;  // 两轴焦距和主点，单位 px。
    std::array<cv::Point2f, 4> dst_pts{};  // 保存实际相机图上的透视四边形。
    for (std::size_t i = 0; i < 4; ++i) {  // 每个真实角点独立投影，不能只把方形平移到图上。
        const Eigen::Vector3d p_enu = landmark.position_enu_m + r_enu_from_tag * corners_tag[i];  // 先把标签局部点放到墙上。
        const Eigen::Vector3d p_body = r_enu_from_body.transpose() * (p_enu - true_drone_pos);  // 从世界坐标减机身位置，转到机体系。
        const Eigen::Vector3d p_cam = cam_to_body_rot.transpose() * (p_body - cam_to_body_trans);  // 再扣安装偏移并转为相机 RDF。
        assert(p_cam.z() > 0.3);  // 四角都要位于相机前方，深度大于 30 cm。
        dst_pts[i] = cv::Point2f(  // 按针孔相机公式从三维取到像素坐标。
            static_cast<float>(fx * (p_cam.x() / p_cam.z()) + cx),  // x/z 乘横向焦距，再加横向主点。
            static_cast<float>(fy * (p_cam.y() / p_cam.z()) + cy));  // y/z 乘纵向焦距，再加纵向主点。
    }

    const std::array<cv::Point2f, 4> src_pts{  // 用内侧检测边框对应 24 cm 物理边，不把外侧白边算进标签边长。
        cv::Point2f(31.5F, 31.5F),  // 上左边界落在第 31 和 32 px 之间。
        cv::Point2f(287.5F, 31.5F),  // 源图右上。
        cv::Point2f(287.5F, 287.5F),  // 源图右下。
        cv::Point2f(31.5F, 287.5F),  // 源图左下，与三维四角顺序相同。
    };
    const cv::Mat homography = cv::getPerspectiveTransform(src_pts.data(), dst_pts.data());  // 由对应四角求平面透视变换。
    cv::Mat gray_canvas(480, 640, CV_8UC1, cv::Scalar(230));  // 用亮灰底模拟没有其他标记的视野。
    cv::warpPerspective(tag_hi, gray_canvas, homography, gray_canvas.size(),  // 把整张标签贴进透视四边形。
                        cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(230));  // 双线性插值模拟边界采样，图外与背景同亮度。

    auto ppm = std::make_shared<nano_armor_vision::PpmImage>();  // 相机替身发布主控正常接收的 RGB 图类型。
    ppm->width = 640;  // 与造图和标定宽度相同。
    ppm->height = 480;  // 与造图和标定高度相同。
    ppm->rgb.resize(640U * 480U * 3U);  // 给每个像素留连续三个颜色字节。
    for (int y = 0; y < 480; ++y) {  // 按行把灰度场景转成假相机的彩图格式。
        for (int x = 0; x < 640; ++x) {  // 同一亮度写进三个通道。
            const uint8_t v = gray_canvas.at<uint8_t>(y, x);  // 取这个像素合成后的亮度。
            const std::size_t idx = (static_cast<std::size_t>(y) * 640U + static_cast<std::size_t>(x)) * 3U;  // 由行列换成 RGB 交错缓冲中的像素首地址。
            ppm->rgb[idx + 0U] = v;  // 红通道保持灰度值。
            ppm->rgb[idx + 1U] = v;  // 绿通道与红相同，不引入颜色偏差。
            ppm->rgb[idx + 2U] = v;  // 蓝通道相同，转回灰度仍是原图。
        }
    }

    /* 2. 单模块测试：验证解算精度、飞控 IMU 重力防翻折剔除与圆均值校准 */
    AprilTag_Init_Config_s acfg{};  // 单模块和完整主控使用同一组几何和门槛。
    acfg.enabled = true;  // 必须走标签的检测和位置反解路径。
    acfg.family = "tag36h11";  // 和画面里实际使用的标签家族一致。
    acfg.quad_decimate = 2.0F;  // 四边形搜索降采样两倍，保持常用检测设置。
    acfg.nthreads = 1;  // 检测库内部只用一个线程，便于复现测试。
    acfg.refine_edges = true;  // 允许在原图上细化降采样得到的边。
    acfg.init_frames = 3;  // 三条合格航向观测才允许起飞前对齐。
    acfg.max_imu_rp_error_deg = 12.0;  // 视觉倾角和 IMU 重力方向夹角最多容许 12°。
    acfg.fx_px = fx;  // 解算用造图时的横向焦距。
    acfg.fy_px = fy;  // 纵向焦距也保持一致。
    acfg.cx_px = cx;  // 对齐横向光心，避免系统性的方向偏差。
    acfg.cy_px = cy;  // 对齐纵向光心，避免把像面偏移误解为俯仰。
    acfg.camera_to_body_rotation = cam_to_body_rot;  // 提供正确的相机到机体旋转。
    acfg.camera_to_body_translation_m = cam_to_body_trans;  // 解算机身原点时补回 5 cm 安装偏移。
    acfg.landmarks.push_back(landmark);  // 登记有真值三维位姿的标签锚点。

    AprilTagObsInstance tag_mod;  // 先单独验检测和门控，再跑整个线程链路。
    std::string err;  // 保存检测模块错误。
    assert(tag_mod.Init(acfg, err));  // 初始化必须识别标定和锚点配置。

    /* 2a. 构造与真实姿态冲突的 IMU 横滚角（+45 deg），验证防翻折重力门限可靠拦截 */
    ImuTiltSnapshot bad_imu{};  // 与图像几何冲突的倾角样本。
    bad_imu.valid = true;  // 声明 IMU 有效，否则不会进重力方向比较。
    bad_imu.grounded = true;  // 模拟地面校准条件。
    bad_imu.armed = false;  // 解锁限制不是本次拒绝的原因。
    bad_imu.roll_flu_rad = 0.78;  // 假称飞机侧倾约 45°，实际图像对应零横滚。
    bad_imu.pitch_flu_rad = true_pitch;  // 俯仰保持正确，单独考验横滚冲突。
    AprilTagObservation obs_bad{};  // 保留检测结果和被拒绝的理由。
    assert(tag_mod.ProcessFrame(*ppm, 1, 10000, true, bad_imu, obs_bad, err));  // 首帧仍应成功完成处理。
    assert(obs_bad.tag_id == 0 && !obs_bad.accepted);  // 能解出 ID，但姿态不够可信就不能拿来校准。
    assert(obs_bad.reject_reason == "imu_gravity_flip_rejected");  // 确认真正触发防翻折门控，不是识别失败。

    /* 2b. 传入一致的飞控 IMU 横滚俯仰，连续 3 帧触发起飞前圆均值初始化 */
    ImuTiltSnapshot good_imu{};  // 正例使用构图时同一套倾角。
    good_imu.valid = true;  // 实际仍要经过重力方向比较。
    good_imu.grounded = true;  // 仅地面阶段允许初始对齐。
    good_imu.armed = false;  // 飞机仍未解锁。
    good_imu.roll_flu_rad = true_roll;  // 横滚和图像真值一致。
    good_imu.pitch_flu_rad = true_pitch;  // 俯仰也与三维投影一致。

    AprilTagObservation obs_ok{};  // 保留最新合格观测和校准请求。
    for (uint64_t seq = 2; seq <= 4; ++seq) {  // 再连续输入三帧，之前被拒的一帧不参与均值。
        assert(tag_mod.ProcessFrame(*ppm, seq, seq * 20000, true, good_imu, obs_ok, err));  // 每帧有递增编号和板端时间。
        assert(obs_ok.accepted && obs_ok.has_pose && obs_ok.tag_id == 0);  // 识别和位姿门控均通过。
        assert(obs_ok.reprojection_error_px < 1.5);  // 用求出的位姿把四角画回原图，角点偏移的均方根需低于 1.5 px。
        assert(obs_ok.imu_rp_err_deg < 2.5);  // 重力方向误差不仅过门，还要低于 2.5°。
        assert(std::abs(obs_ok.yaw_obs_rad - true_yaw) < 0.025);  // 航向观测与真值的偏差小于 0.025 rad。
        assert((obs_ok.world_pos_obs_m - true_drone_pos).norm() < 0.05);  // 三维机位反解偏差不超过 5 cm。
    }
    assert(obs_ok.request_align_yaw && obs_ok.calibration_mode == "pre_takeoff_init");  // 第三条好观测应请求用圆均值做起飞前初始化。
    assert(tag_mod.PreTakeoffAligned());  // 一次起飞前对齐完成后，模块记住已校准状态。
    tag_mod.DeInit();  // 下一段由主控自行创建检测器，不借用单模块状态。

    /* 3. RunRtos 并发启动飞控定位、ToF、相机采集、AprilTag 和遥测五个任务。 */
    std::array<char, 64> rtos_log_tmpl{"/tmp/drone-onboard-rtoslog-XXXXXX"};  // 保存实际跨任务输出的 JSONL。
    const int rlfd = mkstemp(rtos_log_tmpl.data());  // 申请本次闭环的独立日志。
    assert(rlfd >= 0);  // 有可写文件才能检查任务输出。
    close(rlfd);  // 让主控按正常路径打开日志。
    const std::string rtos_log_path = rtos_log_tmpl.data();  // 测试从同一路径读回观测与定位事件。

    {  // 在线程全部结束并回收后再删除临时日志。
        FlightPeer peer;  // 测试线程担当假 PX4，和主控任务并发收发串口。
        Onboard_Init_Config_s config{};  // 使用实机的任务组和消息通道。
        config.flight_controller.serial.device = peer.name;  // 给飞控任务绑定虚拟线路的主控端。
        config.flight_controller.serial.lock_path = peer.lock_path;  // 虚拟端有单独的串口锁。
        config.localization.initial_position_m = {1.2, 1.0, 0.5};  // 位置从构图真值开始，只给偏航引入初值错误。
        config.localization.initial_yaw_rad = -0.35; // 初始航向故意设错，标签必须把它对齐到 +0.26 rad。
        config.sensors.push_back(Tof_Init_Config_s{});  // 主控还需同时轮询假 ToF。
        config.localization.mounts.push_back(config.sensors.back().mount);
        config.camera.poll_interval_us = 15000;  // 相机采集任务每 15 ms 查新。
        config.apriltag = acfg;  // 使用单模块验证过的标定、锚点和重力门控。
        config.apriltag.pre_takeoff_hz = 25.0;  // 地面对齐阶段最多每秒处理 25 张标签图。
        config.log = rtos_log_path;  // 结果由遥测任务写出，不直接读取运行中的估计对象。

        auto sensor = std::make_unique<FakeTof>();  // 用正常回波模拟正在工作的测距板。
        auto* sensor_state = sensor.get();  // 保留指针检查任务退出后有没有调用设备关停。
        std::vector<std::unique_ptr<TofDevice>> devices;  // 按传感器顺序移交设备。
        devices.push_back(std::move(sensor));  // 设备之后由主控释放。
        OnboardInstance app(std::move(devices), std::make_unique<MultiFrameCamera>(ppm));  // 连续提供同一透视场景，满足三帧校准要求。

        volatile std::sig_atomic_t running = 1;  // 先启动任务组，达到断言条件后再停。
        std::string run_err;  // 接收任务级初始化、运行及清理错误。
        assert(app.OnboardInit(config, &running, run_err));  // 确认所有已启用模块准备好。

        TaskResult rtos_result = TaskResult::Fault;  // 若并发主控没有正确返回，不能用默认成功掩盖。
        std::thread rtos_runner([&]() {  // 把 RunRtos 放到后台，前台继续模拟飞控与读日志。
            rtos_result = app.RunRtos(run_err);  // 实际启动各周期任务，退出状态在线程回收后读取。
        });  // 此后两端通过虚拟串口交换消息。

        bool synchronized = false;  // 假飞控回复过对时探测后才开始发送传感器观测。
        bool yaw_calibrated = false;  // 等定位日志确认偏航已回到真值。
        bool saw_apriltag_json = false;  // 同时要求记录确实来自接纳的 AprilTag。
        const auto offset_ns = 800000000LL - static_cast<int64_t>(monotonic_us()) * 1000LL;  // 把假飞控时钟起点布置成当前约 0.8 s。
        const uint64_t deadline = monotonic_us() + 4000000ULL;  // 整条闭环最多等待 4 s。
        uint64_t last_hb_us = 0;  // 0 表示要马上发送首帧心跳。
        uint64_t last_telem_us = 0;  // 对时后立即发送首组传感器遥测。

        while (monotonic_us() < deadline && !(yaw_calibrated && saw_apriltag_json)) {  // 两类输出都确认才提前结束，否则按超时退出来检查。
            const uint64_t loop_now = monotonic_us();  // 本轮用同一个时刻驱动假飞控节拍。
            if (last_hb_us == 0 || loop_now - last_hb_us >= 250000ULL) {  // 心跳每 250 ms 一次，始终比主控超时短。
                last_hb_us = loop_now;  // 记下这次报到时间。
                peer.Heartbeat(false);  // 一直保持未解锁，允许起飞前对齐。
            }
            for (const auto& message : peer.Read()) {  // 在飞控端读取真正的串口上行。
                if (message.msgid == MAVLINK_MSG_ID_TIMESYNC) {  // 本用例只需应答时钟探测，不检查其他上行。
                    mavlink_timesync_t req{};  // 接收板端发来的 ns 时刻。
                    mavlink_msg_timesync_decode(&message, &req);  // 从线上解出 Nano 的 ts1，量测时钟后续也按它对齐。
                    if (req.tc1 == 0) {  // 只给主动请求回包，避免应答和应答反复互发。
                        mavlink_message_t resp{};  // 准备模拟 PX4 回传的整帧。
                        mavlink_msg_timesync_pack(1, 1, &resp, req.ts1 + offset_ns, req.ts1, 200, 191);  // 原样返还 ts1，并填入加偏移后的假飞控时刻。
                        peer.Send(resp);  // 通过伪串口将回包交给飞控任务。
                        synchronized = true;  // 之后可以开始发送飞控时间轴上的量测。
                    }
                }
            }
            if (synchronized && (last_telem_us == 0 || loop_now - last_telem_us >= 20000ULL)) {  // 回过对时后，每 20 ms 造一组飞控遥测。
                last_telem_us = loop_now;  // 采样节拍按本机单调钟推进。
                const auto sample_us = static_cast<uint64_t>(  // IMU 载荷要求非负微秒时刻。
                    static_cast<int64_t>(loop_now) + offset_ns / 1000LL);  // 把采样点换到同一个假飞控时钟。
                mavlink_message_t msg{};  // 复用整帧对象，每次编码后单独发出。
                mavlink_msg_extended_sys_state_pack(1, 1, &msg, MAV_VTOL_STATE_UNDEFINED,  // 四旋翼试验不需要 VTOL 状态。
                                                    MAV_LANDED_STATE_ON_GROUND);  // 明确报告着地，不让主控用解锁位猜测。
                peer.Send(msg);  // 为紧随其后的姿态和 IMU 建立地面条件。
                mavlink_msg_attitude_pack(1, 1, &msg, static_cast<uint32_t>(sample_us / 1000ULL),  // 姿态时间从 us 转成飞控开机 ms。
                                          static_cast<float>(true_roll),  // 机体前轴相同，两边横滚符号不变。
                                          static_cast<float>(-true_pitch),  // FLU 俯仰取反才是 MAVLink 的 FRD 读数。
                                          1.5707963F, 0.0F, 0.0F, 0.0F);  // 飞控固定报告朝东且不转，标签负责修正绝对航向。
                peer.Send(msg);  // 标签任务将使用新鲜横滚、俯仰做重力门控。
                mavlink_highres_imu_t imu_msg{};  // 零初始化水平加速度和三轴角速度。
                imu_msg.time_usec = sample_us;  // 记录同一组量测的飞控时刻，us。
                imu_msg.zacc = -9.80665F;  // 静止的比力向上，在 FRD 是负的 Z。
                imu_msg.abs_pressure = 1013.25F;  // 给主控一份稳定的绝对气压，hPa。
                imu_msg.fields_updated = HIGHRES_IMU_UPDATED_ABS_PRESSURE | 0x3f;  // 气压、三轴加速度和三轴角速度均更新。
                mavlink_msg_highres_imu_encode(1, 1, &msg, &imu_msg);  // 打包假 PX4 的高分辨率 IMU 帧。
                peer.Send(msg);  // 让飞控定位任务持续有预测输入。
            }

            static uint64_t last_log_check_us = 0;  // 限制重读日志的频率，避免测试忙扫文件。
            const uint64_t check_now = monotonic_us();  // 编码发包之后重新取当前时刻。
            if (check_now - last_log_check_us >= 100000ULL) {  // 每 100 ms 检查一次完整日志。
                last_log_check_us = check_now;  // 下一次检查从此时重新计间隔。
                std::ifstream log_in(rtos_log_path);  // 直接看遥测线程正在交付的结果。
                for (std::string line; std::getline(log_in, line);) {  // 逐行区分观测事件和定位状态。
                    if (line.empty()) {  // 读到空行时没有有效事件。
                        continue;  // 不给解析器传空输入。
                    }
                    const auto rec = nlohmann::json::parse(line, nullptr, false);  // 并发写日志可能刚好读到半行，解析不抛异常。
                    if (rec.is_discarded()) {  // 半条记录没有资格用来判断校准。
                        continue;  // 以后重读时再等完整事件。
                    }
                    const std::string tp = rec.value("type", "");  // 用 JSONL 类型区分检测与融合结果。
                    if (tp == "apriltag" && rec.value("accepted", false)) {  // 只要有一条观测通过 ID、重投影和倾角门控。
                        saw_apriltag_json = true;  // 说明图像已从相机任务到达标签任务和日志。
                    } else if (tp == "localization" && rec.value("apriltag_aligned", false)) {  // 还得看这次观测有没有进入定位状态。
                        const double est_yaw = rec.value("yaw_rad", -99.0);  // 缺航向字段时使用肯定不会通过的值。
                        if (std::abs(est_yaw - true_yaw) < 0.04) {  // 闭环估计必须走出错误初值，进入真值 0.04 rad 内。
                            yaw_calibrated = true;  // 标签到定位的任务间对齐请求已经起效。
                        }
                    }
                }
            }
            sleep_ms(2);  // 让后台任务推进，不用前台循环占满 CPU。
        }

        const auto dyn_snap = app.SetVisionResourcePreset(VisionResourcePreset::Balanced, false, "mission_test");  // 任务运行中切到均衡并关闭自动策略，不重启主控。
        assert(dyn_snap.allocation.preset == VisionResourcePreset::Balanced);  // API 返回实际采用的新预设。
        assert(!app.GetVisionResourceAllocation().auto_flight_policy);  // 飞控状态此后不能覆盖手工分配。
        const auto ratio_snap = app.SetVisionResourceRatio(0.0, "landing_align");  // 装甲板资源设为 0%，留给标签对齐。
        assert(ratio_snap.allocation.preset == VisionResourcePreset::AprilTagOnly);  // 比例端点应落到纯标签预设，而不是不明确的自定义模式。
        sleep_ms(30);  // 让运行中的线程有机会看到切换后的配置。

        running = 0;  // 通知任务组正常结束。
        rtos_runner.join();  // 等协调线程完成子任务回收，再读取退出状态。
        assert(rtos_result == TaskResult::Finished && run_err.empty());  // 正常停机不应留下任一任务故障。
        assert(synchronized && saw_apriltag_json && yaw_calibrated);  // 必须有对时、有合格观测并有航向闭环结果。
        assert(app.OnboardDeInit(run_err) && sensor_state->stopped);  // 全部线程退出后仍要关测距等设备。
    }

    unlink(rtos_log_path.c_str());  // 主控不再持有日志，删除用例临时文件。
}
#endif  // 视觉闭环需要图像依赖和假推理库。


/* ===================== 类 FreeRTOS 调度原语与航向 EKF 融合单元测试 ===================== */

void testRtosPrimitives() {  // 邮箱、事件队列和周期任务分开测，出错时能定位到具体原语。
    LatestTopic<int> mailbox;  // 覆盖邮箱只留最新状态，像控制环只取最新陀螺仪读数。
    int val = 0;  // 接收读出的负载。
    uint64_t seq = 0;  // 消费者尚未读到任何发布号。
    uint64_t stamp = 0;  // 接收与负载绑定的发布时刻，us。
    assert(!mailbox.ReadLatest(val));  // 没发布过不能把默认值当量测。
    assert(!mailbox.ReadIfNewer(seq, val));  // 等待新消息的查询也不应误报。

    assert(mailbox.Publish(11, 1000) == 1);  // 首条发布序号应为 1。
    assert(mailbox.Publish(22, 2000) == 2); // 消费者还没读，后发的 22 覆盖旧值 11。
    assert(mailbox.ReadIfNewer(seq, val, &stamp));  // 上次见到的序号仍是零，应有一份新状态。
    assert(val == 22 && seq == 2 && stamp == 2000);  // 值、序号、时间必须来自同一次发布。
    assert(!mailbox.ReadIfNewer(seq, val));  // 同一序号不能再当新状态消费。

    std::atomic<bool> active{true};  // 告诉等待函数测试仍在运行，不能因停止标记提前返回。
    std::thread publisher([&]() {  // 从第二个线程唤醒正在等新值的消费者。
        sleep_ms(8);  // 先给消费者时间进入等待。
        mailbox.Publish(99, 3000);  // 真正调用发布接口完成通知。
    });  // 生产者与消费者共享同一个邮箱。
    assert(mailbox.WaitForNewer(seq, val, 250000, active));  // 允许等 250 ms，消息到达就应返回。
    assert(val == 99 && seq == 3);  // 唤醒要伴随正确的新值和序号。
    publisher.join();  // 回收发布者后再销毁邮箱。

    BoundedEventQueue<int, 3> queue;  // 事件队列保序，但只留最近三项防止积压。
    queue.Push(1);  // 第一项将成为溢出时丢掉的最旧事件。
    queue.Push(2);  // 第二项尚未超容量。
    queue.Push(3);  // 第三项使队列恰好填满。
    queue.Push(4); // 挤掉最旧事件 1，保住最近的 2、3、4。
    std::vector<int> drained;  // 一次取完后比较实际消费顺序。
    queue.Drain(drained);  // 测试生产环境使用的批量取出接口。
    assert((drained == std::vector<int>{2, 3, 4}));  // 溢出只丢最早一项，剩余事件不乱序。

    PeriodicTask task;  // 用于测试实时配置和动态改周期。
    std::atomic<int> ticks{0};  // 回调线程计数，主线程无锁读取。
    const uint64_t t0 = monotonic_us();  // 给后续实时任务等待设置统一的超时起点。
    PeriodicTask nice_task;  // 单独开一个普通任务验证 Linux nice 调节。
    std::atomic<int> nice_ticks{0};  // 按拍数安排两次优先级改动。
    assert(nice_task.Start(RtosTaskConfig::MakeNormal("UnitNiceTask", 4000, 2), [&]() -> bool {  // 普通任务周期 4 ms，初始 nice 为 2。
        const int n = nice_ticks.fetch_add(1);  // 当前拍号从 0 起，给改设置的时机编号。
        if (n == 1) {  // 任务运行中先请求合法的优先级。
            nice_task.SetNice(8);  // 提高 nice 值，给别的任务让出一部分 CPU 优先级。
        } else if (n == 2) {  // 下一拍故意给越界值。
            nice_task.SetNice(99); // 请求值 99 应裁剪至 Linux 上界 +19。
        }
        return n < 4;  // 共跑五拍，最后由回调主动收尾。
    }));  // 能创建任务才算通过起点检查。
    while (nice_task.IsRunning()) {  // 等回调完成两次动态设置并退出。
        sleep_ms(2);  // 给定时线程让出执行时间。
    }
    nice_task.Join();  // 线程彻底退出后再检查计数与最终设置。
    assert(nice_task.TargetNice() == 19 && nice_ticks.load() >= 5);  // 检查目标 nice 已裁剪、任务完整执行；不假定有权限修改 OS 的所有调度设置。

    assert(task.Start(RtosTaskConfig::MakeRealTime("UnitRtTask", 5000, 20), [&]() -> bool {  // 起始周期 5 ms，请求实时优先级 20。
        if (ticks.fetch_add(1) >= 4) {  // 跑几拍后再改，确保执行的是运行期更新。
            task.SetPeriodUs(3000);  // 后续周期请求缩到 3 ms，不重启任务。
        }
        return ticks.load() < 8;  // 第八拍到达后正常退出。
    }));  // 确认实时配置的任务至少能启动。
    while (task.IsRunning() && monotonic_us() - t0 < 1000000) {  // 最多轮询一秒等待它跑满。
        sleep_ms(2);  // 不占着 CPU 等工作线程。
    }
    task.Join();  // 确认线程资源已经回收。
    assert(ticks.load() >= 8);  // 改周期后仍要完成预定拍数，不应中途停摆。
    assert(task.LoopCount() >= 7);  // 内部循环至少计入七次继续执行的回调。
}


void testVisionResourceScheduler() {  // 验预设、比例插值、自动策略交接和运行中指令。
    const auto p_armor = MakeVisionAllocationForPreset(VisionResourcePreset::ArmorOnly);  // 先检查资源全部给装甲板的端点。
    assert(p_armor.armor_enabled && p_armor.armor_max_hz == 0.0 && !p_armor.apriltag_enabled);  // 只开装甲板且不额外限制帧率，0 Hz 这里不是停用。
    assert(p_armor.armor_share_pct == 100.0);  // 对外报告的装甲板资源比例为 100%。

    const auto p_tag = MakeVisionAllocationForPreset(VisionResourcePreset::AprilTagOnly);  // 另一端点把视觉资源全部给标签。
    assert(!p_tag.armor_enabled && p_tag.apriltag_enabled && p_tag.apriltag_max_hz == 0.0);  // 关闭装甲板，让标签按可用速度全速处理。
    assert(p_tag.armor_share_pct == 0.0);  // 装甲板占比为零。

    const auto p_bal = MakeVisionAllocationByRatio(50.0);  // 滑条中点应命中已有均衡档，不另造一档。
    assert(p_bal.preset == VisionResourcePreset::Balanced);  // 确保固定锚点保留预设身份。
    assert(p_bal.armor_enabled && p_bal.apriltag_enabled);  // 均衡时两路都要能工作。
    assert(p_bal.armor_max_hz == 10.0 && p_bal.apriltag_max_hz == 6.0);  // 50% 表示算力配比，不代表两路处理帧率相同。

    const auto r_35 = MakeVisionAllocationByRatio(35.0);  // 在两个预设锚点中间给一个非整档输入。
    assert(r_35.preset == VisionResourcePreset::Custom);  // 中间比例应按插值配置，不硬取最近预设。
    assert(r_35.armor_max_hz > 4.0 && r_35.armor_max_hz < 10.0);  // 装甲板限频落在两相邻档之间。
    assert(r_35.apriltag_max_hz < 12.0 && r_35.apriltag_max_hz > 6.0);  // 同时标签向另一方向分到更多帧率。

    /* 边界裁剪校验 */
    VisionResourceAllocation raw_dirty{};  // 模拟手工输入的越界运行参数。
    raw_dirty.armor_share_pct = 250.0;  // 百分比超过全量。
    raw_dirty.armor_max_hz = -12.0;  // 负帧率无实际意义。
    raw_dirty.apriltag_max_hz = 999.0;  // 帧率远超允许上限。
    raw_dirty.armor_nice = -50;  // nice 小到超出 Linux 优先级范围。
    raw_dirty.apriltag_nice = 88;  // nice 大到超出 Linux 优先级范围。
    const auto clean = SanitizeVisionAllocation(raw_dirty);  // 应在交给各任务前统一裁剪输入。
    assert(clean.armor_share_pct == 100.0);  // 占比上限为 100%。
    assert(clean.armor_max_hz == 0.0 && clean.apriltag_max_hz == 60.0);  // 帧率范围为 0～60 Hz，0 表示不设限。
    assert(clean.armor_nice == -20 && clean.apriltag_nice == 19);  // 两端分别裁剪到 -20 与 +19。

    /* 自动策略联动与手动接管防覆盖测试 */
    VisionResourceController ctrl;  // 控制器负责飞控事件或人工指令改变当前分配。
    ctrl.Init(MakeVisionAllocationForPreset(VisionResourcePreset::Balanced, true), true, true, "config");  // 两模块可用，初始均衡并启用飞行自动策略。
    const auto auto_fly = ctrl.OnFlightArmedChanged(true, 10.0, 3.5);  // 模拟解锁事件，传入各阶段的标签预算。
    assert(auto_fly.has_value() && auto_fly->allocation.preset == VisionResourcePreset::ArmorPriority);  // 解锁应自动切到装甲板优先。
    assert(std::abs(auto_fly->allocation.apriltag_max_hz - 3.5) < 1e-6);  // 标签仍可低频校正，采用配置的飞行期 3.5 Hz。

    /* 手动设置比例后 auto_flight_policy 自动置 false，后续飞控状态跳变不再覆盖手动分配 */
    const auto manual_snap = ctrl.ApplyRatio(20.0, false, "flight_mission");  // 人工让装甲板占 20%，并接管自动切档。
    assert(!manual_snap.allocation.auto_flight_policy);  // 手工分配已经关闭自动策略。
    assert(manual_snap.allocation.preset == VisionResourcePreset::AprilTagPriority);  // 20% 恰好对应标签优先的锚点。
    assert(!ctrl.OnFlightArmedChanged(false, 10.0, 3.5).has_value());  // 后续上锁事件不能再把人工配置覆盖掉。
    assert(ctrl.Allocation().preset == VisionResourcePreset::AprilTagPriority);  // 配置查询仍给出人工设定值。

    /* POSIX 管道非阻塞热指令解析与 JSONL 状态确认帧回传测试 */
    int pipe_fds[2]{-1, -1};  // 一端代替程序的 stdin，另一端模拟界面发控制指令。
    assert(::pipe(pipe_fds) == 0);  // 用系统管道验证真正的字节读取与断行处理。
    assert(::fcntl(pipe_fds[0], F_SETFL, O_NONBLOCK) == 0);  // 读完已有字节就返回，不能卡住控制任务。

    StdinCommandPoller poller;  // 用运行中处理资源指令的实际入口。
    poller.Init(pipe_fds[0], false);  // 接入本试例的读取端，而不占用运行器真正的标准输入。

    const std::string cmds =  // 一次写入多条换行分隔的 JSON，测试按行而不是按一次 read 解包。
        R"({"cmd":"set_vision_resource","armor_share_pct":0,"source":"gui_slider"})" "\n"  // 先模拟 GUI 滑条改成纯标签。
        R"({"cmd":"set_vision_resource","armor_enabled":true,"armor_max_hz":12.5,"armor_nice":1,"apriltag_enabled":true,"apriltag_max_hz":4.5,"apriltag_nice":6})" "\n"  // 再给两路各自的启停、限频和 nice。
        R"({"cmd":"get_vision_resource"})" "\n";  // 最后查询，不应额外修改配置版本。
    assert(::write(pipe_fds[1], cmds.data(), cmds.size()) == static_cast<ssize_t>(cmds.size()));  // 确保三条输入都完整送达，排除短写导致的缺命令。

    std::vector<nlohmann::json> responses;  // 收集消费者实际会读到的状态确认。
    poller.Poll(ctrl, [&](const VisionResourceSnapshot& s) {  // 像主控一拍一样轮询并处理已到的指令。
        responses.push_back(nlohmann::json::parse(FormatVisionResourceJsonLine(s)));  // 用正式 JSONL 输出格式再解析，检查协议能往返。
    });  // 管道写端还没关，非阻塞读取也应正常返回。
    ::close(pipe_fds[0]);  // 轮询结束后回收读端。
    ::close(pipe_fds[1]);  // 写端也不再有消费者。

    assert(responses.size() == 3);  // 每一条指令应有且只有一次状态确认。
    assert(responses[0].at("preset") == "apriltag_only" && !responses[0].at("armor_enabled").get<bool>());  // 比例零要关掉装甲板，而不是只限它的帧率。
    assert(responses[0].at("source") == "gui_slider");  // 回传保留来源，界面可区分这次是谁改的。
    assert(responses[1].at("preset") == "custom");  // 分别设两路参数后应报告自定义档。
    assert(std::abs(responses[1].at("armor_max_hz").get<double>() - 12.5) < 1e-6);  // 装甲板 12.5 Hz 的小数不能被截成整数。
    assert(std::abs(responses[1].at("apriltag_max_hz").get<double>() - 4.5) < 1e-6);  // 标签 4.5 Hz 应分别保存。
    assert(responses[1].at("apriltag_nice").get<int>() == 6);  // 运行优先级设置也要出现在返回状态里。
    assert(responses[2].at("revision") == responses[1].at("revision"));  // 只查不改，版本号必须保持不变。
}

void testEstimatorYawCalibration() {  // 区分地面直接改航向锚点和运行中的慢速纠偏。
    Localization_Init_Config_s cfg{};  // 不接地图和串口，直接给定位器确定的初值。
    cfg.initial_position_m = {1.0, 1.0, 0.2};  // 机体位于地面参考上方 0.2 m。
    cfg.initial_yaw_rad = 0.0;  // 先令定位航向为 ENU 零方向。
    cfg.floor_z_m = 0.0;  // 将 ENU 零高程设为地面。

    LocalizationInstance loc;  // 跑真实 EKF 包装，不需要真机输入。
    loc.Init(cfg);  // 建立起始位置、航向和协方差。

    InertialSample imu{};  // 人工输入可精确控制增量的飞控姿态。
    imu.time_us = 100000;  // 首条 IMU 来自飞控开机后 100 ms。
    imu.attitude_valid = true;  // 让预测使用本帧的姿态。
    imu.attitude_rpy = {0.0, 0.0, 0.10}; // 飞控航向读数为 0.10 rad，将作为后续增量的基准。
    imu.grounded = true;  // 模拟起飞前在地面。
    imu.stationary = true;  // 不让机体平移影响航向校准用例。
    loc.Predict(imu);  // 先把首个 IMU 姿态送进定位器。

    /* 1. 起飞前静态对齐：将 EKF 航向直接重置为 +0.42 rad，后续 IMU 增量在此新锚点上累加 */
    assert(loc.AlignYaw(105000, 0.42, 0.04));  // 模拟标签给出 0.42 rad 和方差，允许直接设新的地面锚点。
    auto est = loc.Task(105000);  // 在对齐时刻读取定位输出。
    assert(std::abs(est.yaw_rad - 0.42) < 1e-4);  // 起飞前对齐不应被飞行阶段的单步限幅卡住。

    imu.time_us = 125000;  // 送一条严格更新的 IMU 样本。
    imu.attitude_rpy = {0.0, 0.0, 0.15}; // IMU 航向比首帧增加 0.05 rad。
    loc.Predict(imu);  // 用增量推进，不能拿 0.15 直接覆盖标签对齐结果。
    est = loc.Task(125000);  // 检查对齐之后的下一帧估计。
    assert(std::abs(est.yaw_rad - 0.47) < 1e-3);  // 应在新锚点 0.42 上累加 0.05。

    /* 2. 飞行中低频纠偏：超出新息门控阈值（0.35 rad）的野值必须被拒绝 */
    assert(!loc.FuseYaw(130000, 1.60, 0.05, 0.35, 0.06));  // 故意给比当前估计偏得多的观测，必须在 0.35 rad 门限处拦下。
    assert(std::abs(loc.Task(130000).yaw_rad - 0.47) < 1e-3);  // 拒绝观测后原有航向不应被悄悄改写。

    /* 3. 门控内的偏航偏差（目标 0.65 rad，新息 +0.18 rad）受单步限幅（0.06 rad）平滑收敛 */
    assert(loc.FuseYaw(140000, 0.65, 0.02, 0.35, 0.06));  // 这次差 0.18 rad，在创新门限内应参与融合。
    const double after_step1 = loc.Task(140000).yaw_rad;  // 第一次融合后立即取值，检查是否发生跳变。
    assert(after_step1 > 0.47 && after_step1 <= 0.47 + 0.061);  // 应朝观测前进，但只许改约 0.06 rad，多留 0.001 rad 比较容差。

    for (int k = 0; k < 8; ++k) {  // 连续合格观测应一点一点消掉偏差。
        assert(loc.FuseYaw(150000 + static_cast<uint64_t>(k) * 20000, 0.65, 0.03, 0.35, 0.06));  // 每 20 ms 喂一条同目标的新观测。
    }
    assert(std::abs(loc.Task(310000).yaw_rad - 0.65) < 0.02);  // 最终收敛到目标 0.02 rad 内，不是永远停在第一步限幅处。
}

}  // namespace

int main() {  // CTest 运行这个入口；断言失败指向具体模块和场景。
    testCameraShmProtocol();  // 相机共享区写到一半不能读，重启会话还能续读。
    testTimesync();  // 对时回包匹配、延迟过滤和偏差过期。
    testOdometryTransform();  // 位置、速度、姿态与协方差同时换轴。
    testTerrainCompactRoundTrip();  // 二进制地图往返后仍能正确射线测距。
    testTofArray();  // 毫米转米，按状态和距离同时筛回波。
    testTofConfig();
    testLocalizationTofCount();
    testRtosPrimitives();  // 验证最新值邮箱、有界队列和周期任务。
    testVisionResourceScheduler();  // 检查算力切档和管道热指令。
    testEstimatorYawCalibration();  // 地面对齐航向；飞行期门控和缓慢纠偏。
    testFlightLink(StopReason::Hangup);  // 伪串口断开应报故障并回收设备。
    testFlightLink(StopReason::Sensor);  // 测距故障触发整机停机。
    testFlightLink(StopReason::Signal);  // Ctrl+C 等价标志应正常结束，不报设备故障。
#if defined(ONBOARD_WITH_VISION) && defined(MOCK_CVIRUNTIME_PATH)  // 两套依赖齐全才执行视觉路径。
    testShmCameraDeviceAndHwGrayAprilTag();  // 实际共享区串联相机驱动与标签检测。
    testVisionIntegrationAndFault();  // 假 YOLO 张量经过四角 PnP，并验证推理异常。
    testAprilTagAndRtosClosedLoop();  // 五个任务用标签、伪飞控和定位完成航向闭环。
    testAprilTagRoiReacquisition();  // 标签跳出旧窗口后重新全图搜索。
    testShmCameraReadMaskAndGrayOnlyAprilTag();  // 按需取图，不搬多余彩图或灰度。
    testAprilTagRoiTrackingAndRefresh();  // 局部视图保持全图角点坐标，定期回全图。
    testShmDirectPlanarPullAndTearRecovery();  // 三平面零拷贝直读、独立游标与撕裂恢复。
    testDualModelRoiVisionIntegration();  // 双模型锁定态动态 ROI 切换、原图坐标还原与遥测字段。
#endif  // 所有视觉用例共用相同编译条件。
}
