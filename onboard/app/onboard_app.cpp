/**
 * @file onboard_app.cpp
 * @brief 机载版 robot.c：读整机配置，初始化设备，再把任务和消息中心接起来。
 * @note OnboardTask 给测试逐拍调用；RunRtos 给实机用，飞控和定位先跑，图像与日志放到独立线程。
 */
#include "onboard_app.hpp" // 总控接口、模块句柄和任务消息。

#include "platform.h" // 本机单调时钟和可中断的毫秒等待。

#ifdef ONBOARD_WITH_VISION // 只有视觉版依赖 TPU 工作器的配置解析。
#include "nano_armor_vision/config_json.hpp" // 读取模型和同一枚镜头的标定。
#endif // ONBOARD_WITH_VISION

#include <nlohmann/json.hpp> // 启动配置和上位机 JSONL 共用这一套读写接口。

#include <algorithm> // 频率范围和多个模块的节拍取值。
#include <cmath> // 参数有限性检查、周期换算和定位不确定度。
#include <fstream> // 从配置文件流读 JSON。
#include <limits>
#include <set> // 检查重复标签编号。
#include <stdexcept> // 启动时把坏配置报给调用者。
#include <unistd.h> // STDIN_FILENO 指定上位机输入管道。
#include <utility> // 转交设备和共享帧的所有权。

namespace onboard { // 机载主控的配置和生命周期。
namespace { // 仅本文件使用的配置校验工具。

/* ===================== 配置校验辅助函数 ===================== */

using Json = nlohmann::json; // 启动对象和遥测对象使用同一类型。

/** @brief 打开 JSON 文件，读不进来时把文件名随错误带回。 */
Json readJson(const std::filesystem::path& path) {
    std::ifstream input(path); // 从调用方指定的文件读配置。
    if (!input) { // 路径不存在或文件没权限读。
        throw std::runtime_error("cannot open " + path.string()); // 出错时区分主配置和外部地图。
    }
    return Json::parse(input); // 语法损坏时由 JSON 解析器给出错误位置。
}

/** @brief 读取三分量的位置或角度，单位由调用位置决定。 */
Eigen::Vector3d vector3(const Json& data) {
    if (!data.is_array() || data.size() != 3) { // 不能缺一轴，也不能多一轴。
        throw std::invalid_argument("expected three coordinates"); // 避免把不完整的坐标传给定位。
    }
    const Eigen::Vector3d value(data.at(0), data.at(1), data.at(2)); // 保持配置里的 X、Y、Z 顺序。
    if (!value.allFinite()) { // 任意分量不是有限数都不能参与运算。
        throw std::invalid_argument("coordinates must be finite"); // 阻止 NaN/无穷进入算法。
    }
    return value; // 交回实际填入的三个值。
}

/** @brief 按行读 3×3 外参矩阵；这里检查形状及有限性。 */
Eigen::Matrix3d matrix3(const Json& data) {
    if (!data.is_array() || data.size() != 3) { // 外层要有三行。
        throw std::invalid_argument("expected 3x3 rotation matrix"); // 不接受拍扁的九元素数组。
    }
    Eigen::Matrix3d mat = Eigen::Matrix3d::Zero(); // 逐格装入，不依赖 Eigen 的内部存放顺序。
    for (std::size_t r = 0; r < 3; ++r) { // 先按 JSON 的行遍历。
        if (!data.at(r).is_array() || data.at(r).size() != 3) { // 一行也必须正好三个值。
            throw std::invalid_argument("expected 3 elements per rotation row"); // 拒绝长短不齐的矩阵。
        }
        for (std::size_t c = 0; c < 3; ++c) { // 保留每行里原本的列顺序。
            mat(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(c)) = data.at(r).at(c).get<double>(); // 不转置，不改外参方向。
        }
    }
    if (!mat.allFinite()) { // 填完再统一查九个数。
        throw std::invalid_argument("rotation matrix elements must be finite"); // 错误不会留到做坐标变换时才发现。
    }
    return mat; // 原顺序的相机外参矩阵。
}

/** @brief 读取五项镜头畸变系数，沿用标定文件顺序。 */
std::array<double, 5> distortion5(const Json& data) {
    if (!data.is_array() || data.size() != 5) { // 当前接口用五参数模型。
        throw std::invalid_argument("distortion must contain 5 coefficients"); // 不静默截短别的畸变模型。
    }
    std::array<double, 5> d{}; // 保存完整的一套系数。
    for (std::size_t i = 0; i < 5; ++i) { // 下标与标定器定义一一对应。
        d[i] = data.at(i).get<double>(); // 不重新排列径向和切向系数。
        if (!std::isfinite(d[i])) { // 发现非有限值就停止读配置。
            throw std::invalid_argument("distortion coefficients must be finite"); // 不让坏值进入投影计算。
        }
    }
    return d; // 两路视觉可共用这套畸变。
}

/** @brief 检查测距安装角、视场和有效量程是否合法。 */
bool valid(const TofMount& mount) {
    return std::isfinite(mount.roll_rad) && std::isfinite(mount.yaw_rad) && // 安装横滚、偏航要能用于旋转。
           std::isfinite(mount.pitch_down_rad) && mount.horizontal_fov_rad > 0 && // 下俯角要有限，水平视场要正。
           mount.horizontal_fov_rad < 3.14 && mount.vertical_fov_rad > 0 && // 水平视场不足半圈，垂直视场要正。
           mount.vertical_fov_rad < 3.14 && mount.min_range_m > 0 && // 垂直视场也不足半圈，最近量程不能为零。
           mount.max_range_m > mount.min_range_m && std::isfinite(mount.max_range_m); // 最远量程要有限且大于最近量程。
}

/** @brief 相对路径以配置文件所在目录为基准，共享内存地址原样传递。 */
std::filesystem::path resolveRelative(const std::filesystem::path& base_file, const std::string& raw) {
    if (raw.empty()) { // 空串表示没有配置帧源或文件。
        return {}; // 不误解析成所在目录。
    }
    if (raw.rfind("shm://", 0) == 0) { // 相机 BSP 用此前缀识别共享内存对象。
        return std::filesystem::path(raw); // 不在前面拼配置目录。
    }
    const std::filesystem::path p(raw); // 其余当普通文件路径。
    return p.is_absolute() ? p : (base_file.parent_path() / p); // 绝对路径不改，执行目录也不影响相对路径。
}

#ifdef ONBOARD_WITH_VISION
/** @brief 把视觉频率换算成微秒节拍，无效值则使用预设节拍。 */
uint64_t hzToPeriodUs(double hz, uint64_t fallback_us) {
    if (!std::isfinite(hz) || hz <= 0.05) { // 无穷、NaN 或过小的频率不用于求倒数。
        return fallback_us; // 由此任务决定备用节拍，0 也可表示不限频。
    }
    const double clamped = std::clamp(hz, 0.2, 200.0); // 有效频率也要裁到通用区间。
    return static_cast<uint64_t>(std::llround(1000000.0 / clamped)); // 1 秒等于 1000000 us。
}
#endif

}  // namespace

/* ===================== 整机配置加载 ===================== */

Onboard_Init_Config_s LoadOnboardConfig(const std::filesystem::path& path) { // 启动前先检查完整配置，不边开设备边找缺项。
    const auto input = readJson(path); // 先读主 JSON，地图或视觉配置可另有文件。
    const auto& uart = input.at("fc"); // 飞控配置是必填项。
    Onboard_Init_Config_s config; // 像 robot_def.h 的参数表，先拿各模块默认值。
    config.flight_controller.serial.device = uart.at("device").get<std::string>(); // 要打开的 Linux 串口设备节点。
    config.flight_controller.serial.baud = uart.value("baud", 115200u); // 默认 115200 baud，需与飞控端一致。
    config.flight_controller.serial.lock_path = uart.value("lock_path", ""); // 可为串口单独指定锁文件。
    const int system_id = uart.value("system_id", 0); // 先用整数检查，不提前窄化到一字节。
    const int component_id = uart.value("component_id", static_cast<int>(MAV_COMP_ID_AUTOPILOT1)); // 默认对接主飞控组件。
    const auto baud = config.flight_controller.serial.baud; // 校验 BSP 支持的波特率。
    if (system_id < 0 || system_id > 255 || component_id < 0 || component_id > 255 || // 两个 ID 都必须装得进 MAVLink 一字节。
        (baud != 57600 && baud != 115200 && baud != 230400 && baud != 460800 && baud != 921600) || // 只接受串口层实现的档位。
        config.flight_controller.serial.device.empty()) { // 空名字不是有效设备。
        throw std::invalid_argument("invalid fc serial or identity"); // 启动前就能看到串口或身份配置错误。
    }
    config.flight_controller.system_id = static_cast<uint8_t>(system_id); // 范围查完才转成线上的一字节。
    config.flight_controller.component_id = static_cast<uint8_t>(component_id); // 按同样的规则保存组件号。

    auto& localization = config.localization; // 地图和初值一起交给定位器。
    const auto map = input.value("map", ""); // 不指定外部地图时，几何直接写在主配置。
    const auto map_path = map.empty() ? path : path.parent_path() / map; // 相对地图路径从主配置所在目录查找。
    const auto geometry = map.empty() ? input : readJson(map_path); // 按选定来源取墙和地面参数。
    const auto terrain = input.value("terrain", ""); // 主配置可直接覆盖地形三角网。
    if (!terrain.empty()) { // 用主配置显式指定的地形优先。
        localization.terrain = path.parent_path() / terrain; // 此路径相对于主配置。
    } else if (geometry.contains("terrain_triangles_file")) { // 否则看地图自带的地形引用。
        localization.terrain = map_path.parent_path() / geometry.at("terrain_triangles_file").get<std::string>(); // 地图里的相对路径以地图所在目录为基准。
    }
    for (const auto& item : geometry.value("walls", Json::array())) { // 墙表可空，每条由平面线段和高度区间定义。
        MapWall wall; // 未写高度时保留墙结构体的默认范围。
        wall.start = {item.at("x1").get<double>(), item.at("y1").get<double>()}; // 场地平面起点，m。
        wall.end = {item.at("x2").get<double>(), item.at("y2").get<double>()}; // 场地平面终点，m。
        wall.min_z = item.value("z_min", wall.min_z); // 墙的下边界高度，m。
        wall.max_z = item.value("z_max", wall.max_z); // 墙的上边界高度，m。
        if (!wall.start.allFinite() || !wall.end.allFinite() || // 两个端点都要有有限的平面坐标。
            (wall.end - wall.start).norm() < 1e-6 || !(wall.min_z < wall.max_z)) { // 去掉接近零长的墙，也不接受颠倒的高度范围。
            throw std::invalid_argument("invalid wall segment"); // 坏墙会使测距几何判断失真，直接拒绝启动配置。
        }
        localization.walls.push_back(wall); // 留给定位器做测距与地图匹配。
    }
    localization.floor_z_m = input.value("floor_z_m", // 主配置可直接指定地面高度。
        geometry.value("room", Json::object()).value("floor_z", 0.0)); // 未指定就取地图中的地面高度，默认 0 m。
    localization.initial_position_m = vector3(input.at("initial_position_m")); // 启动位置是必填的三个米值。
    localization.initial_yaw_rad = input.value("initial_yaw_rad", 0.0); // 初始航向用 rad，不是角度。
    if (!std::isfinite(localization.initial_yaw_rad) || std::abs(localization.initial_yaw_rad) > 3.142 || // 航向应在约 ±π 内。
        !std::isfinite(localization.floor_z_m)) { // 地面高度不能是非有限值。
        throw std::invalid_argument("invalid initial heading or floor"); // 拒绝坏初值进入定位器。
    }

    const auto sensors = input.value("sensors", Json::array());
    if (!sensors.is_array()) {
        throw std::invalid_argument("sensors must be an array");
    }
    config.sensors.reserve(sensors.size());
    localization.mounts.reserve(sensors.size());
    for (const auto& sensor : sensors) { // 按配置顺序给设备分配索引。
        Tof_Init_Config_s tof; // 保留未覆盖的测距板默认参数。
        tof.device = sensor.contains("device") ? sensor.at("device").get<std::string>() : sensor.value("bus", "");
        if (sensor.contains("frequency_hz")) {
            const auto& frequency = sensor.at("frequency_hz");
            if (!frequency.is_number_integer()) {
                throw std::invalid_argument("ToF frequency_hz must be a positive integer");
            }
            const auto frequency_hz = frequency.get<uint64_t>();
            if (frequency_hz == 0 || frequency_hz > std::numeric_limits<unsigned>::max()) {
                throw std::invalid_argument("ToF frequency_hz out of range");
            }
            tof.frequency_hz = static_cast<unsigned>(frequency_hz);
        }
        if (sensor.contains("valid_status")) { // 允许现场覆盖状态码白名单。
            const auto& statuses = sensor.at("valid_status");
            if (!statuses.is_array()) {
                throw std::invalid_argument("ToF valid_status must be an array");
            }
            tof.valid_status.clear(); // 显式列表替换默认，不自动合并。
            for (const auto& status : statuses) {
                if (!status.is_number_integer() || status.get<uint64_t>() > 255) {
                    throw std::invalid_argument("invalid ToF status code"); // 不让错误编码混进有效测距白名单。
                }
                tof.valid_status.push_back(status.get<uint8_t>());
            }
        }
        const auto mount = sensor.value("mount", Json::object()); // 没写安装标定就用模块默认。
        tof.mount.translation_m = vector3(mount.value("translation_m", Json::array({0, 0, 0}))); // 板子相对机体参考点的三轴偏移，m。
        tof.mount.roll_rad = mount.value("roll_rad", 0.0); // 板子安装横滚，rad。
        tof.mount.pitch_down_rad = mount.value("pitch_down_rad", 0.0); // 下俯量，正值表示向下，rad。
        tof.mount.yaw_rad = mount.value("yaw_rad", 0.0); // 板子安装偏航，rad。
        tof.mount.horizontal_fov_rad = mount.value("horizontal_fov_rad", tof.mount.horizontal_fov_rad); // 横向总视场，rad。
        tof.mount.vertical_fov_rad = mount.value("vertical_fov_rad", tof.mount.vertical_fov_rad); // 纵向总视场，rad。
        tof.mount.min_range_m = mount.value("min_range_m", tof.mount.min_range_m); // 太近的回波不送定位。
        tof.mount.max_range_m = mount.value("max_range_m", tof.mount.max_range_m); // 太远的回波不送定位。
        if (!valid(tof.mount) || tof.valid_status.empty()) { // 检查安装几何，也不允许白名单一个状态都没有。
            throw std::invalid_argument("invalid ToF mount or status allowlist"); // 避免看似启动了但每格都无效。
        }
        localization.mounts.push_back(tof.mount); // 外参顺序与设备索引一致。
        config.sensors.push_back(std::move(tof)); // 按相同顺序登记硬件配置。
    }

    /* ===================== 装甲板视觉与共用相机标定 ===================== */

    if (input.contains("vision")) { // 没有视觉段时保持模块默认关闭。
        const auto& vis = input.at("vision"); // 模型设置和可共用的相机参数都从这里取。
        if (!vis.is_object()) { // 字段必须按名字配，不能填成列表或字符串。
            throw std::invalid_argument("vision must be a JSON object"); // 提前报出整个配置段格式错误。
        }
        config.vision.enabled = vis.value("enabled", false); // 可只写相机标定而不启用装甲板。
        config.vision.timeout_us = vis.value("timeout_us", 250000ULL); // 视觉结果默认有效 250 ms，配置值用 us。
        if (config.vision.timeout_us == 0) { // 有效窗口不能为零。
            throw std::invalid_argument("vision.timeout_us must be positive"); // 指明需要改哪个参数。
        }
        const std::string frame_file = vis.value("frame_path", ""); // 接受图像文件或 shm:// 帧源。
        if (!frame_file.empty()) { // 此处填了帧源就把它作为两路共用入口。
            config.vision.camera.frame_path = resolveRelative(path, frame_file); // 普通相对路径指向配置目录，shm:// 不拼目录。
            config.camera.frame_path = config.vision.camera.frame_path; // 采集任务只开一个帧源。
        }
        config.vision.camera.poll_interval_us = vis.value("poll_interval_us", 20000ULL); // 默认每 20 ms 查一次新图。
        config.camera.poll_interval_us = config.vision.camera.poll_interval_us; // 让共享采集沿用这份节拍。

        // 同一枚镜头的内外参只抄一遍；标签没单独覆盖时就用这里的数。
        config.apriltag.width = vis.value("width", config.apriltag.width); // 标定时横向像素数。
        config.apriltag.height = vis.value("height", config.apriltag.height); // 标定时纵向像素数。
        config.apriltag.fx_px = vis.value("fx_px", config.apriltag.fx_px); // 水平焦距，px。
        config.apriltag.fy_px = vis.value("fy_px", config.apriltag.fy_px); // 垂直焦距，px。
        config.apriltag.cx_px = vis.value("cx_px", config.apriltag.cx_px); // 主点横坐标，px。
        config.apriltag.cy_px = vis.value("cy_px", config.apriltag.cy_px); // 主点纵坐标，px。
        if (vis.contains("distortion")) { // 有镜头畸变就跟内参一起继承。
            config.apriltag.distortion = distortion5(vis.at("distortion")); // 保持原先五项顺序。
        }
        if (vis.contains("camera_to_body_rotation")) { // 共用相机到机体的安装方向。
            config.apriltag.camera_to_body_rotation = matrix3(vis.at("camera_to_body_rotation")); // 读入相机 RDF 到机体 FLU 的旋转。
        }
        if (vis.contains("camera_to_body_translation_m")) { // 共用相机相对机体的安装位置。
            config.apriltag.camera_to_body_translation_m = vector3(vis.at("camera_to_body_translation_m")); // 偏移用 m，不是 mm。
        }

#ifdef ONBOARD_WITH_VISION // 视觉构建才链接模型工作器的 JSON 加载器。
        const std::string external_cfg = vis.value("config_file", ""); // 允许把模型参数单独放一个文件。
        const bool should_validate_worker = config.vision.enabled || !external_cfg.empty() || vis.contains("model_path"); // 即使未启用，只要填了工作器配置也做校验。
        if (should_validate_worker) { // 纯共享相机参数不用走模型加载。
            if (!external_cfg.empty()) { // 指定独立文件时优先用它。
                const auto cfg_path = resolveRelative(path, external_cfg); // 从主配置目录解析相对位置。
                config.vision.worker = nano_armor_vision::loadVisionConfigFile(cfg_path.string()); // 模型和标定交给视觉库校验。
            } else { // 模型配置直接写在 vision 段里。
                config.vision.worker = nano_armor_vision::parseVisionConfig(vis); // 不重复实现视觉库的字段读取。
            }
            const auto& cal = config.vision.worker.calibration; // 优先使用装甲板实际要用的标定。
            if (cal.width > 0 && cal.height > 0 && cal.fx_px > 0.0 && cal.fy_px > 0.0) { // 工作器有有效的尺寸和焦距，才把整套标定交给标签。
                config.apriltag.width = cal.width; // 两边按相同基准宽度缩放。
                config.apriltag.height = cal.height; // 高度也与同一份标定对应。
                config.apriltag.fx_px = cal.fx_px; // 共用水平焦距。
                config.apriltag.fy_px = cal.fy_px; // 共用垂直焦距。
                config.apriltag.cx_px = cal.cx_px; // 共用主点横坐标。
                config.apriltag.cy_px = cal.cy_px; // 共用主点纵坐标。
                config.apriltag.distortion = cal.distortion; // 不要只复制焦距，畸变也必须对应。
                config.apriltag.camera_to_body_rotation = cal.camera_to_body_rotation; // 两个模块对镜头朝向用同一个定义。
                config.apriltag.camera_to_body_translation_m = cal.camera_to_body_translation_m; // 与旋转配套的机体内安装偏移。
            }
        }
        if (config.vision.enabled && config.camera.frame_path.empty()) { // 开了模型就要有帧源。
            throw std::invalid_argument("vision.frame_path is required when vision.enabled is true"); // 先补路径，避免启动后一直等不到图。
        }
#else // 无视觉构建不允许打开装甲板模块。
        if (config.vision.enabled) { // JSON 与当前二进制能力不一致。
            throw std::invalid_argument("vision.enabled requires ONBOARD_WITH_VISION=ON build"); // 明确要换带视觉的构建。
        }
#endif // ONBOARD_WITH_VISION
    }

    /* ===================== AprilTag 检测、校准与场地标签 ===================== */

    if (input.contains("apriltag")) { // 不想用标签时可以省略整段。
        const auto& atag = input.at("apriltag"); // 之后允许覆盖装甲板继承来的标定。
        if (!atag.is_object()) { // 只接受带字段名的配置对象。
            throw std::invalid_argument("apriltag must be a JSON object"); // 报出是哪一段格式错。
        }
        auto& acfg = config.apriltag; // 直接填整机配置里的标签参数。
        acfg.enabled = atag.value("enabled", false); // 写了标签数据也不默认打开检测。
        const std::string tag_frame = atag.value("frame_path", ""); // 标签单开时可在这里指定源。
        if (!tag_frame.empty() && config.camera.frame_path.empty()) { // 已有共用帧源时不另开一路。
            config.camera.frame_path = resolveRelative(path, tag_frame); // 普通文件和共享内存用同一套路径规则。
        }
        if (atag.contains("poll_interval_us")) { // 标签也可提出相机查询周期。
            config.camera.poll_interval_us = std::min( // 两路都读同一张图，采集按更短的查询周期。
                config.camera.poll_interval_us, atag.at("poll_interval_us").get<uint64_t>()); // 都按 us 比较。
        }

        acfg.family = atag.value("family", acfg.family); // 必须跟现场打印的标签码族一致。
        if (acfg.family != "tag36h11" && acfg.family != "tag25h9") { // 这两个码族编进了检测器。
            throw std::invalid_argument("apriltag.family must be 'tag36h11' or 'tag25h9'"); // 避免用错码族时一直检测不到。
        }
        acfg.quad_decimate = atag.value("quad_decimate", acfg.quad_decimate); // 先缩图再找四边形的倍率。
        acfg.nthreads = atag.value("nthreads", acfg.nthreads); // 检测器内部线程数。
        acfg.refine_edges = atag.value("refine_edges", acfg.refine_edges); // 是否回到原图细找边缘。
        acfg.min_white_black_diff = atag.value("min_white_black_diff", acfg.min_white_black_diff); // 黑白格最小亮度差。
        acfg.min_cluster_pixels = atag.value("min_cluster_pixels", acfg.min_cluster_pixels); // 参与拟合的像素簇最小点数。
        acfg.roi_tracking = atag.value("roi_tracking", acfg.roi_tracking); // 是否优先在上次标签附近找。
        acfg.roi_expand_scale = atag.value("roi_expand_scale", acfg.roi_expand_scale); // 搜索框相对于标签框的放大倍数。
        acfg.roi_min_size_px = atag.value("roi_min_size_px", acfg.roi_min_size_px); // 搜索区域最小边长，px。
        acfg.roi_max_misses = atag.value("roi_max_misses", acfg.roi_max_misses); // 连续漏检若干帧后放弃旧搜索框。
        acfg.roi_full_refresh_frames = atag.value("roi_full_refresh_frames", acfg.roi_full_refresh_frames); // 每隔多少帧再扫全图，0 关闭定期刷新。
        if (acfg.min_white_black_diff < 5 || acfg.min_white_black_diff > 200) { // 对比度阈值限制在当前允许区间。
            throw std::invalid_argument("apriltag.min_white_black_diff must be in [5, 200]"); // 给出亮度差的可填范围。
        }
        if (acfg.min_cluster_pixels < 5 || acfg.min_cluster_pixels > 2000) { // 拒绝过小或过大的像素簇阈值。
            throw std::invalid_argument("apriltag.min_cluster_pixels must be in [5, 2000]"); // 报错指出允许像素数。
        }
        if (!std::isfinite(acfg.roi_expand_scale) || acfg.roi_expand_scale < 1.1 || acfg.roi_expand_scale > 6.0) { // ROI 至少比标签大一点，又不能扩大过头。
            throw std::invalid_argument("apriltag.roi_expand_scale must be finite and in [1.1, 6.0]"); // 非有限放缩也不允许。
        }
        if (acfg.roi_min_size_px < 48 || acfg.roi_min_size_px > 1920) { // ROI 最小边长不能超出配置范围。
            throw std::invalid_argument("apriltag.roi_min_size_px must be in [48, 1920]"); // 错误范围用 px 给出。
        }
        if (acfg.roi_max_misses < 1 || acfg.roi_max_misses > 100) { // 漏检后切回全图的等待范围为 1～100 帧。
            throw std::invalid_argument("apriltag.roi_max_misses must be in [1, 100]"); // 防止配置成一直追一块空窗。
        }
        if (acfg.roi_full_refresh_frames < 0 || acfg.roi_full_refresh_frames > 1000) { // 0 有关闭含义，负数无效。
            throw std::invalid_argument("apriltag.roi_full_refresh_frames must be in [0, 1000]"); // 超范围不改成另一个周期。
        }
        acfg.max_hamming = atag.value("max_hamming", acfg.max_hamming); // 最多允许纠正多少码位。
        acfg.min_decision_margin = atag.value("min_decision_margin", acfg.min_decision_margin); // 解码判定至少要有的亮度裕度。
        acfg.max_reprojection_error_px = atag.value("max_reprojection_error_px", acfg.max_reprojection_error_px); // 角点投回图像后允许的 RMS 误差，px。
        acfg.max_imu_rp_error_deg = atag.value("max_imu_rp_error_deg", acfg.max_imu_rp_error_deg); // 所选姿态与 IMU 倾斜方向的最大差，°。
        acfg.default_tag_size_m = atag.value("default_tag_size_m", acfg.default_tag_size_m); // 单个标签没声明边长时用它，m。

        acfg.pre_takeoff_hz = atag.value("pre_takeoff_hz", acfg.pre_takeoff_hz); // 起飞前自动档的目标检测频率。
        acfg.in_flight_hz = atag.value("in_flight_hz", acfg.in_flight_hz); // 解锁后自动档的目标检测频率。

        if (atag.contains("calibration_mode")) { // 校准模式是起飞对齐和飞行融合两个开关的组合。
            const std::string mode = atag.at("calibration_mode").get<std::string>(); // 用固定名字选一组开关。
            if (mode == "both") { // 起飞前和飞行中都用视觉航向。
                acfg.enable_pre_takeoff_init = true; // 允许地面一次性对齐。
                acfg.enable_in_flight_fuse = true; // 解锁后继续小步融合。
            } else if (mode == "pre_takeoff_only") { // 只做起飞前校准。
                acfg.enable_pre_takeoff_init = true; // 未解锁时积攒对齐样本。
                acfg.enable_in_flight_fuse = false; // 飞行时不把标签航向送进融合。
            } else if (mode == "in_flight_only") { // 只在飞行期间修正航向。
                acfg.enable_pre_takeoff_init = false; // 不改起飞前的初值。
                acfg.enable_in_flight_fuse = true; // 允许在途小步融合。
            } else if (mode == "observe_only") { // 只输出观测，方便比对日志。
                acfg.enable_pre_takeoff_init = false; // 不发起飞前对齐请求。
                acfg.enable_in_flight_fuse = false; // 不发飞行融合请求。
            } else { // 不猜配置者想选哪个模式。
                throw std::invalid_argument("invalid apriltag.calibration_mode: " + mode); // 把无效名字带到启动错误。
            }
        }
        acfg.enable_pre_takeoff_init = atag.value("enable_pre_takeoff_init", acfg.enable_pre_takeoff_init); // 显式字段可覆盖模式中的起飞前开关。
        acfg.init_frames = atag.value("init_frames", acfg.init_frames); // 达到规定帧数才判断起飞前对齐。
        acfg.init_spread_gate_rad = atag.value("init_spread_gate_rad", acfg.init_spread_gate_rad); // 起飞前几帧航向必须足够集中，rad。
        acfg.enable_in_flight_fuse = atag.value("enable_in_flight_fuse", acfg.enable_in_flight_fuse); // 显式字段也可覆盖飞行融合开关。
        acfg.yaw_sigma_rad = atag.value("yaw_sigma_rad", acfg.yaw_sigma_rad); // 告诉定位器这次航向观测的标准差，rad。
        acfg.yaw_gate_rad = atag.value("yaw_gate_rad", acfg.yaw_gate_rad); // 与当前航向偏差过大时拒绝融合，rad。
        acfg.yaw_max_step_rad = atag.value("yaw_max_step_rad", acfg.yaw_max_step_rad); // 限制每次融合最多修多少，rad。

        acfg.width = atag.value("width", acfg.width); // 标签单独写宽度才覆盖继承值。
        acfg.height = atag.value("height", acfg.height); // 使用这套内参时对应的图像高度。
        acfg.fx_px = atag.value("fx_px", acfg.fx_px); // 可覆盖横向焦距，px。
        acfg.fy_px = atag.value("fy_px", acfg.fy_px); // 可覆盖纵向焦距，px。
        acfg.cx_px = atag.value("cx_px", acfg.cx_px); // 可覆盖横向主点，px。
        acfg.cy_px = atag.value("cy_px", acfg.cy_px); // 可覆盖纵向主点，px。
        if (atag.contains("distortion")) { // 另一套镜头参数可单独给畸变。
            acfg.distortion = distortion5(atag.at("distortion")); // 校验后再替换整组。
        }
        if (atag.contains("camera_to_body_rotation")) { // 标签专用安装旋转优先于继承值。
            acfg.camera_to_body_rotation = matrix3(atag.at("camera_to_body_rotation")); // 仍按相机到机体方向读取。
        }
        if (atag.contains("camera_to_body_translation_m")) { // 标签可指定自己的安装偏移。
            acfg.camera_to_body_translation_m = vector3(atag.at("camera_to_body_translation_m")); // 与外参旋转配在同一个机体坐标系。
        }

        const Json& tag_list = atag.contains("tags") // 优先用 tags 列表。
                                   ? atag.at("tags") // 存放实地测好的标签位置和朝向。
                                   : (atag.contains("landmarks") ? atag.at("landmarks") : Json::array()); // 没有 tags 时读兼容名字 landmarks，都没有就留空。
        if (!tag_list.is_array()) { // 每张标签占列表里的一项。
            throw std::invalid_argument("apriltag.tags must be a JSON array"); // 不能拿单个对象当整张地标表。
        }
        std::set<int> seen_ids; // 同一个码号不能对应两处安装位置。
        for (const auto& item : tag_list) { // 逐张登记标签的实际安装参数。
            AprilTagLandmark lm{}; // 为每块码单独存一份尺寸和位姿。
            lm.id = item.at("id").get<int>(); // 必须跟印在现场的标签 ID 一致。
            lm.size_m = item.value("size_m", acfg.default_tag_size_m); // 黑边方框实测边长，m。
            lm.position_enu_m = vector3(item.value("position_m", Json::array({0.0, 0.0, 0.0}))); // 标签中心的场地 ENU 坐标，m。
            lm.rpy_enu_rad = vector3(item.value("rpy_rad", Json::array({0.0, 0.0, 0.0}))); // 标签到场地的横滚、俯仰、偏航，rad。
            if (lm.id < 0 || !std::isfinite(lm.size_m) || lm.size_m <= 0.0 || !seen_ids.insert(lm.id).second) { // 排除负号、重复 ID 和不可用尺寸。
                throw std::invalid_argument("invalid or duplicate AprilTag landmark id or size_m"); // 配置错时不凑合拿来校准。
            }
            acfg.landmarks.push_back(lm); // 供检测后按 ID 查已知场地位姿。
        }

        if (acfg.quad_decimate < 0.5f || acfg.nthreads < 1 || acfg.nthreads > 4 || // 缩图倍率和内部线程数要在可用范围。
            acfg.default_tag_size_m <= 0.0 || acfg.pre_takeoff_hz <= 0.0 || acfg.pre_takeoff_hz > 60.0 || // 默认标签尺寸要正，起飞前节拍最多 60 Hz。
            acfg.in_flight_hz <= 0.0 || acfg.in_flight_hz > 60.0 || acfg.init_frames == 0 || // 在途频率同样为正且不超过 60 Hz；地面对齐至少一帧。
            acfg.yaw_sigma_rad <= 0.0 || acfg.yaw_gate_rad <= 0.0 || acfg.yaw_max_step_rad <= 0.0 || // 融合尺度、拒绝阈值和步长都要为正。
            acfg.width <= 0 || acfg.height <= 0 || acfg.fx_px <= 0.0 || acfg.fy_px <= 0.0) { // 相机尺寸和焦距不能为零或负。
            throw std::invalid_argument("invalid apriltag detector, schedule or calibration parameter"); // 启动前拒绝无效检测、周期或标定配置。
        }

#ifdef ONBOARD_WITH_VISION // 视觉版允许启动标签检测。
        if (acfg.enabled && config.camera.frame_path.empty()) { // 两段都没提供图像入口时无帧可读。
            throw std::invalid_argument("frame_path is required when apriltag.enabled is true"); // 提示补上共享帧来源。
        }
#else // 无视觉版没有相机与标签后端。
        if (acfg.enabled) { // 配置开关不能让未编入的模块出现。
            throw std::invalid_argument("apriltag.enabled requires ONBOARD_WITH_VISION=ON build"); // 指明所需的构建选项。
        }
#endif // ONBOARD_WITH_VISION
    }

    config.vision_resource = MakeDefaultVisionAllocation( // 先按实际打开的视觉模块选启动档位。
        config.vision.enabled, config.apriltag.enabled, config.apriltag.pre_takeoff_hz); // 单开标签时沿用起飞前节拍。
    if (input.contains("vision_resource")) { // 可进一步指定运行期开关、频率和 nice。
        config.vision_resource = ParseVisionResourceConfigJson( // 已有的默认档用作未填写字段的起点。
            input.at("vision_resource"), config.vision_resource); // 解析后得到一致的整套参数。
        config.has_vision_resource = true; // 启动遥测可区分配置覆盖还是默认。
    }

    config.log = input.value("log", "-"); // 默认输出到标准输出，空字符串关闭。
    return config; // 整机配置校验完才交给初始化。
}

/* ===================== 装甲板视觉遥测 ===================== */

std::string FormatVisionJsonLine(const VisionObservation& obs, bool include_sync) { // 一帧对应一条日志，便于录包按帧回放。
    Json candidates = Json::array(); // 就算没检测到目标，也输出空候选列表。
    for (const auto& item : obs.candidates) { // 上位机可叠画所有候选，不只看 PnP 选中的那个。
        Json corners = Json::array(); // 每个候选都有自己的一组角点。
        for (const auto& pt : item.corners_px) { // 依次为左下、左上、右上、右下。
            corners.push_back({pt.x(), pt.y()}); // 原图像素坐标，先横后纵。
        }
        candidates.push_back({ // 把同一块板的属性和四角放一起。
            {"class_id", item.class_id}, // 模型分类编号。
            {"color_id", item.color_id}, // 颜色编号，0 蓝、1 红、2 白。
            {"size", item.size}, // 物理规格编号，0 小板、1 大板。
            {"score", item.score}, // 检测置信度，0～1。
            {"corners_px", std::move(corners)}, // 原图上的四个像素点。
        }); // 一块候选对应一个对象。
    }
    Json vis_record{ // 这些字段即使没有可用的三维解也会发。
        {"type", "vision"}, // 上位机据此分到视觉面板。
        {"sequence", obs.sequence}, // 用帧号匹配录下来的图像。
        {"time_us", obs.stamp_us}, // 帧时间，us；能对时时用飞控时钟，否则用本机单调时钟。
        {"frame_valid", obs.frame_valid}, // 帧可读，不表示一定识别到了装甲板。
        {"image_size", {obs.image_width, obs.image_height}}, // 原图宽、高，px。
        {"detections", obs.detection_count}, // 筛掉低分、合并重复框后剩下的候选数。
        {"candidates", std::move(candidates)}, // 候选四角和属性，供上位机画框。
        {"pnp_valid", obs.pnp_valid}, // 是否有通过检查的三维位置。
        {"compute_ms", obs.compute_ms}, // 单帧处理耗时，ms；-1 表示未报告。
        {"pnp_ms", obs.pnp_ms}, // 选板和 PnP 耗时，ms；-1 表示未报告。
        {"used_roi_model", obs.used_roi_model}, // 本帧是否使用锁定态小分辨率 ROI 模型。
    }; // 先生成每帧都有的基础记录。
    if (obs.used_roi_model) { // 仅 ROI 推理帧附带裁剪窗口 [x, y, w, h]，px。
        vis_record["roi_rect"] = {obs.roi_rect[0], obs.roi_rect[1], obs.roi_rect[2], obs.roi_rect[3]};
    }
    if (include_sync) { // 调用方可选择附带对时状态。
        vis_record["time_sync"] = obs.time_synced; // 工作器当前会话是否收到过有效飞控对时。
    }
    if (obs.pnp_valid) { // 只有有解时才发选中目标的位置信息。
        Json corners = Json::array(); // 单独记录算 PnP 的那一块板。
        for (const auto& pt : obs.corners_px) { // 角点顺序仍是左下、左上、右上、右下。
            corners.push_back({pt.x(), pt.y()}); // 便于在源图上对照这次解。
        }
        vis_record["class_id"] = obs.class_id; // 选中的目标类型。
        vis_record["color_id"] = obs.color_id; // 选中的目标颜色。
        vis_record["score"] = obs.score; // 本次三维解所用候选的检测置信度。
        vis_record["reprojection_error_px"] = obs.reprojection_error_px; // 四个角点投回原图后的像素 RMS。
        vis_record["corners_px"] = std::move(corners); // 选中板的原图四角，不是三维点。
        vis_record["camera_rdf_m"] = {obs.camera_rdf_m.x(), obs.camera_rdf_m.y(), obs.camera_rdf_m.z()}; // 相对镜头，右、下、前，m。
        vis_record["body_flu_m"] = {obs.body_flu_m.x(), obs.body_flu_m.y(), obs.body_flu_m.z()}; // 相对机体，前、左、上，m。
    }
    return vis_record.dump() + "\n"; // 补换行，下游可按行解析。
}

/* ===================== RobotInit 与飞控状态快照 ===================== */

OnboardInstance::OnboardInstance(std::vector<std::unique_ptr<TofDevice>> devices, // 设备由实机入口或测试构造。
                                 std::unique_ptr<CameraDevice> camera) // 可传假相机；不传则按需创建真实相机。
    : tof_(std::move(devices)), camera_(std::move(camera)) {} // 总控接管设备，并在 Init 后才使用。

OnboardInstance::~OnboardInstance() { // 避免成员析构时仍有任务访问它们。
    StopRtosTasks(); // 先停线程，之后由各成员的析构清理其持有资源。
}

bool OnboardInstance::OnboardInit(const Onboard_Init_Config_s& config, // 像 RobotInit 一样按配置把模块接好。
                                  const volatile std::sig_atomic_t* running, std::string& error) { // 退出标志在入口，失败原因通过 error 带回。
    StopRtosTasks(); // 清工作状态前先等旧线程停下。
    config_ = config; // 保存副本，任务不依赖调用者的局部变量。
    running_ = running; // 各模块使用同一份退出请求。
    tick_us_ = 0; // 首次单拍可立即算定位。
    log_us_ = 0; // 允许输出第一份定位日志。
    apriltag_poll_us_ = 0; // 没有上一次标签检测。
    armor_submit_us_ = 0; // 没有上一次投递。
    single_last_armed_ = false; // 单拍模式从未解锁基线判断状态变化。
    const auto sensor_count = config_.sensors.size();
    tof_log_us_.assign(sensor_count, 0);
    last_odometry_us_ = 0; // 新会话从零判断哪些位姿还没发过。
    telemetry_loc_seq_ = 0; // 定位日志从新邮箱开始读。
    telemetry_tof_seq_.assign(sensor_count, 0);
    rtos_fault_.store(false, std::memory_order_relaxed); // 工作线程已停，不用拿此标志同步旧数据。
    fault_error_.clear(); // 新会话不显示上一次故障。

    fc_state_topic_.Reset(); // 不用上一会话的时钟偏差和飞控姿态。
    tof_topics_.clear();
    tof_topics_.resize(sensor_count);
    apriltag_cal_topic_.Reset(); // 新会话不能接着处理旧标签校准。
    loc_telemetry_topic_.Reset(); // 清掉上一轮的定位快照。
    tof_telemetry_topics_.clear();
    tof_telemetry_topics_.resize(sensor_count);
    telemetry_queue_.Clear(); // 丢掉旧会话还没写的事件。
#ifdef ONBOARD_WITH_VISION // 视觉版才有共享帧邮箱。
    camera_topic_.Reset(); // 释放邮箱握着的最后一帧引用。
#endif // ONBOARD_WITH_VISION

    if (!process_lock_.Init("/tmp/drone-onboard.lock", error) || // 先抢排他锁，避免两份进程一起碰飞控和传感器。
        !log_.Init(config.log, error)) { // 拿到锁后才打开本次日志。
        return false; // 不再初始化后续模块，由调用方收尾。
    }
    localization_.Init(config.localization); // 先装好地图和初值，再让传感器供数。
    if (!tof_.Init(config.sensors, running_, 0, error) || // 先逐颗初始化 ToF；初始化等待期间可收到停机请求。
        !fc_.Init(config.flight_controller, error)) { // 测距就绪后再打开飞控串口。
        return false; // 保留最先失败的模块报错。
    }

#ifdef ONBOARD_WITH_VISION // 有视觉支持才打开相机。
    if (config.vision.enabled || config.apriltag.enabled) { // 至少一路需要图才启动共用帧源。
        if (!camera_) { // 保留测试或调用方注入的设备。
            camera_ = MakeCameraDevice(); // 实机默认创建 Linux 相机读取器。
        }
        const Camera_Init_Config_s cam_cfg = // 先选已合并的共享配置。
            !config.camera.frame_path.empty() ? config.camera : config.vision.camera; // 直接构造的旧配置也可用装甲板帧源。
        if (!camera_->Init(cam_cfg, error)) { // 先确保帧源能初始化，再开消费者。
            return false; // 相机错误直接交回调用方。
        }
    }
#endif // ONBOARD_WITH_VISION
    if (!vision_.Init(config.vision, error, /*external_camera=*/true) || // 共享相机由 APP 供帧，TPU 工作器别再开第二路。
        !apriltag_.Init(config.apriltag, error)) { // 初始化标签检测器；未启用的模块可直接通过。
        return false; // 不发布模块可用快照，调用方可统一 DeInit。
    }

    const VisionResourceAllocation init_alloc = // 两路资源都准备完，再决定初始分配。
        config.has_vision_resource // 显式填写的配置优先。
            ? config.vision_resource // 直接用配置中解析好的完整值。
            : MakeDefaultVisionAllocation(config.vision.enabled, config.apriltag.enabled, // 默认按可用模块挑档。
                                          config.apriltag.pre_takeoff_hz); // 需要时给标签起飞前频率。
    vision_sched_.Init(init_alloc, config.vision.enabled, config.apriltag.enabled, // 可用性与热调开关分开登记。
                       config.has_vision_resource ? "config" : "default"); // 给上位机标明初始策略来源。
    if (config.vision.enabled || config.apriltag.enabled || config.has_vision_resource) { // 有视觉或显式策略时才发启动快照。
        telemetry_queue_.Push(FormatVisionResourceJsonLine(vision_sched_.Snapshot())); // 等遥测任务把初值写出去。
    }

    startup_us_ = monotonic_us(); // 所有模块就绪后开始计飞控心跳等待时间。
    return startup_us_ != 0; // 没有有效本机时间时不进入任务。
}

ImuTiltSnapshot OnboardInstance::BuildImuTilt(uint64_t now_us) const { // 把标签检测真正需要的飞控信息单独打包。
    ImuTiltSnapshot tilt{}; // 没有新鲜姿态时有效位默认 false。
    const auto& flight = fc_.Feedback(); // 读取飞控线程掌握的状态。
    tilt.armed = flight.armed; // 视觉据此区分地面对齐与飞行融合。
    tilt.grounded = !flight.armed && flight.Grounded(now_us); // 要未解锁且落地信息有效，才允许地面校准。
    Eigen::Vector3d rpy = Eigen::Vector3d::Zero(); // 接收机体姿态，下面只用横滚和俯仰。
    if (fc_.AttitudeRpy(now_us, rpy)) { // 超时姿态不能拿来判断朝天方向。
        tilt.valid = true; // 告诉标签检测可以用当前重力方向。
        tilt.roll_flu_rad = rpy.x(); // 绕机体前轴的横滚，rad。
        tilt.pitch_flu_rad = rpy.y(); // 绕机体左轴的俯仰，rad。
    }
    return tilt; // 不用飞控自己的偏航去校准偏航。
}

/* ===================== 测试用单线程步进 ===================== */

TaskResult OnboardInstance::OnboardTask(std::string& error) { // 不创建 APP 任务线程，固定顺序走一次，方便测试注入错误。
    if (running_ && !*running_) { // 入口收到退出信号就不再接触设备。
        return TaskResult::Finished; // 正常停机，不报硬件故障。
    }

    /* 1. 排空飞控串口上行遥测并维护 HEARTBEAT / TIMESYNC */
    if (!fc_.Task(localization_, config_.localization.floor_z_m, error)) { // 先收飞控数据，让对时和姿态是这拍最新的。
        return TaskResult::Fault; // 串口问题由 fc_ 填好原因。
    }
    const auto now = monotonic_us(); // 本拍统一用本机单调钟做节拍判断。
    const auto& flight = fc_.Feedback(); // 取刚处理完的飞控状态。
    if (flight.link_interrupted || // 链路明确中断时不再给启动宽限。
        (!flight.Fresh(now) && (flight.heartbeat_us || now - startup_us_ > 5000000))) { // 已见过心跳就检查是否过期，否则给首包 5 s。
        error = "flight heartbeat timeout"; // 让调用方区分心跳断链和串口写失败。
        return TaskResult::Fault; // 失去可靠飞控状态就结束当前运行。
    }

    /* 2. 轮询 ToF 测距传感器并送入七维定位器 */
    std::vector<TofObservation> observations;
    std::size_t count = 0;
    const auto tof = tof_.Task(now, observations, count, error); // 同步查设备有没有新测距。
    if (tof == TofPoll::Error) { // 测距设备访问失败。
        return TaskResult::Fault; // 这条故障不当成「暂时没数据」。
    }
    if (tof == TofPoll::Stopped) { // 设备等待中已看到退出请求。
        return TaskResult::Finished; // 停机不是测距故障。
    }
    const auto sample_time = monotonic_us(); // 读帧结束后取当前时间，检查对时新鲜度。
    for (auto& observation : observations) {
        const auto time = fc_.RemoteUs(observation.local_time_us, sample_time); // 转采样时刻，不用当前时刻冒充。
        if (time) { // 只有变换到飞控时间轴才能和 IMU 对齐。
            observation.frame.time_us = *time; // 保持定位器所用时钟一致。
            localization_.FuseTof(observation.frame); // 原始测距进定位，不等日志节拍。
        }
        const int sidx = observation.frame.sensor_index; // 用板子自己的索引，而不是当前批次位置。
        if (sidx >= 0 && static_cast<std::size_t>(sidx) < tof_log_us_.size() &&
            now - tof_log_us_[static_cast<std::size_t>(sidx)] >= 250000) { // 每颗至少间隔 250 ms 才输出下一张热图。
            tof_log_us_[static_cast<std::size_t>(sidx)] = now; // 记录这颗板的输出时刻。
            std::array<int, kTofCells> dist_mm{}; // 逐格距离要转回整数 mm。
            std::array<int, kTofCells> valid_mask{}; // 单独给上位机标出哪些格可用。
            for (std::size_t cell = 0; cell < kTofCells; ++cell) { // 保持 8×8 的原槽位顺序。
                dist_mm[cell] = static_cast<int>(std::lround(observation.frame.distance_m[cell] * 1000.0)); // 米换毫米后四舍五入。
                valid_mask[cell] = observation.frame.valid[cell] ? 1 : 0; // 无效格还会占原位置，但不应拿去画有效距离。
            }
            const Json tof_record{ // 这条记录只对应一颗 ToF 的一帧。
                {"type", "tof_frame"}, // 上位机将其分到测距热图。
                {"sensor", sidx}, // 传感器配置索引。
                {"time_us", time ? *time : observation.local_time_us}, // 无对时时仍可记录本机采样时间。
                {"time_sync", time.has_value()}, // 说明上一项属于哪个时钟。
                {"distance_mm", dist_mm}, // 64 格距离。
                {"valid", valid_mask}, // 与距离逐格对应的有效位。
            }; // 序列化时保持整帧成一行。
            log_.Write(tof_record.dump() + "\n"); // 单拍模式直接写，和之后的步骤顺序确定。
        }
    }

    if (flight.armed != single_last_armed_) { // 只有上锁或解锁这一跳才考虑自动换档。
        single_last_armed_ = flight.armed; // 下一拍用该值比较边沿。
        if (const auto snap = vision_sched_.OnFlightArmedChanged( // 自动策略关闭时不会返回新快照。
                flight.armed, config_.apriltag.pre_takeoff_hz, config_.apriltag.in_flight_hz)) { // 地面和解锁分别用各自节拍。
            log_.Write(FormatVisionResourceJsonLine(*snap)); // 记录运行策略换到了哪一档。
        }
    }

    /* 3. 共享相机取帧、投递异步 NPU 装甲板工作器与按频执行 AprilTag 校准 */
#ifdef ONBOARD_WITH_VISION // 无视觉版仍走后面的定位节拍。
    const auto synced_now = fc_.RemoteUs(now, now); // 工作器回收结果时用来检查观测时效。
    const auto res_alloc = vision_sched_.Allocation(); // 两路用同一版本的热调设定。
    const bool want_armor = config_.vision.enabled && res_alloc.armor_enabled; // 启动时有模块且这一拍没暂停才投图。
    const bool want_apriltag = config_.apriltag.enabled && res_alloc.apriltag_enabled; // 同理判断是否要算标签。
    if ((want_armor || want_apriltag) && camera_) { // 两路都关时不用读取像素。
        CameraRawFrame raw{}; // 只拿一份共享帧供两路读取。
        camera_->SetReadMask(want_armor, want_apriltag); // 前者要 RGB，后者要灰度。
        const auto cam_state = camera_->Task(now, raw, error); // 相机本拍没新帧也可正常继续。
        if (cam_state == CameraPoll::Error) { // 读取失败与没新帧是两回事。
            return TaskResult::Fault; // 真实错误返回给单拍调用方。
        }
        if (cam_state == CameraPoll::Frame && raw.image) { // 只有新帧且图像引用有效才继续。
            const auto frame_fc_us = fc_.RemoteUs(raw.local_time_us, now); // 两路共享同一个采样时刻映射。
            if (want_armor && !raw.image->rgb.empty()) { // 只有灰度的帧不能交给装甲板模型。
                const uint64_t armor_interval = // 正频率换成投递最短间隔。
                    res_alloc.armor_max_hz > 0.0 ? hzToPeriodUs(res_alloc.armor_max_hz, 0) : 0ULL; // 0 表示随新帧尝试投递。
                if (armor_interval == 0 || armor_submit_us_ == 0 || now - armor_submit_us_ >= armor_interval) { // 首次、不限频或间隔已到时才提交。
                    if (vision_.SubmitExternalFrame(raw, frame_fc_us)) { // TPU 队列有空才接这张图；这里不等模型算完。
                        armor_submit_us_ = now; // 成功接收才消耗一次限频配额。
                    }
                }
            }
            if (want_apriltag) { // 标签也读这张相机图，不再取第二份。
                const uint64_t min_interval = // 标签有自己的检测间隔，不跟着 TPU 限频。
                    res_alloc.apriltag_max_hz > 0.0 ? hzToPeriodUs(res_alloc.apriltag_max_hz, 0) : 0ULL; // 0 表示每张新图都可尝试。
                if (min_interval == 0 || apriltag_poll_us_ == 0 || now - apriltag_poll_us_ >= min_interval) { // 达到间隔才在这一拍运行检测。
                    apriltag_poll_us_ = now; // 只要尝试了就记时间，漏检也受限频。
                    AprilTagObservation tag_obs{}; // 接收标签位姿、航向和校准请求。
                    std::string tag_err; // 标签此处若没产出观测就跳过。
                    if (apriltag_.ProcessFrame(*raw.image, raw.sequence, // 借用原帧，不复制整张图。
                                               frame_fc_us.value_or(raw.local_time_us), // 无对时时可用本机时间记录结果。
                                               frame_fc_us.has_value(), BuildImuTilt(now), // 把时间来源和姿态一起传过去。
                                               tag_obs, tag_err, raw.gray.get())) { // 有现成灰度就直接借用。
                        if (frame_fc_us) { // 定位器只融合飞控时钟域的标签数据。
                            if (tag_obs.request_align_yaw) { // 起飞前的一次性航向对齐优先。
                                (void)localization_.AlignYaw(*frame_fc_us, tag_obs.yaw_obs_rad, // 用采样时刻和标签算出的航向。
                                                             config_.apriltag.yaw_sigma_rad); // 同时给出观测标准差。
                            } else if (tag_obs.request_fuse_yaw) { // 飞行中只做受限修正。
                                (void)localization_.FuseYaw(*frame_fc_us, tag_obs.yaw_obs_rad, // 按标签时刻融合航向。
                                                            config_.apriltag.yaw_sigma_rad, // 观测多可信。
                                                            config_.apriltag.yaw_gate_rad, // 偏差太大就拒绝。
                                                            config_.apriltag.yaw_max_step_rad); // 每拍最多修多少。
                            }
                        }
                        log_.Write(FormatAprilTagJsonLine(tag_obs)); // 没对时时也保留检测日志供回放。
                    }
                }
            }
        }
    }
    if (config_.vision.enabled) { // 热调暂停新投递，也要把之前的 TPU 结果收回来。
        VisionObservation vis_obs{}; // 接收已经算完的一帧。
        const auto vis_state = vision_.PollCompleted(now, synced_now, vis_obs, error); // 只查看结果，不等后台算完。
        if (vis_state == VisionPoll::Error) { // 工作器报告真实错误。
            return TaskResult::Fault; // 不让失败表现成长期空结果。
        }
        if (vis_state == VisionPoll::Updated) { // 有新结果才写一行。
            log_.Write(FormatVisionJsonLine(vis_obs, true)); // 同步模式也保留对时状态。
        }
    }
#endif // ONBOARD_WITH_VISION

    /* 4. 50 Hz 定位解算与位姿回传，5 Hz 状态汇总日志 */
    if (now - tick_us_ < 20000) { // 上层可以更快调用，但定位最多每 20 ms 算一拍。
        return TaskResult::Running; // 不到定位节拍并非任务结束。
    }
    tick_us_ = now; // 记录本次定位节拍。
    const auto stamp = fc_.RemoteUs(now, now); // 用飞控时间推进定位器。
    Estimate estimate; // 对时或心跳没就绪时只保留默认估计。
    if (stamp && flight.Fresh(now)) { // 时钟和飞控状态都可信才能算。
        estimate = localization_.Task(*stamp); // 输出位置、速度与航向。
        if (!flight.armed && !flight.offboard && flight.Grounded(now) && // 只在上锁、落地且不在 Offboard 时回传。
            estimate.z_valid && !estimate.stale_input && // 高度有效，而且定位输入没超时。
            estimate.time_us > last_odometry_us_) { // 位姿时间严格递增，旧的不会重发。
            if (!fc_.SendOdometry(estimate)) { // 串口没成功写出 ODOMETRY。
                error = "flight odometry write failed"; // 标出出错的是回传链路。
                return TaskResult::Fault; // 交给上层结束本次运行。
            }
            last_odometry_us_ = estimate.time_us; // 只有确实发送成功才推进水位。
        }
    }
    if (now - log_us_ >= 200000) { // 每 200 ms 输出一次面板状态。
        log_us_ = now; // 下一条日志至少晚 200 ms。
        const double xy_unc = std::sqrt(std::max(0.0, estimate.covariance(0, 0) + estimate.covariance(1, 1))); // 水平两轴方差和开根，转换为 m。
        const Json record{ // 一行里放同一拍的定位与系统状态。
            {"type", "localization"}, // 上位机定位面板的记录类型。
            {"time_us", estimate.time_us}, // 估计对应的飞控时间，us。
            {"position_m", {estimate.position_m.x(), estimate.position_m.y(), estimate.position_m.z()}}, // 场地坐标位置，m。
            {"velocity_mps", {estimate.velocity_mps.x(), estimate.velocity_mps.y(), estimate.velocity_mps.z()}}, // 场地坐标速度，m/s。
            {"yaw_rad", estimate.yaw_rad}, // 定位估计航向，rad。
            {"xy_uncertainty_m", std::isfinite(xy_unc) ? xy_unc : 0.0}, // 避免非有限值写入 JSON。
            {"xy_valid", estimate.xy_valid}, // 水平位置是否可用。
            {"structural_valid", estimate.structural_valid}, // 墙面等结构约束是否有效。
            {"flow_valid", estimate.flow_valid}, // 光流观测是否有效。
            {"z_valid", estimate.z_valid}, // 高度是否可用。
            {"armed", flight.armed}, // 飞控解锁状态。
            {"offboard", flight.offboard}, // 飞控是否为 Offboard。
            {"time_sync", stamp.has_value()}, // 这一拍是否可换算飞控时间。
            {"imu_bias_ready", localization_.BiasReady()}, // 定位器的 IMU 偏差是否就绪。
            {"vision_completed", vision_.CompletedCount()}, // 装甲板模块累计完成帧数。
            {"apriltag_completed", apriltag_.CompletedCount()}, // 标签模块累计完成帧数。
            {"apriltag_aligned", apriltag_.PreTakeoffAligned()}, // 标签模块是否已经生成起飞前对齐。
        }; // 字段与并发遥测格式一致。
        log_.Write(record.dump() + "\n"); // 单拍测试可以直接按日志行核对。
    }
    return TaskResult::Running; // 这一拍走完，调用方可继续推进。
}

/* ===================== 类 FreeRTOS 多任务 + LatestTopic 并发调度 ===================== */

void OnboardInstance::RecordFault(const std::string& message) { // 任一后台任务可报告故障并请求大家停下。
    { // 只在写错误文本时持锁。
        std::lock_guard<std::mutex> lock(fault_mutex_); // 防止两个任务同时改字符串。
        if (fault_error_.empty()) { // 保留先到的报错，后续连带故障不覆盖。
            fault_error_ = message; // 主循环收尾后会把它返回给入口。
        }
    }
    rtos_fault_.store(true, std::memory_order_release); // 先保存错误，再向 acquire 读取的主线程发布故障。
    rtos_active_.store(false, std::memory_order_release); // 再广播停机，其他任务下一次查标志就退出。
#ifdef ONBOARD_WITH_VISION // 视觉任务可能正在睡着等图。
    camera_topic_.WakeAll(); // 通知它们重查已经置 false 的运行标志。
    vision_.WakeWaiters(); // 同时唤醒在完成事件上等待的视觉线程。
#endif // ONBOARD_WITH_VISION
}

void OnboardInstance::FlushTelemetry(bool force_all) { // 线程运行时只由遥测调用，主循环等 Join 后才能接手。
    /* 1. 输出各颗 ToF 4 Hz 采样快照 */
    for (std::size_t i = 0; i < tof_telemetry_topics_.size(); ++i) { // 各颗传感器按自身序号刷新。
        TofTelemetrySnapshot snap{}; // 拷贝出来后重新组 JSON，不在邮箱锁里写文件。
        if (tof_telemetry_topics_[i].ReadIfNewer(telemetry_tof_seq_[i], snap)) { // 没有新热图就不重复。
            const Json tof_record{ // 单颗传感器的一次热图抽样。
                {"type", "tof_frame"}, // 给上位机识别记录种类。
                {"sensor", snap.sensor_index}, // 配置中的传感器编号。
                {"time_us", snap.time_us}, // 测距时间，us。
                {"time_sync", snap.time_sync}, // true 用飞控时间，false 用本机时间。
                {"distance_mm", snap.distance_mm}, // 按 8×8 槽位输出毫米值。
                {"valid", snap.valid_mask}, // 与距离一一对应的有效数组。
            }; // 日志字段与单拍模式相同。
            log_.Write(tof_record.dump() + "\n"); // 这一层负责实际 I/O。
        }
    }

    /* 2. 排空 NPU 装甲板与 AprilTag 事件队列中的所有 JSONL 行 */
    std::vector<std::string> pending_lines; // 批量接过当前事件队列。
    telemetry_queue_.Drain(pending_lines); // 取完立刻还锁，其他线程无需等磁盘。
    for (const auto& line : pending_lines) { // 按入队先后写成日志或标准输出。
        log_.Write(line); // 生产者已经补好每行的换行。
    }

    /* 3. 输出 5 Hz 七维定位状态汇总 */
    LocalizationTelemetrySnapshot loc{}; // 邮箱中拿完整的一拍状态。
    const bool has_new = loc_telemetry_topic_.ReadIfNewer(telemetry_loc_seq_, loc); // 定位 50 Hz；日志只挑最新的，不补以前的拍。
    if (has_new || (force_all && loc_telemetry_topic_.ReadLatest(loc))) { // 请求强制输出时允许重复最后一次定位快照。
        const auto& estimate = loc.estimate; // 不去读取飞控线程正在更新的定位器内部。
        const double xy_unc = std::sqrt(std::max(0.0, estimate.covariance(0, 0) + estimate.covariance(1, 1))); // 两轴方差和开根，得水平不确定度。
        const Json record{ // 快照字段进同一条 JSONL。
            {"type", "localization"}, // 上位机识别定位结果。
            {"time_us", estimate.time_us}, // 飞控时钟下的估计时刻。
            {"position_m", {estimate.position_m.x(), estimate.position_m.y(), estimate.position_m.z()}}, // 场地位置，m。
            {"velocity_mps", {estimate.velocity_mps.x(), estimate.velocity_mps.y(), estimate.velocity_mps.z()}}, // 场地速度，m/s。
            {"yaw_rad", estimate.yaw_rad}, // 融合航向，rad。
            {"xy_uncertainty_m", std::isfinite(xy_unc) ? xy_unc : 0.0}, // 水平不确定度，m，非有限时输出 0。
            {"xy_valid", estimate.xy_valid}, // 水平位置可信标志。
            {"structural_valid", estimate.structural_valid}, // 地图结构约束标志。
            {"flow_valid", estimate.flow_valid}, // 光流有效标志。
            {"z_valid", estimate.z_valid}, // 高度可信标志。
            {"armed", loc.armed}, // 同拍飞控解锁标志。
            {"offboard", loc.offboard}, // 同拍 Offboard 状态。
            {"time_sync", loc.time_sync}, // 同拍飞控对时状态。
            {"imu_bias_ready", loc.imu_bias_ready}, // IMU 偏差是否已就绪。
            {"vision_completed", vision_.CompletedCount()}, // 读装甲板当前累计完成数。
            {"apriltag_completed", apriltag_.CompletedCount()}, // 读标签当前累计完成数。
            {"apriltag_aligned", apriltag_.PreTakeoffAligned()}, // 标签模块是否生成过起飞前对齐。
        }; // 结果和诊断字段一起发到面板。
        log_.Write(record.dump() + "\n"); // 日志 I/O 在遥测任务，不打进飞控 20 ms 回调。
    }
}

void OnboardInstance::StopRtosTasks() { // 先通知所有任务，再等线程逐个退出。
    rtos_active_.store(false, std::memory_order_release); // 发布退出标志；各回调用 acquire 先看到它再决定是否开下一拍。
    cam_cap_task_.RequestStop(); // 采集不再启动下一次读图。
    armor_npu_task_.RequestStop(); // 装甲板不再开始新一拍。
    apriltag_task_.RequestStop(); // 标签任务停止处理新帧。
    tof_task_.RequestStop(); // 结束测距线程的周期循环。
    fc_loc_task_.RequestStop(); // 结束飞控与定位线程的周期循环。
    telemetry_task_.RequestStop(); // 结束后台日志输出循环。
#ifdef ONBOARD_WITH_VISION // 相机等待者不一定会等到下一帧。
    camera_topic_.WakeAll(); // 把等图的任务叫起来查停机标志。
    vision_.WakeWaiters(); // 把等待 NPU 完成的线程叫起来退出。
#endif // ONBOARD_WITH_VISION

    cam_cap_task_.Join(); // 确保相机不再发布。
    armor_npu_task_.Join(); // 确保装甲板不再访问相机与模型。
    apriltag_task_.Join(); // 确保标签不再访问相机与检测器。
    tof_task_.Join(); // 等待测距任务退出。
    fc_loc_task_.Join(); // 确保飞控串口和定位器无人并发访问。
    telemetry_task_.Join(); // 主循环可以安全接手剩余日志。
}

TaskResult OnboardInstance::RunRtos(std::string& error) { // 实机入口，像启动一组 FreeRTOS 任务，然后在主线程处理控制输入。
    if (running_ && !*running_) { // 入口刚收到退出请求时别再启动硬件任务。
        return TaskResult::Finished; // 不额外报告故障。
    }

    rtos_active_.store(true, std::memory_order_release); // 发布运行标志，回调读到 true 才允许做一拍。
    rtos_fault_.store(false, std::memory_order_relaxed); // 新任务未启动，清除上一会话的故障状态。
    { // 清文本后马上还锁。
        std::lock_guard<std::mutex> lock(fault_mutex_); // 仍沿用故障文本的保护约定。
        fault_error_.clear(); // 本次只记本次运行的错误。
    }

    unsigned max_tof_hz = 10; // 阵列任务至少按 10 Hz 查询新帧。
    for (const auto& s : config_.sensors) { // 逐颗看配置的测距频率。
        max_tof_hz = std::max(max_tof_hz, s.frequency_hz); // 最快的一颗决定阵列查询节拍。
    }
    const auto tof_period_us = std::max<uint64_t>(1, (1000000ULL + max_tof_hz / 2) / max_tof_hz);

    std::vector<uint64_t> fc_tof_seq(tof_topics_.size()); // 定位任务为每颗测距板保存一个消费游标。
    uint64_t fc_apriltag_seq = 0; // 定位已处理的标签观测序号。
    bool last_armed_state = false; // 只有解锁状态跳变才触发自动换档。
    std::atomic<bool> pending_align_yaw{false}; // 锁存起飞前对齐请求，直到定位确认接收。

    /* 任务 1：FcLocTask（最高优先级 SCHED_FIFO 60，50 Hz = 20000 us） */
    const bool ok_fc = fc_loc_task_.Start( // 飞控串口和定位器集中由这一条线程使用。
        RtosTaskConfig::MakeRealTime("FcLocTask", 20000, 60), // 20 ms 一拍；FIFO 60 优先于测距 FIFO 45。
        [&]() -> bool { // 像 FreeRTOS 任务函数，用本轮 RunRtos 的上下文跑一拍。
            if (!rtos_active_.load(std::memory_order_acquire) || (running_ && !*running_)) { // 接过 release 发出的运行状态，也检查外部退出标志。
                return false; // 不再进入飞控业务。
            }
            std::string task_err; // 串口模块在出错时填具体原因。
            if (!fc_.Task(localization_, config_.localization.floor_z_m, task_err)) { // 先排飞控 RX，维护心跳、对时和定位输入。
                RecordFault(task_err); // 保留首错并通知其他任务退出。
                return false; // 飞控任务不继续使用坏链路。
            }
            const uint64_t now = monotonic_us(); // 用当前本机时间判断数据是否新鲜。
            const auto& flight = fc_.Feedback(); // 这拍刚解析的飞控快照。
            if (flight.link_interrupted || // 明确断链立即报错。
                (!flight.Fresh(now) && (flight.heartbeat_us || now - startup_us_ > 5000000))) { // 见过心跳后查超时；首次给 5 s 宽限。
                RecordFault("flight heartbeat timeout"); // 让主线程知道是心跳掉线。
                return false; // 不用过期状态继续处理这一拍。
            }

            const auto remote_now = fc_.RemoteUs(now, now); // 把当前本机时间映射到飞控开机时间。
            FcStateSnapshot fc_snap{}; // 视觉读这份消息，不跨线程直接读串口模块。
            fc_snap.local_time_us = now; // 留下本机发布钟点。
            fc_snap.time_synced = remote_now.has_value(); // 没有有效时差就只发姿态和状态。
            if (remote_now) { // 有有效对时时才计算偏移。
                fc_snap.remote_minus_local_us = // 视觉拿这个数换算各自的图像采样时间。
                    static_cast<int64_t>(*remote_now) - static_cast<int64_t>(now); // 飞控减本机，单位 us，可能是负数。
            }
            fc_snap.imu_tilt = BuildImuTilt(now); // 给标签检测提供重力方向和在地状态。
            fc_snap.offboard = flight.offboard; // 带上当前模式。
            fc_state_topic_.Publish(fc_snap, now); // 像 message_center 发布最新版状态，两路都可读。

            if (flight.armed != last_armed_state) { // 解锁或上锁边沿与普通状态更新分开判断。
                last_armed_state = flight.armed; // 存作下一拍的比较基准。
                if (const auto snap = vision_sched_.OnFlightArmedChanged( // 自动换档开启才应用并回显。
                        flight.armed, config_.apriltag.pre_takeoff_hz, config_.apriltag.in_flight_hz)) { // 传入地面与解锁后的标签频率。
                    telemetry_queue_.Push(FormatVisionResourceJsonLine(*snap)); // 飞控线程只入队，不写日志文件。
#ifdef ONBOARD_WITH_VISION // 有相机邮箱时通知等待者。
                    camera_topic_.WakeAll(); // 让等图线程重查等待条件，不凭空产生新帧。
                    vision_.WakeWaiters(); // 切档时同样即时唤醒装甲板线程。
#endif // ONBOARD_WITH_VISION
                }
            }

            for (std::size_t sidx = 0; sidx < tof_topics_.size(); ++sidx) { // 逐颗收最新测距消息。
                TofObservation obs{}; // 拿本地副本来换时钟，不修改生产者的数据。
                if (!tof_topics_[sidx].ReadIfNewer(fc_tof_seq[sidx], obs)) { // 这一颗还没出新帧。
                    continue; // 先检查下一颗。
                }
                const auto synced_tof = fc_.RemoteUs(obs.local_time_us, now); // 用测距的实际采样时刻配对 IMU。
                if (synced_tof) { // 时钟没对上不能拿去融合。
                    obs.frame.time_us = *synced_tof; // 赋飞控时钟下的采样时间。
                    localization_.FuseTof(obs.frame); // 跟飞控使用的定位器在同一线程更新。
                }
                if (now - tof_log_us_[sidx] >= 250000) { // 每 250 ms 最多发一次该传感器的可视化快照。
                    tof_log_us_[sidx] = now; // 测距融合不受这个抽样节拍限制。
                    TofTelemetrySnapshot t_snap{}; // 只整理数据，不在高优先级任务序列化和写盘。
                    t_snap.sensor_index = obs.frame.sensor_index; // 保留原传感器编号。
                    t_snap.time_us = synced_tof ? *synced_tof : obs.local_time_us; // 无飞控对时也能画本机测距。
                    t_snap.time_sync = synced_tof.has_value(); // 给上位机标明时间来源。
                    for (std::size_t cell = 0; cell < kTofCells; ++cell) { // 逐格保留原 8×8 排列。
                        t_snap.distance_mm[cell] = static_cast<int>(std::lround(obs.frame.distance_m[cell] * 1000.0)); // 上位机热图用毫米。
                        t_snap.valid_mask[cell] = obs.frame.valid[cell] ? 1 : 0; // 无效格留位，不当成真距离。
                    }
                    tof_telemetry_topics_[sidx].Publish(t_snap, now); // 遥测另一个线程按节拍读取。
                }
            }

            AprilTagObservation tag_obs{}; // 只接收标签任务送来的航向校准请求。
            if (apriltag_cal_topic_.ReadIfNewer(fc_apriltag_seq, tag_obs)) { // 一条观测不会重复应用。
                const std::optional<uint64_t> tag_fc_us = // 统一成滤波器用的飞控时间轴。
                    tag_obs.time_synced ? std::optional<uint64_t>(tag_obs.stamp_us) // 已换过时钟就不要再加偏差。
                                        : fc_.RemoteUs(tag_obs.stamp_us, now); // 标签当时未对时时，这里用新对时再试一次。
                if (tag_fc_us) { // 转换不出来就不将本机时间塞进融合器。
                    if (tag_obs.request_align_yaw) { // 起飞前的一次性对齐优先于普通融合。
                        if (localization_.AlignYaw(*tag_fc_us, tag_obs.yaw_obs_rad, // 把标签航向作为对齐目标。
                                                   config_.apriltag.yaw_sigma_rad)) { // 定位器返回成功才清请求。
                            pending_align_yaw.store(false, std::memory_order_release); // 对齐完成后发布确认；标签侧用 acquire 查看。
                        }
                    } else if (tag_obs.request_fuse_yaw) { // 飞行中按限幅做小步更新。
                        (void)localization_.FuseYaw(*tag_fc_us, tag_obs.yaw_obs_rad, // 以图像采样时刻与观测航向更新。
                                                    config_.apriltag.yaw_sigma_rad, // 置信程度由标准差控制。
                                                    config_.apriltag.yaw_gate_rad, // 差太大拒绝。
                                                    config_.apriltag.yaw_max_step_rad); // 单次更新有限幅。
                    }
                }
            }

            Estimate estimate{}; // 状态无效时照常发布默认定位快照，供面板识别。
            if (remote_now && flight.Fresh(now)) { // 有有效时钟和新鲜飞控遥测才推进定位。
                estimate = localization_.Task(*remote_now); // 完成融合后生成这拍的七维定位估计。
                if (!flight.armed && !flight.offboard && flight.Grounded(now) && // 仅在上锁、非 Offboard 且确认在地时回传。
                    estimate.z_valid && !estimate.stale_input && // 高度有效且输入未过期。
                    estimate.time_us > last_odometry_us_) { // 不把旧时间戳再次送回飞控。
                    if (!fc_.SendOdometry(estimate)) { // 位姿上行失败不能悄悄丢掉。
                        RecordFault("flight odometry write failed"); // 记录飞控串口写故障。
                        return false; // 结束该任务，让主线程收尾。
                    }
                    last_odometry_us_ = estimate.time_us; // 成功发送才推进最近回传时间戳。
                }
            }

            LocalizationTelemetrySnapshot loc_snap{}; // 不让遥测直接读正在融合的内部状态。
            loc_snap.estimate = estimate; // 复制完整的一拍定位结果。
            loc_snap.armed = flight.armed; // 与定位快照配对的解锁标志。
            loc_snap.offboard = flight.offboard; // 与定位快照配对的模式。
            loc_snap.time_sync = remote_now.has_value(); // 上位机可识别对时是否可用。
            loc_snap.imu_bias_ready = localization_.BiasReady(); // 同一拍是否完成 IMU 偏差初始化。
            loc_telemetry_topic_.Publish(std::move(loc_snap), now); // 50 Hz 覆盖发布，遥测按 5 Hz 读取。
            return true; // 这一拍结束，睡到下个 20 ms 钟点。
        }); // 回调只做飞控与融合，不等视觉或磁盘。

    /* 任务 2：TofTask（SCHED_FIFO 45，默认 10 Hz） */
    std::vector<TofObservation> tof_observations;
    const bool ok_tof = config_.sensors.empty() || tof_task_.Start(
        RtosTaskConfig::MakeRealTime("TofTask", tof_period_us, 45), // 需要时仍让 FIFO 60 的飞控先跑。
        [&]() -> bool { // 一拍把已经出结果的传感器查一遍。
            if (!rtos_active_.load(std::memory_order_acquire) || (running_ && !*running_)) { // 接收 release 写入的停机请求，也响应入口信号。
                return false;
            }
            std::size_t count = 0; // 由阵列填回实际读到几颗。
            std::string task_err; // 驱动异常给出具体原因。
            const auto poll = tof_.Task(monotonic_us(), tof_observations, count, task_err); // 传本机单调时间，定时与采样同域。
            if (poll == TofPoll::Error) { // 当前读取真的失败。
                RecordFault(task_err); // 通知其他任务并保留原始故障。
                return false; // 测距线程退出。
            }
            if (poll == TofPoll::Stopped) { // 硬件等待里看到了停止信号。
                return false; // 正常停止，不改故障标志。
            }
            for (const auto& observation : tof_observations) {
                const int sidx = observation.frame.sensor_index;
                if (sidx >= 0 && static_cast<std::size_t>(sidx) < tof_topics_.size()) {
                    tof_topics_[static_cast<std::size_t>(sidx)].Publish( // 每颗只留最新帧给飞控与定位。
                        observation, observation.local_time_us); // 保留采样时刻，统一对时由 FcLocTask 完成。
                }
            }
            return true; // 等下一个测距查询节拍。
        }); // 线程启动状况最后一起核对。

    bool ok_cam = true; // 按配置不启动时，不算采集任务失败。
    bool ok_armor = true; // 装甲板没编入或未启用，保持通过。
    bool ok_apriltag = true; // 标签模块也是可选项。

#ifdef ONBOARD_WITH_VISION // 相机和两路视觉回调只在视觉版编入。
    uint64_t armor_cam_seq = 0; // 装甲板和标签各有自己的读图游标。
    uint64_t apriltag_cam_seq = 0; // 标签读过一帧不影响装甲板还能读它。
    uint64_t last_armor_submit_us = 0; // 没投过图时，不用等限频间隔。
    const auto init_alloc = vision_sched_.Allocation(); // 启动参数取自当前策略，运行中每拍重读。
    const bool direct_rgb_pull = camera_ && camera_->SupportsDirectRgbPull(); // 共享内存源由装甲板线程按需直读，免去采集线程空转拷贝。

    /* 任务 3：CamCapTask（默认每 20 ms 查新帧，按两路任务的需要取像素） */
    if ((config_.vision.enabled || config_.apriltag.enabled) && camera_) { // 至少一路模块已启用并有设备可读。
        const uint64_t cam_poll_us = std::clamp<uint64_t>( // 限制本线程的相机查询周期。
            config_.camera.poll_interval_us ? config_.camera.poll_interval_us : 10000ULL, 2000ULL, 50000ULL); // 0 时用 10 ms，整体裁到 2～50 ms。
        ok_cam = cam_cap_task_.Start( // 两路视觉只共用这一条采集线程。
            RtosTaskConfig::MakeNormal("CamCapTask", cam_poll_us, 0), // 采集用普通线程，nice 0。
            [&]() -> bool { // 每拍按当前策略查一次相机。
                if (!rtos_active_.load(std::memory_order_acquire) || (running_ && !*running_)) { // 接收 release 发来的停机状态，也检查入口信号。
                    return false; // 结束采集，不再发布。
                }
                const auto alloc = vision_sched_.Allocation(); // 本拍取图格式与热调策略一致。
                // 支持零拷贝直读时，彩图由 ArmorNpuTask 在槽位空闲瞬间就地拉取，采集线程仅按需取灰度。
                const bool want_rgb = !direct_rgb_pull && config_.vision.enabled && alloc.armor_enabled;
                const bool want_gray = config_.apriltag.enabled && alloc.apriltag_enabled; // 只有标签工作时才请求灰度。
                if (!want_rgb && !want_gray) { // 两路都暂停，连像素都不搬。
                    return true; // 保留采集线程，下拍可以重新开。
                }
                CameraRawFrame raw{}; // 帧对象握着可在订阅者间共享的只读引用。
                std::string cam_err; // 区分没新图和读取故障。
                camera_->SetReadMask(want_rgb, want_gray); // 告诉相机 BSP 本拍要 RGB、Gray 或两者。
                const auto st = camera_->Task(monotonic_us(), raw, cam_err); // 只取相机产生的新帧。
                if (st == CameraPoll::Error) { // 真正读取失败不能当作相机暂时没出图。
                    RecordFault(cam_err); // 记录来源后通知所有任务停机。
                    return false; // 不继续访问错误帧源。
                }
                if (st == CameraPoll::Frame && raw.image) { // 有一帧且图像引用可用。
                    camera_topic_.Publish(std::move(raw), raw.local_time_us); // 最新图广播给两路，邮箱不再复制像素。
                }
                return true; // 等下一次相机查询。
            }); // 停机后主线程先回收采集再收消费者。
    }

    /* 任务 4：ArmorNpuTask（等新图、限频投递、回收完成结果） */
    if (config_.vision.enabled) { // 启动时没准备模型，不能靠热调开出这个线程。
        ok_armor = armor_npu_task_.Start( // 应用线程管投递和收结果，TPU 工作器自己跑模型。
            RtosTaskConfig::MakeNormal("ArmorNpuTask", 0, init_alloc.armor_nice), // 周期为 0，由回调按需要等帧或睡眠。
            [&]() -> bool { // 先收已算结果，再考虑交新活。
                if (!rtos_active_.load(std::memory_order_acquire) || (running_ && !*running_)) { // acquire 接过已发布的停机标志。
                    return false; // 无需再投帧，工作器由 DeInit 回收。
                }
                const auto alloc = vision_sched_.Allocation(); // 最新设置决定这拍怎么限频和让 CPU。
                armor_npu_task_.SetNice(alloc.armor_nice); // 把目标 nice 交给普通任务调度层，数字越大越谦让。

                FcStateSnapshot fc_snap{}; // 只读飞控线程的消息副本。
                const bool has_fc = fc_state_topic_.ReadLatest(fc_snap); // 没发过快照时只用本机单调时间。

                auto drain_completed = [&]() -> bool { // 投图前后都试着把完成结果领走。
                    for (int round = 0; round < 4; ++round) { // 每次最多查四轮，不在回收上一直占线程。
                        const uint64_t now = monotonic_us(); // 给工作器判断结果时效。
                        const auto now_fc = has_fc ? fc_snap.MapToRemoteUs(now) : std::nullopt; // 对时可用才附带飞控时间。
                        VisionObservation vis_obs{}; // 接收当前完成的检测和 PnP。
                        std::string vis_err; // 保留工作器的原始报错。
                        const auto st = vision_.PollCompleted(now, now_fc, vis_obs, vis_err); // 只取完成件，不等 TPU 算。
                        if (st == VisionPoll::Error) { // 后台工作器真正报错。
                            RecordFault(vis_err); // 让主循环提示同一个故障。
                            return false; // 通知外层别再提交。
                        }
                        if (st == VisionPoll::Updated) { // 本次拿到一条新观测。
                            telemetry_queue_.Push(FormatVisionJsonLine(vis_obs, true)); // 只拼 JSON 行并入队，交给遥测写。
                            continue; // 额度内再看一帧。
                        }
                        break; // 没新结果时早退，不空转查满四次。
                    }
                    return true; // 无故障就允许看新图。
                }; // 共用回收路径。

                if (!drain_completed()) { // 先释放用完的工作器位置。
                    return false; // 收到错误后这一拍不再投递。
                }

                if (!alloc.armor_enabled) { // 暂停时只收尾，不卸载模型。
                    armor_cam_seq = camera_topic_.Sequence(); // 跳过暂停期间的旧图，等恢复后的新帧。
                    if (vision_.InflightCount() > 0) { // 有在途帧时等待完成事件即时唤醒，不做固定轮询。
                        (void)vision_.WaitForCompleted(20000);
                    } else {
                        sleep_ms(20); // 空闲时让出单核 CPU。
                    }
                    return true; // 下拍继续看是否恢复。
                }

                // 无空闲推理槽时不提前拷贝或排队新帧，直接等待 NPU 完成信号以压低排队与轮询帧龄。
                if (!vision_.ReadyForSubmit()) {
                    (void)vision_.WaitForCompleted(20000);
                    return drain_completed();
                }

                const uint64_t min_interval_us = // 限制两次成功投图的最短间隔。
                    alloc.armor_max_hz > 0.0 ? hzToPeriodUs(alloc.armor_max_hz, 0) : 0ULL; // 0 Hz 在这里表示不限频。
                const uint64_t now_before = monotonic_us(); // 用同一个本机时钟比较投递间隔。
                if (min_interval_us > 0 && last_armor_submit_us != 0 && // 不限频和第一帧都不用等。
                    now_before < last_armor_submit_us + min_interval_us) { // 还没到下一次可以投图的时刻。
                    const uint64_t rem_us = (last_armor_submit_us + min_interval_us) - now_before; // 剩下要等的时间，us。
                    const uint64_t wait_us = std::clamp<uint64_t>(rem_us, 1000ULL, 20000ULL);
                    if (vision_.InflightCount() > 0) { // 在途结果优先通过完成事件及时领走。
                        (void)vision_.WaitForCompleted(wait_us);
                        return drain_completed();
                    }
                    sleep_ms(static_cast<uint32_t>(std::max<uint64_t>(1ULL, wait_us / 1000ULL))); // 让出单核 CPU 给标签等线程。
                    return true; // 下拍可能已到允许投图的时间。
                }

                CameraRawFrame raw{}; // 接最新图的只读引用。
                if (direct_rgb_pull) {
                    std::string cam_err;
                    const auto pull = camera_->PullLatestRgb(monotonic_us(), raw, cam_err);
                    if (pull == CameraPoll::Error) {
                        RecordFault(cam_err);
                        return false;
                    }
                    if (pull == CameraPoll::Frame &&
                        (raw.direct_rgb.has_value() || (raw.image && !raw.image->rgb.empty()))) {
                        const bool latest_fc = fc_state_topic_.ReadLatest(fc_snap);
                        const auto fc_stamp = latest_fc ? fc_snap.MapToRemoteUs(raw.local_time_us) : std::nullopt;
                        if (vision_.SubmitExternalFrame(raw, fc_stamp)) {
                            last_armor_submit_us = monotonic_us();
                        }
                    } else if (vision_.InflightCount() > 0) {
                        (void)vision_.WaitForCompleted(1000); // 双槽在途时边等完成边以 1 ms 间隔检新帧。
                    } else {
                        sleep_ms(1); // 暂无更新帧时短休 1 ms，降低采样等待延迟。
                    }
                } else {
                    if (camera_topic_.WaitForNewer(armor_cam_seq, raw, 5000, rtos_active_) && // 无新图时睡，发布时唤醒，最多等 5 ms 再查完成队列。
                        raw.image && !raw.image->rgb.empty()) { // 不能把刚切档时残留的纯灰度帧送进模型。
                        const bool latest_fc = fc_state_topic_.ReadLatest(fc_snap); // 等图之后刷新对时信息。
                        const auto fc_stamp = latest_fc ? fc_snap.MapToRemoteUs(raw.local_time_us) : std::nullopt; // 转的是相机采样时刻，不是投递时刻。
                        if (vision_.SubmitExternalFrame(raw, fc_stamp)) { // 工作器接下新图才算投递成功。
                            last_armor_submit_us = monotonic_us(); // 开始计算下一次投递的限频间隔。
                        }
                    }
                }
                return drain_completed(); // 试着再收一批，不等下一张图。
            }); // 此回调只负责搬运共享引用与观测。
    }

    /* 任务 5：AprilTagTask（共享灰度帧做航向观测，锁存起飞前对齐请求） */
    if (config_.apriltag.enabled) { // 启动时初始化过检测器，才创建线程。
        const uint64_t init_tag_period = !init_alloc.apriltag_enabled // 初始暂停时仍留轮询机会。
                                             ? 50000ULL // 每 50 ms 看是否重新打开。
                                             : (init_alloc.apriltag_max_hz > 0.0 // 运行时区分周期和逐帧两种模式。
                                                    ? hzToPeriodUs(init_alloc.apriltag_max_hz, 100000) // 限频值换成微秒，备用周期 100 ms。
                                                    : 0ULL); // 0 让回调自己等新图。
        ok_apriltag = apriltag_task_.Start( // 在单独的普通线程跑灰度检测。
            RtosTaskConfig::MakeNormal("AprilTagTask", init_tag_period, init_alloc.apriltag_nice), // 按启动策略给节拍与谦让度。
            [&]() -> bool { // 每拍重新读策略并决定是否检测。
                if (!rtos_active_.load(std::memory_order_acquire) || (running_ && !*running_)) { // acquire 接收已发布的停机请求。
                    return false; // 不再取图或占用检测器。
                }
                const auto alloc = vision_sched_.Allocation(); // 取整份当前策略，不混用不同版本的开关与频率。
                apriltag_task_.SetNice(alloc.apriltag_nice); // 下一拍尝试把目标 nice 应用到本线程。

                if (!alloc.apriltag_enabled) { // 暂停检测，不销毁检测器。
                    apriltag_task_.SetPeriodUs(50000); // 放慢到 50 ms 一次检查恢复命令。
                    apriltag_cam_seq = camera_topic_.Sequence(); // 不在重新打开后处理暂停时留下的旧图。
                    return true; // 保持线程可热启动。
                }

                CameraRawFrame raw{}; // 只拿共享帧引用，装甲板可同时读同一张图。
                if (alloc.apriltag_max_hz <= 0.0) { // 不限频时来一张新图就处理。
                    apriltag_task_.SetPeriodUs(0); // 周期睡眠交给等图的条件变量。
                    if (!camera_topic_.WaitForNewer(apriltag_cam_seq, raw, 15000, rtos_active_) || !raw.image) { // 最多等 15 ms，无图或空引用就跳过。
                        return true; // 下拍再查开关，停机标志会先处理。
                    }
                } else { // 限频时只在定好的节拍上查新图。
                    apriltag_task_.SetPeriodUs(hzToPeriodUs(alloc.apriltag_max_hz, 100000)); // 换成 us 周期，用来安排下一拍。
                    if (!camera_topic_.ReadIfNewer(apriltag_cam_seq, raw) || !raw.image) { // 不阻塞等待，不拿旧帧重复计算。
                        return true; // 到下一拍再扫新图。
                    }
                }

                FcStateSnapshot fc_snap{}; // 对时偏差和重力方向从同一份飞控快照读。
                const bool has_fc = fc_state_topic_.ReadLatest(fc_snap); // 飞控还没发布时保持默认值。
                const auto fc_stamp = has_fc ? fc_snap.MapToRemoteUs(raw.local_time_us) : std::nullopt; // 转图像采样时间而不是处理时间。
                AprilTagObservation tag_obs{}; // 接收检测和航向校准请求。
                std::string tag_err; // 接收检测器诊断；没产出观测时不写日志。
                if (apriltag_.ProcessFrame(*raw.image, raw.sequence, // 借用原图，保留相机帧号。
                                           fc_stamp.value_or(raw.local_time_us), // 没对时也能输出本机采样时间。
                                           fc_stamp.has_value(), // 明确告诉下游对应哪个时钟。
                                           has_fc ? fc_snap.imu_tilt : ImuTiltSnapshot{}, // 有飞控横滚和俯仰才用它排除翻折解。
                                           tag_obs, tag_err, raw.gray.get())) { // 有灰度就借用；检测器的 ROI 直接按原行步长在灰度缓冲上看，不另拷图。
                    if (tag_obs.request_align_yaw) { // 起飞前对齐是一次性边沿，不能只靠会被覆盖的邮箱。
                        pending_align_yaw.store(true, std::memory_order_release); // 先锁存请求，后续 acquire 读取时还能接力。
                    }
                    if (tag_obs.request_align_yaw || tag_obs.request_fuse_yaw) { // 只给定位器送需要处理的观测。
                        if (pending_align_yaw.load(std::memory_order_acquire)) { // 查看定位侧是否已用 release 确认对齐。
                            tag_obs.request_align_yaw = true; // 未确认就给下一条校准消息继续带上这个请求，避免被普通融合消息盖掉。
                        }
                        apriltag_cal_topic_.Publish(tag_obs, tag_obs.stamp_us); // 发给唯一管理定位器的 FcLocTask。
                    }
                    telemetry_queue_.Push(FormatAprilTagJsonLine(tag_obs)); // 检测结果单独给遥测，不等待定位融合。
                }
                return true; // 下一拍继续查开关与帧。
            }); // 检测线程不直接碰飞控串口或滤波器。
    }
#endif // ONBOARD_WITH_VISION

    /* 任务 6：TelemetryTask（nice +15，每 200 ms 批量输出 JSONL） */
    const bool ok_telemetry = telemetry_task_.Start( // 让磁盘或终端慢写只拖这一条线程。
        RtosTaskConfig::MakeNormal("TelemetryTask", 200000, 15), // 5 Hz，+15 表示对其他普通任务很谦让。
        [&]() -> bool { // 一拍刷最新状态和已经排队的事件。
            if (!rtos_active_.load(std::memory_order_acquire) || (running_ && !*running_)) { // acquire 与停机方发布的状态配对。
                return false; // 停机后由主线程刷剩余记录。
            }
            FlushTelemetry(false); // 只写新快照，不重复上一拍定位数据。
            return true; // 睡到下一个 5 Hz 节拍。
        }); // 跟设备线程一起统一检查启动结果。

    if (!ok_fc || !ok_tof || !ok_cam || !ok_armor || !ok_apriltag || !ok_telemetry) { // 任一需要的任务没启动就不能继续。
        StopRtosTasks(); // 先把已经启动的线程都收完。
        error = "failed to launch RTOS worker threads"; // 将任务启动失败交给入口。
        return TaskResult::Fault; // 模块由上层按生命周期统一释放。
    }

    StdinCommandPoller stdin_poller; // 主循环负责与实验台交换热调命令。
    stdin_poller.Init(STDIN_FILENO, true); // 只接非交互输入，碰到 TTY 就不抢键盘。

    while (rtos_active_.load(std::memory_order_acquire) && // 接收工作线程已发布的运行状态。
           !rtos_fault_.load(std::memory_order_acquire) && // 看到 release 发布的故障就进入收尾。
           (!running_ || *running_)) { // 没有外部退出标志时由内部状态控制。
        stdin_poller.Poll(vision_sched_, [&](const VisionResourceSnapshot& snap) { // 非阻塞检查 stdin，处理收齐的单行 JSON。
            telemetry_queue_.Push(FormatVisionResourceJsonLine(snap)); // 查询或设置结果从遥测通道回送上位机。
#ifdef ONBOARD_WITH_VISION // 有视觉线程在等相机帧时才广播。
            camera_topic_.WakeAll(); // 通知等图线程重新检查条件，不伪造图像消息。
            vision_.WakeWaiters();
#endif // ONBOARD_WITH_VISION
        }); // 热调保存在控制器，两路任务下一拍读取。
        sleep_ms(5); // 没输入也不空转，下次约 5 ms 后再查。
    }

    StopRtosTasks(); // 回收线程，确保局部变量和日志句柄无人再访问。
    FlushTelemetry(false); // 接手遥测线程没来得及写的快照或事件。

    if (rtos_fault_.load(std::memory_order_acquire)) { // release 发布的故障优先于正常停机结果。
        std::lock_guard<std::mutex> lock(fault_mutex_); // 按同一约定读取最早的错误文本。
        error = fault_error_.empty() ? "unknown RTOS task fault" : fault_error_; // 没有详细原因时也给明确错误。
        return TaskResult::Fault; // 入口可以按故障退出码处理。
    }
    return TaskResult::Finished; // 正常响应停止请求。
}


/* ===================== 飞行状态机的视觉换档接口 ===================== */

VisionResourceSnapshot OnboardInstance::SetVisionResourcePreset(VisionResourcePreset preset, // 状态机可像设置 robot_cmd 工作模式一样直接选档。
                                                                bool keep_auto_policy, // 是否保留当前自动换档开关。
                                                                const std::string& source) { // 为换档记录来源。
    const auto snap = vision_sched_.ApplyPreset(preset, keep_auto_policy, source); // 锁内一次更新两路参数。
    telemetry_queue_.Push(FormatVisionResourceJsonLine(snap)); // 向上位机回显本次应用的版本。
#ifdef ONBOARD_WITH_VISION // 无视觉构建没有相机邮箱。
    camera_topic_.WakeAll(); // 让等待者重查条件，但不制造新帧。
    vision_.WakeWaiters();
#endif // ONBOARD_WITH_VISION
    return snap; // C++ 调用方也能直接检查结果。
}

VisionResourceSnapshot OnboardInstance::SetVisionResourceRatio(double armor_share_pct, // 滑杆输入不是测得的 CPU 百分比。
                                                               const std::string& source) { // 标明是哪一侧设置的比例。
    const auto snap = vision_sched_.ApplyRatio(armor_share_pct, false, source); // 按比例换两路参数，并交给手动控制。
    telemetry_queue_.Push(FormatVisionResourceJsonLine(snap)); // 上位机可看实际限频和滑杆值。
#ifdef ONBOARD_WITH_VISION // 视觉版有帧等待者。
    camera_topic_.WakeAll(); // 通知等图线程检查等待条件。
    vision_.WakeWaiters();
#endif // ONBOARD_WITH_VISION
    return snap; // 返回的是控制器应用的值，不是原始输入。
}

VisionResourceSnapshot OnboardInstance::SetVisionResourceAllocation( // 调用方可以不选档，直接给整组设定。
    const VisionResourceAllocation& alloc, const std::string& source) { // 一起交给控制器校验和记录。
    const auto snap = vision_sched_.ApplyAllocation(alloc, source); // 裁到允许范围后再让任务看到。
    telemetry_queue_.Push(FormatVisionResourceJsonLine(snap)); // 避免在调用者线程直接写文件。
#ifdef ONBOARD_WITH_VISION // 只有视觉版有相机邮箱。
    camera_topic_.WakeAll(); // 通知等待者重查运行状态和帧序号。
    vision_.WakeWaiters();
#endif // ONBOARD_WITH_VISION
    return snap; // 回传实际保存的版本。
}

VisionResourceSnapshot OnboardInstance::SetVisionAutoFlightPolicy(bool enabled, // 改的是自动控制权，不是当前档位。
                                                                  const std::string& source) { // 将来源随版本回显。
    const auto snap = vision_sched_.SetAutoFlightPolicy(enabled, source); // 开关只在后续飞控状态变化时影响换档。
    telemetry_queue_.Push(FormatVisionResourceJsonLine(snap)); // 自动控制开关也要通知上位机。
    return snap; // 不唤醒相机，因为节拍和两路开关没变。
}

VisionResourceAllocation OnboardInstance::GetVisionResourceAllocation() const { // 给状态机看现有的运行策略。
    return vision_sched_.Allocation(); // 拿独立副本，不借用控制器里的可写内存。
}

VisionResourceSnapshot OnboardInstance::GetVisionResourceSnapshot() const { // 给显示或调试看完整状态。
    return vision_sched_.Snapshot(); // 版本、来源、可用性与参数来自同一次加锁读取。
}

/* ===================== 停机与部分初始化后的清理 ===================== */

bool OnboardInstance::OnboardDeInit(std::string& error) { // 初始化失败也走这里，释放已经拿到的资源。
    StopRtosTasks(); // 线程不再访问模块后才拆设备。
    apriltag_.DeInit(); // 先关闭标签消费者。
    vision_.DeInit(); // 停模型工作器并释放它保留的帧引用。
#ifdef ONBOARD_WITH_VISION // 视觉版独立关闭共享相机。
    if (camera_) { // 未创建相机时直接跳过。
        camera_->DeInit(); // 两路都已停止用图，再关取帧设备。
    }
#endif // ONBOARD_WITH_VISION
    const bool result = tof_.DeInit(error); // 保存测距关闭结果，有错也继续释放其他模块。
    fc_.DeInit(); // 关闭飞控串口，归还串口锁。
    localization_.DeInit(); // 无设备再供数后释放定位状态。
    log_.DeInit(); // 不再有线程写日志后关闭输出。
    process_lock_.DeInit(); // 最后才归还整机排他锁，下一进程这时才能启动。
    return result; // 让入口检查测距设备是否正常收尾。
}

}  // namespace onboard
