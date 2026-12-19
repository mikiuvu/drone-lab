/**
 * @file tof_array.hpp
 * @brief 定义 ToF 面阵测距的设备接口、原始帧和阵列观测。
 * @note 每颗传感器一次输出 8×8 个格子的轴向距离，像素有效性与整机在线状态分开判断。
 */
#pragma once  // 同一编译单元只引入一份设备和帧定义。

#include "modules/localization/localization.hpp"  // 与定位模块共用像素数量、安装外参和观测格式。

#include <csignal>  // 初始化接收进程的启停信号标志。
#include <memory>
#include <string>
#include <vector>

namespace onboard {  // 以下类型供板载测距任务和设备驱动共用。

/* ===================== 测距配置与帧类型 ===================== */

/** @brief 单颗 ToF 的设备标识、测距频率和安装外参。 */
struct Tof_Init_Config_s {
    std::string device;                     ///< 由驱动解释的设备标识，可为空。
    unsigned frequency_hz{10};              ///< 8×8 测距频率，Hz。
    TofMount mount;                         ///< 传感器相对机体 FLU 的外参。
    std::vector<uint8_t> valid_status{1};    ///< 接受的回波状态码。
};

/** @brief 一帧原始距离与状态码，时间为本机读取开始时刻。 */
struct TofRawFrame {
    uint64_t local_time_us{0};                    ///< 读帧起点，本机单调时间，us。
    std::array<int16_t, kTofCells> distance_mm{}; ///< 原始轴向深度，mm。
    std::array<uint8_t, kTofCells> status{};       ///< 每个分区的测距状态码。
};

/** @brief 单颗设备或整组阵列一次轮询后的状态。 */
enum class TofPoll {
    Idle,    ///< 暂无完整新帧，下一拍继续轮询。
    Frame,   ///< 已拿到完整帧，各个格子仍要按有效标志取用。
    Stopped, ///< 收到停止信号或设备操作已取消。
    Error    ///< 设备操作失败，或阵列看门狗判定失联。
};

/** @brief 测距设备生命周期；可替换设备不参与应用层融合逻辑。 */
class TofDevice {
public:
    /** @brief 允许阵列通过基类指针释放实际设备对象。 */
    virtual ~TofDevice() = default;
    /**
     * @brief 按配置初始化一颗传感器并开始测距。
     * @param config 设备标识、测距频率和回波配置。
     * @param running 运行标志，清零时可中止设备操作；可为空。
     * @param error 初始化失败时填写故障信息。
     * @return 设备是否已启动测距。
     */
    virtual bool Init(const Tof_Init_Config_s& config, const volatile std::sig_atomic_t* running,
                      std::string& error) = 0;
    /**
     * @brief 轮询一颗设备，数据就绪时读取完整面阵。
     * @param frame 返回 Frame 时存放新帧。
     * @param error 操作失败时填写故障信息。
     * @return 等待、收到帧、停止或出错。
     */
    virtual TofPoll Task(TofRawFrame& frame, std::string& error) = 0;
    /**
     * @brief 停止测距并释放设备资源，也用于清理初始化到一半的设备。
     * @param error 停机失败时填写故障信息。
     * @return 设备是否正常停机。
     */
    virtual bool DeInit(std::string& error) = 0;
};

/** @brief 待定位融合的一颗 ToF 的观测，保留换算时间前的本机时间戳。 */
struct TofObservation {
    uint64_t local_time_us{0}; ///< 读帧起点，本机单调时间，us。
    TofFrame frame;           ///< 距离单位 m，逐格给出有效性；应用层填写飞控时间，us。
};

/** @brief 管理 ToF 设备列表，监测各设备的帧时效并转换有效像素。 */
class TofArrayInstance {
public:  // 应用层负责按 Init、Task、DeInit 的顺序驱动阵列。
    /**
     * @brief 接管阵列内各个设备对象。
     * @param devices 按传感器配置和外参的顺序排列的设备。
     */
    explicit TofArrayInstance(std::vector<std::unique_ptr<TofDevice>> devices);
    /**
     * @brief 依次启动传感器并开启看门狗；允许空列表。
     * @param config 与设备一一对应的配置，按设备顺序排列。
     * @param running 传给设备驱动的运行标志。
     * @param now_us 看门狗起点，单位 us；为 0 时在全部启动后读本机单调时钟。
     * @param error 配置或启动失败时填写故障信息。
     * @return 所有设备是否成功启动。
     */
    bool Init(const std::vector<Tof_Init_Config_s>& config, const volatile std::sig_atomic_t* running,  // 设备编号与定位外参必须对得上。
              uint64_t now_us, std::string& error);
    /**
     * @brief 每颗设备轮询一次，连续 5 s 未收到完整帧则报错。
     * @param now_us 本轮轮询使用的本机单调时间，us。
     * @param observations 清空后按设备顺序填入本轮收到的观测。
     * @param count 已写入的观测数；出错或停止时前面可能已写入部分观测。
     * @param error 驱动出错或设备超时时填写故障信息。
     * @return 本轮轮询状态。
     */
    TofPoll Task(uint64_t now_us, std::vector<TofObservation>& observations, std::size_t& count,
                 std::string& error);
    /**
     * @brief 按初始化的反顺序关停已尝试初始化的设备。
     * @param error 汇总各颗传感器的停机错误。
     * @return 所有设备是否正常停机。
     */
    bool DeInit(std::string& error);

private:  // 设备、配置、看门狗均按同一索引配对。
    std::vector<std::unique_ptr<TofDevice>> devices_; ///< 阵列持有的设备对象。
    std::vector<Tof_Init_Config_s> configs_;         ///< 每颗设备的配置副本，轮询时用于回波筛选。
    std::vector<uint64_t> last_frame_us_;          ///< 各设备最近收到完整帧的轮询时刻，本机单调时间，us。
    std::size_t opened_{0};                         ///< 已尝试初始化、退出时需要清理的设备数。
};

}
