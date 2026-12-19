/**
 * @file timesync_filter.hpp
 * @brief 用 MAVLink TIMESYNC 估算 Nano 与 PX4 的时钟差。
 * @note 两块板各跑自己的晶振，开机时刻也不同；同步后才可把板端采样时刻翻译成飞控时间。
 */
#pragma once  // 每个编译单元只引入一份滤波器定义。

#include <array>     // 固定容量的应答样本环。
#include <cstdint>   // 纳秒计时和偏差使用 64 位整数。
#include <optional>  // 没有有效对时样本时不给出时间映射。

namespace onboard {  // 板载串口收发与传感器采样共用这套时钟换算接口。

/* ===================== MAVLink 时钟同步 ===================== */

/** @brief TIMESYNC 对齐本机单调时钟与飞控开机时钟；本机输入为 ns。 */
class TimesyncFilter {
public:  // 串口层负责实际收发，滤波器只接收各时间点。
    static constexpr int64_t kMaxRttNs = 20000000;    ///< 往返延迟上限，ns；超过 20 ms 的应答不参与对时。
    static constexpr int64_t kLifetimeNs = 5000000000;  ///< 样本存活时长，ns；接收超过 5 s 后弃用。

    /**
     * @brief 记录下一次请求的发送时刻，替换尚未收到应答的旧请求。
     * @param local_ns Nano 的本机单调时间，ns；该值写入 TIMESYNC 的 ts1。
     */
    void Request(int64_t local_ns);
    /**
     * @brief 校验应答并用窗口内 RTT 最短的样本更新时钟差。
     * @param tc1 飞控写入应答的本机时间，ns。
     * @param ts1 飞控原样退回的 Nano 发送时刻，ns。
     * @param receive_ns Nano 收到应答的本机单调时间，ns。
     * @return 应答是否与待处理请求配对并通过延迟检查。
     */
    bool Accept(int64_t tc1, int64_t ts1, int64_t receive_ns);

    /**
     * @brief 把 Nano 采样时刻转换到飞控开机时间轴。
     * @param local_ns 待换算的本机单调时间，ns。
     * @param now_ns 用于判断同步样本是否过期的本机当前时间，ns。
     * @return 飞控时间，us；未同步、样本过期或结果不可表示时为空。
     */
    std::optional<uint64_t> ToRemoteUs(int64_t local_ns, int64_t now_ns) const;
    /**
     * @brief 查询当前窗口中质量最好的往返耗时，用于观察链路排队。
     * @param now_ns 用于判断样本时效的本机当前时间，ns。
     * @return 最短 RTT，ns；无有效样本时为空。
     */
    std::optional<int64_t> BestRttNs(int64_t now_ns) const;

private:  // 每个样本保留时钟差及作为筛选依据的延迟和接收时间。
    struct Sample {  // 未收到应答的空槽用零接收时间标记。
        int64_t offset_ns{0};   ///< 飞控时间减本机往返中点时间，ns。
        int64_t rtt_ns{0};      ///< 该次请求的往返耗时，ns。
        int64_t received_ns{0}; ///< 本机收到应答的单调时间，ns。
    };

    const Sample* Best(int64_t now_ns) const;  // 只挑未过期且 RTT 最短的样本；同延迟时取较新的。
    std::array<Sample, 16> samples_{};         ///< 定长环形缓冲区，保存最近 16 次通过检查的应答。
    std::size_t next_{0};                    ///< 下一个可写样本的槽位。
    int64_t pending_{0};                     ///< 等待回包的请求发送时间，ns；0 表示无待处理请求。
    int64_t filtered_offset_ns_{0};          ///< 平滑后的飞控时间减 Nano 时间，ns，可正可负。
};

}
