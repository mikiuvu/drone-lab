/**
 * @file timesync_filter.cpp
 * @brief 用低延迟的 TIMESYNC 应答更新 Nano 到 PX4 的时钟映射。
 * @note 用收发中点估计飞控写入时刻；低 RTT 样本更不容易受串口缓冲排队影响。
 */
#include "timesync_filter.hpp"  // 同步样本的存储和时间换算接口。

#include <limits>  // 换算时间戳前检查有符号加法上界。

namespace onboard {  // 独立于串口驱动，可用指定时刻做测试。

/* ===================== 样本筛选与偏差平滑 ===================== */

void TimesyncFilter::Request(int64_t local_ns) {  // 发出 tc1 为 0 的探测包前登记本机发送时刻。
    pending_ = local_ns;  // 只等最新请求，迟到的旧应答不能和新时刻配对。
}

const TimesyncFilter::Sample* TimesyncFilter::Best(int64_t now_ns) const {  // 对时和读取时间映射都按同一条时效规则选样本。
    const Sample* best = nullptr;  // 没有合格应答时，映射仍处于未同步状态。
    for (const auto& sample : samples_) {  // 环形槽在回卷后不按时序排列，需要逐个检查。
        if (sample.received_ns <= 0 || sample.received_ns > now_ns ||  // 空槽和相对于查询时刻来自未来的回包都无效。
            now_ns - sample.received_ns > kLifetimeNs) {  // 接收超过 5 s 的样本退出窗口，不再用旧时钟差。
            continue;  // 跳过无效槽，不拿这些数据比较串口延迟。
        }
        if (!best || sample.rtt_ns < best->rtt_ns ||  // 优先选往返时间最短的一次，减少单程排队对中点假设的影响。
            (sample.rtt_ns == best->rtt_ns && sample.received_ns > best->received_ns)) {  // 延迟一样时跟随较新的时钟差。
            best = &sample;  // 只借用槽位，不复制这次对时记录。
        }
    }
    return best;  // 空指针表示窗口里没有可用的同步依据。
}

bool TimesyncFilter::Accept(int64_t tc1, int64_t ts1, int64_t receive_ns) {  // 一次应答提供飞控时刻、原请求时刻和本机收包时刻。
    if (tc1 <= 0 || ts1 <= 0 || ts1 != pending_ || receive_ns <= ts1) {  // 拒绝无有效时刻、串错请求或收发时间倒置的回包。
        return false;  // 不消费正在等待的请求，正确的回包仍有机会到达。
    }
    pending_ = 0;  // 这次请求已经配对，重复回包不再参与计算。
    const int64_t rtt = receive_ns - ts1;  // 从 Nano 发包到收回包的总耗时，ns；两端都用本机同一时钟。
    if (rtt > kMaxRttNs) {  // 超过 20 ms 多半受排队或调度影响，等于 20 ms 仍可用。
        return false;  // 不让慢回包拖偏偏差估计。
    }

    const bool was_synchronized = Best(receive_ns) != nullptr;  // 写入前先看旧映射是否仍有样本支撑。
    // 假设两程耗时相近，发包时刻加一半 RTT 就是飞控写入 tc1 时对应的 Nano 时刻。
    samples_[next_] = {tc1 - (ts1 + rtt / 2), rtt, receive_ns};  // 保存飞控减 Nano 的时钟差、延迟和样本接收时间，单位 ns。
    next_ = (next_ + 1) % samples_.size();  // 固定容量写满后覆盖最早写入的槽，避免长期运行堆积。
    const auto* best = Best(receive_ns);  // 新应答不一定最快，按整个有效窗口重选。
    if (!was_synchronized) {  // 首次同步或断开超过窗口后重获同步，不沿用失效偏差。
        filtered_offset_ns_ = best->offset_ns;  // 直接对齐时钟零点，不从零偏差慢慢追赶。
    } else {
        filtered_offset_ns_ = filtered_offset_ns_ / 4 * 3 + best->offset_ns / 4;  // 约 3/4 旧值、1/4 最佳新参考，减少时间戳在相邻帧间跳动。
    }
    return true;  // 这一回包已入环并用于更新映射。
}

/* ===================== 时间戳映射 ===================== */

std::optional<uint64_t> TimesyncFilter::ToRemoteUs(int64_t local_ns, int64_t now_ns) const {  // 采样时刻和判断链路时效的当前时刻可不同。
    if (local_ns <= 0 || !Best(now_ns)) {  // 缺失的采样时间或过期的同步关系都不能送去融合。
        return std::nullopt;  // 让调用方等待可用同步，而不是拿两板不同的时间直接相减。
    }
    if (filtered_offset_ns_ > 0 &&  // 本机时间已为正，只有正偏差才可能使加法上溢。
        local_ns > std::numeric_limits<int64_t>::max() - filtered_offset_ns_) {  // 先用剩余量检查，避免直接相加溢出。
        return std::nullopt;  // 不生成回卷后的伪时间。
    }
    const int64_t remote_ns = local_ns + filtered_offset_ns_;  // 把采样时间沿时间轴平移，换到飞控开机原点。
    if (remote_ns < 1000) {  // 排除飞控开机前的时间和不足 1 μs、转换后会变成零的时间。
        return std::nullopt;  // 不能用负数或零冒充有效的飞控采样时间。
    }
    return static_cast<uint64_t>(remote_ns / 1000);  // ns 转成定位与上行里程计使用的 us，舍去亚微秒部分。
}

std::optional<int64_t> TimesyncFilter::BestRttNs(int64_t now_ns) const {  // 对外提供可比较的链路往返延迟，不暴露内部样本槽。
    const auto* best = Best(now_ns);  // 和时间映射共用时效判定，避免汇报已失效的低延迟历史记录。
    return best ? std::optional<int64_t>(best->rtt_ns) : std::nullopt;  // 有效值单位 ns；空值表示当前没有同步样本。
}

}
