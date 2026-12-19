/**
 * @file topic_bus.hpp
 * @brief 机载版步兵 message_center：最新值广播给各任务，日志事件另走环形队列。
 * @note LatestTopic 像长度为 1 的 FreeRTOS 队列用 xQueueOverwrite，新帧总是覆盖未读旧帧。
 *       装甲板和 AprilTag 各拿一份 std::shared_ptr<const PpmImage>；消息只拷贝帧信息和引用，
 *       两个任务共读同一份像素。比如一帧 640×480 的 RGB8 约 900 KiB，不按订阅者再拷一份。
 *       没新帧时可以挂起等通知，不用让线程空转抢 CPU。
 */
#pragma once // 同一编译单元只定义一次消息模板。

#include <array>              // 环形队列在对象里留好固定数量的槽位。
#include <atomic>             // 等帧时同时检查跨线程停机标志。
#include <chrono>             // 消息等待超时按微秒传入。
#include <condition_variable> // 发来新帧时把睡着的线程叫醒。
#include <cstddef>            // 容量和槽位用 std::size_t。
#include <cstdint>            // 序号与时间戳用定宽整数。
#include <mutex>              // 消息内容、序号和时间戳一起保护。
#include <utility>            // 发布消息和转移事件时移动对象。
#include <vector>             // 遥测用自己的数组接走一批事件。

namespace onboard { // 机载任务共用的消息接口。

/* ===================== 最新值覆盖式发布-订阅邮箱 ===================== */

/** @brief 广播最新一条 T；每位订阅者自己记上次见到的序号。 */
template <typename T> // T 按值存放；需要共读大数据时在 T 内持有只读共享引用。
class LatestTopic {
public: // 发布端和各订阅者使用同一个邮箱对象。
    LatestTopic() = default;                             ///< 新建的邮箱还没收到消息。
    LatestTopic(const LatestTopic&) = delete;             ///< 不复制邮箱及其等待者状态。
    LatestTopic& operator=(const LatestTopic&) = delete;  ///< 不能用另一个邮箱覆盖正在使用的对象。

    /**
     * @brief 发布一条最新消息（覆盖旧值，递增序号并唤醒等待中的订阅任务）
     * @param value    待发布的数据对象
     * @param stamp_us 采样时间戳，单位 us
     * @return 本次发布分配的递增序号（从 1 开始）
     */
    uint64_t Publish(T value, uint64_t stamp_us = 0) {
        uint64_t seq = 0; // 记住本次拿到的序号，解锁后也不会被别的发布改掉。
        { // 数据和元信息在同一把锁里更新。
            std::lock_guard<std::mutex> lock(mutex_); // 避免读到半条消息。
            data_ = std::move(value); // 直接盖掉上一次发布，不排历史帧。
            stamp_us_ = stamp_us; // 时间戳和这份数据一起换。
            seq = ++sequence_; // 从 1 开始计帧，0 留给空邮箱。
        }
        cv_.notify_all(); // 先放锁再唤醒所有订阅者，大家都能看到这帧。
        return seq; // 返回这一帧的序号。
    }

    /**
     * @brief 直接查看最新值，不等新消息，已读过也能再拿一遍。
     * @param out 最新消息。
     * @param out_seq 可选，接收该消息的序号。
     * @param out_stamp_us 可选，接收该消息的时间戳，单位 us。
     * @return 有已发布消息返回 true，空邮箱返回 false。
     */
    bool ReadLatest(T& out, uint64_t* out_seq = nullptr, uint64_t* out_stamp_us = nullptr) const {
        std::lock_guard<std::mutex> lock(mutex_); // 保证取到的内容和序号属于同一条消息。
        if (sequence_ == 0) { // 空邮箱里的默认构造值不是一条消息。
            return false; // 不改调用方的输出。
        }
        out = data_; // 相机消息里只复制共享引用，不复制像素。
        if (out_seq) { // 有的消费者只需要内容。
            *out_seq = sequence_; // 按需带出对应序号。
        }
        if (out_stamp_us) { // 时间戳也能不取。
            *out_stamp_us = stamp_us_; // 带出生产者填的采样时间。
        }
        return true; // 成功取到最新快照。
    }

    /**
     * @brief 查帧序号，有新货才读；不等新消息。
     * @param io_last_seq 每位订阅者自己保存的序号，有新消息时推进到最新。
     * @param out 最新消息。
     * @param out_stamp_us 可选，接收该消息的时间戳，单位 us。
     * @return 拿到更新的消息返回 true。
     */
    bool ReadIfNewer(uint64_t& io_last_seq, T& out, uint64_t* out_stamp_us = nullptr) const {
        std::lock_guard<std::mutex> lock(mutex_); // 查序号和复制内容要用同一个锁。
        if (sequence_ <= io_last_seq) { // 序号没比订阅者手里的更新。
            return false; // 没新帧就不覆盖调用方的数据。
        }
        out = data_; // 只取当前最新值，途中漏的老帧不补读。
        io_last_seq = sequence_; // 推进自己的游标，不影响其他订阅者。
        if (out_stamp_us) { // 调用者需要采样时间时再填。
            *out_stamp_us = stamp_us_; // 对齐的是本次复制的内容。
        }
        return true; // 本订阅者消费了新序号。
    }

    /**
     * @brief 没新帧就挂起，不占 CPU 等；发来新消息时由 notify_all() 叫醒。
     * @param io_last_seq 上次消费序号，取到新帧后推进。
     * @param out 最新消息副本；如果有共享图像，只增加对同一份图像的引用。
     * @param timeout_us 等待时限，单位 us。
     * @param running 运行标志；停机方应先置 false，再调用 WakeAll 通知等待者。
     * @return 取到新消息返回 true；超时或收到停机请求返回 false。
     */
    bool WaitForNewer(uint64_t& io_last_seq, T& out, uint64_t timeout_us,
                      const std::atomic<bool>& running) {
        std::unique_lock<std::mutex> lock(mutex_); // 等待时会放锁，让相机任务进来写新帧。
        const bool ready = cv_.wait_for( // 等消息或超时，不用 while 空转轮询。
            lock, // 醒来会拿回同一把锁再查序号。
            std::chrono::microseconds(timeout_us), // 没人来唤醒时也会按时返回。
            [&]() { return !running.load(std::memory_order_relaxed) || sequence_ > io_last_seq; }); // 停机标志只看真假；正常唤醒还要有新序号。
        if (!ready || !running.load(std::memory_order_relaxed) || sequence_ <= io_last_seq) { // 优先处理超时或停机，不把旧帧交出去。
            return false; // 不推进订阅端游标。
        }
        out = data_; // 醒来也只取最新帧，不补读覆盖掉的帧。
        io_last_seq = sequence_; // 下次只等比本帧更大的序号。
        return true; // 订阅端拿到新帧。
    }

    /** @brief 停机时通知所有等待者重新检查运行标志；不发布新帧。 */
    void WakeAll() {
        cv_.notify_all(); // 运行标志由调用方先置 false。
    }

    /** @brief 重置邮箱，重新开始消费时订阅者也要把自己的序号清零。 */
    void Reset() {
        std::lock_guard<std::mutex> lock(mutex_); // 清理过程不让读者看到一半新一半旧。
        data_ = T{}; // 清掉旧消息；如果持有共享引用，这里释放邮箱的那一份。
        stamp_us_ = 0; // 不再提供上一条消息的时间。
        sequence_ = 0; // 重新标记为未发布。
    }

    /** @brief 只查当前序号，不复制消息；0 表示空。 */
    uint64_t Sequence() const {
        std::lock_guard<std::mutex> lock(mutex_); // 和发布写序号用同一把锁。
        return sequence_; // 只给调用方一个当前时刻的序号。
    }

private: // 一个消息槽，加上广播所需状态。
    mutable std::mutex mutex_;           ///< 同时保护数据、序号和采样时间。
    mutable std::condition_variable cv_; ///< 让等帧的任务睡下，到新帧或停机再通知。
    T data_{};                           ///< 唯一的消息槽。
    uint64_t stamp_us_{0};                ///< 最近一条消息的采样时间，单位 us。
    uint64_t sequence_{0};                ///< 最近一次发布的序号。
};

/* ===================== 满时覆盖的遥测事件队列 ===================== */

/** @brief 固定长度的环形队列，满时丢最旧的一条，不等遥测腾槽位。 */
template <typename T, std::size_t Capacity = 64> // 默认最多保留 64 条事件。
class BoundedEventQueue {
public: // 高频任务推入事件，遥测定期批量取走。
    static_assert(Capacity >= 2, "Capacity must be at least 2"); // 容量不合规在编译时就报错。

    /** @brief 推入一条事件；只需争用队列锁，不等空位，也不等写日志。 */
    void Push(T item) {
        std::lock_guard<std::mutex> lock(mutex_); // 生产者和遥测不能同时改环形下标。
        buffer_[(head_ + count_) % Capacity] = std::move(item); // 有空位就写尾部，满了就绕回覆盖队头。
        if (count_ < Capacity) { // 尚未装满，没丢老事件。
            ++count_; // 多一条待取。
        } else { // 队头的老事件已经被覆盖。
            head_ = (head_ + 1) % Capacity; // 后面一条变成最老的待取事件。
            ++dropped_; // 记录一次覆盖，队列长度保持满。
        }
    }

    /** @brief 把当前事件按旧到新移到 out，先清空 out 再填；日志输出由调用方在锁外完成。 */
    void Drain(std::vector<T>& out) {
        std::lock_guard<std::mutex> lock(mutex_); // 这批事件取完前不接受队列变更。
        out.clear(); // 本次批量结果不追加到上一批。
        out.reserve(count_); // 一次预留足够的空间。
        for (std::size_t i = 0; i < count_; ++i) { // 从当前最旧事件读到最新。
            out.push_back(std::move(buffer_[(head_ + i) % Capacity])); // 碰到数组尾部就绕回头部。
        }
        head_ = 0; // 下次从数组头开始装。
        count_ = 0; // 这一批已取空，累计覆盖次数不清。
    }

    /** @brief 丢弃尚未取走的事件，并把覆盖计数清零。 */
    void Clear() {
        std::lock_guard<std::mutex> lock(mutex_); // 不让同时入队的线程看到一半重置状态。
        head_ = 0; // 重置读写起点。
        count_ = 0; // 旧槽位不再进入 Drain 的有效范围。
        dropped_ = 0; // 下一轮从零统计覆盖。
    }

private: // 环形缓存和队列状态。
    std::mutex mutex_;                 ///< 保证队头、长度和槽位同时更新。
    std::array<T, Capacity> buffer_{}; ///< 固定数量的事件槽。
    std::size_t head_{0};              ///< 当前最旧待取事件的下标。
    std::size_t count_{0};             ///< 当前有效事件条数。
    uint64_t dropped_{0};              ///< 自 Clear 以来挤掉的事件数。
};

}  // namespace onboard
