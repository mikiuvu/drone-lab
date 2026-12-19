/**
 * @file rtos_task.hpp
 * @brief 在 Linux 上像 STM32 FreeRTOS 一样创建任务、定节拍和调整优先级。
 * @note SCHED_FIFO 像 FreeRTOS 的抢占式实时任务：线程就绪时，优先级 60 的 FcLocTask
 *       能抢占优先级 45 的 TofTask 和普通视觉线程。WSL 等环境若无实时调度权限，
 *       会打一行提示，任务继续按原来的普通线程策略跑。
 *       普通任务的 nice 是「谦让度」，与实时优先级方向相反；比如遥测用 +15，
 *       忙的时候多把 CPU 让给别的线程。
 */
#pragma once // 同一编译单元只定义一次任务类型。

#include <atomic>     // 周期、停机请求和计数会跨线程读写。
#include <cstdint>    // 周期和计数用定宽整数。
#include <functional> // 每拍业务用可捕获上下文的回调。
#include <string>     // 线程名称由配置持有。
#include <thread>     // 每个任务对应一个 Linux 线程。

namespace onboard { // 机载应用的任务接口。

/* ===================== 调度策略与任务配置 ===================== */

/** @brief 选实时抢占任务，或选按 nice 分 CPU 的普通任务。 */
enum class RtosSchedPolicy {
    RealTimeFifo, ///< SCHED_FIFO，优先级 1～99，数字越大越先跑。
    NormalNice,   ///< SCHED_OTHER 普通任务，nice 为 -20～+19，数字越大越谦让。
};

/** @brief 像 xTaskCreate 的创建参数，再带上业务回调的节拍。 */
struct RtosTaskConfig {
    std::string name{"task"};                              ///< 日志和系统线程列表里显示的名字。
    uint64_t period_us{20000};                             ///< 周期，单位 us；填 0 时由回调自己等事件。
    RtosSchedPolicy policy{RtosSchedPolicy::NormalNice};   ///< 默认按普通线程调度。
    int priority_or_nice{0};                               ///< 按 policy 填实时优先级或 nice，不要把两种数字混用。

    /** @brief 用任务名、周期（us）和 FIFO 优先级组装一个实时任务配置。 */
    static RtosTaskConfig MakeRealTime(std::string task_name, uint64_t period_usec, int fifo_prio) {
        return RtosTaskConfig{std::move(task_name), period_usec, RtosSchedPolicy::RealTimeFifo, fifo_prio}; // FIFO 优先级在任务启动时交给内核。
    }

    /** @brief 用任务名、周期（us）和 nice 组装一个普通任务配置。 */
    static RtosTaskConfig MakeNormal(std::string task_name, uint64_t period_usec, int nice_val) {
        return RtosTaskConfig{std::move(task_name), period_usec, RtosSchedPolicy::NormalNice, nice_val}; // 普通线程启动后也可以改 nice。
    }
};

/* ===================== 线程任务与运行期调节 ===================== */

/**
 * @brief 一个后台线程，按固定节拍执行回调，或由回调自己等事件。
 * @note 周期等待像 vTaskDelayUntil：以目标钟点为基准，不把每拍计算时间累加到周期里。
 */
class PeriodicTask {
public: // 创建、调整和观测一个任务。
    using StepCallback = std::function<bool()>; ///< 返回 true 继续下一拍，返回 false 退出线程。

    PeriodicTask() = default;                       ///< 先建任务对象，调用 Start 才启动线程。
    ~PeriodicTask();                                 ///< 对象销毁前先停下并等线程退出。
    PeriodicTask(const PeriodicTask&) = delete;       ///< 线程句柄不能复制给另一个任务对象。
    PeriodicTask& operator=(const PeriodicTask&) = delete; ///< 禁止用赋值替换一个任务对象。

    /**
     * @brief 创建并启动后台任务线程
     * @param config 任务名称、周期与优先级配置。
     * @param step 每拍执行的业务函数。
     * @return 已有线程没 Join 或回调为空时返回 false；创建线程后返回 true。
     */
    bool Start(const RtosTaskConfig& config, StepCallback step);

    /**
     * @brief 运行中改节拍，不用重建线程。
     * @param period_us 新周期，单位 us；0 表示由回调等待事件。
     * @note 正在长睡时，每隔至多 25 ms 的计划睡眠检查一次是否要缩短周期。
     */
    void SetPeriodUs(uint64_t period_us);

    /**
     * @brief 像 vTaskPrioritySet 一样调整运行中的普通任务；不改 FIFO 优先级。
     * @param nice_val 目标谦让度，裁到 -20～+19；任务在下一拍开头尝试应用。
     */
    void SetNice(int nice_val);

    /** @brief 读目标 nice，不代表内核已接受该设置。 */
    int TargetNice() const {
        return target_nice_.load(std::memory_order_relaxed); // 只看这一项，不靠它同步别的数据。
    }

    /** @brief 读当前配置的任务周期，单位 us。 */
    uint64_t PeriodUs() const {
        return period_us_.load(std::memory_order_relaxed); // 调参线程写入后，读数不需要跟其他字段配套。
    }

    /** @brief 发出停机请求，不等当前回调跑完。 */
    void RequestStop();

    /** @brief 发停机请求并等线程真正退出；已经 Join 过也能再调。 */
    void Join();

    /** @brief 查看线程是否处在启动到退出之间；回收仍由 Join 负责。 */
    bool IsRunning() const {
        return active_.load(std::memory_order_acquire); // 和发布状态的 release 配对，不把取得状态后的读取挪到前面。
    }

    /** @brief 读取回调返回 true 的累计次数，供遥测使用。 */
    uint64_t LoopCount() const {
        return loop_count_.load(std::memory_order_relaxed); // 单独看次数，不用计数来同步任务数据。
    }

    /** @brief 读取发现已到或错过下次唤醒点的累计次数。 */
    uint64_t OverrunCount() const {
        return overrun_count_.load(std::memory_order_relaxed); // 只读诊断数，不拿它判断别的数据是否就绪。
    }

private: // 线程入口和任务运行状态。
    /** @brief 在线程内部设置调度属性，并驱动回调与节拍等待。 */
    void ThreadEntry(RtosTaskConfig config, StepCallback step);

    std::thread thread_;                              ///< 唯一的任务线程句柄，由 Join 回收。
    std::atomic<bool> stop_requested_{false};           ///< 控制端下发的停机请求。
    std::atomic<bool> active_{false};                   ///< 对外发布的运行状态。
    std::atomic<uint64_t> period_us_{20000};             ///< 可热改的周期，单位 us。
    std::atomic<int> target_nice_{0};                   ///< 普通任务下一拍尝试应用的 nice。
    std::atomic<uint64_t> loop_count_{0};                ///< 回调返回 true 的次数。
    std::atomic<uint64_t> overrun_count_{0};             ///< 追不上原节拍、需要重定基准的次数。
};

}  // namespace onboard
