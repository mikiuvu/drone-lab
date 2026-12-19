/**
 * @file rtos_task.cpp
 * @brief 设置 Linux 线程优先级，按固定节拍调用任务回调。
 * @note 绝对时间休眠就像 vTaskDelayUntil：比如周期 20 ms，这拍算 2 ms 或 6 ms，
 *       下拍仍等同一个 20 ms 网格点，不会一拍一拍往后漂。赶不上下一拍时，改从当前时刻排节拍。
 */
#include "rtos_task.hpp" // 任务类和创建配置。

#include <algorithm>      // 把优先级裁到内核接受的范围。
#include <cerrno>         // 读取 nice 失败原因，识别睡眠被信号打断。
#include <cstdio>         // 把调度降级提示写到标准错误。
#include <cstring>        // 截取线程名，翻译内核错误码。
#include <ctime>          // 单调时钟与绝对时间休眠。
#include <pthread.h>      // 给当前线程命名并申请实时调度。
#include <sched.h>        // SCHED_FIFO 策略与优先级范围。
#include <sys/resource.h> // 按 Linux 线程 ID 设置 nice。
#include <sys/syscall.h>  // SYS_gettid 调用号。
#include <unistd.h>       // syscall 接口。

namespace onboard { // 机载应用的线程任务。
namespace { // 这些时钟和调度工具只在本文件使用。

/* ===================== 时钟与线程调度工具 ===================== */

constexpr int64_t kNsPerSec = 1000000000LL; // timespec 每秒对应的纳秒数。
constexpr uint64_t kMaxSleepSliceUs = 25000ULL; // 每段最多计划睡 25 ms，醒来查停机和改频请求。

/** @brief 把一个微秒长度加到绝对钟点上，跨秒时进位。 */
void addMicroseconds(struct timespec& ts, uint64_t delta_us) {
    const int64_t total_ns = static_cast<int64_t>(ts.tv_nsec) + static_cast<int64_t>(delta_us) * 1000LL; // 先把微秒换成纳秒再相加。
    ts.tv_sec += static_cast<time_t>(total_ns / kNsPerSec); // 完整秒数进位到秒字段。
    ts.tv_nsec = static_cast<long>(total_ns % kNsPerSec); // 秒内只留不足一秒的纳秒。
}

/** @brief 判断钟点 a 是否已经不晚于钟点 b。 */
bool timespecLessOrEqual(const struct timespec& a, const struct timespec& b) {
    return (a.tv_sec < b.tv_sec) || (a.tv_sec == b.tv_sec && a.tv_nsec <= b.tv_nsec); // 秒数相同才需要比较纳秒。
}

/** @brief 算离目标还剩多少微秒，结果不大于 0 时不用再睡。 */
int64_t diffMicroseconds(const struct timespec& target, const struct timespec& now) {
    return static_cast<int64_t>(target.tv_sec - now.tv_sec) * 1000000LL + // 整秒差先换成微秒。
           static_cast<int64_t>(target.tv_nsec - now.tv_nsec) / 1000LL; // 再补上秒内的部分。
}

/** @brief 在任务线程里设置名字，申请 FIFO 优先级或普通线程的 nice。 */
void applyInitialThreadAttributes(const RtosTaskConfig& config, id_t tid, int& applied_nice) {
    if (!config.name.empty()) { // 没配名称就保留系统原名。
        char short_name[16]{}; // Linux 留给线程名 15 字节，最后一字节用于 '\0'。
        std::strncpy(short_name, config.name.c_str(), sizeof(short_name) - 1); // 长名字截短，末尾仍有 '\0'。
        (void)pthread_setname_np(pthread_self(), short_name); // 方便在系统线程列表定位，不影响任务运行。
    }

    if (config.policy == RtosSchedPolicy::RealTimeFifo) { // 实时任务走抢占队列，不用 nice。
        const int min_p = sched_get_priority_min(SCHED_FIFO); // Linux 的 FIFO 下限。
        const int max_p = sched_get_priority_max(SCHED_FIFO); // Linux 的 FIFO 上限。
        sched_param param{}; // 交给 pthread 的调度参数。
        param.sched_priority = std::clamp(config.priority_or_nice, min_p, max_p); // 越界配置就贴到最近的合法级别。
        const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param); // 为当前线程申请实时调度。
        if (rc != 0) { // WSL 等环境没有权限时，保留原调度策略继续跑。
            std::fprintf(stderr, // 写标准错误，不混进遥测 JSONL。
                         "onboard-rtos: task '%s' SCHED_FIFO(%d) unavailable (%s), fallback to SCHED_OTHER\n", // 提示本次启动未拿到 FIFO。
                         config.name.c_str(), param.sched_priority, std::strerror(rc)); // pthread 直接返回错误码，不读 errno。
        }
    } else { // 普通任务和其他普通线程分 CPU。
        const int clamped_nice = std::clamp(config.priority_or_nice, -20, 19); // nice 越大越谦让。
        applied_nice = clamped_nice; // 记住本次尝试的目标，不因失败每拍重试。
        if (clamped_nice != 0) { // 配的是 0 就不额外发系统调用。
            if (::setpriority(PRIO_PROCESS, tid, clamped_nice) != 0 && clamped_nice < 0) { // 提高优先级往往需要权限，启动时给出提示。
                std::fprintf(stderr, // 标准错误留给运行诊断。
                             "onboard-rtos: task '%s' nice(%d) unavailable (%s), keeping default nice\n", // 保留线程实际的 nice。
                             config.name.c_str(), clamped_nice, std::strerror(errno)); // setpriority 失败原因从 errno 取。
            }
        }
    }
}

}  // namespace

/* ===================== 创建、调参和停机 ===================== */

PeriodicTask::~PeriodicTask() { // 线程还在跑时不能销毁它用的对象。
    Join(); // 先通知，再等到线程不再访问成员。
}

bool PeriodicTask::Start(const RtosTaskConfig& config, StepCallback step) { // 像 xTaskCreate 一样把业务回调交给后台线程。
    if (thread_.joinable() || !step) { // 上一个线程没回收，或没给任务内容，都不能启动。
        return false; // 不覆盖旧线程句柄。
    }
    stop_requested_.store(false, std::memory_order_relaxed); // 新线程还没启动，清掉上次的退出请求。
    period_us_.store(config.period_us, std::memory_order_relaxed); // 把第一拍使用的周期备好。
    const int init_nice = (config.policy == RtosSchedPolicy::NormalNice) // 只有普通任务会用这个值。
                              ? std::clamp(config.priority_or_nice, -20, 19) // 普通任务按 nice 范围裁剪。
                              : 0; // FIFO 任务不把实时优先级当成 nice。
    target_nice_.store(init_nice, std::memory_order_relaxed); // 工作线程以这个目标开始，不另用它做跨线程同步。
    loop_count_.store(0, std::memory_order_relaxed); // 每次启动重新做回调计数。
    overrun_count_.store(0, std::memory_order_relaxed); // 每次启动重新做超期计数。
    active_.store(true, std::memory_order_release); // 先备好初值，再对 acquire 读者发布运行状态。
    thread_ = std::thread(&PeriodicTask::ThreadEntry, this, config, std::move(step)); // 线程取得配置副本和回调的所有权。
    return true; // 线程已创建。
}

void PeriodicTask::SetPeriodUs(uint64_t period_us) { // 不重建任务，直接改下一次检查使用的周期。
    period_us_.store(period_us, std::memory_order_relaxed); // 周期独立更新，不需要和其他字段排序。
}

void PeriodicTask::SetNice(int nice_val) { // 对应运行中的 vTaskPrioritySet，由普通线程自己向内核申请。
    target_nice_.store(std::clamp(nice_val, -20, 19), std::memory_order_relaxed); // 只传目标数字，不搭带别的数据。
}

void PeriodicTask::RequestStop() { // 通知任务退出，不在调用处等。
    stop_requested_.store(true, std::memory_order_release); // 先完成前面的写入，再把停机请求交给 acquire 读者。
}

void PeriodicTask::Join() { // 等到任务真停下，才能回收线程句柄。
    stop_requested_.store(true, std::memory_order_release); // 发布停机请求，和任务循环的 acquire 配对。
    if (thread_.joinable()) { // 没启动或已经回收就不用再等。
        thread_.join(); // 回调退出后才返回。
    }
    active_.store(false, std::memory_order_release); // 对外宣布回收完成，前面的退出处理不会排到状态发布之后。
}

/* ===================== 跑一拍，睡到下个绝对钟点 ===================== */

void PeriodicTask::ThreadEntry(RtosTaskConfig config, StepCallback step) { // 这里已经在后台任务线程里。
    const auto tid = static_cast<id_t>(::syscall(SYS_gettid)); // 拿 Linux 线程 ID，改 nice 时不误改其他线程。
    int applied_nice = 0; // 上次尝试设置的 nice，用来避免重复调内核。
    applyInitialThreadAttributes(config, tid, applied_nice); // 在第一拍之前把线程名和优先级配好。

    struct timespec next_wakeup{}; // 像 vTaskDelayUntil 保存上次节拍，后面在这个基准上往前加。
    ::clock_gettime(CLOCK_MONOTONIC, &next_wakeup); // 用单调时钟，不跟着系统时间校准跳变。

    while (!stop_requested_.load(std::memory_order_acquire)) { // 接过 release 发来的请求，看到停机就不再开下一拍。
        if (config.policy == RtosSchedPolicy::NormalNice) { // 普通任务才响应运行期 nice 设置。
            const int desired_nice = target_nice_.load(std::memory_order_relaxed); // 目标谦让度是独立一个数。
            if (desired_nice != applied_nice) { // 目标有变化才申请，避免每拍都进内核。
                (void)::setpriority(PRIO_PROCESS, tid, desired_nice); // 没权限调高优先级时沿用原来的，不打断业务。
                applied_nice = desired_nice; // 记已尝试的目标，哪怕未成功也不在同一目标上反复申请。
            }
        }

        struct timespec step_begin{}; // 本拍起点；睡眠中缩短周期时，从这里重新算目标。
        ::clock_gettime(CLOCK_MONOTONIC, &step_begin); // 业务开始前记下起点。

        if (!step()) { // 业务主动返回 false 时退出，不再等下一拍。
            break; // 走线程退出的统一状态更新。
        }
        loop_count_.fetch_add(1, std::memory_order_relaxed); // 回调成功返回 true 才计一拍，计数只供观察。

        const uint64_t scheduled_period = period_us_.load(std::memory_order_relaxed); // 按当前独立周期值排下一次唤醒。
        if (scheduled_period == 0 || stop_requested_.load(std::memory_order_acquire)) { // 事件任务由回调等待；看到发布的停机请求也不再睡。
            ::clock_gettime(CLOCK_MONOTONIC, &next_wakeup); // 不保留事件等待前的旧节拍。
            continue; // 回到循环入口，先重新查停机标志。
        }

        addMicroseconds(next_wakeup, scheduled_period); // 从上一个目标点往前加，不把这拍的运行耗时叠进去。
        struct timespec now{}; // 存放用于比较的当前钟点。
        ::clock_gettime(CLOCK_MONOTONIC, &now); // 业务跑完后看看是否还赶得上下一个点。
        if (timespecLessOrEqual(next_wakeup, now)) { // 已到或超过目标钟点就不睡。
            overrun_count_.fetch_add(1, std::memory_order_relaxed); // 记一次超期；这个数不承担同步。
            next_wakeup = now; // 从当前时间重新排节拍，不连着补跑旧拍。
            continue; // 先查停机，再开始一拍。
        }

        // 长睡拆成最多 25 ms 一段：2 Hz 改成 12 Hz 或请求停机时，下个检查点不用等旧周期睡完。
        while (!stop_requested_.load(std::memory_order_acquire)) { // 每段醒来重查 release 发来的停机请求。
            const uint64_t latest_period = period_us_.load(std::memory_order_relaxed); // 再看周期有没有单独更新。
            if (latest_period < scheduled_period) { // 这里只提前响应缩短周期，不拉长已定的等待。
                next_wakeup = step_begin; // 从这拍开工时刻重算目标，而不是从检查时刻开始。
                if (latest_period > 0) { // 改成 0 则结束周期等待，由下一拍回调接手。
                    addMicroseconds(next_wakeup, latest_period); // 用缩短后的周期推进到新钟点。
                }
            }
            ::clock_gettime(CLOCK_MONOTONIC, &now); // 每段都重新读当前时钟。
            const int64_t rem_us = diffMicroseconds(next_wakeup, now); // 看距离本拍目标还差多少微秒。
            if (rem_us <= 0) { // 目标已到或这个间隔不足一微秒。
                break; // 返回外层循环准备下一拍。
            }
            struct timespec slice_target = next_wakeup; // 最后一段仍对准原来的绝对目标。
            if (static_cast<uint64_t>(rem_us) > kMaxSleepSliceUs) { // 剩得太久就先设一个中途检查点。
                slice_target = now; // 检查点从当前时间算，不动最终目标。
                addMicroseconds(slice_target, kMaxSleepSliceUs); // 先睡到 25 ms 后，再查停机和周期。
            }
            const int rc = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &slice_target, nullptr); // Linux 版 vTaskDelayUntil，睡到钟点而不是再等一整拍。
            if (rc != 0 && rc != EINTR) { // 信号打断不算失败：重查剩余时间即可。
                break; // 其他错误放弃本拍等待，避免卡在休眠循环。
            }
        }
    }

    active_.store(false, std::memory_order_release); // 回调循环退出后才发布停止，给 IsRunning 的 acquire 读取。
}

}  // namespace onboard
