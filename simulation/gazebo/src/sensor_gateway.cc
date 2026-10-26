/**
 * @file sensor_gateway.cc
 * @brief 将 Gazebo 深度图转为 ToF UDP 观测，将彩色图发布为带时间戳的最新 PPM 文件。
 */
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// 与离线消融实验共用的 ToF 误差模型；相对路径使本文件不需要额外的包含目录。
#include "../../research/tof_error_model.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

namespace
{
constexpr double kDefaultTofMinM = 0.02;
constexpr double kDefaultTofMaxM = 4.0;

/**
 * @brief 展开话题模板中的车辆和传感器占位符。
 * @param _value 待替换的字符串副本。
 * @param _needle 非空的匹配文本。
 * @param _replacement 替换文本；新插入部分不会再次参与匹配。
 * @return 替换全部匹配后的字符串。
 */
std::string ReplaceAll(std::string _value, const std::string &_needle,
                       const std::string &_replacement)
{
  size_t position = 0;
  while ((position = _value.find(_needle, position)) != std::string::npos)
  {
    _value.replace(position, _needle.size(), _replacement);
    position += _replacement.size();
  }
  return _value;
}

/**
 * @brief 提取图像采集时的仿真时间，纳秒部分截断到微秒。
 * @param _msg Gazebo 图像消息。
 * @return 仿真时间，单位 us；消息缺少时间戳时返回 0。
 */
int64_t SimTimeUs(const gz::msgs::Image &_msg)
{
  if (!_msg.has_header() || !_msg.header().has_stamp())
    return 0;
  const auto &stamp = _msg.header().stamp();
  return static_cast<int64_t>(stamp.sec()) * 1000000LL + stamp.nsec() / 1000LL;
}

// 同时排除 NaN/无穷和量程外深度，端点属于有效量程。
bool FiniteInRange(double _value, double _min, double _max)
{
  return std::isfinite(_value) && _value >= _min && _value <= _max;
}

/**
 * @brief 可选的图像链路时序日志，默认关闭。
 * @note 需要 DRONE_RECORD_IMAGE_TIMING=1 且 DRONE_IMAGE_TIMING_PATH 指向本次运行的新文件；
 *       以独占方式创建，路径已存在时诊断关闭，避免多次运行混写同一证据。
 *       各阶段时间戳在阶段实际发生时读取，逐行 flush，锁只覆盖单行写入。
 *       时间戳来自本机 steady_clock，不能与消息头里的仿真时间直接相减。
 *       序号与失败计数只在本日志启用时分配；写日志失败不改变图像流水线。
 */
class ImageTimingLog
{
  public: explicit ImageTimingLog(int _vehicleCount)
  {
    const char *record = std::getenv("DRONE_RECORD_IMAGE_TIMING");
    if (!record || std::strcmp(record, "1") != 0)
      return;
    const char *path = std::getenv("DRONE_IMAGE_TIMING_PATH");
    if (!path || !*path)
    {
      std::cerr << "sensor_gateway: DRONE_RECORD_IMAGE_TIMING=1 缺少 "
                   "DRONE_IMAGE_TIMING_PATH，图像时序日志关闭\n";
      return;
    }
    file_ = std::fopen(path, "wx");
    if (!file_)
    {
      const int open_errno = errno;
      if (open_errno == EEXIST)
        std::cerr << "sensor_gateway: 图像时序日志路径已存在，拒绝覆盖或追加，诊断关闭: "
                  << path << '\n';
      else
        std::cerr << "sensor_gateway: 无法创建图像时序日志 " << path << ": "
                  << std::strerror(open_errno) << "，诊断关闭\n";
      return;
    }
    const int vehicles = std::max(1, _vehicleCount);
    tofSequence_ = std::make_unique<std::atomic<uint64_t>[]>(
        static_cast<size_t>(vehicles) * 3U);
    cameraSequence_ = std::make_unique<std::atomic<uint64_t>[]>(
        static_cast<size_t>(vehicles));
    for (int i = 0; i < vehicles * 3; ++i)
      tofSequence_[i] = 0;
    for (int i = 0; i < vehicles; ++i)
      cameraSequence_[i] = 0;
    // schema=2：相机行分别记录 transport 回调阶段与工作线程阶段的真实时间戳。
    const std::string header =
        "# image_timing schema=2 clock=steady_clock_us created=exclusive flush=per_line path=" +
        std::string(path) + " start_us=" + std::to_string(NowUs()) + "\n";
    Write(header.data(), static_cast<int>(header.size()), header.size() + 1U);
  }

  public: ~ImageTimingLog()
  {
    if (!file_)
      return;
    const bool flushed = std::fflush(file_) == 0;
    const bool closed = std::fclose(file_) == 0;
    file_ = nullptr;
    std::cerr << "sensor_gateway: 图像时序日志关闭 lines=" << lines_
              << " write_failures=" << write_failures_ << " status="
              << ((flushed && closed && write_failures_ == 0) ? "ok" : "incomplete")
              << '\n';
  }

  public: bool enabled() const { return file_ != nullptr; }

  /**
   * @brief 返回该车辆/方向的诊断回调序号；诊断关闭时不分配也不递增计数。
   */
  public: uint64_t NextTofSequence(int _vehicle, int _sensor)
  {
    if (!file_)
      return 0;
    return ++tofSequence_[static_cast<size_t>(_vehicle) * 3U +
                          static_cast<size_t>(_sensor)];
  }

  /**
   * @brief 返回该车辆的诊断相机回调序号；诊断关闭时返回 0。
   */
  public: uint64_t NextCameraSequence(int _vehicle)
  {
    if (!file_)
      return 0;
    return ++cameraSequence_[static_cast<size_t>(_vehicle)];
  }

  public: static uint64_t NowUs()
  {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
  }

  public: static uint64_t ThreadId()
  {
    return static_cast<uint64_t>(
        std::hash<std::thread::id>{}(std::this_thread::get_id()));
  }

  /**
   * @brief 记录一次深度回调：入口、转换完成、sendto 前后与结果。
   * @note callback_seq 按 vehicle/sensor 在诊断开启时递增，覆盖早退与失败回调；
   *       未走到的阶段写 0；rc 为 Send() 的真假（1 成功、0 失败）。
   */
  public: void Depth(int _vehicle, int _sensor, uint64_t _headerSimUs,
                     uint64_t _callbackSequence, uint64_t _threadId, uint64_t _entryUs,
                     uint64_t _convertedUs, uint64_t _sendBeginUs,
                     uint64_t _sendEndUs, long _rc, const char *_reason)
  {
    if (!file_)
      return;
    char line[384];
    const int length = std::snprintf(line, sizeof(line),
        "tof veh=%d sen=%d hdr_sim_us=%llu callback_seq=%llu tid=%llu ev=frame "
        "t_entry=%llu t_conv=%llu t_send0=%llu t_send1=%llu rc=%ld reason=%s\n",
        _vehicle, _sensor, static_cast<unsigned long long>(_headerSimUs),
        static_cast<unsigned long long>(_callbackSequence),
        static_cast<unsigned long long>(_threadId),
        static_cast<unsigned long long>(_entryUs),
        static_cast<unsigned long long>(_convertedUs),
        static_cast<unsigned long long>(_sendBeginUs),
        static_cast<unsigned long long>(_sendEndUs), _rc, _reason);
    if (length > 0)
      Write(line, length, sizeof(line));
  }

  /**
   * @brief 一次相机帧的时间戳集合；回调阶段与工作线程阶段分别填写。
   * @note entry/copy/submit 由 transport 回调线程在阶段发生时读取；
   *       dequeue 及其之后的字段由工作线程读取。两者都是本机 steady_clock。
   */
  public: struct CameraEvent
  {
    int vehicle{0};
    uint64_t headerSimUs{0};
    uint64_t callbackSequence{0};
    uint64_t frameSequence{0};
    uint64_t callbackThreadId{0};
    uint64_t workerThreadId{0};
    uint64_t entryUs{0};
    uint64_t copyEndUs{0};
    uint64_t submitUs{0};
    uint64_t dequeueUs{0};
    uint64_t convertBeginUs{0};
    uint64_t convertEndUs{0};
    uint64_t ppmBeginUs{0};
    uint64_t ppmEndUs{0};
    uint64_t jsonBeginUs{0};
    uint64_t jsonEndUs{0};
    uint64_t replacedPending{0};
    long rc{0};
    const char *reason{"ok"};
  };

  /**
   * @brief 记录一次相机帧：回调入口/拷贝/入队，工作线程取帧、转换与两次写文件。
   * @note callback_seq 按成功换入该车槽位的回调递增；正常失败与处理异常都各写一行。
   *       被新帧覆盖或在停止时被丢弃的帧不写行，因此跳号表示这两类未处理帧之一，
   *       覆盖的帧数由 slot_replaced 与汇总行 replaced_before_process 给出，停止丢弃
   *       由 dropped_at_stop 给出。frame_seq 是生产 metadata 的帧序号，转换失败或
   *       尚未分配时为 0；未走到的阶段写 0；rc 为最终是否写出 PPM 与 JSON。
   */
  public: void Camera(const CameraEvent &_event)
  {
    if (!file_)
      return;
    char line[768];
    const int length = std::snprintf(line, sizeof(line),
        "cam veh=%d hdr_sim_us=%llu callback_seq=%llu frame_seq=%llu "
        "tid=%llu tid_worker=%llu ev=frame t_entry=%llu t_copy=%llu "
        "t_submit=%llu t_deq=%llu t_conv0=%llu t_conv1=%llu t_ppm0=%llu "
        "t_ppm1=%llu t_json0=%llu t_json1=%llu slot_replaced=%llu "
        "rc=%ld reason=%s\n",
        _event.vehicle,
        static_cast<unsigned long long>(_event.headerSimUs),
        static_cast<unsigned long long>(_event.callbackSequence),
        static_cast<unsigned long long>(_event.frameSequence),
        static_cast<unsigned long long>(_event.callbackThreadId),
        static_cast<unsigned long long>(_event.workerThreadId),
        static_cast<unsigned long long>(_event.entryUs),
        static_cast<unsigned long long>(_event.copyEndUs),
        static_cast<unsigned long long>(_event.submitUs),
        static_cast<unsigned long long>(_event.dequeueUs),
        static_cast<unsigned long long>(_event.convertBeginUs),
        static_cast<unsigned long long>(_event.convertEndUs),
        static_cast<unsigned long long>(_event.ppmBeginUs),
        static_cast<unsigned long long>(_event.ppmEndUs),
        static_cast<unsigned long long>(_event.jsonBeginUs),
        static_cast<unsigned long long>(_event.jsonEndUs),
        static_cast<unsigned long long>(_event.replacedPending),
        _event.rc, _event.reason);
    if (length > 0)
      Write(line, length, sizeof(line));
  }

  /**
   * @brief 追加一行并逐行 flush；flush 结果决定这一行是否算写入成功。
   * @note 短写会丢字节，缓冲写失败也只在 flush 时暴露，两者都计入失败；
   *       失败只累计计数并报告一次，不影响图像流水线。
   */
  private: void Write(const char *_line, int _length, size_t _capacity)
  {
    const size_t count = std::min<size_t>(static_cast<size_t>(_length), _capacity - 1U);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!file_)
      return;
    errno = 0;
    const size_t written = std::fwrite(_line, 1, count, file_);
    const int fwrite_errno = errno;
    const bool flushed = std::fflush(file_) == 0;
    const int flush_errno = errno;
    if (written == count && flushed)
    {
      ++lines_;
      return;
    }
    // flush 失败时优先报告 flush 的 errno；它未设置时保留 fwrite 的错误码。
    const int write_errno = !flushed && flush_errno ? flush_errno : fwrite_errno;
    ++write_failures_;
    if (!failure_reported_)
    {
      failure_reported_ = true;
      std::cerr << "sensor_gateway: 图像时序日志写入失败 written=" << written
                << '/' << count << " flushed=" << (flushed ? "yes" : "no")
                << " errno=" << write_errno << " ("
                << std::strerror(write_errno) << ")，后续只累计计数\n";
    }
  }

  private: FILE *file_{nullptr};
  private: std::mutex mutex_;
  private: uint64_t lines_{0};
  private: uint64_t write_failures_{0};
  private: bool failure_reported_{false};
  // 诊断序号只在日志启用时分配和递增。
  private: std::unique_ptr<std::atomic<uint64_t>[]> tofSequence_;
  private: std::unique_ptr<std::atomic<uint64_t>[]> cameraSequence_;
};

/**
 * @brief 相机帧的后台发布通道：transport 回调只交付消息，转换与写盘在工作线程完成。
 * @note 每车只保留一个待处理帧，新帧覆盖旧帧并计数，队列长度与车辆数同级；
 *       单条工作线程轮转服务各车，不为单帧创建线程。互斥锁只保护槽位交换与停止标志，
 *       转换和 PPM/JSON 写在锁外进行。Stop() 拒绝新帧、丢弃待处理帧并 join 工作线程；
 *       返回后工作线程已退出，仍持有本对象 shared_ptr 的迟到回调只会被拒绝。
 *
 * 该通道不依赖 SensorGateway 实例：运行目录、时序日志和帧序号都由本对象持有。
 */
class CameraPipeline
{
  public: CameraPipeline(int _vehicleCount, std::string _runtimeDir,
                         std::shared_ptr<ImageTimingLog> _timing)
      : vehicleCount_(std::max(1, _vehicleCount)),
        runtimeDir_(std::move(_runtimeDir)),
        timing_(std::move(_timing)),
        sequence_(new std::atomic<uint64_t>[static_cast<size_t>(std::max(1, _vehicleCount))]),
        pending_(static_cast<size_t>(std::max(1, _vehicleCount))),
        replaced_(static_cast<size_t>(std::max(1, _vehicleCount)), 0)
  {
    for (int i = 0; i < vehicleCount_; ++i)
      sequence_[i] = 0;
    worker_ = std::thread([this]() { Run(); });
  }

  public: ~CameraPipeline()
  {
    Stop();
  }

  /**
   * @brief 交付一帧彩色图像：拷贝消息、换入该车最新槽位、唤醒工作线程后返回。
   * @param _vehicle 车辆编号；越界帧直接丢弃。
   * @param _msg transport 提供的图像消息；调用返回后不再引用。
   * @note 回调内不做格式转换、不写盘、不等待工作线程；深拷贝在锁外完成。
   *       停止后到达的帧在拷贝前就被拒绝，换入槽位前再检查一次；拷贝抛异常同样计入
   *       拒绝，不留下半帧。
   */
  public: void Submit(int _vehicle, const gz::msgs::Image &_msg)
  {
    if (_vehicle < 0 || _vehicle >= vehicleCount_)
      return;
    // 停止后必然丢弃，先做无锁检查，避免为放弃的帧复制整幅图像。
    if (stopping_.load(std::memory_order_acquire))
    {
      ++rejected_;
      return;
    }
    const bool timing = timing_ && timing_->enabled();
    Frame frame;
    try
    {
      frame.headerSimUs =
          static_cast<uint64_t>(std::max<int64_t>(0, SimTimeUs(_msg)));
      if (timing)
      {
        frame.entryUs = ImageTimingLog::NowUs();
        frame.callbackThreadId = ImageTimingLog::ThreadId();
      }
      // transport 缓冲区只在回调内有效，交付前深拷贝；队列锁不覆盖这一步。
      frame.msg = _msg;
      if (timing)
        frame.copyEndUs = ImageTimingLog::NowUs();
    }
    catch (...)
    {
      ++rejected_;
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // 拷贝期间可能已进入停止，换入前再检查一次。
      if (stopping_.load(std::memory_order_relaxed))
      {
        ++rejected_;
        return;
      }
      if (pending_[_vehicle])
      {
        ++replaced_[_vehicle];
        ++replaced_total_;
      }
      pending_[_vehicle] = std::move(frame);
      if (timing)
      {
        // 槽位换入之后才分配诊断序号并读时钟：t_submit 是本帧真正可被取走的时刻。
        pending_[_vehicle]->callbackSequence = timing_->NextCameraSequence(_vehicle);
        pending_[_vehicle]->submitUs = ImageTimingLog::NowUs();
      }
    }
    waiting_.notify_one();
  }

  /**
   * @brief 停止接收新帧、丢弃仍在槽位的帧并等待工作线程退出。
   * @note 可重复或并发调用：首次调用完成 join，其余调用在首次调用返回后直接返回。
   *       返回后工作线程已退出，不再转换或写盘；仍持有本对象 shared_ptr 的迟到回调
   *       会在 Submit 的停止检查处被拒绝，不访问槽位。丢弃与替换数量在汇总行中如实
   *       报告，不把停止时未处理的帧计为已发布。join 会等待在途帧处理结束；若该帧的
   *       写盘被外部阻塞（例如管道没有读端），停止随之等待。
   */
  public: void Stop()
  {
    std::call_once(stopOnce_, [this]() { StopOnce(); });
  }

  private: void StopOnce()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_.store(true, std::memory_order_release);
      for (auto &slot : pending_)
      {
        if (!slot)
          continue;
        slot.reset();
        ++dropped_at_stop_;
      }
    }
    waiting_.notify_all();
    if (worker_.joinable())
      worker_.join();
    std::cerr << "sensor_gateway: 相机发布通道已停止 started=" << started_.load()
              << " completed=" << completed_.load() << " failed=" << failed_.load()
              << " replaced_before_process=" << replaced_total_.load()
              << " dropped_at_stop=" << dropped_at_stop_.load()
              << " rejected=" << rejected_.load() << '\n';
    if (failed_.load() != 0)
    {
      std::ostringstream reasons;
      for (size_t index = 0; index < failedReasons_.size(); ++index)
      {
        if (failedReasons_[index] == 0)
          continue;
        reasons << ' ' << FailReasonName(static_cast<FailReason>(index))
                << '=' << failedReasons_[index];
      }
      std::cerr << "sensor_gateway: 相机失败原因" << reasons.str() << '\n';
    }
  }

  private: struct Frame
  {
    gz::msgs::Image msg;
    uint64_t headerSimUs{0};
    uint64_t callbackSequence{0};
    uint64_t callbackThreadId{0};
    uint64_t entryUs{0};
    uint64_t copyEndUs{0};
    uint64_t submitUs{0};
    uint64_t dequeueUs{0};
    uint64_t replacedPending{0};
  };

  /** 相机帧失败原因；固定集合，异常路径只做计数递增，不分配内存。 */
  private: enum class FailReason
  {
    kConvert = 0,
    kRuntimeDir,
    kPpmWrite,
    kJsonWrite,
    kException,
    kExceptionUnknown,
    kCount,
  };

  private: static const char *FailReasonName(FailReason _reason)
  {
    switch (_reason)
    {
      case FailReason::kConvert: return "convert_fail";
      case FailReason::kRuntimeDir: return "runtime_dir_fail";
      case FailReason::kPpmWrite: return "ppm_write_fail";
      case FailReason::kJsonWrite: return "json_write_fail";
      case FailReason::kException: return "exception";
      case FailReason::kExceptionUnknown: return "exception_unknown";
      case FailReason::kCount: break;
    }
    return "unknown";
  }

  /**
   * @brief 把一帧记为失败并累计原因；只由工作线程调用，可安全用于异常处理路径。
   */
  private: void Fail(FailReason _reason) noexcept
  {
    ++failed_;
    ++failedReasons_[static_cast<size_t>(_reason)];
  }

  /**
   * @brief 为处理异常的帧补一条诊断行；未到达的阶段保持 0，全程不分配内存。
   */
  private: void LogException(int _vehicle, const Frame &_frame,
                             const char *_reason) noexcept
  {
    if (!timing_ || !timing_->enabled())
      return;
    ImageTimingLog::CameraEvent event;
    event.vehicle = _vehicle;
    event.headerSimUs = _frame.headerSimUs;
    event.callbackSequence = _frame.callbackSequence;
    event.callbackThreadId = _frame.callbackThreadId;
    event.workerThreadId = ImageTimingLog::ThreadId();
    event.entryUs = _frame.entryUs;
    event.copyEndUs = _frame.copyEndUs;
    event.submitUs = _frame.submitUs;
    event.dequeueUs = _frame.dequeueUs;
    event.replacedPending = _frame.replacedPending;
    event.frameSequence = 0;
    event.rc = 0;
    event.reason = _reason;
    timing_->Camera(event);
  }

  /**
   * @brief 单工作线程主循环：等待槽位非空，按车辆轮转取走一帧并在锁外处理。
   * @note 每帧都在异常边界内处理：抛出异常的帧计为 failed 且不重试，工作线程继续
   *       服务后续帧，避免异常逃出线程触发 std::terminate。
   */
  private: void Run()
  {
    for (;;)
    {
      Frame frame;
      int vehicle = -1;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        waiting_.wait(lock, [this]()
        {
          if (stopping_.load(std::memory_order_acquire))
            return true;
          for (const auto &slot : pending_)
          {
            if (slot)
              return true;
          }
          return false;
        });
        if (stopping_.load(std::memory_order_acquire))
          return;
        for (int offset = 0; offset < vehicleCount_; ++offset)
        {
          const int candidate = (nextVehicle_ + offset) % vehicleCount_;
          if (!pending_[candidate])
            continue;
          frame = std::move(*pending_[candidate]);
          pending_[candidate].reset();
          frame.replacedPending = replaced_[candidate];
          replaced_[candidate] = 0;
          vehicle = candidate;
          nextVehicle_ = (candidate + 1) % vehicleCount_;
          break;
        }
        if (vehicle >= 0 && timing_ && timing_->enabled())
          frame.dequeueUs = ImageTimingLog::NowUs();
      }
      if (vehicle < 0)
        continue;
      ++started_;
      try
      {
        Process(vehicle, frame);
      }
      catch (const std::exception &error)
      {
        Fail(FailReason::kException);
        LogException(vehicle, frame, "exception");
        if (!exceptionReported_)
        {
          exceptionReported_ = true;
          try
          {
            std::cerr << "sensor_gateway: 相机帧处理抛出异常，后续同类只计入 failed: "
                      << error.what() << '\n';
          }
          catch (...)
          {
          }
        }
      }
      catch (...)
      {
        Fail(FailReason::kExceptionUnknown);
        LogException(vehicle, frame, "exception_unknown");
      }
    }
  }

  /**
   * @brief 转换一帧并写出 PPM 与 metadata；每个失败分支按真实原因计入 failed。
   * @param _vehicle 车辆编号。
   * @param _frame 工作线程已取走的帧；本函数在锁外执行。
   * @note frame_seq 只对实际处理的帧递增。PPM 与 JSON 是两次独立替换：PPM 写成而
   *       JSON 失败时，目录里会留下新 PPM 与旧 JSON 的配对，消费者须按 frame_seq
   *       与 sim_time_us 核对，标识不一致即拒绝该配对。失败的写入不改动该文件已有内容。
   */
  private: void Process(int _vehicle, const Frame &_frame)
  {
    const bool timing = timing_ && timing_->enabled();
    ImageTimingLog::CameraEvent event;
    event.vehicle = _vehicle;
    event.headerSimUs = _frame.headerSimUs;
    event.callbackSequence = _frame.callbackSequence;
    event.callbackThreadId = _frame.callbackThreadId;
    event.entryUs = _frame.entryUs;
    event.copyEndUs = _frame.copyEndUs;
    event.submitUs = _frame.submitUs;
    event.dequeueUs = _frame.dequeueUs;
    event.replacedPending = _frame.replacedPending;
    if (timing)
      event.workerThreadId = ImageTimingLog::ThreadId();
    const auto log = [&](uint64_t _frameSequence, long _rc, const char *_reason)
    {
      if (!timing)
        return;
      event.frameSequence = _frameSequence;
      event.rc = _rc;
      event.reason = _reason;
      timing_->Camera(event);
    };

    std::vector<uint8_t> rgb;
    if (timing)
      event.convertBeginUs = ImageTimingLog::NowUs();
    const bool converted = ConvertToPpm(_frame.msg, rgb);
    if (timing)
      event.convertEndUs = ImageTimingLog::NowUs();
    if (!converted)
    {
      // 生产帧序号尚未分配，诊断行记 0；该帧计入 failed。
      Fail(FailReason::kConvert);
      log(0, 0, "convert_fail");
      return;
    }

    const auto sequence = ++sequence_[_vehicle];
    const auto width = _frame.msg.width();
    const auto height = _frame.msg.height();
    std::vector<uint8_t> ppm;
    const auto prefix = "P6\n# frame_seq=" + std::to_string(sequence) +
                        " sim_time_us=" + std::to_string(SimTimeUs(_frame.msg)) +
                        "\n" + std::to_string(width) + " " +
                        std::to_string(height) + "\n255\n";
    ppm.reserve(prefix.size() + rgb.size());
    ppm.insert(ppm.end(), prefix.begin(), prefix.end());
    ppm.insert(ppm.end(), rgb.begin(), rgb.end());

    std::error_code error;
    std::filesystem::create_directories(runtimeDir_, error);
    if (error)
    {
      Fail(FailReason::kRuntimeDir);
      log(sequence, 0, "runtime_dir_fail");
      return;
    }
    const auto base = std::filesystem::path(runtimeDir_) /
                      ("camera_" + std::to_string(_vehicle));
    if (timing)
      event.ppmBeginUs = ImageTimingLog::NowUs();
    const bool ppm_written = AtomicWrite(base.string() + ".ppm", ppm);
    if (timing)
      event.ppmEndUs = ImageTimingLog::NowUs();
    if (!ppm_written)
    {
      Fail(FailReason::kPpmWrite);
      log(sequence, 0, "ppm_write_fail");
      return;
    }

    std::ostringstream metadata;
    metadata << "{\"schema\":1,\"kind\":\"camera_frame\",\"vehicle\":"
             << _vehicle << ",\"sim_time_us\":" << SimTimeUs(_frame.msg)
             << ",\"frame_seq\":" << sequence
             << ",\"width\":" << width << ",\"height\":" << height
             << ",\"source_pixel_format\":\""
             << gz::msgs::PixelFormatType_Name(_frame.msg.pixel_format_type())
             << "\",\"source_bytes\":" << _frame.msg.data().size()
             << ",\"frame_bytes\":" << ppm.size()
             << ",\"path\":\"camera_" << _vehicle << ".ppm\"}\n";
    if (timing)
      event.jsonBeginUs = ImageTimingLog::NowUs();
    const bool json_written =
        AtomicWrite(base.string() + ".json", metadata.str(), std::ios::out);
    if (timing)
      event.jsonEndUs = ImageTimingLog::NowUs();
    if (json_written)
    {
      ++completed_;
      log(sequence, 1, "ok");
      return;
    }
    Fail(FailReason::kJsonWrite);
    log(sequence, 0, "json_write_fail");
  }

  /**
   * @brief 去除行填充和 alpha，并把 RGB/BGR 图像统一为连续 RGB 字节。
   * @param _msg RGB、BGR、RGBA 或 BGRA 的 8 位图像。
   * @param _rgb 输出 width×height×3 字节，不包含 PPM 文件头。
   * @return 尺寸、格式和缓冲区完整性检查通过时为 true。
   */
  private: static bool ConvertToPpm(const gz::msgs::Image &_msg,
                                    std::vector<uint8_t> &_rgb)
  {
    const auto width = _msg.width();
    const auto height = _msg.height();
    if (width == 0 || height == 0 || width > 12000 || height > 12000)
      return false;
    const auto format = _msg.pixel_format_type();
    size_t bytesPerPixel = 0;
    if (format == gz::msgs::RGB_INT8 || format == gz::msgs::BGR_INT8)
      bytesPerPixel = 3;
    else if (format == gz::msgs::RGBA_INT8 || format == gz::msgs::BGRA_INT8)
      bytesPerPixel = 4;
    else
      return false;
    const auto stride = _msg.step() != 0 ? _msg.step() : width * bytesPerPixel;
    if (stride < width * bytesPerPixel ||
        static_cast<size_t>(height - 1) * stride + width * bytesPerPixel >
            _msg.data().size())
      return false;
    _rgb.resize(static_cast<size_t>(width) * height * 3U);
    for (uint32_t y = 0; y < height; ++y)
    {
      const auto *source = reinterpret_cast<const uint8_t *>(
          _msg.data().data() + static_cast<size_t>(y) * stride);
      for (uint32_t x = 0; x < width; ++x)
      {
        const auto sourceIndex = static_cast<size_t>(x) * bytesPerPixel;
        const auto destinationIndex = (static_cast<size_t>(y) * width + x) * 3U;
        const bool bgr = format == gz::msgs::BGR_INT8 || format == gz::msgs::BGRA_INT8;
        _rgb[destinationIndex + 0] = source[sourceIndex + (bgr ? 2 : 0)];
        _rgb[destinationIndex + 1] = source[sourceIndex + 1];
        _rgb[destinationIndex + 2] = source[sourceIndex + (bgr ? 0 : 2)];
      }
    }
    return true;
  }

  /**
   * @brief 完整写入同目录临时文件，再重命名替换文本目标。
   * @param _target 输出文件；本通道按车辆串行处理，同一目标不会被并发写入。
   * @param _data 完整文件内容。
   * @param _mode 流打开模式，内部追加 trunc。
   * @return 写入、刷新、关闭状态检查和重命名均成功时为 true。
   */
  private: static bool AtomicWrite(const std::filesystem::path &_target,
                                   const std::string &_data,
                                   std::ios::openmode _mode)
  {
    const auto temporary = _target.string() + ".tmp";
    std::ofstream file(temporary, _mode | std::ios::trunc);
    if (!file)
      return false;
    file.write(_data.data(), static_cast<std::streamsize>(_data.size()));
    file.flush();
    if (!file)
      return false;
    file.close();
    // close() 也可能暴露延迟写入错误，刷新成功不足以判定文件完整。
    if (!file)
      return false;
    std::error_code error;
    std::filesystem::rename(temporary, _target, error);
    if (error)
    {
      std::error_code ignored;
      std::filesystem::remove(temporary, ignored);
      return false;
    }
    return true;
  }

  /**
   * @brief 以二进制模式写临时文件并重命名替换目标，避免读到半帧。
   * @param _target 输出文件；本通道按车辆串行处理，同一目标不会被并发写入。
   * @param _data 完整二进制内容。
   * @return 写入、刷新、关闭状态检查和重命名均成功时为 true。
   */
  private: static bool AtomicWrite(const std::filesystem::path &_target,
                                   const std::vector<uint8_t> &_data)
  {
    const auto temporary = _target.string() + ".tmp";
    std::ofstream file(temporary, std::ios::binary | std::ios::trunc);
    if (!file)
      return false;
    file.write(reinterpret_cast<const char *>(_data.data()),
               static_cast<std::streamsize>(_data.size()));
    file.flush();
    if (!file)
      return false;
    file.close();
    // close() 也可能暴露延迟写入错误，刷新成功不足以判定文件完整。
    if (!file)
      return false;
    std::error_code error;
    std::filesystem::rename(temporary, _target, error);
    if (error)
    {
      std::error_code ignored;
      std::filesystem::remove(temporary, ignored);
      return false;
    }
    return true;
  }

  private: int vehicleCount_;
  private: std::string runtimeDir_;
  private: std::shared_ptr<ImageTimingLog> timing_;
  private: std::unique_ptr<std::atomic<uint64_t>[]> sequence_;
  private: std::vector<std::optional<Frame>> pending_;
  private: std::vector<uint64_t> replaced_;
  private: std::mutex mutex_;
  private: std::condition_variable waiting_;
  private: std::once_flag stopOnce_;
  private: std::thread worker_;
  // 停止标志同时被回调和工作线程读取，用原子量支持无锁快路径。
  private: std::atomic<bool> stopping_{false};
  private: int nextVehicle_{0};
  // started = completed + failed；failed 按固定原因桶计数，异常路径同样只做自增。
  private: std::atomic<uint64_t> started_{0};
  private: std::atomic<uint64_t> completed_{0};
  private: std::atomic<uint64_t> failed_{0};
  private: std::array<uint64_t, static_cast<size_t>(FailReason::kCount)> failedReasons_{};
  private: bool exceptionReported_{false};
  private: std::atomic<uint64_t> replaced_total_{0};
  private: std::atomic<uint64_t> dropped_at_stop_{0};
  private: std::atomic<uint64_t> rejected_{0};
};

/**
 * @brief 持有图像订阅、UDP 套接字和各机相机发布状态。
 * @note 深度回调在本线程处理并发送 UDP；彩色图像只交给 CameraPipeline，
 *       由单工作线程转换并写盘。深度回调仍直接使用本对象成员。
 */
class SensorGateway final
{
  public: SensorGateway() = default;
  public: ~SensorGateway()
  {
    // 先停止相机工作线程：停止后到达的回调只持有 CameraPipeline 的 shared_ptr。
    if (cameraPipeline_)
      cameraPipeline_->Stop();
    if (socketFd_ >= 0)
      ::close(socketFd_);
  }

  /**
   * @brief 解析参数、建立 UDP 套接字并订阅每机三个深度话题和一个彩色话题。
   * @param _argc 参数数量，包含程序名。
   * @param _argv 参数数组；话题模板中的 {i}/{s} 分别为车辆/传感器编号。
   * @return 初始化完成返回 true；帮助请求、参数检查或资源创建失败返回 false。
   * @note 数值转换异常向调用方传播；每机 UDP 目标端口为 base + vehicle。
   */
  public: bool Configure(int _argc, char **_argv)
  {
    for (int i = 1; i < _argc; ++i)
    {
      const std::string argument = _argv[i];
      auto requireValue = [&](const char *, std::string &_target) -> bool
      {
        if (i + 1 >= _argc)
        {
          std::cerr << argument << " requires a value\n";
          return false;
        }
        _target = _argv[++i];
        return true;
      };
      if (argument == "--help")
      {
        PrintUsage();
        return false;
      }
      if (argument == "--runtime-dir")
      {
        if (!requireValue("--runtime-dir", runtimeDir_)) return false;
      }
      else if (argument == "--tof-topic")
      {
        if (!requireValue("--tof-topic", tofTopicTemplate_)) return false;
      }
      else if (argument == "--camera-topic")
      {
        if (!requireValue("--camera-topic", cameraTopicTemplate_)) return false;
      }
      else if (argument == "--udp-host")
      {
        if (!requireValue("--udp-host", udpHost_)) return false;
      }
      else if (argument == "--vehicle-count")
      {
        std::string value;
        if (!requireValue("--vehicle-count", value)) return false;
        vehicleCount_ = std::stoi(value);
      }
      else if (argument == "--udp-base-port")
      {
        std::string value;
        if (!requireValue("--udp-base-port", value)) return false;
        udpBasePort_ = std::stoi(value);
      }
      else if (argument == "--tof-noise-std-m")
      {
        std::string value;
        if (!requireValue("--tof-noise-std-m", value)) return false;
        tofNoiseStdM_ = std::stod(value);
      }
      else if (argument == "--tof-invalid-probability")
      {
        std::string value;
        if (!requireValue("--tof-invalid-probability", value)) return false;
        tofInvalidProbability_ = std::stod(value);
      }
      else if (argument == "--tof-mixed-pixel-probability")
      {
        std::string value;
        if (!requireValue("--tof-mixed-pixel-probability", value)) return false;
        tofMixedPixelProbability_ = std::stod(value);
      }
      else if (argument == "--tof-mixed-pixel-threshold-m")
      {
        std::string value;
        if (!requireValue("--tof-mixed-pixel-threshold-m", value)) return false;
        tofMixedPixelThresholdM_ = std::stod(value);
      }
      else if (argument == "--tof-range-sigma-per-m")
      {
        std::string value;
        if (!requireValue("--tof-range-sigma-per-m", value)) return false;
        tofRangeSigmaPerM_ = std::stod(value);
      }
      else if (argument == "--tof-bias-bound-m")
      {
        std::string value;
        if (!requireValue("--tof-bias-bound-m", value)) return false;
        tofBiasBoundM_ = std::stod(value);
      }
      else if (argument == "--tof-scale-bound")
      {
        std::string value;
        if (!requireValue("--tof-scale-bound", value)) return false;
        tofScaleBound_ = std::stod(value);
      }
      else if (argument == "--tof-frame-bias-std-m")
      {
        std::string value;
        if (!requireValue("--tof-frame-bias-std-m", value)) return false;
        tofFrameBiasStdM_ = std::stod(value);
      }
      else if (argument == "--tof-research-schema")
      {
        researchSchema_ = true;
      }
      else if (argument == "--seed")
      {
        std::string value;
        if (!requireValue("--seed", value)) return false;
        seed_ = std::stoull(value, nullptr, 0);
      }
      else
      {
        std::cerr << "unknown argument: " << argument << '\n';
        PrintUsage();
        return false;
      }
    }

    if (vehicleCount_ < 1 || udpBasePort_ < 1 ||
        udpBasePort_ + vehicleCount_ > 65536)
    {
      std::cerr << "vehicle count or UDP port is outside the supported range\n";
      return false;
    }
    // 命令行参数组装成共享剖面；缺省值等于本程序原有参数，不改变默认行为。
    profile_ = drone_sim::research::TofNoiseProfile{
        tofNoiseStdM_, tofRangeSigmaPerM_, tofBiasBoundM_, tofScaleBound_,
        tofFrameBiasStdM_, tofInvalidProbability_};
    // 研究模式与离线消融实验共用同一量程与边缘策略；未开启时保持限幅与边缘失效。
    rangePolicy_ = researchSchema_ ? drone_sim::research::TofRangePolicy::kMarkInvalid
                                   : drone_sim::research::TofRangePolicy::kClamp;
    edgePolicy_ = drone_sim::research::TofEdgePolicy{
        !researchSchema_, tofMixedPixelProbability_, tofMixedPixelThresholdM_};
    if (!drone_sim::research::TofProfileIsValid(profile_) ||
        !std::isfinite(tofMixedPixelProbability_) || tofMixedPixelProbability_ < 0.0 ||
        tofMixedPixelProbability_ > 1.0 || !std::isfinite(tofMixedPixelThresholdM_) ||
        tofMixedPixelThresholdM_ < 0.0)
    {
      std::cerr << "ToF noise and probability values are invalid\n";
      return false;
    }

    socketFd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (socketFd_ < 0)
    {
      std::perror("sensor_gateway: socket");
      return false;
    }

    // 图像时序日志独占创建；诊断序号和计数器由日志对象持有，默认关闭时不分配。
    timing_ = std::make_shared<ImageTimingLog>(vehicleCount_);
    // 相机发布通道：每车一个最新槽位，单工作线程转换与写盘。
    cameraPipeline_ = std::make_shared<CameraPipeline>(vehicleCount_, runtimeDir_, timing_);
    for (int vehicle = 0; vehicle < vehicleCount_; ++vehicle)
    {
      for (int sensor = 0; sensor < 3; ++sensor)
      {
        const auto topic = ReplaceAll(
            ReplaceAll(tofTopicTemplate_, "{i}", std::to_string(vehicle)),
            "{s}", std::to_string(sensor));
        const bool subscribed = node_.Subscribe<gz::msgs::Image>(
            topic,
            [this, vehicle, sensor, timing = timing_](const gz::msgs::Image &_msg)
            {
              OnDepth(vehicle, sensor, _msg, timing);
            });
        if (!subscribed)
        {
          std::cerr << "sensor_gateway: failed to subscribe to " << topic << '\n';
          return false;
        }
      }

      const auto cameraTopic = ReplaceAll(
          cameraTopicTemplate_, "{i}", std::to_string(vehicle));
      const bool subscribed = node_.Subscribe<gz::msgs::Image>(
          cameraTopic,
          [pipeline = cameraPipeline_, vehicle](const gz::msgs::Image &_msg)
          {
            pipeline->Submit(vehicle, _msg);
          });
      if (!subscribed)
      {
        std::cerr << "sensor_gateway: failed to subscribe to " << cameraTopic << '\n';
        return false;
      }
    }

    std::error_code error;
    std::filesystem::create_directories(runtimeDir_, error);
    if (error)
    {
      std::cerr << "sensor_gateway: cannot create runtime directory "
                << runtimeDir_ << ": " << error.message() << '\n';
      return false;
    }

    std::cerr << "sensor_gateway: subscribed to " << vehicleCount_
              << " vehicles; runtime output is " << runtimeDir_ << '\n';
    return true;
  }

  private: static void PrintUsage()
  {
    std::cout
        << "sensor_gateway [options]\n"
        << "  --runtime-dir PATH\n"
        << "  --tof-topic TEMPLATE   default /simulation/vehicle_{i}/tof_{s}/depth_image\n"
        << "  --camera-topic TEMPLATE default /simulation/vehicle_{i}/camera/image\n"
        << "  --udp-host IPv4        default 127.0.0.1\n"
        << "  --udp-base-port N      default 16000\n"
        << "  --tof-noise-std-m M    default 0.003\n"
        << "  --tof-invalid-probability P default 0.03\n"
        << "  --tof-mixed-pixel-probability P default 0.05\n"
        << "  --tof-mixed-pixel-threshold-m M default 0.10\n"
        << "  --tof-range-sigma-per-m M default 0.0\n"
        << "  --tof-bias-bound-m M   default 0.0\n"
        << "  --tof-scale-bound S    default 0.0\n"
        << "  --tof-frame-bias-std-m M default 0.0\n"
        << "  --tof-research-schema   mark out-of-range pixels invalid, disable edge drop\n"
        << "  --seed N                default 0x544f465f53494d\n";
  }

  /**
   * @brief 将一条 JSON 观测作为一个 UDP 数据报发送到指定车辆。
   * @param _vehicle 已配置的车辆编号。
   * @param _json 完整报文文本。
   * @param _sendto_errno 可选；仅 sendto 结果异常时写入 errno，其余失败写 0。
   * @return sendto 接受全部字节时为 true；不表示接收方已处理。
   */
  private: bool Send(int _vehicle, const std::string &_json, int *_sendto_errno = nullptr)
  {
    if (_sendto_errno)
      *_sendto_errno = 0;
    if (socketFd_ < 0)
      return false;
    sockaddr_in destination{};
    destination.sin_family = AF_INET;
    destination.sin_port = htons(static_cast<uint16_t>(udpBasePort_ + _vehicle));
    if (::inet_pton(AF_INET, udpHost_.c_str(), &destination.sin_addr) != 1)
      return false;
    errno = 0;
    const auto result = ::sendto(socketFd_, _json.data(), _json.size(), 0,
        reinterpret_cast<const sockaddr *>(&destination), sizeof(destination));
    if (result == static_cast<ssize_t>(_json.size()))
      return true;
    if (_sendto_errno)
      *_sendto_errno = errno;
    return false;
  }

  /**
   * @brief 按图像行跨度读取并校验一个轴向深度像素。
   * @param _msg R_FLOAT32 米制或 L_INT16 毫米制图像。
   * @param _x 列号，从 0 开始。
   * @param _y 行号，从 0 开始。
   * @param _depthM 输出深度，单位 m；仅返回 true 时可作为有效测量使用。
   * @return 格式、字节范围和有限量程检查全部通过时为 true。
   */
  private: bool ReadDepth(const gz::msgs::Image &_msg, uint32_t _x, uint32_t _y,
                          double &_depthM) const
  {
    if (_x >= _msg.width() || _y >= _msg.height())
      return false;
    const auto format = _msg.pixel_format_type();
    size_t bytesPerPixel = 0;
    switch (format)
    {
      case gz::msgs::R_FLOAT32: bytesPerPixel = sizeof(float); break;
      case gz::msgs::L_INT16: bytesPerPixel = sizeof(uint16_t); break;
      default: return false;
    }
    const auto stride = _msg.step() != 0 ? _msg.step() : _msg.width() * bytesPerPixel;
    const auto offset = static_cast<size_t>(_y) * stride +
                        static_cast<size_t>(_x) * bytesPerPixel;
    if (offset + bytesPerPixel > _msg.data().size())
      return false;
    if (format == gz::msgs::R_FLOAT32)
    {
      float value = 0.0F;
      std::memcpy(&value, _msg.data().data() + offset, sizeof(value));
      _depthM = static_cast<double>(value);
    }
    else
    {
      uint16_t value = 0;
      std::memcpy(&value, _msg.data().data() + offset, sizeof(value));
      _depthM = static_cast<double>(value) * 0.001;
    }
    return FiniteInRange(_depthM, tofMinM_, tofMaxM_);
  }

  /**
   * @brief 将 8×8 深度图加入测量噪声和失效模型，再发送行优先 ToF 报文。
   * @param _vehicle 车辆编号。
   * @param _sensor 三向 ToF 编号 0..2。
   * @param _msg transport 提供的原始深度图；非 8×8 图像直接忽略。
   * @param _timing 订阅时捕获的图像时序日志；回调生命周期内保持有效。
   * @note distance_m 为轴向深度；无效像素输出 0，消费者须同时检查 valid 掩码。
   */
  private: void OnDepth(int _vehicle, int _sensor, const gz::msgs::Image &_msg,
                        const std::shared_ptr<ImageTimingLog> &_timing)
  {
    // 诊断默认关闭；关闭时不取序号、不读时钟，回调行为与原来一致。
    const bool timing = _timing && _timing->enabled();
    const uint64_t entry_us = timing ? ImageTimingLog::NowUs() : 0;
    const uint64_t header_sim_us = timing
        ? static_cast<uint64_t>(std::max<int64_t>(0, SimTimeUs(_msg))) : 0;
    const uint64_t callback_seq = timing ? _timing->NextTofSequence(_vehicle, _sensor) : 0;
    const uint64_t thread_id = timing ? ImageTimingLog::ThreadId() : 0;

    if (_msg.width() != 8 || _msg.height() != 8)
    {
      if (timing)
        _timing->Depth(_vehicle, _sensor, header_sim_us, callback_seq, thread_id,
                       entry_us, 0, 0, 0, 0, "not_8x8");
      return;
    }

    // 1. 先保存原始深度和有效性，边缘判定始终使用未加噪的邻域。
    const auto simUs = SimTimeUs(_msg);
    std::array<double, drone_sim::research::kTofPixelCount> depth{};
    std::array<bool, drone_sim::research::kTofPixelCount> sourceValid{};
    for (int y = 0; y < 8; ++y)
    {
      for (int x = 0; x < 8; ++x)
      {
        const auto index = y * 8 + x;
        sourceValid[index] = ReadDepth(_msg, x, y, depth[index]);
      }
    }

    // 2. 共享误差模型按 (种子, 车辆, 传感器, 帧时间, 像素) 派生随机量，
    //    回调先后顺序不影响同帧结果；量程外像素按 rangePolicy_ 处理。
    const auto frame = drone_sim::research::ApplyTofFrame(
        profile_, edgePolicy_, seed_, _vehicle, _sensor, simUs, depth, sourceValid,
        tofMinM_, tofMaxM_, rangePolicy_);
    const uint64_t converted_us = timing ? ImageTimingLog::NowUs() : 0;

    std::ostringstream json;
    json << std::setprecision(9)
         << "{\"schema\":1,\"kind\":\"tof\",\"vehicle\":" << _vehicle
         << ",\"sensor\":" << _sensor
         << ",\"sim_time_us\":" << SimTimeUs(_msg) << ",\"distance_m\":[";
    for (int index = 0; index < drone_sim::research::kTofPixelCount; ++index)
    {
      if (index != 0)
        json << ',';
      json << frame.distance_m[index];
    }
    json << "],\"valid\":[";
    for (int index = 0; index < drone_sim::research::kTofPixelCount; ++index)
    {
      if (index != 0)
        json << ',';
      json << (frame.valid[index] ? "true" : "false");
    }
    json << "]}\n";
    const uint64_t send_begin_us = timing ? ImageTimingLog::NowUs() : 0;
    int send_errno = 0;
    const bool sent = Send(_vehicle, json.str(), &send_errno);
    if (timing)
    {
      const uint64_t send_end_us = ImageTimingLog::NowUs();
      char reason[48];
      if (sent)
        std::snprintf(reason, sizeof(reason), "ok");
      else if (send_errno)
        std::snprintf(reason, sizeof(reason), "send_fail_errno=%d", send_errno);
      else
        std::snprintf(reason, sizeof(reason), "send_fail");
      _timing->Depth(_vehicle, _sensor, header_sim_us, callback_seq, thread_id,
                     entry_us, converted_us, send_begin_us, send_end_us,
                     sent ? 1 : 0, reason);
    }
  }

  // 声明顺序决定析构顺序（逆序）：transport 节点先销毁，随后相机通道停止工作线程，
  // 诊断日志最后关闭。相机回调另持 CameraPipeline 的 shared_ptr，不访问本对象。
  private: std::shared_ptr<ImageTimingLog> timing_;
  private: std::shared_ptr<CameraPipeline> cameraPipeline_;
  private: gz::transport::Node node_;
  private: int socketFd_{-1};
  private: std::string runtimeDir_{"simulation/runtime"};
  private: std::string tofTopicTemplate_{"/simulation/vehicle_{i}/tof_{s}/depth_image"};
  private: std::string cameraTopicTemplate_{"/simulation/vehicle_{i}/camera/image"};
  private: std::string udpHost_{"127.0.0.1"};
  private: int vehicleCount_{4};
  private: int udpBasePort_{16000};
  // ToF 有效深度下限/上限与噪声标准差使用 m；失效概率无单位。
  private: double tofMinM_{kDefaultTofMinM};
  private: double tofMaxM_{kDefaultTofMaxM};
  // 缺省值直接引用共享误差模型常量，保证默认参数只有一处定义。
  private: double tofNoiseStdM_{drone_sim::research::kDefaultTofNoiseStdM};
  private: double tofInvalidProbability_{drone_sim::research::kDefaultTofDropProbability};
  private: double tofMixedPixelProbability_{
      drone_sim::research::kDefaultTofMixedPixelProbability};
  // 四邻域边缘深度差门限，单位 m。
  private: double tofMixedPixelThresholdM_{
      drone_sim::research::kDefaultTofMixedPixelThresholdM};
  // 共享剖面的新增项；未显式传参时保持原有的纯白噪声行为。
  private: double tofRangeSigmaPerM_{0.0};
  private: double tofBiasBoundM_{0.0};
  private: double tofScaleBound_{0.0};
  private: double tofFrameBiasStdM_{0.0};
  private: drone_sim::research::TofNoiseProfile profile_;
  private: drone_sim::research::TofEdgePolicy edgePolicy_;
  // 量程外处理方式与边缘策略由研究模式选择；缺省与改造前的 gateway 行为一致。
  private: drone_sim::research::TofRangePolicy rangePolicy_{
      drone_sim::research::TofRangePolicy::kClamp};
  private: bool researchSchema_{false};
  private: uint64_t seed_{0x544f465f53494dULL};
};

}  // namespace

/**
 * @brief 配置图像网关并保持进程存活，消息处理由 transport 回调驱动。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 配置失败返回 2；成功后持续等待外部进程管理器结束进程。
 */
int main(int argc, char **argv)
{
  SensorGateway gateway;
  if (!gateway.Configure(argc, argv))
    return 2;
  while (true)
    std::this_thread::sleep_for(std::chrono::hours(24));
}
