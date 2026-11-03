#include "companion/vision_worker.hpp"
#ifdef COMPANION_WITH_CVI_NPU
#include "companion/npu_vision.hpp"
#endif
#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#ifdef __linux__
#include <sys/resource.h>
#endif

namespace companion {
namespace {
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
struct Completed {
  VisionResult result;
  std::array<double, 3> milliseconds{{-1, -1, -1}};
  std::array<bool, 3> accepted{};
  double compute_ms{0};
};
Completed process(const VisionRequest& request) {
  Completed done;
  const auto start = Clock::now();
  auto& out = done.result;
  out.stamp = request.stamp; out.sequence = request.sequence;
  try {
    auto image = request.image;
    if (!image) {
      auto loaded = readPpm(request.image_path);
      if (loaded) image = std::make_shared<const PpmImage>(std::move(*loaded));
    }
    if (!image || (request.verify_metadata &&
        (image->sim_time_us != request.stamp || image->frame_seq != request.sequence))) {
      out.error = "camera_frame_mismatch";
    } else {
      out.frame_valid = true;
      const auto measure = [&](int stage, auto&& call) {
        const auto begin = Clock::now(); done.accepted[stage] = call();
        done.milliseconds[stage] = elapsed(begin);
      };
      std::optional<ArmorColorMasks> masks;
      if (request.pixel) measure(0, [&] {
#ifdef COMPANION_WITH_OPENCV
        if(request.pnp){
          masks=classifyArmorPixels(*image,request.detection);
          out.pixel=detectArmorStrips(*image,request.camera,request.detection,std::move(masks->strips));
        }else
#endif
        out.pixel = detectArmorStrips(*image, request.camera, request.detection);
        return out.pixel.valid;
      });
      if (request.pnp) measure(1, [&] {
#ifdef COMPANION_WITH_OPENCV
        out.pnp = masks?detectRmArmor(*image,request.camera,request.strip_height_m,request.bottom_separation_m,std::move(masks->pnp)):
            detectRmArmor(*image,request.camera,request.strip_height_m,request.bottom_separation_m);
        if (out.pnp.valid && request.pose_valid) {
          const auto projection=cameraPointProjection(out.pnp.position_camera_m,request.exposure_pose,request.camera_forward_m);
          const auto covariance=projection?worldObservationCovariance(projection->pose_jacobian,
              request.exposure_covariance,request.pnp_variance_m2):std::nullopt;
          if(projection&&covariance){
            out.world=projection->position;out.world_covariance=*covariance;out.world_valid=true;
          }else out.error="invalid_pnp_world_uncertainty";
        }
        return out.pnp.valid;
#else
        throw std::runtime_error("OpenCV armor detection unavailable");
        return false;
#endif
      });
      if (request.guide_mode == GuideMode::Always ||
          (request.guide_mode == GuideMode::Fallback && !out.world_valid)) measure(2, [&] {
        out.green_ran = true;
        const auto& guide_image = request.guide_image ? *request.guide_image : *image;
        out.guide = detectGreenGuide(guide_image, request.guide_x_px, request.guide_y_px, request.guide_radius_px);
        const auto projection = request.pose_valid ? guideArmorProjection(out.guide, request.camera,
            request.exposure_pose, request.camera_forward_m, request.guide_center.x(), request.guide_offset) : std::nullopt;
        const auto covariance=projection?worldObservationCovariance(projection->pose_jacobian,
            request.exposure_covariance,request.guide_variance_m2):std::nullopt;
        const bool accepted = projection && covariance && std::abs(projection->position.y() - request.guide_center.y()) <= request.guide_y_gate_m &&
            std::abs(projection->position.z() - request.guide_center.z() - request.guide_offset.z()) < request.guide_z_gate_m;
        if (accepted && !out.world_valid) {
          out.world = projection->position; out.world_covariance=*covariance;out.world_valid = true; out.green = true;
        }
        if(projection&&!covariance)out.error="invalid_guide_world_uncertainty";
        return accepted;
      });
    }
  } catch (const std::exception& e) { out.error = e.what(); }
  // CPU 路径保持相机对齐假设下的原有算术，供下游按机体系使用同一参考点。
  out.pnp_body_m = Eigen::Vector3d(out.pnp.position_camera_m.z() + request.camera_forward_m,
      -out.pnp.position_camera_m.x(), -out.pnp.position_camera_m.y());
  done.compute_ms = elapsed(start);
  done.result.compute_ms = done.compute_ms;
  return done;
}
#ifdef COMPANION_WITH_CVI_NPU
// NPU 常驻上下文：模型在构造线程加载，detect 只在 worker 线程串行调用。
struct NpuContext {
  NpuVisionConfig config;
  drone_sim::research::NpuArmorDetector detector;
  explicit NpuContext(NpuVisionConfig value)
      : config(std::move(value)), detector(config.model_path, config.library_path) {}
};
struct NpuPrepared {
  std::shared_ptr<const PpmImage> image;
  Completed done;
  bool can_infer{false};
};
// 直接构造也要先校验配置，且必须早于加载模型与启动线程。
NpuVisionConfig ValidatedConfig(NpuVisionConfig config) {
  validateNpuVisionConfig(config);
  return config;
}
// 过程相机必须与 NPU 标定一致；否则同一像素无法给出该标定下的位置。
bool NpuCameraMatches(const CameraConfig& camera, const NpuVisionConfig& config) {
  return camera.width == config.width && camera.height == config.height &&
      camera.fx_px == config.fx_px && camera.fy_px == config.fy_px &&
      camera.cx_px == config.cx_px && camera.cy_px == config.cy_px;
}
// NN 只给出二维框与置信度：不提供灯条统计，也不给出深度，因此 range_valid 恒为 false。
ArmorObservation npuObservation(const drone_sim::research::ArmorDetection& detection) {
  ArmorObservation observation;
  observation.valid = true;
  observation.centroid_x_px = detection.left + (detection.width - 1) * 0.5;
  observation.centroid_y_px = detection.top + (detection.height - 1) * 0.5;
  observation.confidence = detection.score;
  observation.range_valid = false;
  observation.rejection_reason = "npu_detection_no_range";
  return observation;
}
NpuPrepared prepareNpu(const VisionRequest& request, const NpuContext& context) {
  NpuPrepared prepared;
  auto& out = prepared.done.result;
  out.stamp = request.stamp; out.sequence = request.sequence; out.npu = true;
  auto image = request.image;
  if (!image) {
    auto loaded = readPpm(request.image_path);
    if (loaded) image = std::make_shared<const PpmImage>(std::move(*loaded));
  }
  if (!image || (request.verify_metadata &&
      (image->sim_time_us != request.stamp || image->frame_seq != request.sequence))) {
    out.error = "camera_frame_mismatch";
    return prepared;
  }
  out.frame_valid = true;
  if (request.guide_mode != GuideMode::Disabled) {
    out.error = "guide_unsupported_in_npu_mode";
  } else if (!NpuCameraMatches(request.camera, context.config)) {
    out.error = "npu_camera_calibration_mismatch";
  } else if (image->width != context.config.width || image->height != context.config.height) {
    out.error = "npu_image_geometry_mismatch";
  } else {
    prepared.image = std::move(image);
    prepared.can_infer = true;
  }
  return prepared;
}
void applyNpuFrame(const VisionRequest& request, const NpuContext& context,
                   drone_sim::research::NpuArmorFrameResult&& frame, Completed& done) {
  auto& out = done.result;
  out.npu_stage_ms = frame.stage_ms;
  out.npu_detections = static_cast<int>(frame.decoded.detections.size());
  if (!frame.decoded.ok) {
    out.error = frame.decoded.error;
    return;
  }
  if (!frame.decoded.detections.empty())
    out.pixel = npuObservation(frame.decoded.detections.front());
  const auto select_begin = Clock::now();
  const auto pose = selectNpuArmorPose(frame.decoded.detections, context.config);
  out.npu_pnp_ms = elapsed(select_begin);
  out.npu_class_id = pose.selected_class_id;
  out.npu_color_id = pose.selected_color_id;
  out.npu_size = pose.selected_size;
  out.npu_score = pose.selected_score;
  // 唯一关联要求该帧 anchor 类别只有一个候选，且被选中的就是它；其它类别不影响判定。
  if (context.config.anchor_class_id >= 0) {
    const auto anchor = std::count_if(
        frame.decoded.detections.begin(), frame.decoded.detections.end(),
        [&](const drone_sim::research::ArmorDetection& detection) {
          return detection.class_id == context.config.anchor_class_id;
        });
    out.npu_anchor_unique =
        anchor == 1 && pose.selected_class_id == context.config.anchor_class_id;
  }
  if (!pose.pnp_valid) return;
  out.pnp = pose.pnp;
  out.pnp_body_m = pose.position_body_m;
  if (request.pose_valid) {
    const auto world_begin = Clock::now();
    const auto projection = npuArmorWorldProjection(
        pose.pnp.position_camera_m, context.config, request.exposure_pose);
    const auto covariance = projection ? worldObservationCovariance(
        projection->pose_jacobian, request.exposure_covariance,
        context.config.position_variance_m2) : std::nullopt;
    out.npu_world_ms = elapsed(world_begin);
    if (projection && covariance) {
      out.world = projection->position;
      out.world_covariance = *covariance;
      out.world_valid = true;
    } else {
      out.error = "invalid_pnp_world_uncertainty";
    }
  }
}
Completed processNpu(const VisionRequest& request, NpuContext& context) {
  const auto start = Clock::now();
  Completed done;
  try {
    auto prepared = prepareNpu(request, context);
    done = std::move(prepared.done);
    if (prepared.can_infer) {
      const drone_sim::research::ArmorImage view{
          prepared.image->rgb.data(), prepared.image->width, prepared.image->height};
      applyNpuFrame(request, context,
                    context.detector.detect(view, prepared.image->rgb.size(), context.config.decode),
                    done);
    }
  } catch (const std::exception& error) {
    done.result.stamp = request.stamp;
    done.result.sequence = request.sequence;
    done.result.npu = true;
    done.result.error = error.what();
  } catch (...) {
    done.result.stamp = request.stamp;
    done.result.sequence = request.sequence;
    done.result.npu = true;
    done.result.error = "npu processing failed";
  }
  done.compute_ms = elapsed(start);
  done.result.compute_ms = done.compute_ms;
  return done;
}
#endif
}

struct VisionWorker::Impl {
  mutable std::mutex mutex;
  mutable std::mutex statistics_mutex;
  std::condition_variable wake;
  std::optional<VisionRequest> pending;
  std::optional<VisionResult> result;
  VisionWorkerStats stats;
  bool stopping{false}, asynchronous, record_timings;
  std::thread thread;
#ifdef COMPANION_WITH_CVI_NPU
  std::unique_ptr<NpuContext> npu;
  struct NpuSlot {
    std::unique_ptr<NpuContext> context;
    bool busy{false};
    explicit NpuSlot(const NpuVisionConfig& config)
        : context(std::make_unique<NpuContext>(config)) {}
  };
  struct NpuJob {
    int slot_index{-1};
    VisionRequest request;
    Clock::time_point started;
    std::unique_ptr<drone_sim::research::NpuArmorInferenceStart> inference;
    Completed done;
  };
  int pipeline_slots{1};
  bool defer_decode_until_next_forward{false};
  std::array<std::unique_ptr<NpuSlot>, 2> npu_slots;
  std::deque<std::unique_ptr<NpuJob>> npu_ready;
  std::mutex pipeline_mutex;
  std::condition_variable pipeline_wake, decode_wake;
  bool pipeline_stopping{false};
#ifdef COMPANION_DEFER_TEST_HOOKS
  std::atomic<bool> decode_permit{true};
#else
  bool decode_permit{true};
#endif
  std::atomic<bool> decode_active{false};
  std::thread infer_thread, decode_thread;
#endif
  explicit Impl(bool async, bool record) : asynchronous(async), record_timings(record) {
    if (async) thread = std::thread([this] { run(); });
  }
#ifdef COMPANION_WITH_CVI_NPU
  Impl(NpuVisionConfig config, bool record)
      : asynchronous(true), record_timings(record), pipeline_slots(config.pipeline_slots),
        defer_decode_until_next_forward(config.defer_decode_until_next_forward) {
    if (pipeline_slots == 1) {
      npu = std::make_unique<NpuContext>(std::move(config));
      thread = std::thread([this] { run(); });
    } else {
      for (auto& slot : npu_slots) slot = std::make_unique<NpuSlot>(config);
      StartPipelineThreads();
    }
  }
#endif
  ~Impl() { stop(); }
  void publish(Completed done) {
    std::optional<VisionResult> previous;
    {
      std::lock_guard<std::mutex> statistics_lock(statistics_mutex);
      ++stats.completed;
      stats.failed += !done.result.error.empty();
      stats.last_compute_ms = done.compute_ms;
      stats.max_compute_ms = std::max(stats.max_compute_ms, done.compute_ms);
      for (int stage = 0; stage < 3; ++stage) if (done.milliseconds[stage] >= 0) {
        if(record_timings)stats.stages[stage].milliseconds.push_back(done.milliseconds[stage]);
        done.accepted[stage] ? ++stats.stages[stage].accepted : ++stats.stages[stage].rejected;
      }
      std::lock_guard<std::mutex> lock(mutex);
      if (result) ++stats.result_replaced;
      previous = std::move(result);
      result = std::move(done.result);
    }
  }
  void stop() {
#ifdef COMPANION_WITH_CVI_NPU
    if (pipeline_slots == 2) {
      stopPipeline();
      return;
    }
#endif
    if (!asynchronous) return;
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopping = true;
    }
    wake.notify_all();
    if (thread.joinable()) thread.join();
  }
  void run() {
#ifdef __linux__
    if (setpriority(PRIO_PROCESS, 0, 5) == 0) {
      std::lock_guard<std::mutex> lock(statistics_mutex);
      stats.worker_nice = 5;
    }
#endif
    for (;;) {
      std::optional<VisionRequest> job;
      {
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait(lock, [&] { return stopping || pending.has_value(); });
        if (stopping) return;
        job = std::move(pending); pending.reset();
      }
#ifdef COMPANION_WITH_CVI_NPU
    if (npu) {
      // 单槽没有独立的 slot 队列，但取到 NPU 任务时同样占用一个处理位置。
      std::lock_guard<std::mutex> lock(statistics_mutex);
      stats.max_inflight = std::max<uint64_t>(stats.max_inflight, 1);
    }
      auto done = npu ? processNpu(*job, *npu) : process(*job);
#else
      auto done = process(*job);
#endif
      publish(std::move(done));
    }
  }
#ifdef COMPANION_WITH_CVI_NPU
  int freeSlotLocked() const {
    for (int index = 0; index < pipeline_slots; ++index)
      if (!npu_slots[index]->busy) return index;
    return -1;
  }
  bool decodePermit() const {
#ifdef COMPANION_DEFER_TEST_HOOKS
    return decode_permit.load(std::memory_order_acquire);
#else
    return decode_permit;
#endif
  }
  void setDecodePermit(bool permit) {
#ifdef COMPANION_DEFER_TEST_HOOKS
    decode_permit.store(permit, std::memory_order_release);
#else
    decode_permit = permit;
#endif
  }
  void markFatal(const char* message) noexcept {
    stopPipelineThreads();
    try {
      {
        std::lock_guard<std::mutex> lock(statistics_mutex);
        ++stats.fatal;
        ++stats.failed;
      }
    } catch (...) {
    }
    try {
      std::lock_guard<std::mutex> lock(statistics_mutex);
      stats.fatal_error = message;
    } catch (...) {
    }
  }
  void stopPipelineThreads() noexcept {
    try {
      {
        std::lock_guard<std::mutex> lock(mutex);
        stopping = true;
      }
      wake.notify_all();
      {
        std::lock_guard<std::mutex> lock(pipeline_mutex);
        pipeline_stopping = true;
        setDecodePermit(true);
      }
      pipeline_wake.notify_all();
      decode_wake.notify_all();
    } catch (...) {
    }
  }
  void joinPipelineThreads() {
    pipeline_wake.notify_all();
    decode_wake.notify_all();
    if (infer_thread.joinable()) infer_thread.join();
    if (decode_thread.joinable()) decode_thread.join();
  }
  void StartPipelineThreads() {
    try {
      decode_thread = std::thread([this] {
        try {
          runDecode();
        } catch (const std::exception& error) {
          markFatal(error.what());
        } catch (...) {
          markFatal("npu decode thread failed");
        }
      });
      infer_thread = std::thread([this] {
        try {
          runInfer();
        } catch (const std::exception& error) {
          markFatal(error.what());
        } catch (...) {
          markFatal("npu inference thread failed");
        }
      });
    } catch (...) {
      stopPipelineThreads();
      joinPipelineThreads();
      throw;
    }
  }
  void stopPipeline() {
    stopPipelineThreads();
    joinPipelineThreads();
    std::deque<std::unique_ptr<NpuJob>> discarded;
    {
      std::lock_guard<std::mutex> lock(pipeline_mutex);
      discarded.swap(npu_ready);
    }
    // token 和图像只在锁外析构，避免运行库释放或大对象销毁占住消息锁。
    discarded.clear();
  }
  void runInfer() {
#ifdef __linux__
    if (setpriority(PRIO_PROCESS, 0, 5) == 0) {
      std::lock_guard<std::mutex> lock(statistics_mutex);
      stats.worker_nice = 5;
    }
#endif
    bool deferred_decode_active = false;
    auto release_deferred_decode = [&]() noexcept {
      if (!deferred_decode_active) return;
      deferred_decode_active = false;
      try {
#ifdef COMPANION_DEFER_TEST_HOOKS
        const auto& config = npu_slots[0]->context->config;
        if (config.test_before_defer_release) config.test_before_defer_release();
        if (config.test_unlocked_defer_release) {
          setDecodePermit(true);
          decode_wake.notify_one();
          if (config.test_after_unlocked_defer_release)
            config.test_after_unlocked_defer_release();
          return;
        }
#endif
        {
          std::lock_guard<std::mutex> lock(pipeline_mutex);
          setDecodePermit(true);
        }
        decode_wake.notify_one();
      } catch (...) {
        markFatal("deferred decode release failed");
        decode_wake.notify_all();
      }
    };
    struct DeferredDecodeGuard {
      std::function<void()> release;
      ~DeferredDecodeGuard() noexcept { release(); }
    } deferred_guard{release_deferred_decode};

    for (;;) {
      int slot_index = -1;
      {
        std::unique_lock<std::mutex> lock(pipeline_mutex);
        pipeline_wake.wait(lock, [&] {
          return pipeline_stopping || freeSlotLocked() >= 0;
        });
        if (pipeline_stopping) return;
        slot_index = freeSlotLocked();
      }

      std::optional<VisionRequest> request;
      {
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait(lock, [&] { return stopping || pending.has_value(); });
        if (stopping) return;
        request = std::move(pending);
        pending.reset();
      }
      int inflight = 0;
      {
        std::lock_guard<std::mutex> lock(pipeline_mutex);
        if (pipeline_stopping) return;
        npu_slots[slot_index]->busy = true;
        for (int index = 0; index < pipeline_slots; ++index)
          if (npu_slots[index]->busy) ++inflight;
      }
      {
        std::lock_guard<std::mutex> lock(statistics_mutex);
        stats.max_inflight = std::max<uint64_t>(stats.max_inflight, inflight);
      }

      auto job = std::make_unique<NpuJob>();
      job->slot_index = slot_index;
      job->request = std::move(*request);
#ifdef COMPANION_DEFER_TEST_HOOKS
      const std::uint64_t job_sequence = job->request.sequence;
#endif
      job->started = Clock::now();
      if (deferred_decode_active && !job->request.image)
        release_deferred_decode();
      try {
        auto prepared = prepareNpu(job->request, *npu_slots[slot_index]->context);
        job->done = std::move(prepared.done);
        if (deferred_decode_active && !prepared.can_infer)
          release_deferred_decode();
        if (prepared.can_infer) {
          const auto& image = *prepared.image;
          const drone_sim::research::ArmorImage view{
              image.rgb.data(), image.width, image.height};
          if (decode_active.load(std::memory_order_acquire)) {
            std::lock_guard<std::mutex> lock(statistics_mutex);
            ++stats.forward_decode_overlap_samples;
          }
          auto inference = npu_slots[slot_index]->context->detector.beginInfer(
              view, image.rgb.size(), npu_slots[slot_index]->context->config.decode,
              [&] { release_deferred_decode(); });
          release_deferred_decode();
          if (inference.token) {
            job->inference =
                std::make_unique<drone_sim::research::NpuArmorInferenceStart>(
                    std::move(inference));
          } else {
            drone_sim::research::NpuArmorFrameResult rejected;
            rejected.decoded = std::move(inference.validation);
            rejected.stage_ms = inference.stage_ms;
            applyNpuFrame(job->request, *npu_slots[slot_index]->context,
                          std::move(rejected), job->done);
          }
        }
      } catch (const std::exception& error) {
        release_deferred_decode();
        job->done.result.stamp = job->request.stamp;
        job->done.result.sequence = job->request.sequence;
        job->done.result.npu = true;
        job->done.result.error = error.what();
      } catch (...) {
        release_deferred_decode();
        job->done.result.stamp = job->request.stamp;
        job->done.result.sequence = job->request.sequence;
        job->done.result.npu = true;
        job->done.result.error = "npu inference failed";
      }

      bool queued = false;
      int ready_size = 0;
      bool defer_this_ready = false;
      bool pending_has_image = false;
      {
        std::lock_guard<std::mutex> lock(mutex);
        pending_has_image = pending.has_value() && pending->image != nullptr;
      }
      {
        std::lock_guard<std::mutex> lock(pipeline_mutex);
        if (!pipeline_stopping) {
          npu_ready.push_back(std::move(job));
          ready_size = static_cast<int>(npu_ready.size());
          queued = true;
          defer_this_ready =
              defer_decode_until_next_forward && pending_has_image &&
              freeSlotLocked() >= 0;
          setDecodePermit(!defer_this_ready);
        } else {
          npu_slots[slot_index]->busy = false;
          setDecodePermit(true);
          pipeline_wake.notify_all();
        }
      }
      if (queued) {
        std::lock_guard<std::mutex> lock(statistics_mutex);
        stats.max_ready = std::max<uint64_t>(stats.max_ready, ready_size);
      }
      if (!queued) return;
      if (defer_this_ready) {
        deferred_decode_active = true;
#ifdef COMPANION_DEFER_TEST_HOOKS
        const auto& config = npu_slots[slot_index]->context->config;
        if (config.test_pause_decode_wait_sequence == job_sequence)
          decode_wake.notify_one();
        if (config.test_after_defer_arm) config.test_after_defer_arm();
        if (config.test_defer_arm_delay_ms > 0)
          std::this_thread::sleep_for(
              std::chrono::milliseconds(config.test_defer_arm_delay_ms));
        if (config.test_throw_after_defer_arm)
          throw std::runtime_error("test fatal after defer arm");
#endif
      } else {
        decode_wake.notify_one();
      }
    }
  }
  void runDecode() {
#ifdef __linux__
    if (setpriority(PRIO_PROCESS, 0, 5) == 0) {
      std::lock_guard<std::mutex> lock(statistics_mutex);
      stats.worker_nice = 5;
    }
#endif
    for (;;) {
      std::unique_ptr<NpuJob> job;
      {
        std::unique_lock<std::mutex> lock(pipeline_mutex);
        for (;;) {
          if (pipeline_stopping ||
              (!npu_ready.empty() && decodePermit()))
            break;
#ifdef COMPANION_DEFER_TEST_HOOKS
          if (!npu_ready.empty()) {
            const NpuJob& front = *npu_ready.front();
            const auto& config =
                npu_slots[front.slot_index]->context->config;
            if (front.request.sequence ==
                    config.test_pause_decode_wait_sequence &&
                config.test_before_decode_wait)
              config.test_before_decode_wait();
          }
#endif
          decode_wake.wait(lock);
        }
        if (pipeline_stopping) return;
        job = std::move(npu_ready.front());
        npu_ready.pop_front();
      }

      decode_active.store(true, std::memory_order_release);
      try {
        if (job->inference && job->inference->token) {
          auto& context = *npu_slots[job->slot_index]->context;
#ifdef COMPANION_DEFER_TEST_HOOKS
          if (context.config.test_decode_delay_ms > 0)
            std::this_thread::sleep_for(
                std::chrono::milliseconds(context.config.test_decode_delay_ms));
          if (job->request.sequence ==
              static_cast<std::uint64_t>(context.config.test_throw_decode_sequence))
            throw std::runtime_error("test decode failure");
#endif
          auto frame = context.detector.finishInfer(
              std::move(*job->inference->token));
          applyNpuFrame(job->request, context, std::move(frame), job->done);
        }
      } catch (const std::exception& error) {
        job->done.result.error = error.what();
      } catch (...) {
        job->done.result.error = "npu decode failed";
      }
      job->done.compute_ms = elapsed(job->started);
      job->done.result.compute_ms = job->done.compute_ms;
      decode_active.store(false, std::memory_order_release);
      job->inference.reset();
      bool published = true;
      try {
        publish(std::move(job->done));
      } catch (...) {
        published = false;
        markFatal("npu result publish failed");
      }
      {
        std::lock_guard<std::mutex> lock(pipeline_mutex);
        npu_slots[job->slot_index]->busy = false;
      }
      if (!published) return;
      pipeline_wake.notify_one();
    }
  }
#endif
};
VisionWorker::VisionWorker(bool asynchronous, bool record_timings) : impl_(std::make_unique<Impl>(asynchronous,record_timings)) {}
#ifdef COMPANION_WITH_CVI_NPU
VisionWorker::VisionWorker(const NpuVisionConfig& config, bool record_timings)
    : impl_(std::make_unique<Impl>(ValidatedConfig(config), record_timings)) {}
#endif
VisionWorker::~VisionWorker() = default;
VisionBackend parseVisionBackend(const std::string& name) {
  if (name == "cpu") return VisionBackend::Cpu;
  if (name == "cvi_npu") return VisionBackend::CviNpu;
  throw std::invalid_argument("unknown companion.vision.backend: " + name);
}
bool VisionWorker::submit(VisionRequest request) {
  if (!request.stamp || request.stamp <= last_submitted_) { ++submit_invalid_; return false; }
  if (!impl_->asynchronous) {
    last_submitted_ = request.stamp;
    auto done = process(request);
    ++impl_->stats.submitted; impl_->publish(std::move(done)); return true;
  }
  std::optional<VisionRequest> previous;
  std::unique_lock<std::mutex> lock(impl_->mutex, std::try_to_lock);
  if (!lock.owns_lock()) { ++submit_busy_; return false; }
  if (impl_->stopping) { ++submit_stopped_; return false; }
  last_submitted_ = request.stamp; ++impl_->stats.submitted;
  if (impl_->pending) ++impl_->stats.pending_replaced;
  previous = std::move(impl_->pending);
  impl_->pending = std::move(request);
  lock.unlock();
  impl_->wake.notify_one(); return true;
}
std::optional<VisionResult> VisionWorker::poll(uint64_t now, uint64_t timeout) {
  std::unique_lock<std::mutex> lock(impl_->mutex, std::try_to_lock);
  if (!lock.owns_lock()) { ++poll_busy_; return std::nullopt; }
  if (!impl_->result) return std::nullopt;
  auto result = std::move(impl_->result); impl_->result.reset();
  // 结果校验和释放不占用消息锁。
  lock.unlock();
  if (result->stamp > now) { ++impl_->stats.future; return std::nullopt; }
  if (result->stamp <= last_published_ || now - result->stamp > timeout) {
    ++impl_->stats.stale; return std::nullopt;
  }
  last_published_ = result->stamp;
  return result;
}
VisionWorkerStats VisionWorker::stats() const {
  std::scoped_lock lock(impl_->mutex, impl_->statistics_mutex);
  auto result = impl_->stats;
  result.submit_invalid = submit_invalid_;
  result.submit_busy = submit_busy_;
  result.submit_stopped = submit_stopped_;
  result.poll_busy = poll_busy_;
  return result;
}
}  // namespace companion
