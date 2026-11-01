/** @brief 定位、视觉、导航与撞击任务的计时和定频回放测试。 */
#include "companion/armor_tracker.hpp"
#include "companion/estimator.hpp"
#include "companion/intercept.hpp"
#include "companion/periodic_motion_worker.hpp"
#include "companion/vision_worker.hpp"
#include "companion/latest_tof.hpp"
#include "companion/rm_auto_aim.hpp"
#include "companion/team_mission.hpp"
#include "companion/terrain.hpp"
#include "companion/vision.hpp"
#include <opencv2/core.hpp>
#include <nlohmann/json.hpp>
#include <sys/resource.h>
#include <sys/utsname.h>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <thread>

using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using namespace companion;
namespace {
volatile std::sig_atomic_t running = 1;
volatile double sink = 0;
void stop(int) { running = 0; }

struct Stats {
  std::vector<double> milliseconds;
  uint64_t accepted = 0, rejected = 0;
  Json json() const {
    if (milliseconds.empty()) return {{"samples", 0}};
    auto v = milliseconds;
    std::sort(v.begin(), v.end());
    auto percentile = [&](double p) { return v[static_cast<size_t>(p * (v.size() - 1))]; };
    return {{"samples", v.size()}, {"mean_ms", std::accumulate(v.begin(), v.end(), 0.0) / v.size()},
      {"p50_ms", percentile(.50)}, {"p95_ms", percentile(.95)}, {"p99_ms", percentile(.99)},
      {"max_ms", v.back()}, {"over_10ms", std::count_if(v.begin(), v.end(), [](double ms) { return ms > 10; })},
      {"over_20ms", std::count_if(v.begin(), v.end(), [](double ms) { return ms > 20; })},
      {"accepted", accepted}, {"rejected", rejected}};
  }
};

// 相机帧率对应的单帧预算，只用于统计超出预算的帧数，不参与任何算法或安全门限。
constexpr double kDeadline24FpsMs = 1000.0 / 24.0;
constexpr double kDeadline15FpsMs = 1000.0 / 15.0;
// 视觉曝光状态时效与主 runner 一致：最近快照距曝光时刻小于该值才视为有效。
constexpr uint64_t kExposurePoseTimeoutUs = 80000;

Json percentiles(std::vector<double> samples) {
  if (samples.empty()) return {{"samples", 0}};
  std::sort(samples.begin(), samples.end());
  const auto percentile = [&](double p) { return samples[static_cast<size_t>(p * (samples.size() - 1))]; };
  return {{"samples", samples.size()},
      {"mean_ms", std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size()},
      {"p50_ms", percentile(.50)}, {"p95_ms", percentile(.95)}, {"p99_ms", percentile(.99)},
      {"max_ms", samples.back()}};
}

struct Options {
  std::string image, guide_image, terrain, poses, output, mode = "paced";
  std::string vision_backend = "cpu", npu_config, frames_dir;
  double seconds = 60;
  int camera_hz = 15, tof_hz = 15;
  bool periodic_async = true;
  bool vision_async = true, tof_bounded = true;
  bool tof_navigation_slot = true;
  bool frames_preload = false, guide_branch_set = false, vision_async_set = false;
  GuideMode guide_mode = GuideMode::Always;
};

Options options(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (++i >= argc) throw std::runtime_error("Missing option value");
    const std::string value = argv[i];
    if (key == "--image") o.image = value;
    else if (key == "--guide-image") o.guide_image = value;
    else if (key == "--terrain") o.terrain = value;
    else if (key == "--poses") o.poses = value;
    else if (key == "--output") o.output = value;
    else if (key == "--mode") o.mode = value;
    else if (key == "--seconds") o.seconds = std::stod(value);
    else if (key == "--camera-hz") o.camera_hz = std::stoi(value);
    else if (key == "--tof-hz") o.tof_hz = std::stoi(value);
    else if (key == "--periodic-async") {
      if (value != "0" && value != "1") throw std::runtime_error("Invalid periodic async value");
      o.periodic_async = value == "1";
    }
    else if (key == "--vision-async" || key == "--tof-bounded" || key == "--tof-navigation-slot") {
      if (value != "0" && value != "1") throw std::runtime_error("Invalid scheduling value");
      if (key == "--vision-async") { o.vision_async = value == "1"; o.vision_async_set = true; }
      else if(key=="--tof-bounded")o.tof_bounded = value == "1";
      else o.tof_navigation_slot=value=="1";
    }
    else if (key == "--vision-branches") {
      o.guide_branch_set = true;
      if (value == "all") o.guide_mode = GuideMode::Always;
      else if (value == "fallback") o.guide_mode = GuideMode::Fallback;
      else throw std::runtime_error("Invalid vision branch policy");
    }
    else if (key == "--vision-backend") {
      if (value != "cpu" && value != "npu") throw std::runtime_error("Invalid vision backend");
      o.vision_backend = value;
    }
    else if (key == "--npu-config") o.npu_config = value;
    else if (key == "--frames-dir") o.frames_dir = value;
    else if (key == "--frames-preload") {
      if (value != "0" && value != "1") throw std::runtime_error("Invalid frames preload value");
      o.frames_preload = value == "1";
    }
    else throw std::runtime_error("Unknown option: " + key);
  }
  if (o.terrain.empty() || o.poses.empty() || o.output.empty() ||
      !std::isfinite(o.seconds) || o.seconds <= 0 || o.seconds > 600 ||
      o.camera_hz < 1 || o.camera_hz > 60 || o.tof_hz < 1 || o.tof_hz > 30 ||
      (o.mode != "paced" && o.mode != "micro")) throw std::runtime_error("Invalid load-test options");
  if (o.vision_backend == "npu") {
    if (o.frames_dir.empty() || o.npu_config.empty())
      throw std::runtime_error("NPU backend requires --frames-dir and --npu-config");
    if (!o.image.empty() || !o.guide_image.empty())
      throw std::runtime_error("--image and --guide-image are not used with --vision-backend npu");
    // 绿色引导依赖相机与机体对齐的像素假设，NPU 后端不提供该合同，主 runner 同样拒绝该组合。
    if (o.guide_branch_set) throw std::runtime_error("NPU backend does not support --vision-branches");
    // NPU 后端的 worker 固定异步推理，同步开关没有对应实现，不能静默忽略。
    if (o.vision_async_set) throw std::runtime_error("NPU backend does not support --vision-async");
    if (!visionNpuCompiled())
      throw std::runtime_error("NPU backend requires a build with COMPANION_WITH_CVI_NPU=ON");
  } else if (o.image.empty()) {
    throw std::runtime_error("Invalid load-test options");
  } else if (!o.frames_dir.empty() || !o.npu_config.empty() || o.frames_preload) {
    throw std::runtime_error("--frames-dir, --npu-config and --frames-preload require --vision-backend npu");
  }
  return o;
}

Json readJson(const std::string& path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("Cannot open " + path);
  Json j; stream >> j; return j;
}

double cpuSeconds() {
  rusage r{};
  if (getrusage(RUSAGE_SELF, &r)) throw std::runtime_error("getrusage failed");
  return r.ru_utime.tv_sec + r.ru_stime.tv_sec + (r.ru_utime.tv_usec + r.ru_stime.tv_usec) * 1e-6;
}

Json resources(double wall_s) {
  Json row{{"elapsed_s", wall_s}, {"process_cpu_seconds", cpuSeconds()}};
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind("VmRSS:", 0) == 0) row["rss_kib"] = std::stoll(line.substr(6));
    if (line.rfind("VmHWM:", 0) == 0) row["peak_rss_kib"] = std::stoll(line.substr(6));
  }
  std::ifstream memory("/proc/meminfo");
  while (std::getline(memory, line))
    if (line.rfind("MemAvailable:", 0) == 0) row["available_memory_kib"] = std::stoll(line.substr(13));
  const std::filesystem::path thermal("/sys/class/thermal");
  if (std::filesystem::exists(thermal)) for (const auto& entry : std::filesystem::directory_iterator(thermal)) {
    if (entry.path().filename().string().rfind("thermal_zone", 0) != 0) continue;
    std::ifstream temperature(entry.path() / "temp");
    double raw = 0;
    if (temperature >> raw) row["temperatures_c"][entry.path().filename().string()] = raw / 1000;
  }
  return row;
}

struct PoseInput { uint64_t us; Eigen::Vector3d position; int vehicle; };

class Workload {
 public:
  explicit Workload(const Options& o) : o_(o), terrain_(TerrainMap::load(o.terrain)),
      config_(configuration()), estimator_(config_), mission_(missionConfig()), periodic_(o.periodic_async) {
    // NPU 后端在调用线程加载模型，相机几何取自同一份显式配置；CPU 后端保持原有回放路径。
    if (o_.vision_backend == "npu") initNpuBackend();
    else initCpuBackend();
    periodic_.setHorizonCap(.6);
    periodic_.setHorizonFraction(.25);
    camera_.strip_center_separation_m = .18409;
    const auto recorded = readJson(o.poses);
    for (const auto& j : recorded.at("poses"))
      poses_.push_back({j.at("sim_time_us").get<uint64_t>(),
          Eigen::Vector3d(j.at("x_m").get<double>(), j.at("y_m").get<double>(), j.at("z_m").get<double>()),
          j.at("vehicle").get<int>()});
    if (poses_.size() < 200 || poses_.back().us <= poses_.front().us)
      throw std::runtime_error("Recorded visual pose fixture is too short");
    for (int sensor = 0; sensor < 3; ++sensor) {
      frames_[sensor].sensor_index = sensor;
      for (int cell = 0; cell < 64; ++cell) {
        TerrainMap::Hit hit;
        const auto ray = Estimator::tofRayBody(config_.tof_mounts[sensor], cell / 8, cell % 8);
        if (terrain_->raycast({10.6, 0, 1.44}, ray, 4, hit)) {
          frames_[sensor].valid[cell] = 1; frames_[sensor].distance_m[cell] = hit.depth_m;
        }
      }
    }
  }

  template<class F> void measure(const std::string& name, F&& f) {
    const auto begin = Clock::now(); f();
    stats_[name].milliseconds.push_back(std::chrono::duration<double, std::milli>(Clock::now() - begin).count());
  }

  void tick(uint64_t tick, uint64_t previous, bool all = false) {
    const uint64_t now = 1000000 + tick * 10000;
    const auto due = [&](int rate, int phase = 0) {
      return all || tick == 0 || (tick + phase) * rate / 100 > (previous + phase) * rate / 100;
    };
    const bool navigation_due=due(50);
    measure("imu_predict", [&] {
      ImuSample imu; imu.sim_time_us = now; imu.attitude_valid = true;
      estimator_.predict(imu); sink = estimator_.estimate().pose.x_m;
    });
    if (due(50)) measure("flow_height", [&] {
      estimator_.fuseHeightAssist({now, 1.44, "SIM_HEIGHT_ASSIST"});
      auto r = estimator_.fuseOpticalFlow({now, 0, 0, .95, .0004});
      count("flow_height", r.accepted);
    });
    for (int sensor = 0; sensor < 3; ++sensor) if (due(o_.tof_hz, sensor * 2)) {
      frames_[sensor].sim_time_us = now;
      if (o_.tof_bounded) tof_queue_.submit(frames_[sensor]);
      else measure("tof_frame", [&] {
        auto r = estimator_.fuseTof(frames_[sensor]); count("tof_frame", r.accepted); sink = r.inliers;
      });
    }
    // NPU 后端与主 runner 一致：控制槽开始记录一次估计器快照，视觉曝光状态只从这些快照按时效规则选取。
    if (o_.vision_backend == "npu" && navigation_due) {
      pose_history_.push_back(estimator_.estimate());
      while (pose_history_.size() > 120) pose_history_.pop_front();
      ++exposure_snapshots_;
    }
    if (due(o_.camera_hz)) {
      measure("vision_submit", [&] {
        VisionRequest request; request.stamp = now;
        request.verify_metadata = false;
        if (o_.vision_backend == "npu") {
          request.sequence = ++vision_sequence_;
          // 帧身份由本地序号给出；PPM 注释不是生产相机元数据，不参与匹配校验。
          auto& frame = camera_frames_[frame_index_++ % camera_frames_.size()];
          if (o_.frames_preload) request.image = frame.image; else request.image_path = frame.path;
          request.guide_mode = GuideMode::Disabled;
        } else {
          request.sequence = tick + 1;
          request.image = image_; request.guide_image = guide_image_;
        }
        request.camera = camera_; request.detection.enemy_color = ArmorColor::Blue; request.detection.max_pair_aspect = 6;
        request.strip_height_m = .093427; request.bottom_separation_m = .108873;
        if (o_.vision_backend == "npu") {
          if (const auto exposure = exposureSnapshot(now)) {
            request.exposure_pose = exposure->pose;
            request.exposure_covariance = exposure->covariance.topLeftCorner<4,4>();
            request.pose_valid = true; ++exposure_valid_;
          } else ++exposure_invalid_;
        } else {
          request.exposure_pose = config_.initial_pose; request.pose_valid = true;
          request.exposure_covariance = config_.initial_covariance.topLeftCorner<4,4>();
          request.guide_mode = o_.guide_mode; request.guide_x_px = camera_.cx_px; request.guide_y_px = camera_.cy_px;
          request.guide_radius_px = 100; request.guide_center.x() = 11.58; request.camera_forward_m = .05;
        }
        const bool accepted = vision_->submit(std::move(request));
        count("vision_submit", accepted);
        ++vision_submits_; accepted ? ++vision_submit_accepted_ : ++vision_submit_rejected_;
      });
    }
    measure("vision_poll", [&] {
      if (auto done = vision_->poll(now, camera_.timeout_us)) {
        observation_ = done->pixel; camera_stamp_ = done->stamp; ++vision_used_;
        frame_ages_.milliseconds.push_back((now - done->stamp) * .001);
        recordVisionResult(*done);
      }
    });
    if (navigation_due) {
      measure("target_tracking", [&] {
        advanceRecordedPoses(tick * 10000, now);
        track_ = tracker_.at(now); count("target_tracking", track_.valid); sink = track_.position.y();
      });
      measure("periodic_service", [&] { periodic_.service(now); });
      measure("periodic_learning", [&] {
        if (track_.valid) periodic_.observeMeasurement(track_.measurement_time_us,track_.measurement_position);
        auto prediction = periodic_.predict(now); count("periodic_learning", prediction.valid); sink = prediction.position.y();
        if (prediction.valid && (prediction_trace_.empty() || now >= prediction_trace_.back().stamp + 100000))
          prediction_trace_.push_back({now, prediction.position.y(), prediction.confidence, periodic_.period_estimate()});
        const auto& learning=periodic_.learningStats();
        if(periodic_.ready()!=last_periodic_ready_||learning.motion_resets!=last_motion_resets_){
          periodic_events_.push_back({{"time_us",now},{"ready",periodic_.ready()},
            {"motion_resets",learning.motion_resets},{"reset_error_m",learning.last_motion_reset_error_m},
            {"reset_shared",learning.last_motion_reset_shared},{"reset_boundary_us",learning.last_motion_reset_us},
            {"samples",periodic_.sample_count()},{"reject",periodic_.learn_reject()}});
          last_periodic_ready_=periodic_.ready();last_motion_resets_=learning.motion_resets;
        }
      });
      measure("navigation", [&] {
        const std::vector<PeerEstimate> no_peers;
        auto intention = makeControlIntention(now, estimator_.estimate(), {}, camera_, no_peers, {{11.0, 0, 0}}, &waypoint_, .45, false);
        sink = intention.velocity_flu_mps.norm();
      });
      const auto navigation_time=Clock::now();
      if(last_navigation_!=Clock::time_point{})navigation_intervals_.milliseconds.push_back(
          std::chrono::duration<double,std::milli>(navigation_time-last_navigation_).count());
      last_navigation_=navigation_time;
      measure("intercept_guidance", [&] {
        auto e = estimator_.estimate();
        auto plan = planIntercept({e.pose.x_m, e.pose.y_m, e.pose.z_m}, e.velocity_enu_mps,
            track_.position, track_.velocity, 3, 1.5, .8);
        auto visual = visual_.update(now, observation_, camera_stamp_);
        count("intercept_guidance", plan.valid && track_.valid); sink = plan.velocity.norm() + visual.velocity_flu_mps.norm();
      });
    }
    if (due(10)) measure("team_impact_schedule", [&] {
      for (int id = 0; id < 4; ++id) {
        TeamVehicleStatus s; s.vehicle = id; s.sim_time_us = now; s.xy_valid = s.z_valid = s.ready = s.armed = true;
        s.visual_ready = true;
        if (commands_.empty()) { s.x_m = 0; s.y_m = id * .5; s.z_m = 1.5355; }
        else {
          const auto& c = commands_[id]; s.x_m = c.target_x_m; s.y_m = c.target_y_m; s.z_m = c.target_z_m;
          if (c.phase == TeamPhase::CONTACT && c.active_vehicle == id) {
            const auto target = missionConfig().target;
            s.x_m = target.x; s.y_m = target.y; s.z_m = target.z; ++impacts_[id];
          }
          if (c.phase == TeamPhase::LAND_ALL) { s.landed = true; s.armed = false; }
        }
        s.impact_seq = impacts_[id]; mission_.updateStatus(s, now);
      }
      commands_ = mission_.step(now, now);
      phase_counts_[teamPhaseName(mission_.phase())]++;
      if (mission_.phase() == TeamPhase::COMPLETE) { mission_ = TeamMission(missionConfig()); commands_.clear(); impacts_.fill(0); }
      sink = commands_.size();
    });
    if (o_.tof_bounded&&(!o_.tof_navigation_slot||navigation_due)) if (auto frame = tof_queue_.take()) measure("tof_frame", [&] {
      tof_start_.milliseconds.push_back(std::chrono::duration<double,std::milli>(Clock::now()-last_navigation_).count());
      tof_frame_age_.milliseconds.push_back((now-frame->sim_time_us)*.001);
      auto r = estimator_.fuseTof(*frame); count("tof_frame", r.accepted); sink = r.inliers;
      tof_end_.milliseconds.push_back(std::chrono::duration<double,std::milli>(Clock::now()-last_navigation_).count());
    });
  }

  Json results() const {
    Json j;
    for (const auto& [name, stat] : stats_) j["stages"][name] = stat.json();
    const auto vision = vision_->stats();
    const std::array<const char*, 3> names{{"vision_pixel", "vision_detect_pnp", "green_guide"}};
    for (int i = 0; i < 3; ++i) {
      Stats stat; stat.milliseconds = vision.stages[i].milliseconds;
      stat.accepted = vision.stages[i].accepted; stat.rejected = vision.stages[i].rejected;
      j["stages"][names[i]] = stat.json();
    }
    j["vision_pipeline"] = {{"asynchronous", o_.vision_backend == "npu" || o_.vision_async},
        {"attempted", vision_submits_}, {"accepted", vision_submit_accepted_},
        {"rejected", vision_submit_rejected_}, {"observed", vision_observed_},
        {"submitted", vision.submitted},
        {"completed", vision.completed}, {"used", vision_used_}, {"pending_replaced", vision.pending_replaced},
        {"result_replaced", vision.result_replaced}, {"stale", vision.stale}, {"future", vision.future},
        {"submit_invalid", vision.submit_invalid}, {"submit_busy", vision.submit_busy},
        {"submit_stopped", vision.submit_stopped}, {"poll_busy", vision.poll_busy},
        {"failed", vision.failed}, {"fatal", vision.fatal}, {"fatal_error", vision.fatal_error},
        {"max_inflight", vision.max_inflight}, {"max_ready", vision.max_ready},
        {"forward_decode_overlap_samples", vision.forward_decode_overlap_samples},
        {"nice", vision.worker_nice}, {"max_compute_ms", vision.max_compute_ms},
        {"frame_age", frame_ages_.json()},
        {"branches", o_.vision_backend == "npu" ? "disabled" : (o_.guide_mode == GuideMode::Always ? "all" : "fallback")}};
    // 端到端帧龄 = poll 结果取回时刻 - 提交时刻。只有取回的结果进入该样本集，
    // 被替换/过期/未来的帧单独计数，不能并入这里的 deadline 统计。
    const auto age_over = [&](double budget) {
      return static_cast<uint64_t>(std::count_if(frame_ages_.milliseconds.begin(), frame_ages_.milliseconds.end(),
                                                 [&](double ms) { return ms > budget; }));
    };
    j["vision_pipeline"]["frame_age_budget"] = {
        {"samples", frame_ages_.milliseconds.size()},
        {"camera_hz", o_.camera_hz}, {"camera_deadline_ms", 1000.0 / o_.camera_hz},
        {"frames_over_camera_deadline", age_over(1000.0 / o_.camera_hz)},
        {"deadline_24fps_ms", kDeadline24FpsMs}, {"frames_over_24fps_deadline", age_over(kDeadline24FpsMs)},
        {"deadline_15fps_ms", kDeadline15FpsMs}, {"frames_over_15fps_deadline", age_over(kDeadline15FpsMs)}};
    j["vision_backend"] = visionBackendReport();
    j["frame_input"] = frameInputReport();
    j["npu_pipeline"] = npuPipelineReport(vision);
    j["tof_queue"] = {{"bounded", o_.tof_bounded}, {"submitted", tof_queue_.submitted},
        {"replaced", tof_queue_.replaced}, {"taken", tof_queue_.taken},
        {"navigation_slot",o_.tof_navigation_slot},{"start_since_navigation",tof_start_.json()},
        {"end_since_navigation",tof_end_.json()},{"frame_age",tof_frame_age_.json()}};
    j["navigation_intervals"] = navigation_intervals_.json();
    j["terrain_storage_bytes"] = terrain_->storageBytes();
    j["image_bytes"] = image_ ? image_->rgb.size() : 0;
    j["periodic_model_ready"] = periodic_.ready(); j["periodic_samples"] = periodic_.sample_count();
    j["periodic_period_s"] = periodic_.period_estimate(); j["periodic_reject"] = periodic_.learn_reject();
    const auto& learning = periodic_.learningStats();
    j["periodic_background"] = {{"submitted", learning.submitted}, {"completed", learning.completed},
        {"discarded", learning.discarded}, {"failed", learning.failed}, {"last_ms", learning.last_ms},
        {"publication_rejected", learning.publication_rejected},
        {"motion_suspensions", learning.motion_suspensions}, {"motion_resets", learning.motion_resets},
        {"last_motion_reset_us", learning.last_motion_reset_us},
        {"max_ms", learning.max_ms}, {"nice", learning.worker_nice}};
    j["periodic_async"] = o_.periodic_async;
    j["periodic_events"] = periodic_events_;
    j["periodic_prediction_trace"] = Json::array();
    for (const auto& p : prediction_trace_)
      j["periodic_prediction_trace"].push_back({{"time_us", p.stamp}, {"y_m", p.y},
          {"confidence", p.confidence}, {"period_s", p.period}});
    j["mission_phase_counts"] = phase_counts_;
    j["outcome_reasons"] = reasons_;
    for (int sensor = 0; sensor < 3; ++sensor)
      j["valid_tof_cells"].push_back(std::accumulate(frames_[sensor].valid.begin(), frames_[sensor].valid.end(), 0));
    j["recorded_pose_count"] = poses_.size();
    return j;
  }

 private:
  struct FrameFile { std::string path; std::shared_ptr<const PpmImage> image; };

  void initCpuBackend() {
    vision_ = std::make_unique<VisionWorker>(o_.vision_async, true);
    auto image = readPpm(o_.image);
    if (!image) throw std::runtime_error("Invalid PPM fixture");
    image_ = std::make_shared<const PpmImage>(std::move(*image));
    auto guide_image = readPpm(o_.guide_image.empty() ? o_.image : o_.guide_image);
    if (!guide_image || guide_image->width != image_->width || guide_image->height != image_->height)
      throw std::runtime_error("Invalid guide PPM fixture");
    guide_image_ = std::make_shared<const PpmImage>(std::move(*guide_image));
    camera_.width = image_->width; camera_.height = image_->height;
    camera_.fx_px = camera_.fy_px = image_->width * .5;
    camera_.cx_px = (image_->width - 1) * .5; camera_.cy_px = (image_->height - 1) * .5;
  }
  void initNpuBackend() {
#ifdef COMPANION_WITH_CVI_NPU
    npu_config_ = parseNpuVisionConfig(npuConfigNode(readJson(o_.npu_config)));
    camera_.width = npu_config_->width; camera_.height = npu_config_->height;
    camera_.fx_px = npu_config_->fx_px; camera_.fy_px = npu_config_->fy_px;
    camera_.cx_px = npu_config_->cx_px; camera_.cy_px = npu_config_->cy_px;
    loadCameraFrames();
    vision_ = std::make_unique<VisionWorker>(*npu_config_, true);
#else
    throw std::runtime_error("NPU backend requires a build with COMPANION_WITH_CVI_NPU=ON");
#endif
  }
  // 配置文件可直接是 npu 节点，也可包在顶层 npu 键或 companion.vision.npu 下。
  static Json npuConfigNode(const Json& document) {
    if (document.contains("companion")) return document.at("companion").at("vision").at("npu");
    if (document.contains("npu")) return document.at("npu");
    return document;
  }
  void loadCameraFrames() {
    for (const auto& entry : std::filesystem::directory_iterator(o_.frames_dir)) {
      if (!entry.is_regular_file()) continue;
      std::string extension = entry.path().extension().string();
      std::transform(extension.begin(), extension.end(), extension.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (extension == ".ppm") camera_frames_.push_back({entry.path().string(), nullptr});
    }
    std::sort(camera_frames_.begin(), camera_frames_.end(),
              [](const FrameFile& a, const FrameFile& b) { return a.path < b.path; });
    if (camera_frames_.empty()) throw std::runtime_error("No PPM frames in " + o_.frames_dir);
    const auto begin = Clock::now();
    if (o_.frames_preload) {
      for (auto& frame : camera_frames_) {
        auto image = readPpm(frame.path);
        if (!image || image->width != camera_.width || image->height != camera_.height)
          throw std::runtime_error("Frame geometry does not match the NPU configuration: " + frame.path);
        frames_bytes_ += image->rgb.size();
        frame.image = std::make_shared<const PpmImage>(std::move(*image));
      }
      frames_preload_s_ = std::chrono::duration<double>(Clock::now() - begin).count();
    } else {
      // 运行期仍由 worker 逐帧读 PPM；启动时只探测首帧几何，避免尺寸不匹配的空转采样。
      const auto image = readPpm(camera_frames_.front().path);
      if (!image || image->width != camera_.width || image->height != camera_.height)
        throw std::runtime_error(
            "Frame geometry does not match the NPU configuration: " + camera_frames_.front().path);
      frame_probe_s_ = std::chrono::duration<double>(Clock::now() - begin).count();
    }
  }
  // 曝光状态取自已记录的估计器快照，取距曝光时刻最近且小于 80 ms 的快照，与主 runner 的最近匹配规则一致。
  std::optional<Estimate> exposureSnapshot(uint64_t stamp) const {
    if (pose_history_.empty()) return std::nullopt;
    const auto distance = [&](const Estimate& estimate) {
      return std::llabs(static_cast<int64_t>(estimate.sim_time_us) - static_cast<int64_t>(stamp));
    };
    const auto nearest = std::min_element(pose_history_.begin(), pose_history_.end(),
        [&](const Estimate& a, const Estimate& b) { return distance(a) < distance(b); });
    if (distance(*nearest) >= kExposurePoseTimeoutUs) return std::nullopt;
    return *nearest;
  }
  void recordVisionResult(const VisionResult& result) {
    ++vision_observed_; // 只统计 poll 取回的样本，worker 完成但被替换或过期的帧不计入
    if (!result.npu) return; // CPU 后端的分阶段耗时由 vision_pipeline.stages 给出
    const auto stage = [&](const char* name, double milliseconds) {
      if (milliseconds >= 0) npu_stage_ms_[name].push_back(milliseconds);
    };
    stage("npu_preprocess_ms", result.npu_stage_ms[0]);
    stage("npu_forward_ms", result.npu_stage_ms[1]);
    stage("npu_output_copy_ms", result.npu_stage_ms[2]);
    stage("npu_decode_ms", result.npu_stage_ms[3]);
    stage("npu_pnp_ms", result.npu_pnp_ms);
    stage("npu_world_ms", result.npu_world_ms);
    if (result.compute_ms >= 0) frame_compute_ms_.push_back(result.compute_ms);
    ++npu_polled_;
    npu_candidates_ += static_cast<uint64_t>(result.npu_detections);
    if (result.npu_detections > 0) ++npu_detected_;
    // npu_pnp_ms/world_ms 为 -1 表示该帧未进入对应阶段；非负只证明阶段被调用，
    // 是否真正完成 IPPE 解算与投影以 pnp_valid/world_valid 为准。
    if (result.npu_pnp_ms >= 0) ++npu_pnp_stage_calls_;
    if (result.pnp.valid) { ++npu_pnp_valid_; ++npu_pnp_valid_by_class_[result.npu_class_id]; }
    // 有检测但无有效 PnP 的帧只按可观察事实计数；VisionResult 不携带选择/解算的拒绝细因。
    else if (result.npu_detections > 0) ++npu_detected_without_pnp_;
    if (result.npu_world_ms >= 0) ++npu_world_stage_calls_;
    if (result.world_valid) ++npu_world_valid_;
    else if (result.pnp.valid) ++npu_pnp_valid_without_world_;
    if (!result.error.empty()) { ++npu_errors_; ++npu_error_reasons_[result.error]; }
  }
  Json visionBackendReport() const {
    Json j{{"backend", o_.vision_backend}, {"npu_compiled", visionNpuCompiled()},
        {"camera_width", camera_.width}, {"camera_height", camera_.height},
        {"fx_px", camera_.fx_px}, {"fy_px", camera_.fy_px},
        {"cx_px", camera_.cx_px}, {"cy_px", camera_.cy_px}};
#ifdef COMPANION_WITH_CVI_NPU
    if (npu_config_) j["npu_config"] = {
        {"model_path", npu_config_->model_path}, {"library_path", npu_config_->library_path},
        {"score_threshold", npu_config_->decode.score_threshold},
        {"nms_threshold", npu_config_->decode.nms_threshold},
        {"my_color", static_cast<int>(npu_config_->decode.my_color)},
        {"allowed_class_ids", npu_config_->allowed_class_ids},
        {"anchor_class_id", npu_config_->anchor_class_id},
        {"position_variance_m2", npu_config_->position_variance_m2},
        {"object_points_definition", npu_config_->object_points_definition}};
#endif
    return j;
  }
  Json frameInputReport() const {
    if (o_.vision_backend != "npu") return {{"mode", "cpu_single_image_fixture"}};
    Json j{{"directory", o_.frames_dir}, {"count", camera_frames_.size()},
        {"mode", o_.frames_preload ? "preloaded" : "runtime_ppm_decode"}};
    if (frames_preload_s_ >= 0) { j["preload_s"] = frames_preload_s_; j["preload_bytes"] = frames_bytes_; }
    if (frame_probe_s_ >= 0) j["geometry_probe_s"] = frame_probe_s_;
    return j;
  }
  // 复用 results() 已取得的 worker 快照，保证 vision_pipeline 与 npu_pipeline 的 worker 计数一致。
  Json npuPipelineReport(const VisionWorkerStats& worker) const {
    Json j{{"compiled", visionNpuCompiled()}, {"polled", npu_polled_},
        {"worker_submitted", worker.submitted}, {"worker_completed", worker.completed},
        {"pending_replaced", worker.pending_replaced}, {"result_replaced", worker.result_replaced},
        {"stale", worker.stale}, {"future", worker.future}, {"failed", worker.failed},
        {"submit_attempted", vision_submits_}, {"submit_accepted", vision_submit_accepted_},
        {"submit_rejected", vision_submit_rejected_}, {"detected", npu_detected_},
        {"decoded_candidates", npu_candidates_},
        {"pnp_selector_calls", npu_pnp_stage_calls_}, {"pnp_valid", npu_pnp_valid_},
        {"world_projection_calls", npu_world_stage_calls_}, {"world_valid", npu_world_valid_},
        {"detected_without_valid_pnp", npu_detected_without_pnp_},
        {"pnp_valid_without_world", npu_pnp_valid_without_world_},
        {"errors", npu_errors_}, {"error_reasons", npu_error_reasons_}};
    j["pnp_valid_by_class_id"] = npu_pnp_valid_by_class_;
    // 阶段分位数只覆盖 poll 取回的样本；worker 完成但被替换或过期的帧不在样本集内，
    // 尾延迟与总体分位数需结合上方 worker_completed/stale/result_replaced 计数解读。
    j["stage_ms_scope"] = "polled_results";
    for (const auto& [name, samples] : npu_stage_ms_) j["stage_ms"][name] = percentiles(samples);
    j["stage_ms"]["frame_compute_ms"] = percentiles(frame_compute_ms_);
    const auto over = [&](double budget) {
      return static_cast<uint64_t>(std::count_if(frame_compute_ms_.begin(), frame_compute_ms_.end(),
                                                 [&](double ms) { return ms > budget; }));
    };
    // compute_ms 从 worker 取得任务后计到 decode/PnP 完成：单槽为串行处理；
    // 双槽还计入内部 ready 队列和线程交接等待，不含外部 latest-pending 等待与帧龄。
    // 超限计数只覆盖 poll 取回样本，不用于推断管线吞吐率。
    j["compute_budget"] = {{"basis", "frame_compute_ms_service_time"},
        {"camera_hz", o_.camera_hz}, {"camera_deadline_ms", 1000.0 / o_.camera_hz},
        {"frames_over_camera_deadline", over(1000.0 / o_.camera_hz)},
        {"deadline_24fps_ms", kDeadline24FpsMs}, {"frames_over_24fps_deadline", over(kDeadline24FpsMs)},
        {"deadline_15fps_ms", kDeadline15FpsMs}, {"frames_over_15fps_deadline", over(kDeadline15FpsMs)}};
    j["exposure_pose"] = {{"snapshots", exposure_snapshots_}, {"valid", exposure_valid_},
        {"invalid", exposure_invalid_}, {"timeout_us", kExposurePoseTimeoutUs}};
    return j;
  }
  EstimatorConfig configuration() {
    EstimatorConfig cfg; cfg.terrain = terrain_; cfg.initial_pose = {10.6, 0, 1.44, 0, 0, 0};
    cfg.initial_covariance *= .01;
    for (int sensor = 0; sensor < 3; ++sensor) {
      cfg.tof_mounts[sensor].yaw_rad = sensor * 2 * kPi / 3;
      cfg.tof_mounts[sensor].horizontal_fov_rad = cfg.tof_mounts[sensor].vertical_fov_rad = kPi / 4;
    }
    return cfg;
  }
  static TeamMissionConfig missionConfig() {
    TeamMissionConfig c; c.homes.clear(); c.assembly.clear(); c.order.clear();
    for (int id = 0; id < 4; ++id) { c.homes.push_back({0, id * .5, .55, 0}); c.assembly.push_back({8.8, id * .5, 1.5355, 0}); c.order.push_back(id); }
    c.cruise_z_m = 1.5355;
    c.approach = {10.6, 0, 1.5355, 0}; c.target = {11.58, 0, 1.5355, 0}; return c;
  }
  void count(const std::string& stage, bool accepted) { accepted ? ++stats_[stage].accepted : ++stats_[stage].rejected; }
  void advanceRecordedPoses(uint64_t elapsed, uint64_t now) {
    const uint64_t span = poses_.back().us - poses_.front().us + 100000;
    const auto cycle = elapsed / span;
    if (cycle != replay_cycle_) { replay_index_ = 0; replay_cycle_ = cycle; }
    const uint64_t raw_time = poses_.front().us + elapsed % span;
    std::vector<PeriodicSample> shared;
    while (replay_index_ < poses_.size() && poses_[replay_index_].us <= raw_time) {
      const auto& p = poses_[replay_index_++];
      const uint64_t stamp = 1000000 + cycle * span + p.us - poses_.front().us;
      if (p.vehicle == 0) tracker_.observe(stamp, p.position, .0064);
      else shared.push_back({stamp, p.position.y(),p.vehicle});
    }
    if (!shared.empty()) periodic_.merge(shared);
    sink = now;
  }
  Options o_;
  std::shared_ptr<const TerrainMap> terrain_;
  EstimatorConfig config_;
  Estimator estimator_;
  TeamMission mission_;
  CameraConfig camera_;
  std::shared_ptr<const PpmImage> image_, guide_image_;
  std::array<TofFrame, 3> frames_;
  std::vector<PoseInput> poses_;
  size_t replay_index_ = 0;
  uint64_t replay_cycle_ = 0;
  ArmorTracker tracker_;
  ArmorTrack track_;
  PeriodicMotionWorker periodic_;
  std::unique_ptr<VisionWorker> vision_;
#ifdef COMPANION_WITH_CVI_NPU
  std::optional<NpuVisionConfig> npu_config_;
#endif
  std::vector<FrameFile> camera_frames_;
  size_t frame_index_ = 0;
  uint64_t vision_sequence_ = 0;
  double frames_preload_s_ = -1, frame_probe_s_ = -1;
  size_t frames_bytes_ = 0;
  std::deque<Estimate> pose_history_;
  uint64_t exposure_snapshots_ = 0, exposure_valid_ = 0, exposure_invalid_ = 0;
  uint64_t vision_submits_ = 0, vision_submit_accepted_ = 0, vision_submit_rejected_ = 0, vision_observed_ = 0;
  uint64_t npu_polled_ = 0, npu_candidates_ = 0, npu_detected_ = 0;
  uint64_t npu_pnp_stage_calls_ = 0, npu_pnp_valid_ = 0, npu_world_stage_calls_ = 0, npu_world_valid_ = 0;
  uint64_t npu_detected_without_pnp_ = 0, npu_pnp_valid_without_world_ = 0;
  uint64_t npu_errors_ = 0;
  std::map<std::string, std::vector<double>> npu_stage_ms_;
  std::map<std::string, uint64_t> npu_error_reasons_;
  std::map<int, uint64_t> npu_pnp_valid_by_class_;
  std::vector<double> frame_compute_ms_;
  LatestTof tof_queue_;
  uint64_t vision_used_{0};
  Stats frame_ages_;
  Stats navigation_intervals_;
  Stats tof_start_,tof_end_,tof_frame_age_;
  Clock::time_point last_navigation_{};
  struct PredictionTrace { uint64_t stamp; double y, confidence, period; };
  std::vector<PredictionTrace> prediction_trace_;
  Json periodic_events_=Json::array();
  bool last_periodic_ready_{false};
  uint64_t last_motion_resets_{0};
  VisualTargetTracker visual_;
  ArmorObservation observation_;
  uint64_t camera_stamp_ = 0;
  int waypoint_ = 0;
  std::map<std::string, Stats> stats_;
  std::map<std::string, uint64_t> phase_counts_;
  std::map<std::string, std::map<std::string, uint64_t>> reasons_;
  std::vector<TeamCommand> commands_;
  std::array<uint64_t, 4> impacts_{};
};
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto o = options(argc, argv);
    cv::setNumThreads(1);
    std::signal(SIGINT, stop); std::signal(SIGTERM, stop);
    Workload work(o);
    Json trace = Json::array();
    const double cpu_start = cpuSeconds();
    const auto start = Clock::now();
    uint64_t tick = 0, previous = 0, completed = 0, skipped = 0, misses = 0;
    double next_resource = 0, next_progress = 10;
    Stats completion, work_times;
    if (o.mode == "micro") {
      for (tick = 0; tick < 3500 && running; ++tick) {
        const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
        if (elapsed >= o.seconds) break;
        work.tick(tick * 2, tick ? (tick - 1) * 2 : 0, true);
        ++completed;
        if (elapsed >= next_resource) { trace.push_back(resources(elapsed)); next_resource = elapsed + 1; }
        const auto temperature = trace.back().value("temperatures_c", Json::object());
        for (const auto& t : temperature.items())
          if (t.value().get<double>() >= 85) running = 0;
      }
    } else {
      while (running) {
        const auto scheduled = start + std::chrono::microseconds(tick * 10000);
        std::this_thread::sleep_until(scheduled);
        const auto begin = Clock::now();
        const double elapsed = std::chrono::duration<double>(begin - start).count();
        if (elapsed >= o.seconds) break;
        const uint64_t current = static_cast<uint64_t>(elapsed * 100);
        if (current > tick) { skipped += current - tick; tick = current; }
        work.tick(tick, previous);
        previous = tick; ++tick; ++completed;
        const auto end = Clock::now();
        const double duration = std::chrono::duration<double, std::milli>(end - begin).count();
        const double lag = std::chrono::duration<double, std::milli>(end - start).count() - previous * 10;
        work_times.milliseconds.push_back(duration); completion.milliseconds.push_back(lag);
        if (lag > 10) ++misses;
        if (elapsed >= next_resource) { trace.push_back(resources(elapsed)); next_resource = elapsed + 1; }
        if (elapsed >= next_progress) { std::cout << "elapsed=" << elapsed << "s ticks=" << completed << " skipped=" << skipped << std::endl; next_progress += 10; }
        const auto temperature = trace.back().value("temperatures_c", Json::object());
        for (const auto& t : temperature.items()) if (t.value().get<double>() >= 85) running = 0;
      }
    }
    const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
    auto output = work.results();
    utsname host{}; uname(&host); rusage usage{}; getrusage(RUSAGE_SELF, &usage);
    output["host_arch"] = host.machine; output["host_name"] = host.nodename;
    output["opencv_runtime"] = cv::getVersionString(); output["opencv_headers"] = CV_VERSION;
    output["opencv_threads"] = cv::getNumThreads(); output["peak_rss_kib"] = usage.ru_maxrss;
    output["elapsed_s"] = elapsed; output["process_cpu_seconds"] = cpuSeconds() - cpu_start;
    output["process_cpu_percent"] = 100 * output["process_cpu_seconds"].get<double>() / elapsed;
    output["mode"] = o.mode; output["camera_hz"] = o.camera_hz; output["tof_hz_each"] = o.tof_hz;
    output["requested_duration_s"] = o.seconds; output["completed_ticks"] = completed;
    output["skipped_ticks"] = skipped; output["deadline_misses"] = misses;
    output["tick_work"] = work_times.json(); output["tick_completion_lag"] = completion.json();
    output["resources"] = trace; output["stopped_early"] = !running;
    output["inputs"] = {{"image", o.image}, {"guide_image", o.guide_image}, {"terrain", o.terrain},
        {"poses", o.poses}, {"frames_dir", o.frames_dir}, {"npu_config", o.npu_config}};
    output["workload"] = "Single-vehicle algorithm kernels, three ToF streams, camera vision pipeline, four-vehicle mission schedule, recorded visual pose replay";
    output["timing_scope"] = "Algorithm calls and vision stages inside the worker; camera capture, ToF hardware I/O, MAVLink transport and actuator execution are excluded";
    std::ofstream file(o.output); file << output.dump(2) << '\n';
    if (!file) throw std::runtime_error("Cannot write result");
    std::cout << output.dump(2) << std::endl;
    return running ? 0 : 2;
  } catch (const std::exception& e) { std::cerr << e.what() << std::endl; return 1; }
}
