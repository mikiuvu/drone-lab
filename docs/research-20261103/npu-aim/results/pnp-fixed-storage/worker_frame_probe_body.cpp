/** Board-side worker result and independent runtime pointer probe. */

#include "companion/npu_vision.hpp"
#include "companion/vision.hpp"
#include "companion/vision_worker.hpp"
#include "npu_runtime.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using companion::GuideMode;
using companion::ArmorColor;
using companion::NpuVisionConfig;
using companion::PpmImage;
using companion::VisionRequest;
using companion::VisionResult;
using companion::VisionWorker;
using companion::VisionWorkerStats;
using drone_sim::research::RuntimeModel;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

struct Options {
  std::filesystem::path npu_config;
  std::filesystem::path frames_dir;
  std::filesystem::path output;
  int burst_frames{30};
};

Options Parse(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string key = argv[index];
    const auto value = [&]() -> std::string {
      if (++index >= argc) throw std::runtime_error("missing value for " + key);
      return argv[index];
    };
    if (key == "--npu-config") {
      options.npu_config = value();
    } else if (key == "--frames-dir") {
      options.frames_dir = value();
    } else if (key == "--output") {
      options.output = value();
    } else if (key == "--burst-frames") {
      options.burst_frames = std::stoi(value());
    } else {
      throw std::runtime_error("unknown option: " + key);
    }
  }
  if (options.npu_config.empty() || options.frames_dir.empty() || options.output.empty() ||
      options.burst_frames <= 0) {
    throw std::runtime_error(
        "usage: worker_frame_probe --npu-config PATH --frames-dir DIR "
        "--output PATH [--burst-frames N]");
  }
  return options;
}

Json ReadJson(const std::filesystem::path& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open JSON: " + path.string());
  Json value;
  input >> value;
  return value;
}

Json NpuConfigNode(const Json& document) {
  if (document.contains("companion"))
    return document.at("companion").at("vision").at("npu");
  if (document.contains("npu")) return document.at("npu");
  return document;
}

std::string PointerString(void* pointer) {
  std::ostringstream stream;
  stream << pointer;
  return stream.str();
}

Json TensorJson(const drone_sim::research::RuntimeTensorInfo& tensor) {
  return Json{{"name", tensor.name},
              {"name_present", tensor.name_present},
              {"shape", tensor.shape},
              {"format", tensor.format},
              {"count", tensor.count},
              {"mem_size", tensor.mem_size},
              {"qscale", tensor.qscale},
              {"zero_point", tensor.zero_point},
              {"pixel_format", tensor.pixel_format}};
}

Json PnpJson(const companion::RmArmorDetection& pnp) {
  Json corners = Json::array();
  for (const auto& corner : pnp.corners) {
    corners.push_back({corner.x(), corner.y()});
  }
  return Json{{"valid", pnp.valid},
              {"position_camera_m",
               {pnp.position_camera_m.x(), pnp.position_camera_m.y(),
                pnp.position_camera_m.z()}},
              {"reprojection_error_px", pnp.reprojection_error_px},
              {"corners", std::move(corners)}};
}

Json ResultJson(const VisionResult& result, const std::string& frame) {
  return Json{{"stamp", result.stamp},
              {"sequence", result.sequence},
              {"frame", frame},
              {"frame_valid", result.frame_valid},
              {"npu", result.npu},
              {"npu_detections", result.npu_detections},
              {"selected_class_id", result.npu_class_id},
              {"selected_color_id", result.npu_color_id},
              {"selected_size", result.npu_size},
              {"selected_score", result.npu_score},
              {"pnp", PnpJson(result.pnp)},
              {"pnp_body_m",
               {result.pnp_body_m.x(), result.pnp_body_m.y(), result.pnp_body_m.z()}},
              {"world_valid", result.world_valid},
              {"world", {result.world.x(), result.world.y(), result.world.z()}},
              {"npu_stage_ms", result.npu_stage_ms},
              {"npu_pnp_ms", result.npu_pnp_ms},
              {"npu_world_ms", result.npu_world_ms},
              {"compute_ms", result.compute_ms},
              {"error", result.error}};
}

Json StatsJson(const VisionWorkerStats& stats) {
  return Json{{"submitted", stats.submitted},
              {"completed", stats.completed},
              {"pending_replaced", stats.pending_replaced},
              {"result_replaced", stats.result_replaced},
              {"submit_invalid", stats.submit_invalid},
              {"submit_busy", stats.submit_busy},
              {"submit_stopped", stats.submit_stopped},
              {"poll_busy", stats.poll_busy},
              {"stale", stats.stale},
              {"future", stats.future},
              {"failed", stats.failed},
              {"fatal", stats.fatal},
              {"fatal_error", stats.fatal_error},
              {"max_inflight", stats.max_inflight},
              {"max_ready", stats.max_ready},
              {"forward_decode_overlap_samples", stats.forward_decode_overlap_samples}};
}

VisionRequest MakeRequest(const NpuVisionConfig& config,
                          const std::shared_ptr<const PpmImage>& image,
                          uint64_t stamp, uint64_t sequence) {
  VisionRequest request;
  request.stamp = stamp;
  request.sequence = sequence;
  request.image = image;
  request.verify_metadata = false;
  request.camera.width = config.width;
  request.camera.height = config.height;
  request.camera.fx_px = config.fx_px;
  request.camera.fy_px = config.fy_px;
  request.camera.cx_px = config.cx_px;
  request.camera.cy_px = config.cy_px;
  request.detection.enemy_color = ArmorColor::Blue;
  request.detection.max_pair_aspect = 6;
  request.strip_height_m = .093427;
  request.bottom_separation_m = .108873;
  request.guide_mode = GuideMode::Disabled;
  request.pose_valid = false;
  return request;
}

class Runner {
 public:
  Runner(const NpuVisionConfig& config, const Options& options)
      : config_(config), options_(options), worker_(config_, false) {
    std::vector<std::filesystem::path> paths;
    for (const auto& entry : std::filesystem::directory_iterator(options_.frames_dir)) {
      if (entry.is_regular_file() && entry.path().extension() == ".ppm")
        paths.push_back(entry.path());
    }
    std::sort(paths.begin(), paths.end());
    if (paths.empty()) throw std::runtime_error("no PPM frames");
    for (const auto& path : paths) {
      auto image = companion::readPpm(path.string());
      if (!image || image->width != config_.width || image->height != config_.height)
        throw std::runtime_error("frame geometry mismatch: " + path.string());
      frames_.push_back({path.filename().string(),
                         std::make_shared<const PpmImage>(std::move(*image))});
    }
  }

  Json Run() {
    Json output{{"model_path", config_.model_path},
                {"pipeline_slots", config_.pipeline_slots},
                {"frames", Json::array()},
                {"seven", Json{{"observed", Json::array()}}},
                {"burst30",
                 Json{{"attempts", Json::array()}, {"observed", Json::array()}}}};
    for (const auto& frame : frames_) {
      output["frames"].push_back(frame.name);
    }

    uint64_t sequence = 1;
    const auto run_start = Clock::now();
    uint64_t last_stamp = 1000000;
    const auto currentStamp = [&]() {
      const auto elapsed_us =
          std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - run_start)
              .count();
      return std::max(last_stamp + 1, 1000000 + static_cast<uint64_t>(elapsed_us));
    };
    const auto nextStamp = [&]() {
      last_stamp = currentStamp();
      return last_stamp;
    };
    for (const auto& frame : frames_) {
      const uint64_t this_stamp = nextStamp();
      auto result = RunOne(frame, this_stamp, sequence);
      if (!result)
        throw std::runtime_error("seven-frame request produced no pollable result");
      (*result)["frame"] = frame.name;
      output["seven"]["observed"].push_back(*result);
      ++sequence;
    }
    output["seven"]["stats"] = StatsJson(worker_.stats());

    const auto burst_start = Clock::now();
    uint64_t burst_sequence = 1001;
    std::unordered_map<uint64_t, std::string> sequence_frames;
    std::size_t accepted = 0;
    const auto before_burst = worker_.stats();
    const auto tick = std::chrono::microseconds(33333);
    for (int index = 0; index < options_.burst_frames; ++index) {
      const auto deadline = burst_start + tick * (index + 1);
      while (Clock::now() < deadline) {
        if (auto result = worker_.poll(currentStamp(), 5000000)) {
          auto json = ResultJson(*result, "");
          json["frame"] = sequence_frames.at(result->sequence);
          output["burst30"]["observed"].push_back(std::move(json));
        }
        const auto remaining = deadline - Clock::now();
        std::this_thread::sleep_for(
            std::min(std::chrono::milliseconds(1),
                     std::chrono::duration_cast<std::chrono::milliseconds>(remaining)));
      }
      const auto& frame = frames_[static_cast<std::size_t>(index) % frames_.size()];
      const uint64_t this_stamp = nextStamp();
      auto request = MakeRequest(config_, frame.image, this_stamp, burst_sequence);
      const bool is_accepted = worker_.submit(request);
      if (is_accepted) {
        ++accepted;
        sequence_frames.emplace(burst_sequence, frame.name);
      } else {
        const auto stats = worker_.stats();
        if (stats.submit_stopped != 0)
          throw std::runtime_error("worker stopped during burst");
      }
      output["burst30"]["attempts"].push_back(
          {{"sequence", burst_sequence},
           {"stamp", this_stamp},
           {"frame", frame.name},
           {"accepted", is_accepted}});
      ++burst_sequence;
    }

    const auto drain_deadline = Clock::now() + std::chrono::seconds(3);
    std::optional<VisionWorkerStats> settled_stats;
    bool drain_complete = false;
    while (Clock::now() < drain_deadline) {
      bool consumed = false;
      if (auto result = worker_.poll(currentStamp(), 5000000)) {
        auto json = ResultJson(*result, "");
        json["frame"] = sequence_frames.at(result->sequence);
        output["burst30"]["observed"].push_back(std::move(json));
        consumed = true;
      }
      const auto stats = worker_.stats();
      const bool accounted =
          stats.completed + stats.pending_replaced >= stats.submitted;
      const auto same_settled_stats = [](const VisionWorkerStats& left,
                                         const VisionWorkerStats& right) {
        return left.submitted == right.submitted &&
               left.completed == right.completed &&
               left.pending_replaced == right.pending_replaced &&
               left.result_replaced == right.result_replaced &&
               left.submit_invalid == right.submit_invalid &&
               left.submit_busy == right.submit_busy &&
               left.submit_stopped == right.submit_stopped &&
               left.poll_busy == right.poll_busy &&
               left.stale == right.stale && left.future == right.future &&
               left.failed == right.failed && left.fatal == right.fatal;
      };
      if (!consumed && accounted && settled_stats &&
          same_settled_stats(*settled_stats, stats)) {
        drain_complete = true;
        break;
      }
      settled_stats = !consumed && accounted
                          ? std::optional<VisionWorkerStats>(stats)
                          : std::nullopt;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const auto final_stats = worker_.stats();
    output["burst30"]["stats"] = StatsJson(final_stats);
    output["burst30"]["requested"] = options_.burst_frames;
    output["burst30"]["attempted"] = options_.burst_frames;
    output["burst30"]["accepted"] = accepted;
    output["burst30"]["submit_busy"] =
        final_stats.submit_busy - before_burst.submit_busy;
    output["burst30"]["submit_invalid"] =
        final_stats.submit_invalid - before_burst.submit_invalid;
    output["burst30"]["drain_complete"] = drain_complete;
    output["burst30"]["duration_s"] =
        std::chrono::duration<double>(Clock::now() - burst_start).count();
    return output;
  }

 private:
  struct Frame {
    std::string name;
    std::shared_ptr<const PpmImage> image;
  };

  std::optional<Json> RunOne(const Frame& frame, uint64_t stamp, uint64_t sequence) {
    auto request = MakeRequest(config_, frame.image, stamp, sequence);
    while (!worker_.submit(request)) {
      if (worker_.stats().submit_stopped != 0)
        throw std::runtime_error("worker stopped during seven-frame pass");
      std::this_thread::yield();
    }
    return PollUntil(worker_, stamp, 5000000);
  }

  static std::optional<Json> PollUntil(VisionWorker& worker, uint64_t now,
                                       uint64_t timeout_us) {
    const auto deadline = Clock::now() + std::chrono::seconds(5);
    while (Clock::now() < deadline) {
      if (auto result = worker.poll(now + 1, timeout_us)) {
        return ResultJson(*result, "");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return std::nullopt;
  }

  NpuVisionConfig config_;
  Options options_;
  std::vector<Frame> frames_;
  VisionWorker worker_;
};

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = Parse(argc, argv);
    const Json document = ReadJson(options.npu_config);
    const NpuVisionConfig config =
        companion::parseNpuVisionConfig(NpuConfigNode(document));

    const Json pointer_probe = [&]() {
      RuntimeModel first(config.model_path, config.library_path);
      RuntimeModel second(config.model_path, config.library_path);
      void* const first_input = first.inputData();
      void* const first_output = first.outputData();
      void* const second_input = second.inputData();
      void* const second_output = second.outputData();
      return Json{
          {"first",
           {{"input", PointerString(first_input)},
            {"output", PointerString(first_output)},
            {"input_tensor", TensorJson(first.input())},
            {"output_tensor", TensorJson(first.output())},
            {"model_target", first.modelTarget()}}},
          {"second",
           {{"input", PointerString(second_input)},
            {"output", PointerString(second_output)},
            {"input_tensor", TensorJson(second.input())},
            {"output_tensor", TensorJson(second.output())},
            {"model_target", second.modelTarget()}}},
          {"inputs_distinct", first_input != second_input},
          {"outputs_distinct", first_output != second_output},
          {"scope", "independent probe RuntimeModel instances; not worker pointers"}};
    }();
    Runner runner(config, options);
    Json output = runner.Run();
    output["pointer_probe"] = pointer_probe;

    std::ofstream file(options.output);
    if (!file) throw std::runtime_error("cannot open output");
    file << output.dump(2) << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
