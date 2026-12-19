#include "companion/npu_vision.hpp"
#include "companion/vision.hpp"
#include "companion/vision_worker.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using companion::ArmorColor;
using companion::GuideMode;
using companion::NpuVisionConfig;
using companion::PpmImage;
using companion::VisionRequest;
using companion::VisionResult;
using companion::VisionWorker;
using companion::VisionWorkerStats;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

struct Options {
  std::filesystem::path npu_config;
  std::filesystem::path frames_dir;
  std::filesystem::path output;
};

Options Parse(int argc, char **argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string key = argv[index];
    const auto value = [&]() -> std::string {
      if (++index >= argc) throw std::runtime_error("missing value for " + key);
      return argv[index];
    };
    if (key == "--npu-config")
      options.npu_config = value();
    else if (key == "--frames-dir")
      options.frames_dir = value();
    else if (key == "--output")
      options.output = value();
    else
      throw std::runtime_error("unknown option: " + key);
  }
  if (options.npu_config.empty() || options.frames_dir.empty() ||
      options.output.empty())
    throw std::runtime_error(
        "usage: slot_defer_gate --npu-config PATH --frames-dir DIR --output PATH");
  return options;
}

Json ReadJson(const std::filesystem::path &path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open JSON: " + path.string());
  Json document;
  input >> document;
  return document;
}

Json NpuConfigNode(const Json &document) {
  if (document.contains("companion"))
    return document.at("companion").at("vision").at("npu");
  if (document.contains("npu")) return document.at("npu");
  return document;
}

Json PnpJson(const companion::RmArmorDetection &pnp) {
  Json corners = Json::array();
  for (const auto &corner : pnp.corners)
    corners.push_back({corner.x(), corner.y()});
  return Json{{"valid", pnp.valid},
              {"position_camera_m",
               {pnp.position_camera_m.x(), pnp.position_camera_m.y(),
                pnp.position_camera_m.z()}},
              {"reprojection_error_px", pnp.reprojection_error_px},
              {"corners", std::move(corners)}};
}

Json ResultJson(const VisionResult &result, const std::string &frame) {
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
               {result.pnp_body_m.x(), result.pnp_body_m.y(),
                result.pnp_body_m.z()}},
              {"world_valid", result.world_valid},
              {"world",
               {result.world.x(), result.world.y(), result.world.z()}},
              {"npu_stage_ms", result.npu_stage_ms},
              {"npu_pnp_ms", result.npu_pnp_ms},
              {"npu_world_ms", result.npu_world_ms},
              {"compute_ms", result.compute_ms},
              {"error", result.error}};
}

Json StatsJson(const VisionWorkerStats &stats) {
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
              {"forward_decode_overlap_samples",
               stats.forward_decode_overlap_samples}};
}

VisionRequest MakeRequest(const NpuVisionConfig &config,
                          const std::shared_ptr<const PpmImage> &image,
                          std::uint64_t stamp, std::uint64_t sequence) {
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

Json Run(const NpuVisionConfig &config, const Options &options) {
  struct Frame {
    std::string name;
    std::shared_ptr<const PpmImage> image;
  };

  std::vector<std::filesystem::path> paths;
  for (const auto &entry :
       std::filesystem::directory_iterator(options.frames_dir)) {
    if (entry.is_regular_file() && entry.path().extension() == ".ppm")
      paths.push_back(entry.path());
  }
  std::sort(paths.begin(), paths.end());
  if (paths.empty()) throw std::runtime_error("no PPM frames");

  std::vector<Frame> frames;
  for (const auto &path : paths) {
    auto image = companion::readPpm(path.string());
    if (!image || image->width != config.width ||
        image->height != config.height)
      throw std::runtime_error("frame geometry mismatch: " + path.string());
    frames.push_back({path.filename().string(),
                      std::make_shared<const PpmImage>(std::move(*image))});
  }

  std::vector<std::optional<VisionResult>> results(frames.size() + 1);
  VisionWorkerStats stats;
  {
    VisionWorker worker(config, false);
    constexpr std::uint64_t kStampBase = 2000000;
    constexpr auto kPairGap = std::chrono::milliseconds(5);
    constexpr auto kResultTimeout = std::chrono::seconds(10);
    std::uint64_t stamp = kStampBase;
    std::size_t collected = 0;

    for (std::size_t base = 0; base < frames.size(); base += 2) {
      const std::size_t end = std::min(frames.size(), base + 2);
      for (std::size_t index = base; index < end; ++index) {
        if (index != base) std::this_thread::sleep_for(kPairGap);
        stamp += 1000;
        VisionRequest request =
            MakeRequest(config, frames[index].image, stamp, index + 1);
        while (!worker.submit(request)) {
          const auto current = worker.stats();
          if (current.submit_stopped != 0 || current.fatal != 0)
            throw std::runtime_error("worker stopped during gate submit");
          std::this_thread::yield();
        }
      }

      const auto deadline = Clock::now() + kResultTimeout;
      while (Clock::now() < deadline) {
        if (auto result = worker.poll(stamp + 1, 10000000)) {
          const std::uint64_t sequence = result->sequence;
          if (sequence == 0 || sequence > frames.size() ||
              results[sequence].has_value())
            throw std::runtime_error("unexpected result sequence");
          results[sequence] = std::move(*result);
          ++collected;
        }
        bool pair_complete = true;
        for (std::size_t index = base; index < end; ++index)
          pair_complete = pair_complete && results[index + 1].has_value();
        if (pair_complete) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      for (std::size_t index = base; index < end; ++index)
        if (!results[index + 1])
          throw std::runtime_error("paired gate request produced no result");
    }
    if (collected != frames.size())
      throw std::runtime_error("gate did not collect every PPM result");
    stats = worker.stats();
  }

  Json output{{"model_path", config.model_path},
              {"pipeline_slots", config.pipeline_slots},
              {"defer_decode_until_next_forward",
               config.defer_decode_until_next_forward},
              {"pair_gap_ms", 5},
              {"frames", Json::array()},
              {"results", Json::array()},
              {"stats", StatsJson(stats)}};
  for (std::size_t index = 0; index < frames.size(); ++index) {
    output["frames"].push_back(
        {{"sequence", index + 1}, {"frame", frames[index].name}});
    output["results"].push_back(
        ResultJson(*results[index + 1], frames[index].name));
  }
  return output;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const Options options = Parse(argc, argv);
    const NpuVisionConfig config =
        companion::parseNpuVisionConfig(NpuConfigNode(ReadJson(options.npu_config)));
    const Json output = Run(config, options);
    std::ofstream file(options.output);
    if (!file) throw std::runtime_error("cannot open output");
    file << output.dump(2) << '\n';
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
