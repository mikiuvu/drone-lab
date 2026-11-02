#include "cviruntime.h"
#include "npu_armor_decode.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using drone_sim::research::ArmorImage;
using drone_sim::research::ArmorLetterbox;

namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 480;
constexpr std::size_t kImageCount = 3u * kWidth * kHeight;
constexpr std::size_t kCOutputCount = 21u * 6300u;
constexpr const char *kPrefixInputName = "images_raw";
constexpr const char *kPrefixOutputName = "scaled_input_Conv";
constexpr const char *kCInputName = "images";
constexpr const char *kCOutputName = "graph_output_cast_0_Concat_f32";

double elapsed_ms(Clock::time_point begin) {
  return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

std::string hex_u64(std::uint64_t value) {
  std::ostringstream stream;
  stream << std::hex << std::setfill('0') << std::setw(16) << value;
  return stream.str();
}

std::uint64_t fnv1a(const void *data, std::size_t bytes, std::uint64_t hash = 1469598103934665603ull) {
  const auto *values = static_cast<const std::uint8_t *>(data);
  for (std::size_t index = 0; index < bytes; ++index) {
    hash ^= values[index];
    hash *= 1099511628211ull;
  }
  return hash;
}

template <typename T>
T load_symbol(void *library, const char *name) {
  dlerror();
  void *address = dlsym(library, name);
  const char *error = dlerror();
  if (error != nullptr || address == nullptr) {
    throw std::runtime_error(std::string("missing runtime symbol ") + name + ": " +
                             (error == nullptr ? "unknown" : error));
  }
  return reinterpret_cast<T>(address);
}

struct RuntimeApi {
  CVI_RC (*register_model)(const char *, CVI_MODEL_HANDLE *) = nullptr;
  CVI_RC (*cleanup_model)(CVI_MODEL_HANDLE) = nullptr;
  CVI_RC (*get_tensors)(CVI_MODEL_HANDLE, CVI_TENSOR **, int32_t *, CVI_TENSOR **, int32_t *) = nullptr;
  CVI_RC (*forward)(CVI_MODEL_HANDLE, CVI_TENSOR[], int32_t, CVI_TENSOR[], int32_t) = nullptr;
  void *(*tensor_ptr)(CVI_TENSOR *) = nullptr;
};

RuntimeApi resolve_api(void *library) {
  RuntimeApi api;
  api.register_model = load_symbol<decltype(api.register_model)>(library, "CVI_NN_RegisterModel");
  api.cleanup_model = load_symbol<decltype(api.cleanup_model)>(library, "CVI_NN_CleanupModel");
  api.get_tensors = load_symbol<decltype(api.get_tensors)>(library, "CVI_NN_GetInputOutputTensors");
  api.forward = load_symbol<decltype(api.forward)>(library, "CVI_NN_Forward");
  api.tensor_ptr = load_symbol<decltype(api.tensor_ptr)>(library, "CVI_NN_TensorPtr");
  return api;
}

struct ModelSession {
  ModelSession(const RuntimeApi &api_value, const std::string &path)
      : api(api_value) {
    if (api.register_model(path.c_str(), &model) != 0 || model == nullptr) {
      throw std::runtime_error("CVI_NN_RegisterModel failed: " + path);
    }
    if (api.get_tensors(model, &inputs, &input_count, &outputs, &output_count) != 0) {
      throw std::runtime_error("CVI_NN_GetInputOutputTensors failed: " + path);
    }
    if (inputs == nullptr || outputs == nullptr || input_count != 1 || output_count != 1) {
      throw std::runtime_error("model must expose one input and one output: " + path);
    }
  }

  ~ModelSession() {
    if (model != nullptr) {
      api.cleanup_model(model);
    }
  }

  ModelSession(const ModelSession &) = delete;
  ModelSession &operator=(const ModelSession &) = delete;

  void run() {
    if (api.forward(model, inputs, input_count, outputs, output_count) != 0) {
      throw std::runtime_error("CVI_NN_Forward failed");
    }
  }

  CVI_TENSOR &input() const { return inputs[0]; }
  CVI_TENSOR &output() const { return outputs[0]; }
  void *input_ptr() const { return api.tensor_ptr(&inputs[0]); }
  void *output_ptr() const { return api.tensor_ptr(&outputs[0]); }

  const RuntimeApi &api;
  CVI_MODEL_HANDLE model{nullptr};
  CVI_TENSOR *inputs{nullptr};
  CVI_TENSOR *outputs{nullptr};
  int32_t input_count{0};
  int32_t output_count{0};
};

std::string tensor_name(const CVI_TENSOR &tensor) {
  return tensor.name == nullptr ? std::string() : std::string(tensor.name);
}

std::string tensor_json(const CVI_TENSOR &tensor) {
  std::ostringstream stream;
  stream << "{\"name\":\"" << tensor_name(tensor) << "\",\"format\":" << static_cast<int>(tensor.fmt)
         << ",\"count\":" << tensor.count << ",\"mem_size\":" << tensor.mem_size
         << ",\"qscale\":" << tensor.qscale << ",\"zero_point\":" << tensor.zero_point
         << ",\"pixel_format\":" << static_cast<int>(tensor.pixel_format) << "}";
  return stream.str();
}

void require_tensor(const CVI_TENSOR &tensor, const std::string &label, const std::string &name,
                    CVI_FMT format, std::size_t count, std::size_t bytes,
                    int pixel_format = -1) {
  if (tensor_name(tensor) != name || tensor.fmt != format || tensor.count != count ||
      tensor.mem_size != bytes || tensor.qscale != 1.0f || tensor.zero_point != 0) {
    throw std::runtime_error(label + " tensor contract mismatch: " + tensor_json(tensor));
  }
  if (pixel_format >= 0 && static_cast<int>(tensor.pixel_format) != pixel_format) {
    throw std::runtime_error(label + " pixel format mismatch: " + tensor_json(tensor));
  }
}

void validate_models(const ModelSession &prefix, const ModelSession &c_a, const ModelSession &c_b) {
  require_tensor(prefix.input(), "prefix input", kPrefixInputName, CVI_FMT_UINT8,
                 kImageCount, kImageCount, static_cast<int>(CVI_NN_PIXEL_RGB_PLANAR));
  require_tensor(prefix.output(), "prefix output", kPrefixOutputName, CVI_FMT_BF16,
                 kImageCount, kImageCount * sizeof(std::uint16_t));
  for (const auto *session : {&c_a, &c_b}) {
    require_tensor(session->input(), "C input", kCInputName, CVI_FMT_BF16,
                   kImageCount, kImageCount * sizeof(std::uint16_t));
    require_tensor(session->output(), "C output", kCOutputName, CVI_FMT_FP32,
                   kCOutputCount, kCOutputCount * sizeof(float));
  }
}

void skip_space(const std::vector<std::uint8_t> &data, std::size_t &offset) {
  while (offset < data.size()) {
    if (data[offset] == '#') {
      while (offset < data.size() && data[offset] != '\n') ++offset;
      continue;
    }
    const unsigned char value = data[offset];
    if (value != ' ' && value != '\t' && value != '\r' && value != '\n') break;
    ++offset;
  }
}

std::string ppm_token(const std::vector<std::uint8_t> &data, std::size_t &offset) {
  skip_space(data, offset);
  const std::size_t begin = offset;
  while (offset < data.size() && data[offset] != ' ' && data[offset] != '\t' &&
         data[offset] != '\r' && data[offset] != '\n' && data[offset] != '#') {
    ++offset;
  }
  if (begin == offset) throw std::runtime_error("empty PPM token");
  return std::string(reinterpret_cast<const char *>(data.data() + begin), offset - begin);
}

std::vector<std::uint8_t> read_ppm(const fs::path &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) throw std::runtime_error("cannot open PPM: " + path.string());
  std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(stream)),
                                 std::istreambuf_iterator<char>());
  std::size_t offset = 0;
  if (ppm_token(data, offset) != "P6") throw std::runtime_error("PPM is not P6");
  if (std::stoi(ppm_token(data, offset)) != kWidth ||
      std::stoi(ppm_token(data, offset)) != kHeight ||
      std::stoi(ppm_token(data, offset)) != 255) {
    throw std::runtime_error("unexpected PPM dimensions or maxval");
  }
  if (offset >= data.size() ||
      (data[offset] != ' ' && data[offset] != '\t' &&
       data[offset] != '\r' && data[offset] != '\n')) {
    throw std::runtime_error("missing PPM raster separator");
  }
  if (data[offset] == '\r' && offset + 1 < data.size() && data[offset + 1] == '\n') {
    offset += 2;
  } else {
    ++offset;
  }
  if (data.size() - offset != kImageCount) throw std::runtime_error("unexpected PPM raster size");
  return std::vector<std::uint8_t>(data.begin() + static_cast<std::ptrdiff_t>(offset), data.end());
}

std::vector<std::uint8_t> make_sweep() {
  std::vector<std::uint8_t> rgb(kImageCount);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      const std::uint32_t r = static_cast<std::uint32_t>(x) % 256u;
      const std::size_t i = (static_cast<std::size_t>(y) * kWidth + x) * 3u;
      rgb[i] = static_cast<std::uint8_t>(r);
      rgb[i + 1] = static_cast<std::uint8_t>(255u - r);
      rgb[i + 2] = static_cast<std::uint8_t>((197u * r) % 256u);
    }
  }
  return rgb;
}

struct Fixture {
  std::string name;
  std::vector<std::uint8_t> rgb;
};

std::vector<Fixture> load_fixtures(const fs::path &fixture_root, bool include_sweep) {
  const std::vector<std::string> names = {
      "frame_000006.ppm", "frame_000300.ppm", "frame_000700.ppm", "frame_000842.ppm",
      "frame_001100.ppm", "frame_001400.ppm", "frame_001600.ppm"};
  std::vector<Fixture> fixtures;
  for (const auto &name : names) {
    fixtures.push_back({name.substr(0, name.size() - 4), read_ppm(fixture_root / name)});
  }
  if (include_sweep) {
    fixtures.push_back({"sweep_all256_rgb", make_sweep()});
  }
  return fixtures;
}

std::vector<std::uint16_t> cpu_truncated_bf16(const std::vector<std::uint8_t> &rgb) {
  std::vector<std::uint16_t> result(kImageCount);
  for (int channel = 0; channel < 3; ++channel) {
    for (int y = 0; y < kHeight; ++y) {
      for (int x = 0; x < kWidth; ++x) {
        const std::size_t source = (static_cast<std::size_t>(y) * kWidth + x) * 3u +
                                   static_cast<std::size_t>(channel);
        const float normalized = static_cast<float>(rgb[source]) / 255.0f;
        std::uint32_t bits = 0;
        std::memcpy(&bits, &normalized, sizeof(bits));
        result[static_cast<std::size_t>(channel) * kWidth * kHeight +
               static_cast<std::size_t>(y) * kWidth + x] =
            static_cast<std::uint16_t>(bits >> 16);
      }
    }
  }
  return result;
}

bool ranges_overlap(const void *first, std::size_t first_bytes, const void *second,
                    std::size_t second_bytes) {
  const auto a = reinterpret_cast<std::uintptr_t>(first);
  const auto b = reinterpret_cast<std::uintptr_t>(second);
  if (a > std::numeric_limits<std::uintptr_t>::max() - first_bytes ||
      b > std::numeric_limits<std::uintptr_t>::max() - second_bytes) {
    throw std::runtime_error("pointer range overflows uintptr_t");
  }
  return a < b + second_bytes && b < a + first_bytes;
}

void write_bytes(const fs::path &path, const void *data, std::size_t bytes) {
  fs::create_directories(path.parent_path());
  std::ofstream stream(path, std::ios::binary);
  if (!stream) throw std::runtime_error("cannot write " + path.string());
  stream.write(static_cast<const char *>(data), static_cast<std::streamsize>(bytes));
  if (!stream) throw std::runtime_error("failed writing " + path.string());
}

std::int64_t count_u16_diff(const std::uint16_t *left, const std::uint16_t *right,
                            std::size_t count) {
  std::int64_t diff = 0;
  for (std::size_t i = 0; i < count; ++i) diff += left[i] != right[i];
  return diff;
}

std::int64_t count_f32_diff(const float *left, const float *right, std::size_t count) {
  std::int64_t diff = 0;
  for (std::size_t i = 0; i < count; ++i) {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    std::memcpy(&a, &left[i], sizeof(a));
    std::memcpy(&b, &right[i], sizeof(b));
    diff += a != b;
  }
  return diff;
}

std::int64_t count_nonfinite(const float *values, std::size_t count) {
  std::int64_t result = 0;
  for (std::size_t i = 0; i < count; ++i) result += !std::isfinite(values[i]);
  return result;
}

struct StageSample {
  double write_ms{0};
  double prefix_ms{0};
  double handoff_ms{0};
  double c_ms{0};
  double total_ms{0};
};

struct Summary {
  double mean{0};
  double p50{0};
  double p95{0};
  double max{0};
};

Summary summarize(std::vector<double> values) {
  if (values.empty()) return {};
  std::sort(values.begin(), values.end());
  Summary result;
  result.mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
  result.p50 = values[values.size() / 2];
  result.p95 = values[std::min(values.size() - 1, static_cast<std::size_t>(values.size() * 0.95))];
  result.max = values.back();
  return result;
}

std::string summary_json(const std::vector<double> &values) {
  const auto s = summarize(values);
  std::ostringstream stream;
  stream << "{\"mean_ms\":" << s.mean << ",\"p50_ms\":" << s.p50
         << ",\"p95_ms\":" << s.p95 << ",\"max_ms\":" << s.max << "}";
  return stream.str();
}

int run_gate(const fs::path &fixture_root, const fs::path &output_root,
             ModelSession &prefix, ModelSession &c_a, ModelSession &c_b) {
  const auto fixtures = load_fixtures(fixture_root, true);
  std::ostringstream report;
  report << "{\"schema\":\"two-model-board-gate/v1\",\"cases\":[";
  std::int64_t total_production_cpu_diff = 0;
  std::int64_t total_prefix_production_diff = 0;
  std::int64_t total_prefix_cpu_diff = 0;
  std::int64_t total_handoff_diff = 0;
  std::int64_t total_c_diff = 0;
  std::int64_t total_nonfinite = 0;
  bool first_case = true;

  for (const auto &fixture : fixtures) {
    const ArmorImage image{fixture.rgb.data(), kWidth, kHeight};
    const ArmorLetterbox box =
        drone_sim::research::armorLetterbox(image, kWidth, kHeight);
    if (!box.valid || box.resized_width != kWidth || box.resized_height != kHeight ||
        box.pad_x != 0 || box.pad_y != 0) {
      throw std::runtime_error("production letterbox is not identity for " + fixture.name);
    }

    auto *c_a_input = static_cast<std::uint16_t *>(c_a.input_ptr());
    auto *prefix_input = static_cast<std::uint8_t *>(prefix.input_ptr());
    if (!drone_sim::research::writeArmorInputRgbBf16To(
            image, box, c_a_input, c_a.input().count)) {
      throw std::runtime_error("production BF16 writer failed for " + fixture.name);
    }
    std::vector<std::uint16_t> production(c_a_input, c_a_input + kImageCount);
    const auto expected_cpu = cpu_truncated_bf16(fixture.rgb);

    c_a.run();
    auto *c_a_output = static_cast<float *>(c_a.output_ptr());
    std::vector<float> c_a_values(c_a_output, c_a_output + kCOutputCount);

    if (!drone_sim::research::writeArmorInputRgbU8To(
            image, box, prefix_input, prefix.input().count)) {
      throw std::runtime_error("production U8 writer failed for " + fixture.name);
    }
    std::vector<std::uint8_t> prefix_input_values(prefix_input, prefix_input + kImageCount);
    prefix.run();
    auto *prefix_output = static_cast<std::uint16_t *>(prefix.output_ptr());
    std::vector<std::uint16_t> prefix_values(prefix_output, prefix_output + kImageCount);

    auto *c_b_input = static_cast<std::uint16_t *>(c_b.input_ptr());
    const bool overlap = ranges_overlap(prefix_output, kImageCount * sizeof(std::uint16_t),
                                        c_b_input, kImageCount * sizeof(std::uint16_t));
    std::memmove(c_b_input, prefix_output, kImageCount * sizeof(std::uint16_t));
    std::vector<std::uint16_t> handoff(c_b_input, c_b_input + kImageCount);

    c_b.run();
    auto *c_b_output = static_cast<float *>(c_b.output_ptr());
    std::vector<float> c_b_values(c_b_output, c_b_output + kCOutputCount);

    const auto production_cpu_diff =
        count_u16_diff(production.data(), expected_cpu.data(), kImageCount);
    const auto prefix_production_diff =
        count_u16_diff(prefix_values.data(), production.data(), kImageCount);
    const auto prefix_cpu_diff =
        count_u16_diff(prefix_values.data(), expected_cpu.data(), kImageCount);
    const auto handoff_diff =
        count_u16_diff(handoff.data(), prefix_values.data(), kImageCount);
    const auto c_diff =
        count_f32_diff(c_a_values.data(), c_b_values.data(), kCOutputCount);
    const auto nonfinite =
        count_nonfinite(c_a_values.data(), kCOutputCount) +
        count_nonfinite(c_b_values.data(), kCOutputCount);

    total_production_cpu_diff += production_cpu_diff;
    total_prefix_production_diff += prefix_production_diff;
    total_prefix_cpu_diff += prefix_cpu_diff;
    total_handoff_diff += handoff_diff;
    total_c_diff += c_diff;
    total_nonfinite += nonfinite;

    std::vector<std::uint32_t> expanded(kImageCount);
    for (std::size_t i = 0; i < kImageCount; ++i) {
      expanded[i] = static_cast<std::uint32_t>(production[i]) << 16;
    }
    write_bytes(output_root / "production-bf16" / (fixture.name + ".u16.bin"),
                production.data(), production.size() * sizeof(std::uint16_t));
    write_bytes(output_root / "production-bf16-expanded" / (fixture.name + ".u32.bin"),
                expanded.data(), expanded.size() * sizeof(std::uint32_t));
    write_bytes(output_root / "prefix-u8" / (fixture.name + ".u8.bin"),
                prefix_input_values.data(), prefix_input_values.size());
    write_bytes(output_root / "prefix-bf16" / (fixture.name + ".u16.bin"),
                prefix_values.data(), prefix_values.size() * sizeof(std::uint16_t));
    write_bytes(output_root / "handoff-bf16" / (fixture.name + ".u16.bin"),
                handoff.data(), handoff.size() * sizeof(std::uint16_t));
    write_bytes(output_root / "c-a" / (fixture.name + ".f32.bin"),
                c_a_values.data(), c_a_values.size() * sizeof(float));
    write_bytes(output_root / "c-b" / (fixture.name + ".f32.bin"),
                c_b_values.data(), c_b_values.size() * sizeof(float));

    if (!first_case) report << ',';
    first_case = false;
    report << "{\"frame\":\"" << fixture.name << "\","
           << "\"production_vs_cpu_diff\":" << production_cpu_diff << ','
           << "\"prefix_vs_production_diff\":" << prefix_production_diff << ','
           << "\"prefix_vs_cpu_diff\":" << prefix_cpu_diff << ','
           << "\"handoff_diff\":" << handoff_diff << ','
           << "\"c_diff\":" << c_diff << ','
           << "\"nonfinite\":" << nonfinite << ','
           << "\"overlap\":" << (overlap ? "true" : "false") << ','
           << "\"handoff_method\":\"memmove\"}";
    std::cout << fixture.name << " production_cpu=" << production_cpu_diff
              << " prefix_production=" << prefix_production_diff
              << " handoff=" << handoff_diff << " c=" << c_diff
              << " nonfinite=" << nonfinite << std::endl;
  }

  const bool passed = total_production_cpu_diff == 0 &&
                      total_prefix_production_diff == 0 && total_prefix_cpu_diff == 0 &&
                      total_handoff_diff == 0 && total_c_diff == 0 && total_nonfinite == 0;
  report << "],\"summary\":{\"production_vs_cpu_diff\":" << total_production_cpu_diff
         << ",\"prefix_vs_production_diff\":" << total_prefix_production_diff
         << ",\"prefix_vs_cpu_diff\":" << total_prefix_cpu_diff
         << ",\"handoff_diff\":" << total_handoff_diff
         << ",\"c_diff\":" << total_c_diff
         << ",\"nonfinite\":" << total_nonfinite
         << ",\"status\":\"" << (passed ? "PASS" : "FAIL") << "\"}}";
  const std::string report_text = report.str();
  write_bytes(output_root / "gate-report-base.json", report_text.data(), report_text.size());
  return passed ? 0 : 1;
}

int run_benchmark(const fs::path &fixture_root, const fs::path &output,
                  const std::string &case_name, int warmup, int iterations,
                  ModelSession &prefix, ModelSession &c_a, ModelSession &c_b) {
  const auto fixtures = load_fixtures(fixture_root, false);
  std::vector<StageSample> samples;
  samples.reserve(iterations);
  std::uint64_t aggregate_hash = 1469598103934665603ull;

  auto execute_once = [&](std::size_t frame_index, bool measure) -> StageSample {
    const auto &fixture = fixtures[frame_index % fixtures.size()];
    const ArmorImage image{fixture.rgb.data(), kWidth, kHeight};
    const ArmorLetterbox box =
        drone_sim::research::armorLetterbox(image, kWidth, kHeight);
    StageSample sample;
    const auto total_begin = Clock::now();
    const float *measured_output = nullptr;

    if (case_name == "a") {
      const auto write_begin = Clock::now();
      auto *input = static_cast<std::uint16_t *>(c_a.input_ptr());
      if (!drone_sim::research::writeArmorInputRgbBf16To(
              image, box, input, c_a.input().count)) {
        throw std::runtime_error("A BF16 writer failed");
      }
      sample.write_ms = elapsed_ms(write_begin);
      const auto c_begin = Clock::now();
      c_a.run();
      sample.c_ms = elapsed_ms(c_begin);
      measured_output = static_cast<float *>(c_a.output_ptr());
    } else {
      const auto write_begin = Clock::now();
      auto *input = static_cast<std::uint8_t *>(prefix.input_ptr());
      if (!drone_sim::research::writeArmorInputRgbU8To(
              image, box, input, prefix.input().count)) {
        throw std::runtime_error("B U8 writer failed");
      }
      sample.write_ms = elapsed_ms(write_begin);

      const auto prefix_begin = Clock::now();
      prefix.run();
      sample.prefix_ms = elapsed_ms(prefix_begin);

      const auto handoff_begin = Clock::now();
      auto *source = static_cast<std::uint16_t *>(prefix.output_ptr());
      auto *destination = static_cast<std::uint16_t *>(c_b.input_ptr());
      std::memmove(destination, source, kImageCount * sizeof(std::uint16_t));
      sample.handoff_ms = elapsed_ms(handoff_begin);

      const auto c_begin = Clock::now();
      c_b.run();
      sample.c_ms = elapsed_ms(c_begin);
      measured_output = static_cast<float *>(c_b.output_ptr());
    }
    sample.total_ms = elapsed_ms(total_begin);
    if (measure) {
      aggregate_hash =
          fnv1a(measured_output, kCOutputCount * sizeof(float), aggregate_hash);
    }
    return sample;
  };

  for (int i = 0; i < warmup; ++i) execute_once(static_cast<std::size_t>(i), false);
  for (int i = 0; i < iterations; ++i) {
    samples.push_back(execute_once(static_cast<std::size_t>(i), true));
  }

  std::vector<double> write_values, prefix_values, handoff_values, c_values, total_values;
  for (const auto &sample : samples) {
    write_values.push_back(sample.write_ms);
    prefix_values.push_back(sample.prefix_ms);
    handoff_values.push_back(sample.handoff_ms);
    c_values.push_back(sample.c_ms);
    total_values.push_back(sample.total_ms);
  }

  std::ostringstream report;
  report << "{\"schema\":\"two-model-benchmark/v1\",\"case\":\"" << case_name
         << "\",\"warmup\":" << warmup << ",\"iterations\":" << iterations
         << ",\"fixture_count\":" << fixtures.size()
         << ",\"aggregate_output_fnv1a64\":\"" << hex_u64(aggregate_hash) << "\","
         << "\"write\":" << summary_json(write_values) << ','
         << "\"prefix_forward\":" << summary_json(prefix_values) << ','
         << "\"handoff\":" << summary_json(handoff_values) << ','
         << "\"c_forward\":" << summary_json(c_values) << ','
         << "\"total\":" << summary_json(total_values) << '}';
  write_bytes(output, report.str().data(), report.str().size());
  std::cout << report.str() << std::endl;
  return 0;
}

struct Options {
  std::string mode;
  std::string library;
  std::string prefix_model;
  std::string c_model;
  std::string fixture_root;
  std::string output;
  std::string case_name;
  int warmup{10};
  int iterations{100};
};

Options parse_options(int argc, char **argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error("missing value for " + arg);
      return argv[i];
    };
    if (arg == "--mode") options.mode = next();
    else if (arg == "--library") options.library = next();
    else if (arg == "--prefix-model") options.prefix_model = next();
    else if (arg == "--c-model") options.c_model = next();
    else if (arg == "--fixture-root") options.fixture_root = next();
    else if (arg == "--output") options.output = next();
    else if (arg == "--case") options.case_name = next();
    else if (arg == "--warmup") options.warmup = std::stoi(next());
    else if (arg == "--iterations") options.iterations = std::stoi(next());
    else throw std::runtime_error("unknown argument: " + arg);
  }
  if (options.mode.empty() || options.library.empty() || options.prefix_model.empty() ||
      options.c_model.empty() || options.fixture_root.empty() || options.output.empty()) {
    throw std::runtime_error("missing required argument");
  }
  if (options.mode == "bench" && options.case_name != "a" && options.case_name != "b") {
    throw std::runtime_error("bench requires --case a|b");
  }
  return options;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const Options options = parse_options(argc, argv);
    void *library = dlopen(options.library.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (library == nullptr) throw std::runtime_error(dlerror());
    RuntimeApi api = resolve_api(library);
    int result = 0;
    {
      ModelSession prefix(api, options.prefix_model);
      ModelSession c_a(api, options.c_model);
      ModelSession c_b(api, options.c_model);
      validate_models(prefix, c_a, c_b);
      if (options.mode == "gate") {
        result = run_gate(options.fixture_root, options.output, prefix, c_a, c_b);
      } else if (options.mode == "bench") {
        result = run_benchmark(options.fixture_root, options.output, options.case_name,
                               options.warmup, options.iterations, prefix, c_a, c_b);
      } else {
        throw std::runtime_error("mode must be gate or bench");
      }
    }
    dlclose(library);
    return result;
  } catch (const std::exception &error) {
    std::cerr << error.what() << std::endl;
    return 2;
  }
}
