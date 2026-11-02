#include "cviruntime.h"
#include "npu_armor_decode.hpp"
#include <riscv_vector.h>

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
constexpr std::size_t kOutputCount = 21u * 6300u;
constexpr std::size_t kFp32OutputBytes = kOutputCount * sizeof(float);
constexpr std::size_t kBf16OutputBytes = kOutputCount * sizeof(std::uint16_t);
constexpr const char *kInputName = "images";
constexpr const char *kBaselineOutputName = "graph_output_cast_0_Concat_f32";
constexpr const char *kCandidateOutputName = "graph_output_cast_0_Concat";
constexpr std::uint64_t kFnvOffset = 14695981039346656037ull;
constexpr std::uint64_t kFnvPrime = 1099511628211ull;

double elapsed_ms(Clock::time_point begin) {
  return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

std::string hex_u64(std::uint64_t value) {
  std::ostringstream stream;
  stream << std::hex << std::setfill('0') << std::setw(16) << value;
  return stream.str();
}

std::uint64_t fnv1a64_update(std::uint64_t hash, const void *data,
                             std::size_t bytes) {
  const auto *values = static_cast<const std::uint8_t *>(data);
  for (std::size_t index = 0; index < bytes; ++index) {
    hash ^= values[index];
    hash *= kFnvPrime;
  }
  return hash;
}

std::uint64_t fnv1a64(const void *data, std::size_t bytes) {
  return fnv1a64_update(kFnvOffset, data, bytes);
}

void write_bytes(const fs::path &path, const void *data, std::size_t bytes) {
  fs::create_directories(path.parent_path());
  std::ofstream stream(path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("cannot write " + path.string());
  }
  stream.write(static_cast<const char *>(data), static_cast<std::streamsize>(bytes));
  if (!stream) {
    throw std::runtime_error("failed writing " + path.string());
  }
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
  CVI_RC (*get_tensors)(CVI_MODEL_HANDLE, CVI_TENSOR **, int32_t *, CVI_TENSOR **,
                        int32_t *) = nullptr;
  CVI_RC (*forward)(CVI_MODEL_HANDLE, CVI_TENSOR[], int32_t, CVI_TENSOR[],
                    int32_t) = nullptr;
  void *(*tensor_ptr)(CVI_TENSOR *) = nullptr;
};

RuntimeApi resolve_api(void *library) {
  RuntimeApi api;
  api.register_model =
      load_symbol<decltype(api.register_model)>(library, "CVI_NN_RegisterModel");
  api.cleanup_model =
      load_symbol<decltype(api.cleanup_model)>(library, "CVI_NN_CleanupModel");
  api.get_tensors =
      load_symbol<decltype(api.get_tensors)>(library, "CVI_NN_GetInputOutputTensors");
  api.forward = load_symbol<decltype(api.forward)>(library, "CVI_NN_Forward");
  api.tensor_ptr = load_symbol<decltype(api.tensor_ptr)>(library, "CVI_NN_TensorPtr");
  return api;
}

struct ModelSession {
  ModelSession(const RuntimeApi &api_value, const std::string &path)
      : api(api_value), model_path(path) {
    if (api.register_model(path.c_str(), &model) != 0 || model == nullptr) {
      throw std::runtime_error("CVI_NN_RegisterModel failed: " + path);
    }
    if (api.get_tensors(model, &inputs, &input_count, &outputs, &output_count) != 0) {
      throw std::runtime_error("CVI_NN_GetInputOutputTensors failed: " + path);
    }
    if (inputs == nullptr || outputs == nullptr || input_count != 1 ||
        output_count != 1) {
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

  void forward() {
    if (api.forward(model, inputs, input_count, outputs, output_count) != 0) {
      throw std::runtime_error("CVI_NN_Forward failed: " + model_path);
    }
  }

  CVI_TENSOR &input() const { return inputs[0]; }
  CVI_TENSOR &output() const { return outputs[0]; }
  void *input_ptr() const { return api.tensor_ptr(&inputs[0]); }
  void *output_ptr() const { return api.tensor_ptr(&outputs[0]); }

  const RuntimeApi &api;
  std::string model_path;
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
  stream << "{\"name\":\"" << tensor_name(tensor)
         << "\",\"format\":" << static_cast<int>(tensor.fmt)
         << ",\"count\":" << tensor.count << ",\"mem_size\":" << tensor.mem_size
         << ",\"qscale\":" << tensor.qscale
         << ",\"zero_point\":" << tensor.zero_point
         << ",\"pixel_format\":" << static_cast<int>(tensor.pixel_format) << "}";
  return stream.str();
}

void require_tensor(const CVI_TENSOR &tensor, const std::string &label,
                    const std::string &name, CVI_FMT format, std::size_t count,
                    std::size_t bytes) {
  if (tensor_name(tensor) != name || tensor.fmt != format || tensor.count != count ||
      tensor.mem_size != bytes || tensor.qscale != 1.0f || tensor.zero_point != 0) {
    throw std::runtime_error(label + " tensor contract mismatch: " +
                             tensor_json(tensor));
  }
}

void validate_models(const ModelSession &baseline, const ModelSession &candidate) {
  require_tensor(baseline.input(), "baseline input", kInputName, CVI_FMT_BF16,
                 kImageCount, kImageCount * sizeof(std::uint16_t));
  require_tensor(candidate.input(), "candidate input", kInputName, CVI_FMT_BF16,
                 kImageCount, kImageCount * sizeof(std::uint16_t));
  require_tensor(baseline.output(), "baseline output", kBaselineOutputName,
                 CVI_FMT_FP32, kOutputCount, kFp32OutputBytes);
  require_tensor(candidate.output(), "candidate output", kCandidateOutputName,
                 CVI_FMT_BF16, kOutputCount, kBf16OutputBytes);
}

void skip_space(const std::vector<std::uint8_t> &data, std::size_t &offset) {
  while (offset < data.size()) {
    if (data[offset] == '#') {
      while (offset < data.size() && data[offset] != '\n') {
        ++offset;
      }
      continue;
    }
    const unsigned char value = data[offset];
    if (value != ' ' && value != '\t' && value != '\r' && value != '\n') {
      break;
    }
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
  if (begin == offset) {
    throw std::runtime_error("empty PPM token");
  }
  return std::string(reinterpret_cast<const char *>(data.data() + begin),
                     offset - begin);
}

std::vector<std::uint8_t> read_ppm(const fs::path &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("cannot open PPM: " + path.string());
  }
  std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(stream)),
                                 std::istreambuf_iterator<char>());
  std::size_t offset = 0;
  if (ppm_token(data, offset) != "P6") {
    throw std::runtime_error("PPM is not P6");
  }
  if (std::stoi(ppm_token(data, offset)) != kWidth ||
      std::stoi(ppm_token(data, offset)) != kHeight ||
      std::stoi(ppm_token(data, offset)) != 255) {
    throw std::runtime_error("unexpected PPM dimensions or maxval");
  }
  if (offset >= data.size() ||
      (data[offset] != ' ' && data[offset] != '\t' && data[offset] != '\r' &&
       data[offset] != '\n')) {
    throw std::runtime_error("missing PPM raster separator");
  }
  if (data[offset] == '\r' && offset + 1 < data.size() &&
      data[offset + 1] == '\n') {
    offset += 2;
  } else {
    ++offset;
  }
  if (data.size() - offset != kImageCount) {
    throw std::runtime_error("unexpected PPM raster size");
  }
  return std::vector<std::uint8_t>(
      data.begin() + static_cast<std::ptrdiff_t>(offset), data.end());
}

std::vector<std::uint8_t> make_sweep() {
  std::vector<std::uint8_t> rgb(kImageCount);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      const std::uint32_t value = static_cast<std::uint32_t>(x) % 256u;
      const std::size_t index = (static_cast<std::size_t>(y) * kWidth + x) * 3u;
      rgb[index] = static_cast<std::uint8_t>(value);
      rgb[index + 1] = static_cast<std::uint8_t>(255u - value);
      rgb[index + 2] = static_cast<std::uint8_t>((197u * value) % 256u);
    }
  }
  return rgb;
}

struct Fixture {
  std::string name;
  std::vector<std::uint8_t> rgb;
};

std::vector<Fixture> load_fixtures(const fs::path &root, bool include_sweep) {
  const std::vector<std::string> names = {
      "frame_000006.ppm", "frame_000300.ppm", "frame_000700.ppm",
      "frame_000842.ppm", "frame_001100.ppm", "frame_001400.ppm",
      "frame_001600.ppm"};
  std::vector<Fixture> fixtures;
  for (const auto &name : names) {
    fixtures.push_back({name.substr(0, name.size() - 4), read_ppm(root / name)});
  }
  if (include_sweep) {
    fixtures.push_back({"sweep_all256_rgb", make_sweep()});
  }
  return fixtures;
}

std::int64_t count_u16_diff(const std::uint16_t *left,
                            const std::uint16_t *right,
                            std::size_t count) {
  std::int64_t result = 0;
  for (std::size_t index = 0; index < count; ++index) {
    result += left[index] != right[index];
  }
  return result;
}

std::int64_t count_f32_bit_diff(const float *left, const float *right,
                                std::size_t count) {
  std::int64_t result = 0;
  for (std::size_t index = 0; index < count; ++index) {
    std::uint32_t left_bits = 0;
    std::uint32_t right_bits = 0;
    std::memcpy(&left_bits, &left[index], sizeof(left_bits));
    std::memcpy(&right_bits, &right[index], sizeof(right_bits));
    result += left_bits != right_bits;
  }
  return result;
}

std::int64_t count_nonfinite(const float *values, std::size_t count) {
  std::int64_t result = 0;
  for (std::size_t index = 0; index < count; ++index) {
    result += !std::isfinite(values[index]);
  }
  return result;
}

void expand_bf16_to_fp32_rvv(const std::uint16_t *source, float *destination,
                             std::size_t count) {
  std::size_t offset = 0;
  while (offset < count) {
    const word_type vl = vsetvl_e16m2(
        static_cast<word_type>(count - offset));
    const vuint16m2_t input = vle16_v_u16m2(source + offset, vl);
    const vuint32m4_t widened = vwcvtu_x_x_v_u32m4(input, vl);
    const vuint32m4_t shifted = vsll_vx_u32m4(widened, 16, vl);
    const vfloat32m4_t values = vreinterpret_v_u32m4_f32m4(shifted);
    vse32_v_f32m4(destination + offset, values, vl);
    offset += static_cast<std::size_t>(vl);
  }
}

std::uint32_t float_bits(float value) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

struct StageSample {
  double input_write_ms{0};
  double forward_ms{0};
  double output_pointer_ms{0};
  double expansion_ms{0};
  double total_ms{0};
};

struct Summary {
  double mean_ms{0};
  double p50_ms{0};
  double p95_ms{0};
  double max_ms{0};
};

Summary summarize(std::vector<double> values) {
  if (values.empty()) {
    return {};
  }
  std::sort(values.begin(), values.end());
  Summary result;
  result.mean_ms =
      std::accumulate(values.begin(), values.end(), 0.0) / values.size();
  result.p50_ms = values[values.size() / 2];
  result.p95_ms =
      values[std::min(values.size() - 1,
                      static_cast<std::size_t>(values.size() * 0.95))];
  result.max_ms = values.back();
  return result;
}

std::string summary_json(const std::vector<double> &values) {
  const Summary summary = summarize(values);
  std::ostringstream stream;
  stream << "{\"mean_ms\":" << summary.mean_ms << ",\"p50_ms\":" << summary.p50_ms
         << ",\"p95_ms\":" << summary.p95_ms
         << ",\"max_ms\":" << summary.max_ms << "}";
  return stream.str();
}

std::string tensor_info_json(const ModelSession &baseline,
                             const ModelSession &candidate) {
  std::ostringstream stream;
  stream << "{\"baseline_input\":" << tensor_json(baseline.input())
         << ",\"baseline_output\":" << tensor_json(baseline.output())
         << ",\"candidate_input\":" << tensor_json(candidate.input())
         << ",\"candidate_output\":" << tensor_json(candidate.output()) << "}";
  return stream.str();
}

int run_gate(const fs::path &fixture_root, const fs::path &output_root,
             ModelSession &baseline, ModelSession &candidate) {
  const auto fixtures = load_fixtures(fixture_root, true);
  std::vector<float> expanded(kOutputCount);
  std::ostringstream report;
  report << "{\"schema\":\"output-bf16-board-gate/v1\",\"fixtures\":[";
  std::int64_t total_input_diff = 0;
  std::int64_t total_output_bit_diff = 0;
  std::int64_t total_baseline_nonfinite = 0;
  std::int64_t total_candidate_nonfinite = 0;
  bool first_case = true;

  for (const auto &fixture : fixtures) {
    const ArmorImage image{fixture.rgb.data(), kWidth, kHeight};
    const ArmorLetterbox box =
        drone_sim::research::armorLetterbox(image, kWidth, kHeight);
    if (!box.valid || box.resized_width != kWidth ||
        box.resized_height != kHeight || box.pad_x != 0 || box.pad_y != 0) {
      throw std::runtime_error("production letterbox is not identity for " +
                               fixture.name);
    }

    auto *baseline_input = static_cast<std::uint16_t *>(baseline.input_ptr());
    auto *candidate_input = static_cast<std::uint16_t *>(candidate.input_ptr());
    if (!drone_sim::research::writeArmorInputRgbBf16To(
            image, box, baseline_input, baseline.input().count) ||
        !drone_sim::research::writeArmorInputRgbBf16To(
            image, box, candidate_input, candidate.input().count)) {
      throw std::runtime_error("production BF16 writer failed for " +
                               fixture.name);
    }
    const auto input_diff =
        count_u16_diff(baseline_input, candidate_input, kImageCount);

    baseline.forward();
    const auto *baseline_output =
        static_cast<const float *>(baseline.output_ptr());
    std::vector<float> baseline_values(baseline_output,
                                       baseline_output + kOutputCount);

    candidate.forward();
    const auto *candidate_output =
        static_cast<const std::uint16_t *>(candidate.output_ptr());
    std::vector<std::uint16_t> candidate_values(candidate_output,
                                                candidate_output + kOutputCount);
    expand_bf16_to_fp32_rvv(candidate_values.data(), expanded.data(),
                            expanded.size());

    const auto output_diff =
        count_f32_bit_diff(baseline_values.data(), expanded.data(), kOutputCount);
    const auto baseline_nonfinite =
        count_nonfinite(baseline_values.data(), kOutputCount);
    const auto candidate_nonfinite =
        count_nonfinite(expanded.data(), kOutputCount);
    total_input_diff += input_diff;
    total_output_bit_diff += output_diff;
    total_baseline_nonfinite += baseline_nonfinite;
    total_candidate_nonfinite += candidate_nonfinite;

    write_bytes(output_root / "inputs-baseline" / (fixture.name + ".u16.bin"),
                baseline_input, kImageCount * sizeof(std::uint16_t));
    write_bytes(output_root / "inputs-candidate" / (fixture.name + ".u16.bin"),
                candidate_input, kImageCount * sizeof(std::uint16_t));
    write_bytes(output_root / "outputs-baseline-fp32" /
                    (fixture.name + ".f32.bin"),
                baseline_values.data(), kFp32OutputBytes);
    write_bytes(output_root / "outputs-candidate-bf16" /
                    (fixture.name + ".u16.bin"),
                candidate_values.data(), kBf16OutputBytes);
    write_bytes(output_root / "outputs-candidate-expanded-fp32" /
                    (fixture.name + ".f32.bin"),
                expanded.data(), expanded.size() * sizeof(float));

    if (!first_case) {
      report << ',';
    }
    first_case = false;
    report << "{\"case\":\"" << fixture.name << "\",\"elements\":" << kOutputCount
           << ",\"input_u16_diff\":" << input_diff
           << ",\"output_fp32_bit_diff\":" << output_diff
           << ",\"baseline_nonfinite\":" << baseline_nonfinite
           << ",\"candidate_nonfinite\":" << candidate_nonfinite
           << ",\"baseline_output_fnv1a64\":\""
           << hex_u64(fnv1a64(baseline_values.data(), kFp32OutputBytes))
           << "\",\"candidate_expanded_fnv1a64\":\""
           << hex_u64(fnv1a64(expanded.data(),
                              expanded.size() * sizeof(float)))
           << "\"}";
    std::cout << fixture.name << " input_diff=" << input_diff
              << " output_bit_diff=" << output_diff
              << " nonfinite=" << baseline_nonfinite + candidate_nonfinite
              << std::endl;
  }

  const bool passed =
      total_input_diff == 0 && total_output_bit_diff == 0 &&
      total_baseline_nonfinite == 0 && total_candidate_nonfinite == 0;
  report << "],\"tensor_info\":" << tensor_info_json(baseline, candidate)
         << ",\"summary\":{\"cases\":" << fixtures.size()
         << ",\"elements_per_case\":" << kOutputCount
         << ",\"total_elements\":" << fixtures.size() * kOutputCount
         << ",\"input_u16_diff\":" << total_input_diff
         << ",\"output_fp32_bit_diff\":" << total_output_bit_diff
         << ",\"baseline_nonfinite\":" << total_baseline_nonfinite
         << ",\"candidate_nonfinite\":" << total_candidate_nonfinite
         << ",\"status\":\"" << (passed ? "PASS" : "FAIL") << "\"}}";
  const std::string report_text = report.str();
  write_bytes(output_root / "gate-report.json", report_text.data(),
              report_text.size());
  return passed ? 0 : 1;
}

int run_benchmark(const fs::path &fixture_root, const fs::path &output,
                  const std::string &case_name, int warmup, int iterations,
                  ModelSession &baseline, ModelSession &candidate) {
  const auto fixtures = load_fixtures(fixture_root, false);
  std::vector<StageSample> samples;
  samples.reserve(iterations);
  std::vector<float> expanded(kOutputCount);
  std::uint64_t aggregate = kFnvOffset;

  auto execute_once = [&](std::size_t frame_index, bool checksum) {
    const auto &fixture = fixtures[frame_index % fixtures.size()];
    const ArmorImage image{fixture.rgb.data(), kWidth, kHeight};
    const ArmorLetterbox box =
        drone_sim::research::armorLetterbox(image, kWidth, kHeight);
    StageSample sample;
    const auto total_begin = Clock::now();
    const void *checksum_data = nullptr;
    std::size_t checksum_bytes = 0;

    if (case_name == "a") {
      auto *input = static_cast<std::uint16_t *>(baseline.input_ptr());
      const auto write_begin = Clock::now();
      if (!drone_sim::research::writeArmorInputRgbBf16To(
              image, box, input, baseline.input().count)) {
        throw std::runtime_error("A production BF16 writer failed");
      }
      sample.input_write_ms = elapsed_ms(write_begin);

      const auto forward_begin = Clock::now();
      baseline.forward();
      sample.forward_ms = elapsed_ms(forward_begin);

      const auto pointer_begin = Clock::now();
      checksum_data = baseline.output_ptr();
      sample.output_pointer_ms = elapsed_ms(pointer_begin);
      checksum_bytes = kFp32OutputBytes;
    } else {
      auto *input = static_cast<std::uint16_t *>(candidate.input_ptr());
      const auto write_begin = Clock::now();
      if (!drone_sim::research::writeArmorInputRgbBf16To(
              image, box, input, candidate.input().count)) {
        throw std::runtime_error("B production BF16 writer failed");
      }
      sample.input_write_ms = elapsed_ms(write_begin);

      const auto forward_begin = Clock::now();
      candidate.forward();
      sample.forward_ms = elapsed_ms(forward_begin);

      const auto pointer_begin = Clock::now();
      const auto *source =
          static_cast<const std::uint16_t *>(candidate.output_ptr());
      sample.output_pointer_ms = elapsed_ms(pointer_begin);

      const auto expansion_begin = Clock::now();
      expand_bf16_to_fp32_rvv(source, expanded.data(), expanded.size());
      sample.expansion_ms = elapsed_ms(expansion_begin);
      checksum_data = expanded.data();
      checksum_bytes = expanded.size() * sizeof(float);
    }
    sample.total_ms = elapsed_ms(total_begin);
    if (checksum) {
      aggregate = fnv1a64_update(aggregate, checksum_data, checksum_bytes);
    }
    return sample;
  };

  for (int index = 0; index < warmup; ++index) {
    execute_once(static_cast<std::size_t>(index), false);
  }
  for (int index = 0; index < iterations; ++index) {
    samples.push_back(execute_once(static_cast<std::size_t>(index), true));
  }

  std::vector<double> write_values;
  std::vector<double> forward_values;
  std::vector<double> pointer_values;
  std::vector<double> expansion_values;
  std::vector<double> total_values;
  for (const auto &sample : samples) {
    write_values.push_back(sample.input_write_ms);
    forward_values.push_back(sample.forward_ms);
    pointer_values.push_back(sample.output_pointer_ms);
    expansion_values.push_back(sample.expansion_ms);
    total_values.push_back(sample.total_ms);
  }

  std::ostringstream report;
  report << "{\"schema\":\"output-bf16-benchmark/v1\",\"case\":\""
         << case_name << "\",\"warmup\":" << warmup
         << ",\"iterations\":" << iterations
         << ",\"fixture_count\":" << fixtures.size()
         << ",\"input_write\":" << summary_json(write_values)
         << ",\"forward\":" << summary_json(forward_values)
         << ",\"output_pointer\":" << summary_json(pointer_values)
         << ",\"expansion\":" << summary_json(expansion_values)
         << ",\"total\":" << summary_json(total_values)
         << ",\"measured_frame_count\":" << iterations
         << ",\"rolling_output_fnv1a64\":\"" << hex_u64(aggregate) << "\"}";
  const std::string report_text = report.str();
  write_bytes(output, report_text.data(), report_text.size());
  std::cout << report_text << std::endl;
  return 0;
}

int run_conversion_test(const fs::path &output_root) {
  std::vector<std::uint16_t> all_values(65536);
  std::iota(all_values.begin(), all_values.end(), std::uint32_t{0});
  std::vector<float> all_converted(all_values.size());
  expand_bf16_to_fp32_rvv(all_values.data(), all_converted.data(),
                          all_converted.size());

  std::int64_t exhaustive_diff = 0;
  for (std::size_t index = 0; index < all_values.size(); ++index) {
    const std::uint32_t expected =
        static_cast<std::uint32_t>(all_values[index]) << 16;
    exhaustive_diff += float_bits(all_converted[index]) != expected;
  }

  const std::vector<std::size_t> lengths = {
      1, 2, 3, 5, 7, 15, 31, 33, 63, 127, 257, 1023, 4093};
  const std::vector<std::uint16_t> edge_patterns = {
      0x0000, 0x8000, 0x7f80, 0xff80, 0x7fc0, 0xffc0, 0x0001, 0x8001};
  std::ostringstream cases;
  bool first_case = true;
  std::int64_t total_offset_diff = 0;
  std::int64_t total_guard_diff = 0;
  std::int64_t total_prefix_negative_detected = 0;
  std::int64_t total_suffix_negative_detected = 0;
  std::int64_t total_restore_guard_diff = 0;
  for (std::size_t case_index = 0; case_index < lengths.size(); ++case_index) {
    const std::size_t length = lengths[case_index];
    const std::size_t source_offset = case_index % 4;
    const std::size_t destination_offset = (case_index * 3) % 7;
    const std::size_t guard_count = 8;
    std::vector<std::uint16_t> source(guard_count + source_offset + length +
                                      guard_count);
    for (std::size_t index = 0; index < source.size(); ++index) {
      source[index] =
          static_cast<std::uint16_t>((index * 40503u + 17u) & 0xffffu);
    }
    const std::size_t source_value_begin = guard_count + source_offset;
    for (std::size_t index = 0; index < edge_patterns.size(); ++index) {
      if (index < length) {
        source[source_value_begin + index] = edge_patterns[index];
      }
    }

    std::vector<float> destination(guard_count + destination_offset + length +
                                   guard_count);
    const std::uint32_t guard_bits = 0x3f800000u;
    for (float &value : destination) {
      std::memcpy(&value, &guard_bits, sizeof(guard_bits));
    }
    const std::size_t destination_value_begin =
        guard_count + destination_offset;
    expand_bf16_to_fp32_rvv(source.data() + source_value_begin,
                            destination.data() + destination_value_begin,
                            length);

    std::int64_t value_diff = 0;
    for (std::size_t index = 0; index < length; ++index) {
      const std::uint32_t expected =
          static_cast<std::uint32_t>(source[source_value_begin + index]) << 16;
      value_diff +=
          float_bits(destination[destination_value_begin + index]) != expected;
    }
    auto count_guard_diff = [&]() {
      std::int64_t count = 0;
      for (std::size_t index = 0; index < destination_value_begin; ++index) {
        count += float_bits(destination[index]) != guard_bits;
      }
      for (std::size_t index = destination_value_begin + length;
           index < destination.size(); ++index) {
        count += float_bits(destination[index]) != guard_bits;
      }
      return count;
    };
    const std::int64_t guard_diff = count_guard_diff();
    total_offset_diff += value_diff;
    total_guard_diff += guard_diff;

    auto write_float_bits = [&](std::size_t index, std::uint32_t bits) {
      std::memcpy(&destination[index], &bits, sizeof(bits));
    };
    const std::size_t prefix_probe = destination_value_begin - 1;
    const std::uint32_t prefix_saved = float_bits(destination[prefix_probe]);
    write_float_bits(prefix_probe, prefix_saved ^ 1u);
    const std::int64_t prefix_negative_diff = count_guard_diff();
    write_float_bits(prefix_probe, prefix_saved);

    const std::size_t suffix_probe = destination_value_begin + length;
    const std::uint32_t suffix_saved = float_bits(destination[suffix_probe]);
    write_float_bits(suffix_probe, suffix_saved ^ 1u);
    const std::int64_t suffix_negative_diff = count_guard_diff();
    write_float_bits(suffix_probe, suffix_saved);

    const std::int64_t restore_guard_diff = count_guard_diff();
    total_prefix_negative_detected += prefix_negative_diff > 0;
    total_suffix_negative_detected += suffix_negative_diff > 0;
    total_restore_guard_diff += restore_guard_diff;

    if (!first_case) {
      cases << ',';
    }
    first_case = false;
    cases << "{\"length\":" << length
          << ",\"source_offset\":" << source_offset
          << ",\"destination_offset\":" << destination_offset
          << ",\"source_value_begin\":" << source_value_begin
          << ",\"destination_value_begin\":" << destination_value_begin
          << ",\"bit_diff\":" << value_diff
          << ",\"guard_bit_diff\":" << guard_diff
          << ",\"prefix_negative_detected\":" << (prefix_negative_diff > 0)
          << ",\"suffix_negative_detected\":" << (suffix_negative_diff > 0)
          << ",\"restore_guard_bit_diff\":" << restore_guard_diff << '}';
  }

  const bool passed =
      exhaustive_diff == 0 && total_offset_diff == 0 && total_guard_diff == 0 &&
      total_prefix_negative_detected == static_cast<std::int64_t>(lengths.size()) &&
      total_suffix_negative_detected == static_cast<std::int64_t>(lengths.size()) &&
      total_restore_guard_diff == 0;
  std::ostringstream report;
  report << "{\"schema\":\"output-bf16-rvv-conversion-test/v1\","
         << "\"implementation\":\"vle16_v_u16m2 + vwcvtu_x_x_v_u32m4 + "
            "vsll_vx_u32m4 + vreinterpret_v_u32m4_f32m4 + vse32_v_f32m4\","
         << "\"tail_layout\":\"8 guard + offset + length + 8 guard\","
         << "\"exhaustive_bf16_patterns\":" << all_values.size()
         << ",\"exhaustive_bit_diff\":" << exhaustive_diff
         << ",\"tail_cases\":[" << cases.str() << ']'
         << ",\"tail_bit_diff\":" << total_offset_diff
         << ",\"guard_bit_diff\":" << total_guard_diff
         << ",\"prefix_negative_detected\":" << total_prefix_negative_detected
         << ",\"suffix_negative_detected\":" << total_suffix_negative_detected
         << ",\"restore_guard_bit_diff\":" << total_restore_guard_diff
         << ",\"status\":\"" << (passed ? "PASS" : "FAIL") << "\"}";
  const std::string report_text = report.str();
  write_bytes(output_root / "conversion-test.json", report_text.data(),
              report_text.size());
  std::cout << report_text << std::endl;
  return passed ? 0 : 1;
}

struct Options {
  std::string mode;
  std::string library;
  std::string baseline_model;
  std::string candidate_model;
  std::string fixture_root;
  std::string output;
  std::string case_name;
  int warmup{10};
  int iterations{100};
};

Options parse_options(int argc, char **argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    auto next = [&]() -> std::string {
      if (++index >= argc) {
        throw std::runtime_error("missing value for " + argument);
      }
      return argv[index];
    };
    if (argument == "--mode") {
      options.mode = next();
    } else if (argument == "--library") {
      options.library = next();
    } else if (argument == "--baseline-model") {
      options.baseline_model = next();
    } else if (argument == "--candidate-model") {
      options.candidate_model = next();
    } else if (argument == "--fixture-root") {
      options.fixture_root = next();
    } else if (argument == "--output") {
      options.output = next();
    } else if (argument == "--case") {
      options.case_name = next();
    } else if (argument == "--warmup") {
      options.warmup = std::stoi(next());
    } else if (argument == "--iterations") {
      options.iterations = std::stoi(next());
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }
  if (options.mode.empty() || options.output.empty()) {
    throw std::runtime_error("missing required argument");
  }
  if (options.mode != "conversion-test" &&
      (options.library.empty() || options.baseline_model.empty() ||
       options.candidate_model.empty() || options.fixture_root.empty())) {
    throw std::runtime_error("missing required argument");
  }
  if (options.mode == "bench" && options.case_name != "a" &&
      options.case_name != "b") {
    throw std::runtime_error("bench requires --case a|b");
  }
  return options;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const Options options = parse_options(argc, argv);
    if (options.mode == "conversion-test") {
      return run_conversion_test(options.output);
    }
    void *library = dlopen(options.library.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (library == nullptr) {
      throw std::runtime_error(dlerror());
    }
    const RuntimeApi api = resolve_api(library);
    int result = 0;
    {
      ModelSession baseline(api, options.baseline_model);
      ModelSession candidate(api, options.candidate_model);
      validate_models(baseline, candidate);
      if (options.mode == "gate") {
        result = run_gate(options.fixture_root, options.output, baseline,
                          candidate);
      } else if (options.mode == "bench") {
        result = run_benchmark(options.fixture_root, options.output,
                               options.case_name, options.warmup,
                               options.iterations, baseline, candidate);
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
