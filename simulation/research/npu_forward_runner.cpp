/**
 * @file npu_forward_runner.cpp
 * @brief LicheeRV Nano 常驻 NPU 前向 runner：加载 cvimodel 一次，循环执行预处理、TPU 前向与解码并分阶段计时。
 *
 * 库句柄、模型注册与张量绑定由 simulation/research/npu_runtime 的 RuntimeModel 持有；
 * 预处理与 v8-21 解码来自 simulation/research/npu_armor_decode。本程序负责输入张量按格式写出
 * （uint8 原始像素、fp32 归一化值、bf16 截断值）、前向调用、分阶段计时与原始张量导出。
 *
 * 输入为离线回放的固定测试帧，不是相机实时采集。
 *
 * 用法：
 *   npu_forward_runner --model <cvimodel> (--image-rgb <bin> --image-width W --image-height H | --input-f32 <bin>)
 *                      [--iters N] [--warmup W] [--dump-output <bin>] [--report <json>]
 *                      [--my-color 0|1|2] [--score-threshold F] [--nms-threshold F]
 *                      [--input-write auto|staged|direct] [--loop-events <events.jsonl>]
 *
 * 输入写出方式由模型输入张量格式与 --input-write 共同决定：f32 张量默认 staged（先生成 float
 * 缓冲再拷贝），bf16 与 uint8 张量默认 direct（预处理直接写进张量）；direct 也可显式用于 f32
 * 作为去除拷贝的对照路径。uint8 输入写出原始 0..255 像素，不归一化、不做类型转换；bf16 输入
 * 取 float(v)/255.0f 的高 16 位。
 *
 * --loop-events 给出路径时，在每次运行自己的事件文件里写两行 JSON（稳态测量循环起点与终点的
 * event=begin/end 与 CLOCK_MONOTONIC 绝对纳秒），写完立即 flush；不给路径则不创建文件、不做
 * 事件 IO。报告 end_to_end 段始终带 clockid/begin_ns/end_ns/elapsed_s，供外部编排判定窗口
 * 包含关系；Hz 始终由 loop_wall_s 定义，elapsed_s 是同一窗口的显式 CLOCK_MONOTONIC 读数。
 */

// clock_gettime(CLOCK_MONOTONIC) 是 POSIX 接口；严格 -std=c++17 下需显式声明特性宏。
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/resource.h>
#include <vector>

#include "cviruntime.h"
#include "npu_armor_decode.hpp"
#include "npu_runtime.hpp"

// 通用头中的 RGB_PLANAR 数值必须与真实 SDK 枚举一致：native 测试只覆盖通用常量，
// 这里绑定到实际 SDK 头，避免 SDK 变更后两侧各自自证。
static_assert(static_cast<int>(CVI_NN_PIXEL_RGB_PLANAR) ==
                  drone_sim::research::kArmorUint8PixelFormatRgbPlanar,
              "CVI_NN_PIXEL_RGB_PLANAR != kArmorUint8PixelFormatRgbPlanar");

namespace {

using SteadyClock = std::chrono::steady_clock;
using drone_sim::research::ArmorDecodeOptions;
using drone_sim::research::ArmorDecodeResult;
using drone_sim::research::ArmorDetection;
using drone_sim::research::ArmorImage;
using drone_sim::research::ArmorLetterbox;
using drone_sim::research::ArmorSelfColor;
using drone_sim::research::RuntimeModel;
using drone_sim::research::RuntimeTensorInfo;
using drone_sim::research::runtimeFormatName;
using drone_sim::research::runtimePixelFormatName;
using drone_sim::research::runtimeShapeString;

constexpr const char *kRuntimeLibrary = "libcviruntime.so";
constexpr float kLetterboxFill = 124.0f;

// CLI、文件与契约错误统一以异常上报：main 捕获后打印同一条 error 行并返回 1，
// 由 RuntimeModel 的析构在离开作用域时完成模型与库句柄清理。
[[noreturn]] void Fail(const std::string &message) { throw std::runtime_error(message); }

std::string ReadFile(const std::string &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) { Fail("cannot open " + path); }
  return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

std::size_t ReadStatusKb(const char *field) {
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind(field, 0) == 0) {
      std::istringstream stream(line.substr(std::strlen(field)));
      std::size_t value = 0;
      stream >> value;
      return value;
    }
  }
  return 0;
}

std::string ReadLine(const char *path) {
  std::ifstream stream(path);
  std::string line;
  if (stream) { std::getline(stream, line); }
  return line;
}

std::size_t ReadSizeFromFile(const char *path) {
  std::ifstream stream(path);
  std::size_t value = 0;
  if (stream) { stream >> value; }
  return value;
}

// /proc/stat 首行累计所有 CPU 的 user..idle 时间，单位 USER_HZ。
void ReadProcStat(unsigned long long *busy, unsigned long long *total) {
  std::ifstream stream("/proc/stat");
  std::string label;
  if (!(stream >> label) || label != "cpu") {
    *busy = 0;
    *total = 0;
    return;
  }
  unsigned long long ticks[10] = {0};
  unsigned long long sum = 0;
  unsigned long long idle = 0;
  for (int index = 0; index < 10 && (stream >> ticks[index]); ++index) {
    sum += ticks[index];
  }
  idle = ticks[3] + ticks[4];
  *busy = sum - idle;
  *total = sum;
}

double CpuSeconds(const struct rusage &usage) {
  return static_cast<double>(usage.ru_utime.tv_sec) + static_cast<double>(usage.ru_utime.tv_usec) / 1e6 +
         static_cast<double>(usage.ru_stime.tv_sec) + static_cast<double>(usage.ru_stime.tv_usec) / 1e6;
}

// 统一时间基准：CLOCK_MONOTONIC 的绝对纳秒。Linux 上 steady_clock 与它同源，这里仍显式取
// 时钟 ID 并写进报告与事件文件，便于跨进程窗口闭合和同板比对，不使用墙钟。
constexpr const char *kClockId = "CLOCK_MONOTONIC";

long long MonotonicNs() {
  timespec now{};
  if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
    Fail(std::string("clock_gettime(CLOCK_MONOTONIC) failed: ") + std::strerror(errno));
  }
  return static_cast<long long>(now.tv_sec) * 1000000000ll + static_cast<long long>(now.tv_nsec);
}

// 事件文件每条一行 JSON，写完立即 flush 并检查；写失败直接退出，不静默降级。
void WriteLoopEvent(std::ofstream &_stream, const char *_event, long long _ns) {
  _stream << "{\"event\": \"" << _event << "\", \"clockid\": \"" << kClockId << "\", \"ns\": "
          << _ns << "}\n";
  _stream.flush();
  if (!_stream) {
    Fail(std::string("failed to write loop event: ") + _event);
  }
}

// bf16 为 fp32 高 16 位；取高位即截断，与基线 cvimodel 输入 cast 的实测行为一致。
// 不能用 round-to-nearest-even：本模型输入域（k/255）下两者对 254/256 个取值不同。
uint16_t FloatToBf16Truncate(float value) {
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  return static_cast<uint16_t>(bits >> 16);
}

std::string FormatPrecise(double value) {
  std::ostringstream stream;
  stream.precision(9);
  stream << value;
  return stream.str();
}

struct Options {
  std::string model;
  std::string image_rgb;
  std::string input_f32;
  std::string dump_output;
  std::string report;
  std::string loop_events;
  std::string input_write = "auto";
  int image_width = 0;
  int image_height = 0;
  int iterations = 100;
  int warmup = 10;
  int my_color = 2;
  float score_threshold = drone_sim::research::kArmorDefaultScoreThreshold;
  float nms_threshold = drone_sim::research::kArmorDefaultNmsThreshold;
};

Options ParseOptions(int argc, char **argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string flag = argv[index];
    const bool has_value = index + 1 < argc;
    if (flag == "--model" && has_value) {
      options.model = argv[++index];
    } else if (flag == "--image-rgb" && has_value) {
      options.image_rgb = argv[++index];
    } else if (flag == "--input-f32" && has_value) {
      options.input_f32 = argv[++index];
    } else if (flag == "--image-width" && has_value) {
      options.image_width = std::stoi(argv[++index]);
    } else if (flag == "--image-height" && has_value) {
      options.image_height = std::stoi(argv[++index]);
    } else if (flag == "--dump-output" && has_value) {
      options.dump_output = argv[++index];
    } else if (flag == "--report" && has_value) {
      options.report = argv[++index];
    } else if (flag == "--loop-events" && has_value) {
      options.loop_events = argv[++index];
    } else if (flag == "--iters" && has_value) {
      options.iterations = std::stoi(argv[++index]);
    } else if (flag == "--warmup" && has_value) {
      options.warmup = std::stoi(argv[++index]);
    } else if (flag == "--my-color" && has_value) {
      options.my_color = std::stoi(argv[++index]);
    } else if (flag == "--score-threshold" && has_value) {
      options.score_threshold = std::stof(argv[++index]);
    } else if (flag == "--nms-threshold" && has_value) {
      options.nms_threshold = std::stof(argv[++index]);
    } else if (flag == "--input-write" && has_value) {
      options.input_write = argv[++index];
    } else {
      Fail("unknown or incomplete argument: " + flag);
    }
  }
  if (options.model.empty()) { Fail("--model is required"); }
  if (options.iterations <= 0) { Fail("--iters must be positive"); }
  if (options.warmup < 0) { Fail("--warmup must not be negative"); }
  if (options.input_write != "auto" && options.input_write != "staged" &&
      options.input_write != "direct") {
    Fail("--input-write must be auto, staged or direct, got " + options.input_write);
  }
  if (options.image_rgb.empty() == options.input_f32.empty()) {
    Fail("exactly one of --image-rgb or --input-f32 is required");
  }
  if (!options.image_rgb.empty() && (options.image_width <= 0 || options.image_height <= 0)) {
    Fail("--image-width and --image-height are required with --image-rgb");
  }
  return options;
}

struct Stats {
  double mean = 0.0;
  double median = 0.0;
  double minimum = 0.0;
  double maximum = 0.0;
  double p95 = 0.0;
  double p99 = 0.0;
  double stdev = 0.0;
};

double Percentile(const std::vector<double> &sorted, double quantile) {
  if (sorted.empty()) { return 0.0; }
  const double position = quantile * static_cast<double>(sorted.size() - 1);
  const size_t index = static_cast<size_t>(std::llround(position));
  return sorted[std::min(index, sorted.size() - 1)];
}

Stats Summarize(std::vector<double> samples) {
  Stats stats;
  if (samples.empty()) { return stats; }
  std::sort(samples.begin(), samples.end());
  const double sum = std::accumulate(samples.begin(), samples.end(), 0.0);
  stats.mean = sum / static_cast<double>(samples.size());
  stats.median = Percentile(samples, 0.50);
  stats.minimum = samples.front();
  stats.maximum = samples.back();
  stats.p95 = Percentile(samples, 0.95);
  stats.p99 = Percentile(samples, 0.99);
  double variance = 0.0;
  for (const double value : samples) {
    variance += (value - stats.mean) * (value - stats.mean);
  }
  stats.stdev = std::sqrt(variance / static_cast<double>(samples.size()));
  return stats;
}

std::string FormatDouble(double value) {
  std::ostringstream stream;
  stream.precision(4);
  stream << std::fixed << value;
  return stream.str();
}

std::string StatsJson(const Stats &stats) {
  std::ostringstream stream;
  stream << "{\"mean\": " << FormatDouble(stats.mean)
         << ", \"median\": " << FormatDouble(stats.median)
         << ", \"min\": " << FormatDouble(stats.minimum)
         << ", \"max\": " << FormatDouble(stats.maximum)
         << ", \"p95\": " << FormatDouble(stats.p95)
         << ", \"p99\": " << FormatDouble(stats.p99)
         << ", \"stdev\": " << FormatDouble(stats.stdev) << "}";
  return stream.str();
}

std::string EscapeJson(const std::string &value) {
  std::string escaped;
  for (const char character : value) {
    if (character == '"' || character == '\\') {
      escaped.push_back('\\');
    }
    escaped.push_back(character);
  }
  return escaped;
}

ArmorSelfColor ToSelfColor(int value) {
  switch (value) {
    case 0: return ArmorSelfColor::kRed;
    case 1: return ArmorSelfColor::kBlue;
    default: return ArmorSelfColor::kBoth;
  }
}

int RunRunner(int argc, char **argv) {
  const Options options = ParseOptions(argc, argv);

  RuntimeModel runtime(options.model, kRuntimeLibrary);
  const double register_ms = runtime.registerMs();
  const std::vector<RuntimeTensorInfo> &inputs = runtime.inputs();
  const std::vector<RuntimeTensorInfo> &outputs = runtime.outputs();
  const RuntimeTensorInfo &input = runtime.input();
  const RuntimeTensorInfo &output = runtime.output();

  // before 取 RuntimeModel 在符号解析之后、RegisterModel 之前的 VmRSS，与旧 runner 同一采样边界。
  const std::size_t rss_before_kb = runtime.rssBeforeRegisterKb();

  std::printf("model_file=%s\n", options.model.c_str());
  std::printf("model_target=%s\n",
              runtime.hasModelTarget() ? runtime.modelTarget().c_str() : "(null)");
  std::printf("model_version=%d.%d\n", runtime.modelVersionMajor(), runtime.modelVersionMinor());
  std::printf("register_ms=%.3f\n", register_ms);
  for (std::size_t index = 0; index < inputs.size(); ++index) {
    std::printf("input[%zu] name=%s shape=%s fmt=%s count=%zu mem_size=%zu qscale=%s "
                "zero_point=%d pixel_format=%s\n",
                index, inputs[index].name_present ? inputs[index].name.c_str() : "(null)",
                runtimeShapeString(inputs[index].shape).c_str(),
                runtimeFormatName(inputs[index].format).c_str(), inputs[index].count,
                inputs[index].mem_size, FormatPrecise(inputs[index].qscale).c_str(),
                inputs[index].zero_point,
                runtimePixelFormatName(inputs[index].pixel_format).c_str());
  }
  for (std::size_t index = 0; index < outputs.size(); ++index) {
    std::printf("output[%zu] name=%s shape=%s fmt=%s count=%zu mem_size=%zu\n", index,
                outputs[index].name_present ? outputs[index].name.c_str() : "(null)",
                runtimeShapeString(outputs[index].shape).c_str(),
                runtimeFormatName(outputs[index].format).c_str(), outputs[index].count,
                outputs[index].mem_size);
  }

  const bool decode_enabled = !options.image_rgb.empty();
  const bool direct_write =
      options.input_write == "direct" ||
      (options.input_write == "auto" &&
       (input.format == CVI_FMT_BF16 || input.format == CVI_FMT_UINT8));

  // uint8 输入契约（张量名、qscale/zero_point、像素格式）已由 RuntimeModel 构造期校验；
  // --input-f32 装载的是归一化 float 张量，与原始 0..255 像素不同，必须用 --image-rgb 走预处理。
  if (input.format == CVI_FMT_UINT8 && !decode_enabled) {
    Fail("uint8 input tensor requires --image-rgb; --input-f32 holds normalized floats, "
         "not raw 0..255 pixels");
  }

  // 离线回放输入：RGB8 原图与 I 的 letterbox 参数。
  std::vector<uint8_t> image_rgb;
  ArmorImage image;
  ArmorLetterbox box;
  std::vector<float> pre_buffer;      // staged 写出与 --input-f32 的 f32 暂存
  std::vector<uint16_t> bf16_buffer;  // staged 写出的 bf16 暂存
  std::vector<uint8_t> u8_buffer;     // staged 写出的 uint8 暂存
  const std::size_t armor_input_count =
      static_cast<std::size_t>(drone_sim::research::kArmorInputWidth) *
      drone_sim::research::kArmorInputHeight * 3u;
  if (!options.image_rgb.empty()) {
    const std::string bytes = ReadFile(options.image_rgb);
    const std::size_t expected =
        static_cast<std::size_t>(options.image_width) * options.image_height * 3u;
    if (bytes.size() != expected) {
      Fail("image file size " + std::to_string(bytes.size()) + " != expected " + std::to_string(expected));
    }
    image_rgb.assign(bytes.begin(), bytes.end());
    image.rgb = image_rgb.data();
    image.width = options.image_width;
    image.height = options.image_height;
    box = drone_sim::research::armorLetterbox(image, drone_sim::research::kArmorInputWidth,
                                              drone_sim::research::kArmorInputHeight);
    if (!box.valid) { Fail("armorLetterbox returned invalid transform"); }
    if (!direct_write) {
      if (input.format == CVI_FMT_BF16) {
        bf16_buffer.resize(armor_input_count);
      } else if (input.format == CVI_FMT_UINT8) {
        u8_buffer.resize(armor_input_count);
      } else {
        pre_buffer.resize(armor_input_count);
      }
    }
  } else {
    const std::string bytes = ReadFile(options.input_f32);
    if (bytes.size() != input.count * sizeof(float)) {
      Fail("input file size " + std::to_string(bytes.size()) + " != expected " +
           std::to_string(input.count * sizeof(float)));
    }
    pre_buffer.resize(input.count);
    std::memcpy(pre_buffer.data(), bytes.data(), bytes.size());
  }

  void *input_pointer = runtime.inputData();

  auto prepare_input = [&]() {
    if (!decode_enabled) {
      // 原始 f32 张量输入：按模型输入格式转换；bf16 用与模型输入 cast 相同的截断规则。
      if (input.format == CVI_FMT_FP32) {
        std::memcpy(input_pointer, pre_buffer.data(), pre_buffer.size() * sizeof(float));
      } else {
        auto *destination = static_cast<uint16_t *>(input_pointer);
        for (std::size_t index = 0; index < pre_buffer.size(); ++index) {
          destination[index] = FloatToBf16Truncate(pre_buffer[index]);
        }
      }
      return;
    }
    if (input.format == CVI_FMT_FP32) {
      if (direct_write) {
        if (!drone_sim::research::writeArmorInputRgbFloatTo(
                image, box, static_cast<float *>(input_pointer), input.count)) {
          Fail("writeArmorInputRgbFloatTo failed");
        }
      } else {
        if (!drone_sim::research::writeArmorInputRgbFloat(image, box, &pre_buffer)) {
          Fail("writeArmorInputRgbFloat failed");
        }
        std::memcpy(input_pointer, pre_buffer.data(), pre_buffer.size() * sizeof(float));
      }
      return;
    }
    if (input.format == CVI_FMT_UINT8) {
      if (direct_write) {
        if (!drone_sim::research::writeArmorInputRgbU8To(
                image, box, static_cast<uint8_t *>(input_pointer), input.count)) {
          Fail("writeArmorInputRgbU8To failed");
        }
      } else {
        if (!drone_sim::research::writeArmorInputRgbU8(image, box, &u8_buffer)) {
          Fail("writeArmorInputRgbU8 failed");
        }
        std::memcpy(input_pointer, u8_buffer.data(), u8_buffer.size());
      }
      return;
    }
    if (direct_write) {
      if (!drone_sim::research::writeArmorInputRgbBf16To(
              image, box, static_cast<uint16_t *>(input_pointer), input.count)) {
        Fail("writeArmorInputRgbBf16To failed");
      }
    } else {
      if (!drone_sim::research::writeArmorInputRgbBf16(image, box, &bf16_buffer)) {
        Fail("writeArmorInputRgbBf16 failed");
      }
      std::memcpy(input_pointer, bf16_buffer.data(),
                  bf16_buffer.size() * sizeof(uint16_t));
    }
  };

  const std::size_t tensor_length = output.count;
  std::vector<float> tensor(tensor_length);
  ArmorDecodeOptions decode_options;
  decode_options.features = drone_sim::research::kArmorFeatureCount;
  decode_options.candidates = drone_sim::research::kArmorCandidateCount;
  decode_options.score_threshold = options.score_threshold;
  decode_options.nms_threshold = options.nms_threshold;
  decode_options.my_color = ToSelfColor(options.my_color);
  decode_options.tensor_length = tensor_length;

  std::vector<double> prepare_ms;
  std::vector<double> forward_ms;
  std::vector<double> decode_ms;
  std::vector<double> output_copy_ms;
  prepare_ms.reserve(static_cast<size_t>(options.iterations));
  forward_ms.reserve(static_cast<size_t>(options.iterations));
  decode_ms.reserve(static_cast<size_t>(options.iterations));
  output_copy_ms.reserve(static_cast<size_t>(options.iterations));

  ArmorDecodeResult last_decode;

  auto run_iteration = [&](bool measured) {
    const auto pre_begin = SteadyClock::now();
    prepare_input();
    const double pre_elapsed =
        std::chrono::duration<double, std::milli>(SteadyClock::now() - pre_begin).count();

    const auto forward_begin = SteadyClock::now();
    runtime.forward();
    const double forward_elapsed =
        std::chrono::duration<double, std::milli>(SteadyClock::now() - forward_begin).count();

    double decode_elapsed = 0.0;
    double output_copy_elapsed = 0.0;
    if (decode_enabled) {
      const auto copy_begin = SteadyClock::now();
      std::memcpy(tensor.data(), runtime.outputData(), tensor_length * sizeof(float));
      output_copy_elapsed =
          std::chrono::duration<double, std::milli>(SteadyClock::now() - copy_begin).count();
      const auto decode_begin = SteadyClock::now();
      last_decode = drone_sim::research::decodeArmorV8(tensor.data(), decode_options, box);
      decode_elapsed =
          std::chrono::duration<double, std::milli>(SteadyClock::now() - decode_begin).count();
    }

    if (measured) {
      // 输入准备在所有模式下都计入阶段和：图像模式为 letterbox 预处理，raw 模式为格式转换。
      prepare_ms.push_back(pre_elapsed);
      forward_ms.push_back(forward_elapsed);
      if (decode_enabled) {
        decode_ms.push_back(decode_elapsed);
        output_copy_ms.push_back(output_copy_elapsed);
      }
    }
  };

  for (int iteration = 0; iteration < options.warmup; ++iteration) {
    run_iteration(false);
  }

  // 事件文件默认不创建：只在显式给出 --loop-events 时打开并写入起点/终点两条记录。
  std::ofstream loop_events;
  if (!options.loop_events.empty()) {
    loop_events.open(options.loop_events);
    if (!loop_events) { Fail("cannot open loop events: " + options.loop_events); }
  }

  // 稳态测量窗口：进程 CPU、整机 busy、温度、loadavg 与 ION 高水位在窗口前后各采一次。
  struct rusage usage_before {};
  struct rusage usage_after {};
  getrusage(RUSAGE_SELF, &usage_before);
  unsigned long long machine_busy_before = 0;
  unsigned long long machine_total_before = 0;
  ReadProcStat(&machine_busy_before, &machine_total_before);
  const std::string loadavg_before = ReadLine("/proc/loadavg");
  const std::size_t thermal_before = ReadSizeFromFile("/sys/class/thermal/thermal_zone0/temp");
  const std::size_t ion_before = ReadSizeFromFile("/sys/kernel/debug/ion/carveout/alloc_bytes_wm");

  const auto loop_begin = SteadyClock::now();
  const long long loop_begin_ns = MonotonicNs();
  if (loop_events.is_open()) { WriteLoopEvent(loop_events, "begin", loop_begin_ns); }
  for (int iteration = 0; iteration < options.iterations; ++iteration) {
    run_iteration(true);
  }
  const long long loop_end_ns = MonotonicNs();
  const auto loop_end = SteadyClock::now();
  if (loop_events.is_open()) { WriteLoopEvent(loop_events, "end", loop_end_ns); }

  getrusage(RUSAGE_SELF, &usage_after);
  unsigned long long machine_busy_after = 0;
  unsigned long long machine_total_after = 0;
  ReadProcStat(&machine_busy_after, &machine_total_after);
  const std::string loadavg_after = ReadLine("/proc/loadavg");
  const std::size_t thermal_after = ReadSizeFromFile("/sys/class/thermal/thermal_zone0/temp");
  const std::size_t ion_after = ReadSizeFromFile("/sys/kernel/debug/ion/carveout/alloc_bytes_wm");

  const double loop_wall_s = std::chrono::duration<double>(loop_end - loop_begin).count();
  const double loop_elapsed_s = static_cast<double>(loop_end_ns - loop_begin_ns) * 1e-9;
  const double process_cpu_s = CpuSeconds(usage_after) - CpuSeconds(usage_before);
  const unsigned long long machine_busy_delta = machine_busy_after - machine_busy_before;
  const unsigned long long machine_total_delta = machine_total_after - machine_total_before;
  const double machine_busy_percent =
      machine_total_delta == 0 ? 0.0
                               : 100.0 * static_cast<double>(machine_busy_delta) /
                                     static_cast<double>(machine_total_delta);
  const double process_cpu_percent = loop_wall_s <= 0.0 ? 0.0 : 100.0 * process_cpu_s / loop_wall_s;

  const std::size_t rss_after_kb = ReadStatusKb("VmRSS:");
  const std::size_t peak_rss_kb = ReadStatusKb("VmHWM:");

  if (!options.dump_output.empty()) {
    void *output_pointer = runtime.outputData();
    std::ofstream stream(options.dump_output, std::ios::binary);
    stream.write(static_cast<const char *>(output_pointer),
                 static_cast<std::streamsize>(output.mem_size));
    if (!stream) { Fail("cannot write " + options.dump_output); }
    std::printf("output_dump=%s bytes=%zu\n", options.dump_output.c_str(), output.mem_size);
  }

  const Stats forward_stats = Summarize(forward_ms);
  const Stats prepare_stats = Summarize(prepare_ms);
  const Stats decode_stats = Summarize(decode_ms);
  const Stats output_copy_stats = Summarize(output_copy_ms);
  const double end_to_end_mean_frame_ms =
      loop_wall_s <= 0.0 ? 0.0 : 1000.0 * loop_wall_s / options.iterations;
  const double stage_sum_mean_ms =
      prepare_stats.mean + forward_stats.mean +
      (decode_enabled ? decode_stats.mean + output_copy_stats.mean : 0.0);
  const double other_overhead_ms =
      decode_enabled ? end_to_end_mean_frame_ms - stage_sum_mean_ms : 0.0;

  std::ostringstream report;
  report << "{\n";
  report << "  \"model\": \"" << EscapeJson(options.model) << "\",\n";
  report << "  \"runtime_library\": \"" << kRuntimeLibrary << "\",\n";
  report << "  \"model_target\": \"" << EscapeJson(runtime.modelTarget()) << "\",\n";
  report << "  \"model_version_major\": " << runtime.modelVersionMajor() << ",\n";
  report << "  \"model_version_minor\": " << runtime.modelVersionMinor() << ",\n";
  report << "  \"register_ms\": " << FormatDouble(register_ms) << ",\n";
  report << "  \"input_tensors\": [";
  for (std::size_t index = 0; index < inputs.size(); ++index) {
    report << (index == 0 ? "\n" : ",\n") << "    {\"name\": \""
           << EscapeJson(inputs[index].name_present ? inputs[index].name : std::string())
           << "\", \"shape\": \"" << runtimeShapeString(inputs[index].shape) << "\", \"fmt\": \""
           << runtimeFormatName(inputs[index].format) << "\", \"count\": " << inputs[index].count
           << ", \"mem_size\": " << inputs[index].mem_size << "}";
  }
  report << (inputs.empty() ? "" : "\n  ") << "],\n";
  report << "  \"output_tensors\": [";
  for (std::size_t index = 0; index < outputs.size(); ++index) {
    report << (index == 0 ? "\n" : ",\n") << "    {\"name\": \""
           << EscapeJson(outputs[index].name_present ? outputs[index].name : std::string())
           << "\", \"shape\": \"" << runtimeShapeString(outputs[index].shape) << "\", \"fmt\": \""
           << runtimeFormatName(outputs[index].format) << "\", \"count\": " << outputs[index].count
           << ", \"mem_size\": " << outputs[index].mem_size << "}";
  }
  report << (outputs.empty() ? "" : "\n  ") << "],\n";
  report << "  \"input_mode\": \"" << (decode_enabled ? "offline-frame-replay" : "raw-tensor") << "\",\n";
  report << "  \"input_tensor_fmt\": \"" << runtimeFormatName(input.format) << "\",\n";
  report << "  \"input_tensor_count\": " << input.count << ",\n";
  report << "  \"input_tensor_mem_size\": " << input.mem_size << ",\n";
  report << "  \"input_tensor_quant\": {\"qscale\": " << FormatPrecise(input.qscale)
         << ", \"zero_point\": " << input.zero_point
         << ", \"pixel_format\": \"" << runtimePixelFormatName(input.pixel_format) << "\""
         << ", \"pixel_format_id\": " << input.pixel_format
         << ", \"identity\": " << (input.qscale == 1.0f && input.zero_point == 0 ? "true" : "false")
         << "},\n";
  report << "  \"input_write\": \"" << (decode_enabled ? (direct_write ? "direct" : "staged")
                                                       : "raw-tensor")
         << "\",\n";
  if (decode_enabled) {
    report << "  \"letterbox\": {\"origin_width\": " << box.origin_width
           << ", \"origin_height\": " << box.origin_height
           << ", \"resized_width\": " << box.resized_width
           << ", \"resized_height\": " << box.resized_height
           << ", \"scale\": " << FormatDouble(box.scale)
           << ", \"pad_x\": " << box.pad_x << ", \"pad_y\": " << box.pad_y
           << ", \"fill\": " << kLetterboxFill << "},\n";
  }
  report << "  \"warmup\": " << options.warmup << ",\n";
  report << "  \"iterations\": " << options.iterations << ",\n";
  report << "  \"stage_ms\": {\n";
  report << "    \"input_prepare\": " << StatsJson(prepare_stats) << ",\n";
  report << "    \"preprocess\": " << (decode_enabled ? StatsJson(prepare_stats) : std::string("null")) << ",\n";
  report << "    \"forward\": " << StatsJson(forward_stats) << ",\n";
  report << "    \"decode\": " << (decode_enabled ? StatsJson(decode_stats) : std::string("null")) << ",\n";
  report << "    \"output_copy\": "
         << (decode_enabled ? StatsJson(output_copy_stats) : std::string("null")) << "\n";
  report << "  },\n";
  report << "  \"stage_sum_mean_ms\": " << FormatDouble(stage_sum_mean_ms) << ",\n";
  report << "  \"other_overhead_ms\": "
         << (decode_enabled ? FormatDouble(other_overhead_ms) : std::string("null")) << ",\n";
  report << "  \"forward_hz_mean\": " << FormatDouble(1000.0 / forward_stats.mean) << ",\n";
  report << "  \"detection_count\": " << last_decode.detections.size() << ",\n";
  report << "  \"decode_ok\": " << (last_decode.ok ? "true" : "false") << ",\n";
  report << "  \"decode_error\": \"" << EscapeJson(last_decode.error) << "\",\n";
  report << "  \"detections\": [";
  for (size_t index = 0; index < last_decode.detections.size(); ++index) {
    const ArmorDetection &detection = last_decode.detections[index];
    report << (index == 0 ? "\n" : ",\n") << "    {\"class_id\": " << detection.class_id
           << ", \"color_id\": " << detection.color_id << ", \"size\": " << detection.size
           << ", \"score\": " << FormatDouble(detection.score) << ", \"points\": [";
    for (size_t point = 0; point < detection.points.size(); ++point) {
      report << (point == 0 ? "" : ", ") << "[" << FormatDouble(detection.points[point].x) << ", "
             << FormatDouble(detection.points[point].y) << "]";
    }
    report << "]}";
  }
  report << (last_decode.detections.empty() ? "" : "\n  ") << "],\n";
  report << "  \"pnp\": {\"ran\": false, \"reason\": \"模型训练物理点定义及其与既有模型的匹配关系尚未核实，"
            "未接入 PnP\"},\n";
  report << "  \"end_to_end\": {\"iterations\": " << options.iterations
         << ", \"loop_wall_s\": " << FormatDouble(loop_wall_s)
         << ", \"hz\": " << FormatDouble(loop_wall_s <= 0.0 ? 0.0 : options.iterations / loop_wall_s)
         << ", \"mean_frame_ms\": " << FormatDouble(end_to_end_mean_frame_ms)
         << ", \"clockid\": \"" << kClockId << "\", \"begin_ns\": " << loop_begin_ns
         << ", \"end_ns\": " << loop_end_ns
         << ", \"elapsed_s\": " << FormatDouble(loop_elapsed_s)
         << "},\n";
  report << "  \"process_cpu\": {\"user_s\": " << FormatDouble(usage_after.ru_utime.tv_sec + usage_after.ru_utime.tv_usec / 1e6 -
                                                               (usage_before.ru_utime.tv_sec + usage_before.ru_utime.tv_usec / 1e6))
         << ", \"sys_s\": " << FormatDouble(usage_after.ru_stime.tv_sec + usage_after.ru_stime.tv_usec / 1e6 -
                                            (usage_before.ru_stime.tv_sec + usage_before.ru_stime.tv_usec / 1e6))
         << ", \"total_s\": " << FormatDouble(process_cpu_s)
         << ", \"percent_of_wall\": " << FormatDouble(process_cpu_percent) << "},\n";
  report << "  \"machine_cpu\": {\"busy_ticks\": " << machine_busy_delta
         << ", \"total_ticks\": " << machine_total_delta
         << ", \"busy_percent\": " << FormatDouble(machine_busy_percent) << "},\n";
  report << "  \"sampled_points_not_peaks\": {\"thermal_millideg_c\": [" << thermal_before << ", "
         << thermal_after << "], \"loadavg\": [\"" << loadavg_before << "\", \"" << loadavg_after
         << "\"], \"ion_carveout_alloc_bytes_wm\": [" << ion_before << ", " << ion_after << "]},\n";
  report << "  \"rss_kb\": {\"before\": " << rss_before_kb << ", \"after\": " << rss_after_kb
         << ", \"peak\": " << peak_rss_kb << "}\n";
  report << "}\n";

  if (!options.report.empty()) {
    std::ofstream stream(options.report);
    if (!stream) { Fail("cannot write " + options.report); }
    stream << report.str();
  }
  std::printf("%s", report.str().c_str());
  return 0;
}

}  // namespace

// 所有失败路径（含 RuntimeModel 构造与 forward）都以异常离开作用域，先完成模型与库句柄清理，
// 再在此打印 error 行并返回 1。
int main(int argc, char **argv) {
  try {
    return RunRunner(argc, argv);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
