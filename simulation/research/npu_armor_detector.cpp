/**
 * @file npu_armor_detector.cpp
 * @brief npu_armor_detector.hpp 的实现：逐帧预处理、前向、输出拷贝与解码。
 */
#include "npu_armor_detector.hpp"
#include "npu_runtime.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

namespace drone_sim::research {
namespace {
using Clock = std::chrono::steady_clock;

// 各阶段耗时统一以 steady_clock 计，单位毫秒。
double ElapsedMs(Clock::time_point begin) {
  return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

// 解码阈值语义：有限且落在 [0,1]。
bool ValidThreshold(float value) {
  return std::isfinite(value) && value >= 0.0f && value <= 1.0f;
}
}  // namespace

struct NpuArmorDetector::Impl {
  // 运行时输入张量的元素类型，构造时按模型元数据判定一次。
  enum class InputType { kU8, kBf16, kFp32 };

  Impl(const std::string &model_path, const std::string &library_path)
      : runtime(model_path, library_path), output(runtime.output().count) {
    const std::string format = runtimeFormatName(runtime.input().format);
    if (format == "uint8") {
      input_type = InputType::kU8;
    } else if (format == "bf16") {
      input_type = InputType::kBf16;
    } else if (format == "fp32") {
      input_type = InputType::kFp32;
    } else {
      // RuntimeModel 已把输入 dtype 限定为 fp32/bf16/uint8，这里只做兜底拒绝。
      throw std::runtime_error("unsupported armor input format: " + format);
    }
  }

  RuntimeModel runtime;       // 已注册模型，多帧复用
  std::vector<float> output;  // 固定输出缓冲，长度等于输出张量元素数
  InputType input_type{InputType::kU8};
};

NpuArmorDetector::NpuArmorDetector(const std::string &model_path,
                                   const std::string &library_path)
    : impl_(std::make_unique<Impl>(model_path, library_path)) {}

NpuArmorDetector::~NpuArmorDetector() = default;

NpuArmorFrameResult NpuArmorDetector::detect(const ArmorImage &image, std::size_t rgb_bytes,
                                             const ArmorDecodeOptions &options) {
  NpuArmorFrameResult result;
  if (image.rgb == nullptr || image.width <= 0 || image.height <= 0) {
    result.decoded.error = "RGB8 image requires a non-null buffer and positive dimensions";
    return result;
  }
  // 先按尺寸做溢出检查，再算期望字节数，避免 width * height * 3 回绕。
  const std::size_t width = static_cast<std::size_t>(image.width);
  const std::size_t height = static_cast<std::size_t>(image.height);
  const std::size_t limit = std::numeric_limits<std::size_t>::max();
  if (width > limit / height || width * height > limit / 3) {
    result.decoded.error = "image dimensions overflow the byte count";
    return result;
  }
  const std::size_t expected_bytes = width * height * 3;
  if (rgb_bytes != expected_bytes) {
    result.decoded.error =
        "rgb_bytes " + std::to_string(rgb_bytes) + " != " + std::to_string(expected_bytes);
    return result;
  }
  if (options.features != kArmorFeatureCount || options.candidates != kArmorCandidateCount) {
    result.decoded.error = "armor output requires features=21 and candidates=6300";
    return result;
  }
  const std::size_t output_count = impl_->runtime.output().count;
  if (options.tensor_length != 0 && options.tensor_length != output_count) {
    result.decoded.error = "tensor_length " + std::to_string(options.tensor_length) +
                           " != output element count " + std::to_string(output_count);
    return result;
  }
  if (!ValidThreshold(options.score_threshold) || !ValidThreshold(options.nms_threshold)) {
    result.decoded.error = "score and nms thresholds must be finite and within [0, 1]";
    return result;
  }
  if (options.my_color != ArmorSelfColor::kRed && options.my_color != ArmorSelfColor::kBlue &&
      options.my_color != ArmorSelfColor::kBoth) {
    result.decoded.error = "unknown armor self color";
    return result;
  }
  const ArmorLetterbox box = armorLetterbox(image, kArmorInputWidth, kArmorInputHeight);
  if (!box.valid) {
    result.decoded.error = "invalid letterbox transform";
    return result;
  }

  // 参数全部合法后才触碰张量：指针为空会在此抛出，此时四个阶段都未开始。
  void *const input = impl_->runtime.inputData();
  const std::size_t input_count = impl_->runtime.input().count;

  const auto preprocess_begin = Clock::now();
  bool written = false;
  switch (impl_->input_type) {
    case Impl::InputType::kU8:
      written = writeArmorInputRgbU8To(image, box, static_cast<uint8_t *>(input), input_count);
      break;
    case Impl::InputType::kBf16:
      written = writeArmorInputRgbBf16To(image, box, static_cast<uint16_t *>(input), input_count);
      break;
    case Impl::InputType::kFp32:
      written = writeArmorInputRgbFloatTo(image, box, static_cast<float *>(input), input_count);
      break;
  }
  result.stage_ms[0] = ElapsedMs(preprocess_begin);
  if (!written) {
    throw std::runtime_error("armor input direct write failed");
  }

  const auto forward_begin = Clock::now();
  impl_->runtime.forward();
  result.stage_ms[1] = ElapsedMs(forward_begin);

  const auto copy_begin = Clock::now();
  std::memcpy(impl_->output.data(), impl_->runtime.outputData(),
              impl_->output.size() * sizeof(float));
  result.stage_ms[2] = ElapsedMs(copy_begin);

  // tensor_length 为 0 时填入真实元素数，交给解码器做长度下限检查。
  ArmorDecodeOptions decode_options = options;
  decode_options.tensor_length = output_count;

  const auto decode_begin = Clock::now();
  result.decoded = decodeArmorV8(impl_->output.data(), decode_options, box);
  result.stage_ms[3] = ElapsedMs(decode_begin);
  return result;
}

}  // namespace drone_sim::research
