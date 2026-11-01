/**
 * @file npu_armor_decode.cpp
 * @brief npu_armor_decode.hpp 的实现：letterbox 预处理与 v8-21 输出解码。
 */
#include "npu_armor_decode.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#if defined(NPU_ARMOR_DECODE_C906_RVV07)
#include <riscv_vector.h>

#if __riscv_v != 7000
#error "NPU_ARMOR_DECODE_C906_RVV07 requires the Xuantie RVV 0.7 toolchain"
#endif
#endif

namespace drone_sim::research {

const std::array<const char *, kArmorClassCount> kArmorClassNames{
    "哨兵", "英雄", "工程", "3号步兵", "4号步兵", "5号步兵", "前哨站",
    "基地（底部）", "基地（顶部）"};

const std::array<const char *, kArmorColorCount> kArmorColorNames{
    "蓝色", "红色", "白色", "紫色"};

namespace {

// 双线性采样；源坐标越界时钳制到边缘像素。
void sampleBilinear(const ArmorImage &image, double x, double y, uint8_t *rgb) {
  const int max_x = image.width - 1;
  const int max_y = image.height - 1;
  const double clamped_x = std::min(std::max(x, 0.0), static_cast<double>(max_x));
  const double clamped_y = std::min(std::max(y, 0.0), static_cast<double>(max_y));
  const int x0 = static_cast<int>(std::floor(clamped_x));
  const int y0 = static_cast<int>(std::floor(clamped_y));
  const int x1 = std::min(x0 + 1, max_x);
  const int y1 = std::min(y0 + 1, max_y);
  const double fx = clamped_x - x0;
  const double fy = clamped_y - y0;
  const double weights[4] = {(1.0 - fx) * (1.0 - fy), fx * (1.0 - fy),
                             (1.0 - fx) * fy, fx * fy};
  const size_t offsets[4] = {
      (static_cast<size_t>(y0) * image.width + x0) * 3,
      (static_cast<size_t>(y0) * image.width + x1) * 3,
      (static_cast<size_t>(y1) * image.width + x0) * 3,
      (static_cast<size_t>(y1) * image.width + x1) * 3};
  for (int channel = 0; channel < 3; ++channel) {
    double value = 0.0;
    for (int corner = 0; corner < 4; ++corner)
      value += weights[corner] * image.rgb[offsets[corner] + channel];
    rgb[channel] = static_cast<uint8_t>(std::lround(std::min(std::max(value, 0.0), 255.0)));
  }
}

// 输出元素类型与取值映射：u8 直通，float 归一化到 0..1，bf16 走转换表。
// 上下文在每次预处理开始时取一次：转换表访问带 function-local static 的线程安全 guard，
// 放进逐元素循环会让每个分量的取表都带上 guard 检查与分支（板端 RISC-V 汇编中 guard 的慢路径
// 调用点也在循环内）。
struct U8Traits {
  using Type = uint8_t;
  struct Context {};
  static Context Prepare() { return Context{}; }
  static Type From(const Context &, uint8_t _value) { return _value; }
  static Type Fill(const Context &) { return kArmorLetterboxFill; }
};

struct FloatTraits {
  using Type = float;
  struct Context {};
  static Context Prepare() { return Context{}; }
  static Type From(const Context &, uint8_t _value) {
    return static_cast<float>(_value) / 255.0f;
  }
  static Type Fill(const Context &) {
    return static_cast<float>(kArmorLetterboxFill) / 255.0f;
  }
};

struct Bf16Traits {
  using Type = uint16_t;
  struct Context {
    const uint16_t *table{nullptr};
  };
  static Context Prepare() { return Context{armorBf16InputLut().data()}; }
  static Type From(const Context &context, uint8_t _value) { return context.table[_value]; }
  static Type Fill(const Context &context) { return context.table[kArmorLetterboxFill]; }
};

#if defined(NPU_ARMOR_DECODE_C906_RVV07)
constexpr std::size_t kBf16RvvAlignment = 16;

bool Aligned16(const void *pointer) {
  return (reinterpret_cast<std::uintptr_t>(pointer) &
          (kBf16RvvAlignment - 1)) == 0;
}

// RVV 0.7 的索引 load 使用字节偏移；u8 索引先扩展到 u16，再左移一位读取
// uint16_t 转换表。
inline void StoreBf16ValuesRvv(vuint8m2_t samples, std::uint16_t *destination,
                               word_type vl, const std::uint16_t *lut) {
  const vuint16m4_t indexes = vwcvtu_x_x_v_u16m4(samples, vl);
  const vuint16m4_t byte_offsets = vsll_vx_u16m4(indexes, 1, vl);
  const vuint16m4_t converted = vloxei16_v_u16m4(lut, byte_offsets, vl);
  vse16_v_u16m4(destination, converted, vl);
}

// 一次三通道 segment load 读取 RGB，再分别经原 LUT 写入三个 NCHW 平面。
void StoreBf16RgbRvv(const std::uint8_t *source, std::uint16_t *red,
                     std::uint16_t *green, std::uint16_t *blue, int width,
                     const std::uint16_t *lut) {
  for (int x = 0; x < width;) {
    const word_type vl = vsetvl_e8m2(static_cast<word_type>(width - x));
    vuint8m2_t samples_red, samples_green, samples_blue;
    vlseg3e8_v_u8m2(&samples_red, &samples_green, &samples_blue,
                    source + static_cast<std::size_t>(x) * 3, vl);
    StoreBf16ValuesRvv(samples_red, red + x, vl, lut);
    StoreBf16ValuesRvv(samples_green, green + x, vl, lut);
    StoreBf16ValuesRvv(samples_blue, blue + x, vl, lut);
    x += static_cast<int>(vl);
  }
}

// 仅处理完整 unscaled 图像。resize、padding、非 16B 对齐及异常输入都返回
// false，由现有通用实现保持原语义。
bool writeArmorInputRgbBf16RvvUnscaled(const ArmorImage &image,
                                      const ArmorLetterbox &box,
                                      std::uint16_t *out) {
  if (image.rgb == nullptr || image.width <= 0 || image.height <= 0 ||
      box.resized_width != image.width ||
      box.resized_height != image.height ||
      box.resized_width != box.input_width ||
      box.resized_height != box.input_height || box.pad_x != 0 || box.pad_y != 0) {
    return false;
  }

  const std::size_t plane =
      static_cast<std::size_t>(box.input_width) * box.input_height;
  const bool source_rows_aligned =
      image.height == 1 ||
      (static_cast<std::size_t>(image.width) * 3) % kBf16RvvAlignment == 0;
  const bool destination_rows_aligned =
      box.input_height == 1 ||
      (static_cast<std::size_t>(box.input_width) * sizeof(std::uint16_t)) %
              kBf16RvvAlignment ==
          0;
  const bool planes_aligned =
      (plane * sizeof(std::uint16_t)) % kBf16RvvAlignment == 0;
  const std::uint16_t *lut = armorBf16InputLut().data();
  if (!source_rows_aligned || !destination_rows_aligned || !planes_aligned ||
      !Aligned16(image.rgb) || !Aligned16(out) || !Aligned16(lut)) {
    return false;
  }

  for (int y = 0; y < box.resized_height; ++y) {
    const std::uint8_t *source_row =
        image.rgb + static_cast<std::size_t>(y) * image.width * 3;
    const std::size_t target_row =
        static_cast<std::size_t>(y) * box.input_width;
    StoreBf16RgbRvv(source_row, out + target_row,
                    out + plane + target_row, out + 2 * plane + target_row,
                    box.resized_width, lut);
  }
  return true;
}
#endif

/**
 * @brief letterbox 后按 RGB NCHW 写出到调用方缓冲。
 * @note resized 尺寸等于原图尺寸时不需要插值，直接按行做 HWC→NCHW；需要 padding 时先整幅填
 *       124 再复制，其余情况走双线性通用路径。三种元素类型共用同一几何语义。
 */
template <typename Traits>
void writeLetterboxRgbTo(const ArmorImage &image, const ArmorLetterbox &box,
                         typename Traits::Type *out) {
  const size_t plane = static_cast<size_t>(box.input_width) * box.input_height;
  const typename Traits::Context context = Traits::Prepare();
  const bool unscaled =
      box.resized_width == image.width && box.resized_height == image.height;
  if (unscaled) {
    // 复制区未覆盖整个输出时都要先填 124；居中取整后 pad 可能为 0，但右/下仍余 1 像素。
    if (box.resized_width != box.input_width || box.resized_height != box.input_height)
      std::fill(out, out + plane * 3, Traits::Fill(context));
    for (int y = 0; y < box.resized_height; ++y) {
      const uint8_t *source_row = image.rgb + static_cast<size_t>(y) * image.width * 3;
      const size_t target_row =
          static_cast<size_t>(y + box.pad_y) * box.input_width + box.pad_x;
      for (int x = 0; x < box.resized_width; ++x) {
        out[target_row + x] = Traits::From(context, source_row[x * 3]);
        out[plane + target_row + x] = Traits::From(context, source_row[x * 3 + 1]);
        out[2 * plane + target_row + x] = Traits::From(context, source_row[x * 3 + 2]);
      }
    }
    return;
  }

  std::fill(out, out + plane * 3, Traits::Fill(context));
  const double scale_x = static_cast<double>(image.width) / box.resized_width;
  const double scale_y = static_cast<double>(image.height) / box.resized_height;
  uint8_t rgb[3];
  for (int y = 0; y < box.resized_height; ++y) {
    const size_t target_row =
        static_cast<size_t>(y + box.pad_y) * box.input_width + box.pad_x;
    for (int x = 0; x < box.resized_width; ++x) {
      sampleBilinear(image, (x + 0.5) * scale_x - 0.5, (y + 0.5) * scale_y - 0.5, rgb);
      out[target_row + x] = Traits::From(context, rgb[0]);
      out[plane + target_row + x] = Traits::From(context, rgb[1]);
      out[2 * plane + target_row + x] = Traits::From(context, rgb[2]);
    }
  }
}

/**
 * @brief letterbox 后按 RGB NCHW 写出到可复用 vector。
 * @note 只在长度变化时扩容，稳态下每帧不重新分配。
 */
template <typename Traits>
bool writeLetterboxRgb(const ArmorImage &image, const ArmorLetterbox &box,
                       std::vector<typename Traits::Type> *out) {
  const size_t plane = static_cast<size_t>(box.input_width) * box.input_height;
  if (out->size() != plane * 3)
    out->resize(plane * 3);
  writeLetterboxRgbTo<Traits>(image, box, out->data());
  return true;
}

// 以整数矩形计算交并比，供 NMS 使用。
double armorIoU(const ArmorDetection &lhs, const ArmorDetection &rhs) {
  const double left = std::max(lhs.left, rhs.left);
  const double top = std::max(lhs.top, rhs.top);
  const double right = std::min(lhs.left + lhs.width, rhs.left + rhs.width);
  const double bottom = std::min(lhs.top + lhs.height, rhs.top + rhs.height);
  const double intersection_width = right - left;
  const double intersection_height = bottom - top;
  if (intersection_width <= 0.0 || intersection_height <= 0.0)
    return 0.0;
  const double intersection = intersection_width * intersection_height;
  const double area = static_cast<double>(lhs.width) * lhs.height;
  const double other_area = static_cast<double>(rhs.width) * rhs.height;
  const double total = area + other_area - intersection;
  if (total <= 0.0)
    return 0.0;
  return intersection / total;
}

// 贪心 IoU 非极大值抑制：按分数降序，交并比严格大于阈值时抑制。
std::vector<int> armorNms(const std::vector<ArmorDetection> &detections,
                          float nms_threshold) {
  std::vector<int> order(detections.size());
  for (size_t i = 0; i < order.size(); ++i)
    order[i] = static_cast<int>(i);
  std::stable_sort(order.begin(), order.end(), [&detections](int lhs, int rhs) {
    return detections[lhs].score > detections[rhs].score;
  });
  std::vector<char> suppressed(detections.size(), 0);
  std::vector<int> keep;
  for (size_t i = 0; i < order.size(); ++i) {
    const int index = order[i];
    if (suppressed[index])
      continue;
    keep.push_back(index);
    for (size_t j = i + 1; j < order.size(); ++j) {
      const int other = order[j];
      if (suppressed[other])
        continue;
      if (armorIoU(detections[index], detections[other]) >
          static_cast<double>(nms_threshold))
        suppressed[other] = 1;
    }
  }
  return keep;
}

}  // namespace

void ArmorLetterbox::toOriginal(float x, float y, float *out_x, float *out_y) const {
  if (out_x != nullptr)
    *out_x = (x - static_cast<float>(pad_x)) / scale;
  if (out_y != nullptr)
    *out_y = (y - static_cast<float>(pad_y)) / scale;
}

ArmorLetterbox armorLetterbox(const ArmorImage &image, int input_width, int input_height) {
  ArmorLetterbox box;
  box.origin_width = image.width;
  box.origin_height = image.height;
  box.input_width = input_width;
  box.input_height = input_height;
  if (image.rgb == nullptr || image.width <= 0 || image.height <= 0 ||
      input_width <= 0 || input_height <= 0)
    return box;

  const float scale = std::min(static_cast<float>(input_height) / image.height,
                               static_cast<float>(input_width) / image.width);
  const int resized_width =
      std::min(input_width, static_cast<int>(std::round(image.width * scale)));
  const int resized_height =
      std::min(input_height, static_cast<int>(std::round(image.height * scale)));
  if (resized_width == 0 || resized_height == 0)
    return box;

  box.scale = scale;
  box.resized_width = resized_width;
  box.resized_height = resized_height;
  box.pad_x = std::max(0, (input_width - resized_width) / 2);
  box.pad_y = std::max(0, (input_height - resized_height) / 2);
  box.valid = true;
  return box;
}

bool writeArmorInputRgbU8(const ArmorImage &image, const ArmorLetterbox &box,
                          std::vector<uint8_t> *out) {
  if (out == nullptr || image.rgb == nullptr || !box.valid)
    return false;
  return writeLetterboxRgb<U8Traits>(image, box, out);
}

bool writeArmorInputRgbFloat(const ArmorImage &image, const ArmorLetterbox &box,
                             std::vector<float> *out) {
  if (out == nullptr || image.rgb == nullptr || !box.valid)
    return false;
  return writeLetterboxRgb<FloatTraits>(image, box, out);
}

const std::array<uint16_t, 256> &armorBf16InputLut() {
  // float(v)/255.0f 后取高 16 位：与基线 cvimodel 的输入 cast 实测一致（截断）。
  alignas(16) static const std::array<uint16_t, 256> table = [] {
    std::array<uint16_t, 256> values{};
    for (int index = 0; index < 256; ++index) {
      const float normalized = static_cast<float>(index) / 255.0f;
      uint32_t bits = 0;
      std::memcpy(&bits, &normalized, sizeof(bits));
      values[static_cast<size_t>(index)] = static_cast<uint16_t>(bits >> 16);
    }
    return values;
  }();
  return table;
}

bool writeArmorInputRgbBf16(const ArmorImage &image, const ArmorLetterbox &box,
                            std::vector<uint16_t> *out) {
  if (out == nullptr || image.rgb == nullptr || !box.valid)
    return false;
  const std::size_t plane =
      static_cast<std::size_t>(box.input_width) * box.input_height;
  if (out->size() != plane * 3)
    out->resize(plane * 3);
  return writeArmorInputRgbBf16To(image, box, out->data(), out->size());
}

bool checkArmorUint8InputContract(const char *name, float qscale, int zero_point,
                                  int pixel_format, std::string *error) {
  const std::string tensor_name = name == nullptr ? std::string() : std::string(name);
  if (tensor_name != kArmorUint8InputName) {
    if (error != nullptr) {
      *error = "input name \"" + tensor_name + "\" != \"" + kArmorUint8InputName + "\"";
    }
    return false;
  }
  if (qscale != 1.0f || zero_point != 0) {
    if (error != nullptr) {
      *error = "qscale " + std::to_string(qscale) + ", zero_point " +
               std::to_string(zero_point) + " != 1 / 0";
    }
    return false;
  }
  if (pixel_format != kArmorUint8PixelFormatRgbPlanar) {
    if (error != nullptr) {
      *error = "pixel_format " + std::to_string(pixel_format) + " != " +
               std::to_string(kArmorUint8PixelFormatRgbPlanar);
    }
    return false;
  }
  return true;
}

bool writeArmorInputRgbU8To(const ArmorImage &image, const ArmorLetterbox &box, uint8_t *out,
                            std::size_t capacity) {
  if (out == nullptr || image.rgb == nullptr || !box.valid)
    return false;
  const std::size_t required =
      static_cast<std::size_t>(box.input_width) * box.input_height * 3;
  if (capacity < required)
    return false;
  writeLetterboxRgbTo<U8Traits>(image, box, out);
  return true;
}

bool writeArmorInputRgbFloatTo(const ArmorImage &image, const ArmorLetterbox &box, float *out,
                               std::size_t capacity) {
  if (out == nullptr || image.rgb == nullptr || !box.valid)
    return false;
  const std::size_t required =
      static_cast<std::size_t>(box.input_width) * box.input_height * 3;
  if (capacity < required)
    return false;
  writeLetterboxRgbTo<FloatTraits>(image, box, out);
  return true;
}

bool writeArmorInputRgbBf16To(const ArmorImage &image, const ArmorLetterbox &box,
                              uint16_t *out, std::size_t capacity) {
  if (out == nullptr || image.rgb == nullptr || !box.valid)
    return false;
  const std::size_t required =
      static_cast<std::size_t>(box.input_width) * box.input_height * 3;
  if (capacity < required)
    return false;
#if defined(NPU_ARMOR_DECODE_C906_RVV07)
  if (writeArmorInputRgbBf16RvvUnscaled(image, box, out))
    return true;
#endif
  writeLetterboxRgbTo<Bf16Traits>(image, box, out);
  return true;
}

float armorCandidateConfidence(const float *tensor, int candidates, int candidate_index,
                               int *class_id) {
  if (tensor == nullptr || candidates <= 0 || candidate_index < 0 ||
      candidate_index >= candidates) {
    if (class_id != nullptr)
      *class_id = -1;
    return -std::numeric_limits<float>::infinity();
  }
  int best_class = 0;
  float best_score = tensor[static_cast<size_t>(4) * candidates + candidate_index];
  for (int index = 1; index < kArmorClassCount; ++index) {
    const float score =
        tensor[static_cast<size_t>(4 + index) * candidates + candidate_index];
    if (score > best_score) {
      best_score = score;
      best_class = index;
    }
  }
  if (class_id != nullptr)
    *class_id = best_class;
  return best_score;
}

void armorBoundingRect(const std::array<ArmorPoint, kArmorPointCount> &points, int *left,
                       int *top, int *width, int *height) {
  double min_x = points[0].x;
  double max_x = points[0].x;
  double min_y = points[0].y;
  double max_y = points[0].y;
  for (int index = 1; index < kArmorPointCount; ++index) {
    min_x = std::min(min_x, static_cast<double>(points[index].x));
    max_x = std::max(max_x, static_cast<double>(points[index].x));
    min_y = std::min(min_y, static_cast<double>(points[index].y));
    max_y = std::max(max_y, static_cast<double>(points[index].y));
  }
  const int origin_x = static_cast<int>(std::floor(min_x));
  const int origin_y = static_cast<int>(std::floor(min_y));
  const int far_x = static_cast<int>(std::floor(max_x));
  const int far_y = static_cast<int>(std::floor(max_y));
  if (left != nullptr)
    *left = origin_x;
  if (top != nullptr)
    *top = origin_y;
  if (width != nullptr)
    *width = far_x - origin_x + 1;
  if (height != nullptr)
    *height = far_y - origin_y + 1;
}

std::array<ArmorPoint, kArmorPointCount> armorPlateCornersInProjectOrder(
    const ArmorDetection &detection) {
  std::array<ArmorPoint, kArmorPointCount> ordered{};
  for (int index = 0; index < kArmorPointCount; ++index)
    ordered[index] = detection.points[kArmorToProjectCornerOrder[index]];
  return ordered;
}

ArmorDecodeResult decodeArmorV8(const float *tensor, const ArmorDecodeOptions &options,
                                const ArmorLetterbox &box) {
  ArmorDecodeResult result;
  if (tensor == nullptr) {
    result.error = "null tensor";
    return result;
  }
  if (options.features != kArmorFeatureCount) {
    result.error = "features must be exactly 21";
    return result;
  }
  if (options.candidates <= 0) {
    result.error = "candidate count must be positive";
    return result;
  }
  if (!box.valid) {
    result.error = "invalid letterbox transform";
    return result;
  }
  if (!std::isfinite(options.score_threshold) || !std::isfinite(options.nms_threshold) ||
      options.score_threshold < 0.0f || options.score_threshold > 1.0f ||
      options.nms_threshold < 0.0f || options.nms_threshold > 1.0f) {
    result.error = "threshold outside [0, 1] or non-finite";
    return result;
  }
  const std::size_t required = static_cast<std::size_t>(options.features) *
                               static_cast<std::size_t>(options.candidates);
  if (options.tensor_length != 0 && options.tensor_length < required) {
    result.error = "tensor shorter than features * candidates";
    return result;
  }

  const int stride = options.candidates;
  std::vector<ArmorDetection> candidates;
  for (int index = 0; index < options.candidates; ++index) {
    int class_id = -1;
    const float score = armorCandidateConfidence(tensor, stride, index, &class_id);
    if (!std::isfinite(score) || score < options.score_threshold)
      continue;

    int color_id = 0;
    float best_color = tensor[index];
    for (int color = 1; color < kArmorColorCount; ++color) {
      const float value = tensor[static_cast<size_t>(color) * stride + index];
      if (value > best_color) {
        best_color = value;
        color_id = color;
      }
    }
    if (!std::isfinite(best_color))
      continue;
    if (color_id == static_cast<int>(ArmorColorId::kPurple))
      continue;
    if (color_id == static_cast<int>(ArmorColorId::kBlue) &&
        options.my_color == ArmorSelfColor::kBlue)
      continue;
    if (color_id == static_cast<int>(ArmorColorId::kRed) &&
        options.my_color == ArmorSelfColor::kRed)
      continue;

    ArmorDetection detection;
    detection.class_id = class_id;
    detection.color_id = color_id;
    detection.score = score;
    detection.size = (class_id == 1 || class_id == 7) ? 1 : 0;
    bool finite = true;
    for (int point = 0; point < kArmorPointCount; ++point) {
      const float x = tensor[static_cast<size_t>(13 + point * 2) * stride + index];
      const float y = tensor[static_cast<size_t>(13 + point * 2 + 1) * stride + index];
      if (!std::isfinite(x) || !std::isfinite(y)) {
        finite = false;
        break;
      }
      box.toOriginal(x, y, &detection.points[point].x, &detection.points[point].y);
    }
    if (!finite)
      continue;

    // 与上游一致：任一关键点落在原图范围外即丢弃该检测。
    bool outside = false;
    for (const ArmorPoint &point : detection.points) {
      if (point.x < 0.0f || point.y < 0.0f ||
          point.x > static_cast<float>(box.origin_width) ||
          point.y > static_cast<float>(box.origin_height)) {
        outside = true;
        break;
      }
    }
    if (outside)
      continue;

    armorBoundingRect(detection.points, &detection.left, &detection.top,
                      &detection.width, &detection.height);
    candidates.push_back(detection);
  }

  result.ok = true;
  const std::vector<int> keep = armorNms(candidates, options.nms_threshold);
  result.detections.reserve(keep.size());
  for (const int index : keep)
    result.detections.push_back(candidates[static_cast<size_t>(index)]);
  return result;
}

}  // namespace drone_sim::research
