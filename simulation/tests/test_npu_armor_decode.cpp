/**
 * @file test_npu_armor_decode.cpp
 * @brief npu_armor_decode 的确定性回归测试：letterbox 几何与逆变换、置信度与候选过滤、
 *        关键点还原、包围盒、NMS 与异常输入。
 * @note 期望值按上游参考公式（network_preprocess.cpp / network_postprocess.cpp）与
 *       cv::boundingRect、cv::dnn::NMSBoxes 的实测语义独立计算，不使用源码字符串断言。
 */
#include "npu_armor_decode.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

using namespace drone_sim::research;

namespace {

int g_failures = 0;

#define CHECK(condition)                                                        \
  do {                                                                          \
    if (!(condition)) {                                                         \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);           \
      ++g_failures;                                                             \
    }                                                                           \
  } while (false)

#define CHECK_NEAR(value, expected, tolerance)                                  \
  do {                                                                          \
    const double actual_value = static_cast<double>(value);                      \
    const double wanted_value = static_cast<double>(expected);                   \
    if (!(std::fabs(actual_value - wanted_value) <= (tolerance))) {              \
      std::printf("FAIL %s:%d: %s = %.6f, expected %.6f\n", __FILE__, __LINE__,   \
                  #value, actual_value, wanted_value);                          \
      ++g_failures;                                                             \
    }                                                                           \
  } while (false)

// 21 x candidates 的行主序张量，特征优先：data[feature * candidates + index]。
struct Tensor {
  int candidates{0};
  std::vector<float> data;

  explicit Tensor(int count)
      : candidates(count), data(static_cast<size_t>(21) * count, 0.0f) {}

  float &at(int feature, int index) {
    return data[static_cast<size_t>(feature) * candidates + index];
  }

  void setColors(int index, float blue, float red, float white, float purple) {
    at(0, index) = blue;
    at(1, index) = red;
    at(2, index) = white;
    at(3, index) = purple;
  }

  void setClass(int index, int class_id, float score) { at(4 + class_id, index) = score; }

  void setPoints(int index, const std::array<ArmorPoint, 4> &points) {
    for (int point = 0; point < 4; ++point) {
      at(13 + point * 2, index) = points[point].x;
      at(13 + point * 2 + 1, index) = points[point].y;
    }
  }
};

std::vector<uint8_t> zeroImage(int width, int height) {
  return std::vector<uint8_t>(static_cast<size_t>(width) * height * 3, 0);
}

// 1280x720 -> 640x480：scale 0.5，左右无 padding，上下各 60。
ArmorLetterbox letterbox1280x720(std::vector<uint8_t> *storage) {
  *storage = zeroImage(1280, 720);
  const ArmorImage image{storage->data(), 1280, 720};
  return armorLetterbox(image, 640, 480);
}

// 确定性纹理，避免大片同值像素掩盖映射错误。
std::vector<uint8_t> patternedImage(int width, int height) {
  std::vector<uint8_t> rgb(static_cast<size_t>(width) * height * 3);
  for (size_t i = 0; i < rgb.size(); ++i)
    rgb[i] = static_cast<uint8_t>((i * 37 + 11) % 256);
  return rgb;
}

// 独立参考实现：按 letterbox 公式逐像素双线性采样后写入 NCHW。
std::vector<uint8_t> referenceNchwU8(const std::vector<uint8_t> &rgb, int source_width,
                                     int source_height, const ArmorLetterbox &box) {
  const int width = box.input_width;
  const int height = box.input_height;
  std::vector<uint8_t> out(static_cast<size_t>(width) * height * 3, kArmorLetterboxFill);
  const double scale_x = static_cast<double>(source_width) / box.resized_width;
  const double scale_y = static_cast<double>(source_height) / box.resized_height;
  for (int y = 0; y < box.resized_height; ++y) {
    for (int x = 0; x < box.resized_width; ++x) {
      const double clamped_x = std::min(std::max((x + 0.5) * scale_x - 0.5, 0.0),
                                        static_cast<double>(source_width - 1));
      const double clamped_y = std::min(std::max((y + 0.5) * scale_y - 0.5, 0.0),
                                        static_cast<double>(source_height - 1));
      const int x0 = static_cast<int>(std::floor(clamped_x));
      const int y0 = static_cast<int>(std::floor(clamped_y));
      const int x1 = std::min(x0 + 1, source_width - 1);
      const int y1 = std::min(y0 + 1, source_height - 1);
      const double fx = clamped_x - x0;
      const double fy = clamped_y - y0;
      const double weights[4] = {(1.0 - fx) * (1.0 - fy), fx * (1.0 - fy),
                                 (1.0 - fx) * fy, fx * fy};
      const size_t offsets[4] = {
          (static_cast<size_t>(y0) * source_width + x0) * 3,
          (static_cast<size_t>(y0) * source_width + x1) * 3,
          (static_cast<size_t>(y1) * source_width + x0) * 3,
          (static_cast<size_t>(y1) * source_width + x1) * 3};
      for (int channel = 0; channel < 3; ++channel) {
        double value = 0.0;
        for (int corner = 0; corner < 4; ++corner)
          value += weights[corner] * rgb[offsets[corner] + channel];
        out[(static_cast<size_t>(channel) * height + (y + box.pad_y)) * width +
            (x + box.pad_x)] =
            static_cast<uint8_t>(std::lround(std::min(std::max(value, 0.0), 255.0)));
      }
    }
  }
  return out;
}

// 快速路径与通用路径都必须与参考实现逐元素一致，且输出缓冲跨帧复用。
void checkInputEquivalence(int source_width, int source_height, int net_width,
                           int net_height) {
  const std::vector<uint8_t> rgb = patternedImage(source_width, source_height);
  const ArmorImage image{rgb.data(), source_width, source_height};
  const ArmorLetterbox box = armorLetterbox(image, net_width, net_height);
  CHECK(box.valid);
  const std::vector<uint8_t> expected =
      referenceNchwU8(rgb, source_width, source_height, box);

  std::vector<uint8_t> actual_u8;
  CHECK(writeArmorInputRgbU8(image, box, &actual_u8));
  CHECK(actual_u8.size() == expected.size());
  int mismatches = 0;
  for (size_t i = 0; i < expected.size(); ++i)
    if (actual_u8[i] != expected[i])
      ++mismatches;
  CHECK(mismatches == 0);
  if (mismatches != 0)
    std::printf("  input %dx%d -> %dx%d: %d u8 mismatches\n", source_width, source_height,
                net_width, net_height, mismatches);

  // 第二帧长度不变时不应重新分配缓冲。
  const size_t capacity = actual_u8.capacity();
  CHECK(writeArmorInputRgbU8(image, box, &actual_u8));
  CHECK(actual_u8.capacity() == capacity);

  std::vector<float> actual_float;
  CHECK(writeArmorInputRgbFloat(image, box, &actual_float));
  CHECK(actual_float.size() == expected.size());
  int float_mismatches = 0;
  for (size_t i = 0; i < expected.size(); ++i)
    if (!(std::fabs(actual_float[i] - static_cast<double>(expected[i]) / 255.0) <= 1e-6))
      ++float_mismatches;
  CHECK(float_mismatches == 0);
}

// 网络输入坐标下的四角，还原后为 (200,280)(200,400)(320,400)(320,280)。
const std::array<ArmorPoint, 4> kNetworkPoints{{{100.0f, 200.0f},
                                                {100.0f, 260.0f},
                                                {160.0f, 260.0f},
                                                {160.0f, 200.0f}}};

void testLetterboxGeometry() {
  std::vector<uint8_t> storage;
  const ArmorLetterbox box = letterbox1280x720(&storage);
  CHECK(box.valid);
  CHECK(box.origin_width == 1280 && box.origin_height == 720);
  CHECK(box.input_width == 640 && box.input_height == 480);
  CHECK(box.resized_width == 640 && box.resized_height == 360);
  CHECK(box.pad_x == 0 && box.pad_y == 60);
  CHECK_NEAR(box.scale, 0.5, 1e-6);

  // 同宽高比时整幅缩放，无 padding。
  const std::vector<uint8_t> storage_4x3 = zeroImage(1440, 1080);
  const ArmorImage image_4x3{storage_4x3.data(), 1440, 1080};
  const ArmorLetterbox full = armorLetterbox(image_4x3, 640, 480);
  CHECK(full.valid);
  CHECK(full.resized_width == 640 && full.resized_height == 480);
  CHECK(full.pad_x == 0 && full.pad_y == 0);
  CHECK_NEAR(full.scale, 4.0 / 9.0, 1e-6);

  // 反向映射：网络输入中心回到原图中心。
  float out_x = 0.0f;
  float out_y = 0.0f;
  box.toOriginal(320.0f, 240.0f, &out_x, &out_y);
  CHECK_NEAR(out_x, 640.0, 1e-4);
  CHECK_NEAR(out_y, 360.0, 1e-4);
  CHECK_NEAR(320.0, out_x * box.scale + box.pad_x, 1e-3);
  CHECK_NEAR(240.0, out_y * box.scale + box.pad_y, 1e-3);

  // 非法尺寸不产生有效变换。
  const ArmorImage empty{nullptr, 0, 0};
  CHECK(!armorLetterbox(empty, 640, 480).valid);
  const ArmorImage no_pixels{nullptr, 100, 100};
  CHECK(!armorLetterbox(no_pixels, 640, 480).valid);
}

void testInputTensorLayout() {
  const uint8_t pixels[12] = {255, 0,   0,   0,   255, 0,
                              0,   0,   255, 255, 255, 255};
  const ArmorImage image{pixels, 2, 2};
  const ArmorLetterbox box = armorLetterbox(image, 2, 2);
  CHECK(box.valid && box.pad_x == 0 && box.pad_y == 0);

  std::vector<uint8_t> nchw;
  CHECK(writeArmorInputRgbU8(image, box, &nchw));
  CHECK(nchw.size() == 12);
  const uint8_t expected[12] = {255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255};
  for (size_t i = 0; i < nchw.size(); ++i)
    CHECK(nchw[i] == expected[i]);

  std::vector<float> float_tensor;
  CHECK(writeArmorInputRgbFloat(image, box, &float_tensor));
  CHECK(float_tensor.size() == 12);
  for (size_t i = 0; i < float_tensor.size(); ++i)
    CHECK_NEAR(float_tensor[i], static_cast<double>(expected[i]) / 255.0, 1e-6);
}

void testLetterboxPaddingFill() {
  // 4x2 原图 -> 4x4 输入：上下各补 1 行 124。
  std::vector<uint8_t> pixels(4 * 2 * 3);
  for (size_t i = 0; i < pixels.size(); i += 3) {
    pixels[i] = 10;
    pixels[i + 1] = 20;
    pixels[i + 2] = 30;
  }
  const ArmorImage image{pixels.data(), 4, 2};
  const ArmorLetterbox box = armorLetterbox(image, 4, 4);
  CHECK(box.valid);
  CHECK(box.resized_width == 4 && box.resized_height == 2);
  CHECK(box.pad_x == 0 && box.pad_y == 1);

  std::vector<uint8_t> nchw;
  CHECK(writeArmorInputRgbU8(image, box, &nchw));
  CHECK(nchw.size() == 48);
  for (int channel = 0; channel < 3; ++channel) {
    const size_t plane = static_cast<size_t>(channel) * 16;
    for (int x = 0; x < 4; ++x) {
      CHECK(nchw[plane + x] == 124);
      CHECK(nchw[plane + 12 + x] == 124);
      CHECK(nchw[plane + 4 + x] == static_cast<uint8_t>(10 + channel * 10));
      CHECK(nchw[plane + 8 + x] == static_cast<uint8_t>(10 + channel * 10));
    }
  }
}

void testInputPathEquivalence() {
  // 无缩放、无 padding：板端 640x480 -> 640x480 的同形快速路径。
  checkInputEquivalence(64, 48, 64, 48);
  // 无缩放但需要上下 padding：填 124 后按行复制。
  checkInputEquivalence(64, 48, 64, 56);
  // 需要双线性缩放，无 padding：通用路径。
  checkInputEquivalence(20, 10, 16, 8);
  // 缩放并 padding。
  checkInputEquivalence(20, 10, 16, 10);
  // 居中取整后 pad 为 0，但仍有 1 像素右/下 padding：必须补 124 而不是保留旧内容。
  checkInputEquivalence(64, 48, 64, 49);
  checkInputEquivalence(48, 64, 49, 64);
}

void testDecodeConfidenceAndRestore() {
  std::vector<uint8_t> storage;
  const ArmorLetterbox box = letterbox1280x720(&storage);
  Tensor tensor(2);
  tensor.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  tensor.setClass(0, 3, 0.80f);
  tensor.setPoints(0, kNetworkPoints);

  ArmorDecodeOptions options;
  options.candidates = tensor.candidates;
  options.my_color = ArmorSelfColor::kBoth;
  const ArmorDecodeResult result =
      decodeArmorV8(tensor.data.data(), options, box);
  CHECK(result.ok);
  CHECK(result.detections.size() == 1);
  if (result.detections.size() == 1) {
    const ArmorDetection &detection = result.detections.front();
    CHECK(detection.class_id == 3);
    CHECK(detection.color_id == static_cast<int>(ArmorColorId::kRed));
    CHECK(detection.size == 0);
    CHECK_NEAR(detection.score, 0.80, 1e-6);
    CHECK_NEAR(detection.points[0].x, 200.0, 1e-3);
    CHECK_NEAR(detection.points[0].y, 280.0, 1e-3);
    CHECK_NEAR(detection.points[1].x, 200.0, 1e-3);
    CHECK_NEAR(detection.points[1].y, 400.0, 1e-3);
    CHECK_NEAR(detection.points[2].x, 320.0, 1e-3);
    CHECK_NEAR(detection.points[2].y, 400.0, 1e-3);
    CHECK_NEAR(detection.points[3].x, 320.0, 1e-3);
    CHECK_NEAR(detection.points[3].y, 280.0, 1e-3);
    CHECK(detection.left == 200 && detection.top == 280);
    // floor(320)-floor(200)+1 = 121，与 cv::boundingRect 一致。
    CHECK(detection.width == 121 && detection.height == 121);
  }
}

void testArmorSizeFromClass() {
  std::vector<uint8_t> storage;
  const ArmorLetterbox box = letterbox1280x720(&storage);
  for (const int class_id : {1, 7}) {
    Tensor tensor(1);
    tensor.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
    tensor.setClass(0, class_id, 0.70f);
    tensor.setPoints(0, kNetworkPoints);
    ArmorDecodeOptions options;
    options.candidates = tensor.candidates;
    const ArmorDecodeResult result =
        decodeArmorV8(tensor.data.data(), options, box);
    CHECK(result.detections.size() == 1);
    if (result.detections.size() == 1)
      CHECK(result.detections.front().size == 1);
  }
  // 其余类别为小装甲板。
  Tensor small(1);
  small.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  small.setClass(0, 0, 0.70f);
  small.setPoints(0, kNetworkPoints);
  ArmorDecodeOptions options;
  options.candidates = small.candidates;
  const ArmorDecodeResult result = decodeArmorV8(small.data.data(), options, box);
  CHECK(result.detections.size() == 1);
  if (result.detections.size() == 1)
    CHECK(result.detections.front().size == 0);
}

void testCandidateFiltering() {
  std::vector<uint8_t> storage;
  const ArmorLetterbox box = letterbox1280x720(&storage);

  // 置信度低于阈值。
  Tensor low(1);
  low.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  low.setClass(0, 3, 0.40f);
  low.setPoints(0, kNetworkPoints);
  ArmorDecodeOptions options;
  options.candidates = low.candidates;
  CHECK(decodeArmorV8(low.data.data(), options, box).detections.empty());

  // 紫色异常色。
  Tensor purple(1);
  purple.setColors(0, 0.10f, 0.20f, 0.30f, 0.90f);
  purple.setClass(0, 3, 0.90f);
  purple.setPoints(0, kNetworkPoints);
  options.candidates = purple.candidates;
  CHECK(decodeArmorV8(purple.data.data(), options, box).detections.empty());

  // 己方颜色：我方红丢红，我方蓝丢蓝，演示模式两者都留。
  Tensor red(1);
  red.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  red.setClass(0, 3, 0.90f);
  red.setPoints(0, kNetworkPoints);
  options.candidates = red.candidates;
  options.my_color = ArmorSelfColor::kRed;
  CHECK(decodeArmorV8(red.data.data(), options, box).detections.empty());
  options.my_color = ArmorSelfColor::kBlue;
  CHECK(decodeArmorV8(red.data.data(), options, box).detections.size() == 1);
  options.my_color = ArmorSelfColor::kBoth;
  CHECK(decodeArmorV8(red.data.data(), options, box).detections.size() == 1);

  Tensor blue(1);
  blue.setColors(0, 0.90f, 0.10f, 0.20f, 0.05f);
  blue.setClass(0, 3, 0.90f);
  blue.setPoints(0, kNetworkPoints);
  options.candidates = blue.candidates;
  options.my_color = ArmorSelfColor::kBlue;
  CHECK(decodeArmorV8(blue.data.data(), options, box).detections.empty());
}

void testNms() {
  std::vector<uint8_t> storage;
  const ArmorLetterbox box = letterbox1280x720(&storage);
  const std::array<ArmorPoint, 4> far_points{{{400.0f, 200.0f},
                                              {400.0f, 260.0f},
                                              {460.0f, 260.0f},
                                              {460.0f, 200.0f}}};
  Tensor tensor(2);
  tensor.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  tensor.setClass(0, 3, 0.90f);
  tensor.setPoints(0, kNetworkPoints);
  tensor.setColors(1, 0.10f, 0.90f, 0.20f, 0.05f);
  tensor.setClass(1, 3, 0.80f);
  tensor.setPoints(1, kNetworkPoints);
  ArmorDecodeOptions options;
  options.candidates = tensor.candidates;
  // 完全重合：IoU = 1.0，默认阈值 0.2 抑制低分框。
  CHECK(decodeArmorV8(tensor.data.data(), options, box).detections.size() == 1);
  // 阈值 1.0 时 IoU 不严格大于阈值，两框都保留。
  options.nms_threshold = 1.0f;
  CHECK(decodeArmorV8(tensor.data.data(), options, box).detections.size() == 2);

  // 不相交：IoU = 0，默认阈值下两框都保留。
  Tensor disjoint(2);
  disjoint.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  disjoint.setClass(0, 3, 0.90f);
  disjoint.setPoints(0, kNetworkPoints);
  disjoint.setColors(1, 0.10f, 0.90f, 0.20f, 0.05f);
  disjoint.setClass(1, 3, 0.80f);
  disjoint.setPoints(1, far_points);
  ArmorDecodeOptions disjoint_options;
  disjoint_options.candidates = disjoint.candidates;
  CHECK(decodeArmorV8(disjoint.data.data(), disjoint_options, box).detections.size() == 2);
}

void testNonFiniteInput() {
  std::vector<uint8_t> storage;
  const ArmorLetterbox box = letterbox1280x720(&storage);
  const float nan = std::numeric_limits<float>::quiet_NaN();

  Tensor nan_class(1);
  nan_class.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  nan_class.at(4, 0) = nan;
  nan_class.setPoints(0, kNetworkPoints);
  ArmorDecodeOptions options;
  options.candidates = nan_class.candidates;
  CHECK(decodeArmorV8(nan_class.data.data(), options, box).detections.empty());

  Tensor nan_point(1);
  nan_point.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  nan_point.setClass(0, 3, 0.90f);
  nan_point.setPoints(0, kNetworkPoints);
  nan_point.at(13, 0) = nan;
  CHECK(decodeArmorV8(nan_point.data.data(), options, box).detections.empty());

  // 关键点还原后超出原图范围，按上游语义丢弃。
  Tensor outside(1);
  outside.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  outside.setClass(0, 3, 0.90f);
  outside.setPoints(0, {{{100.0f, 2000.0f}, {100.0f, 260.0f}, {160.0f, 260.0f},
                         {160.0f, 200.0f}}});
  CHECK(decodeArmorV8(outside.data.data(), options, box).detections.empty());
}

void testAbnormalArguments() {
  std::vector<uint8_t> storage;
  const ArmorLetterbox box = letterbox1280x720(&storage);
  Tensor tensor(1);
  tensor.setColors(0, 0.10f, 0.90f, 0.20f, 0.05f);
  tensor.setClass(0, 3, 0.90f);
  tensor.setPoints(0, kNetworkPoints);

  ArmorDecodeOptions options;
  options.candidates = tensor.candidates;
  CHECK(!decodeArmorV8(nullptr, options, box).ok);
  CHECK(decodeArmorV8(tensor.data.data(), options, box).error.empty());

  ArmorDecodeOptions low_features = options;
  low_features.features = 20;
  CHECK(!decodeArmorV8(tensor.data.data(), low_features, box).ok);

  // 仅支持 v8-21；25 等其他布局必须被拒绝，避免契约误解。
  ArmorDecodeOptions high_features = options;
  high_features.features = 25;
  CHECK(!decodeArmorV8(tensor.data.data(), high_features, box).ok);

  ArmorDecodeOptions no_candidates = options;
  no_candidates.candidates = 0;
  CHECK(!decodeArmorV8(tensor.data.data(), no_candidates, box).ok);

  CHECK(!decodeArmorV8(tensor.data.data(), options, ArmorLetterbox{}).ok);

  ArmorDecodeOptions nan_threshold = options;
  nan_threshold.score_threshold = std::numeric_limits<float>::quiet_NaN();
  CHECK(!decodeArmorV8(tensor.data.data(), nan_threshold, box).ok);

  // 阈值必须落在 [0,1]。
  ArmorDecodeOptions high_score = options;
  high_score.score_threshold = 1.5f;
  CHECK(!decodeArmorV8(tensor.data.data(), high_score, box).ok);
  ArmorDecodeOptions negative_score = options;
  negative_score.score_threshold = -0.1f;
  CHECK(!decodeArmorV8(tensor.data.data(), negative_score, box).ok);
  ArmorDecodeOptions high_nms = options;
  high_nms.nms_threshold = 1.5f;
  CHECK(!decodeArmorV8(tensor.data.data(), high_nms, box).ok);
  ArmorDecodeOptions negative_nms = options;
  negative_nms.nms_threshold = -0.1f;
  CHECK(!decodeArmorV8(tensor.data.data(), negative_nms, box).ok);
  ArmorDecodeOptions boundary = options;
  boundary.score_threshold = 0.0f;
  boundary.nms_threshold = 1.0f;
  CHECK(decodeArmorV8(tensor.data.data(), boundary, box).ok);

  ArmorDecodeOptions short_tensor = options;
  short_tensor.tensor_length = static_cast<size_t>(options.features) *
                                   static_cast<size_t>(options.candidates) -
                               1;
  CHECK(!decodeArmorV8(tensor.data.data(), short_tensor, box).ok);

  ArmorDecodeOptions exact_tensor = options;
  exact_tensor.tensor_length = static_cast<size_t>(options.features) *
                               static_cast<size_t>(options.candidates);
  CHECK(decodeArmorV8(tensor.data.data(), exact_tensor, box).ok);
}

void testBoundingRectMatchesCv() {
  int left = 0;
  int top = 0;
  int width = 0;
  int height = 0;

  // 全部为小数：cv2.boundingRect == (9, 20, 23, 21)。
  const std::array<ArmorPoint, 4> fractional{
      {{10.2f, 20.7f}, {30.9f, 21.1f}, {31.4f, 40.2f}, {9.8f, 39.5f}}};
  armorBoundingRect(fractional, &left, &top, &width, &height);
  CHECK(left == 9 && top == 20 && width == 23 && height == 21);

  // 整数坐标（BF16 常见）：cv2.boundingRect == (10, 20, 22, 22)；max 为整数时不能少 1 像素。
  const std::array<ArmorPoint, 4> integers{
      {{10.0f, 20.0f}, {10.0f, 41.0f}, {31.0f, 41.0f}, {31.0f, 20.0f}}};
  armorBoundingRect(integers, &left, &top, &width, &height);
  CHECK(left == 10 && top == 20 && width == 22 && height == 22);

  // 混合：min 为小数、max 为整数，cv2.boundingRect == (10, 20, 22, 22)。
  const std::array<ArmorPoint, 4> mixed{
      {{10.2f, 20.7f}, {10.2f, 41.0f}, {31.0f, 41.0f}, {31.0f, 20.7f}}};
  armorBoundingRect(mixed, &left, &top, &width, &height);
  CHECK(left == 10 && top == 20 && width == 22 && height == 22);

  // 单点：cv2.boundingRect == (5, 5, 1, 1)。
  const std::array<ArmorPoint, 4> single{
      {{5.0f, 5.0f}, {5.0f, 5.0f}, {5.0f, 5.0f}, {5.0f, 5.0f}}};
  armorBoundingRect(single, &left, &top, &width, &height);
  CHECK(left == 5 && top == 5 && width == 1 && height == 1);

  // 负坐标：cv2.boundingRect == (-3, -4, 3, 3)。
  const std::array<ArmorPoint, 4> negative{
      {{-3.0f, -4.0f}, {-3.0f, -2.0f}, {-1.0f, -2.0f}, {-1.0f, -4.0f}}};
  armorBoundingRect(negative, &left, &top, &width, &height);
  CHECK(left == -3 && top == -4 && width == 3 && height == 3);
}

void testConfidenceHelperAndCornerOrder() {
  Tensor tensor(3);
  tensor.at(4 + 0, 0) = 0.10f;
  tensor.at(4 + 3, 0) = 0.80f;
  tensor.at(4 + 8, 0) = 0.20f;
  int class_id = -1;
  CHECK_NEAR(armorCandidateConfidence(tensor.data.data(), tensor.candidates, 0, &class_id),
             0.80, 1e-6);
  CHECK(class_id == 3);
  CHECK(!std::isfinite(armorCandidateConfidence(tensor.data.data(), tensor.candidates, 5,
                                                &class_id)));
  CHECK(!std::isfinite(armorCandidateConfidence(nullptr, tensor.candidates, 0, &class_id)));

  ArmorDetection detection;
  detection.points = kNetworkPoints;
  const std::array<ArmorPoint, 4> ordered =
      armorPlateCornersInProjectOrder(detection);
  CHECK(ordered[0].x == detection.points[1].x && ordered[0].y == detection.points[1].y);
  CHECK(ordered[1].x == detection.points[0].x && ordered[1].y == detection.points[0].y);
  CHECK(ordered[2].x == detection.points[3].x && ordered[2].y == detection.points[3].y);
  CHECK(ordered[3].x == detection.points[2].x && ordered[3].y == detection.points[2].y);
}

}  // namespace

int main() {
  testLetterboxGeometry();
  testInputTensorLayout();
  testLetterboxPaddingFill();
  testInputPathEquivalence();
  testDecodeConfidenceAndRestore();
  testArmorSizeFromClass();
  testCandidateFiltering();
  testNms();
  testNonFiniteInput();
  testAbnormalArguments();
  testBoundingRectMatchesCv();
  testConfidenceHelperAndCornerOrder();

  if (g_failures != 0) {
    std::printf("npu armor decode: %d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("npu armor decode: OK\n");
  return 0;
}
