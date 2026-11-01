/**
 * @file npu_armor_detector.hpp
 * @brief 逐帧常驻的装甲板检测接口：一个已注册模型每帧完成 letterbox 预处理、前向与 v8-21 解码。
 * @note 公共头只包含 npu_armor_decode.hpp 与标准库，不含板端 SDK 头、Eigen 或 OpenCV；SDK 交互
 *       封装在 npu_runtime.hpp 的 RuntimeModel 内。
 *       一个实例绑定一个 cvimodel，构造时注册一次并复用，多帧不重新注册。
 *       detect 写入运行时输入张量，并在返回前同步读取输出张量完成解码；同一实例上的调用须在同一
 *       线程串行执行，下一次 forward 须晚于当前 detect 返回。
 */
#pragma once

#include "npu_armor_decode.hpp"

#include <array>
#include <cstddef>
#include <memory>
#include <string>

namespace drone_sim::research {

/** @brief 单帧检测结果。 */
struct NpuArmorFrameResult {
  ArmorDecodeResult decoded;  ///< 解码结果；ok=false 时 error 说明原因，detections 为空
  /// 阶段耗时，单位 ms，顺序为 preprocess、forward、output_copy、decode；未执行的阶段为 -1；
  /// output_copy 为 0 表示当前实现没有显式输出复制。
  std::array<double, 4> stage_ms{-1, -1, -1, -1};
};

/** @brief 常驻 NPU 装甲板检测器；不可拷贝、不可移动。 */
class NpuArmorDetector {
 public:
  /**
   * @brief 加载运行库并注册模型。
   * @param model_path cvimodel 路径。
   * @param library_path 运行库路径，默认 libcviruntime.so。
   * @throw std::runtime_error 运行库打开、符号解析、模型注册、张量获取或张量契约校验失败，或模型
   *        输入 dtype 不是 uint8/bf16/fp32。
   */
  explicit NpuArmorDetector(const std::string &model_path,
                            const std::string &library_path = "libcviruntime.so");
  ~NpuArmorDetector();

  NpuArmorDetector(const NpuArmorDetector &) = delete;
  NpuArmorDetector &operator=(const NpuArmorDetector &) = delete;
  NpuArmorDetector(NpuArmorDetector &&) = delete;
  NpuArmorDetector &operator=(NpuArmorDetector &&) = delete;

  /**
   * @brief 处理一帧 RGB8 图像。
   * @param image 行主序 RGB8 图像视图，须非空且宽高为正。
   * @param rgb_bytes image.rgb 的字节数，须等于 width * height * 3。
   * @param options 解码参数；features 须为 21，candidates 须为 6300，tensor_length 为 0 或真实输出
   *        元素数，score_threshold 与 nms_threshold 须有限且落在 [0,1]，my_color 须为 kRed、
   *        kBlue 或 kBoth。
   * @return 逐帧结果；图像、字节数或参数非法时 decoded.ok=false、decoded.error 非空、stage_ms 全为
   *         -1，且不读取张量、不执行前向。
   * @throw std::runtime_error 运行库调用失败：张量指针为空、前向返回非零或输入写出失败。
   * @note 预处理把 letterbox 结果直接写进运行时输入张量，前向完成后同步读取运行时输出张量并解码；
   *       返回结果不引用张量缓冲区。不改动模型、归一化与解码语义，不做 PnP、点序重排或时戳。
   */
  NpuArmorFrameResult detect(const ArmorImage &image, std::size_t rgb_bytes,
                             const ArmorDecodeOptions &options);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace drone_sim::research
