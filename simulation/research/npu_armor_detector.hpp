/**
 * @file npu_armor_detector.hpp
 * @brief 逐帧常驻的装甲板检测接口：一个已注册模型每帧完成 letterbox 预处理、前向与 v8-21 解码。
 * @note 公共头只包含 npu_armor_decode.hpp 与标准库，不含板端 SDK 头、Eigen 或 OpenCV；SDK 交互
 *       封装在 npu_runtime.hpp 的 RuntimeModel 内。
 *       一个实例绑定一个 cvimodel，构造时注册一次并复用，多帧不重新注册。
 *       beginInfer 在 forward 线程内完成输入验证、预处理、forward 和输出指针捕获；
 *       finishInfer 只执行 CPU 解码。同一实例最多存在一个未消费 token，token 释放前禁止再次
 *       infer 或 detect。
 */
#pragma once

#include "npu_armor_decode.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace drone_sim::research {

struct NpuArmorInferenceStart;

/** @brief 单帧检测结果。 */
struct NpuArmorFrameResult {
  ArmorDecodeResult decoded;  ///< 解码结果；ok=false 时 error 说明原因，detections 为空
  /// 阶段耗时，单位 ms，顺序为 preprocess、forward、output_copy、decode；未执行的阶段为 -1；
  /// output_copy 为 0 表示当前实现没有显式输出复制。
  std::array<double, 4> stage_ms{-1, -1, -1, -1};
};

/** @brief 常驻 NPU 装甲板检测器；不可拷贝、不可移动。 */
class NpuArmorDetector {
 private:
  struct Impl;

 public:
  /**
   * @brief beginInfer 成功后的单次输出 lease；内部保存只读输出指针、变换和 decode 参数。
   * @note 只能移动，不能复制或 move-assign。析构未消费 token 等同放弃本次结果并释放 lease。
   *       token 可晚于 detector 析构，共享控制状态会保持运行时资源到 token 释放。
   */
  class InferenceToken {
   public:
    ~InferenceToken();
    InferenceToken(InferenceToken &&) noexcept;
    InferenceToken &operator=(InferenceToken &&) = delete;
    InferenceToken(const InferenceToken &) = delete;
    InferenceToken &operator=(const InferenceToken &) = delete;
    explicit operator bool() const noexcept;

   private:
    friend class NpuArmorDetector;
    InferenceToken(std::shared_ptr<Impl> impl, std::uint64_t lease_id,
                   ArmorLetterbox box, ArmorDecodeOptions options,
                   const float *output, std::array<double, 2> stage_ms);

    std::shared_ptr<Impl> impl_;
    std::uint64_t lease_id_{0};
    ArmorLetterbox box_{};
    ArmorDecodeOptions options_{};
    const float *output_{nullptr};
    std::array<double, 2> stage_ms_{-1, -1};
  };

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
   * @brief 同步完成输入验证、预处理、forward，并捕获当前输出指针。
   * @param image 行主序 RGB8 图像视图，须非空且宽高为正。
   * @param rgb_bytes image.rgb 的字节数，须等于 width * height * 3。
   * @param options 解码参数；features 须为 21，candidates 须为 6300，tensor_length 为 0 或
   *        真实输出元素数，score_threshold 与 nms_threshold 须有限且落在 [0,1]，my_color
   *        须为 kRed、kBlue 或 kBoth。
   * @param before_forward 输入张量写完后的同步回调；用于在 SDK forward 前放行上一帧 CPU 解码。
   *        回调抛出的异常与 forward 异常采用相同传播规则。
   * @param after_preprocess_verify 预处理写完输入张量后、forward 前的可选一致性校验回调；
   *        返回 false 时以 camera_frame_torn 拒绝本帧，不执行 forward。
   * @return 前置验证失败时 validation.ok=false、token 为空、stage_ms 全为 -1，不读取张量；
   *         预处理后校验失败时 validation.ok=false、token 为空、stage_ms[0] 为预处理耗时；
   *         成功时 validation.ok=true、stage_ms[0..1] 为 preprocess/forward，token 非空。
   * @throw std::logic_error 同一实例已有未消费 token。
   * @throw std::runtime_error 输入/输出张量指针为空、前向返回非零或输入写出失败。
   * @note forward 返回后直接保存当前输出指针；该指针在 token 释放前保持有效，token 不向调用方
   *       暴露裸指针。
   */
  NpuArmorInferenceStart beginInfer(const ArmorImage &image, std::size_t rgb_bytes,
                                    const ArmorDecodeOptions &options,
                                    const std::function<void()> &before_forward = {},
                                    const std::function<bool()> &after_preprocess_verify = {});

  /**
   * @brief 消费 token，仅执行 CPU decode。
   * @throw std::logic_error token 为空、已消费或属于另一个 detector。
   * @note 先校验 token 归属和 lease，再移动消费；校验失败不释放或消费原 token。
   *       解码不调用 SDK tensor API；返回或抛出时释放已消费 token 的 lease，detections 不引用
   *       运行时输出。
   */
  NpuArmorFrameResult finishInfer(InferenceToken &&token);

  /**
   * @brief 同步处理一帧 RGB8 图像。
   * @return 与 beginInfer + finishInfer 相同；图像、字节数或参数非法时 decoded.ok=false、
   *         decoded.error 非空、stage_ms 全为 -1，且不读取张量、不执行前向。
   * @throw std::logic_error 同一实例已有未消费 token。
   * @throw std::runtime_error 运行库调用失败：张量指针为空、前向返回非零或输入写出失败。
   * @note 不改变模型、归一化、decode 与 PnP 语义；不做 PnP、点序重排或时戳。
   */
  NpuArmorFrameResult detect(const ArmorImage &image, std::size_t rgb_bytes,
                             const ArmorDecodeOptions &options,
                             const std::function<bool()> &after_preprocess_verify = {});

 private:
  std::shared_ptr<Impl> impl_;
};

/** @brief beginInfer 结果；只有 token 非空时 forward 和输出指针捕获已完成。 */
struct NpuArmorInferenceStart {
  ArmorDecodeResult validation;  ///< 成功的 token 对应 ok=true
  std::array<double, 4> stage_ms{-1, -1, -1, -1};
  std::optional<NpuArmorDetector::InferenceToken> token;
};

}  // namespace drone_sim::research
