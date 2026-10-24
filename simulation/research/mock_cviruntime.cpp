/**
 * @file mock_cviruntime.cpp
 * @brief npu_runtime 宿主测试用的伪 libcviruntime.so：按真实 cviruntime.h ABI 导出 CVI_NN_* 符号，
 *        行为由传入的模型路径（场景名）与 NPU_RUNTIME_MOCK_TRACE 环境变量决定，并把每次调用追加
 *        写入 trace 文件；库被 dlclose 卸载时追加 unload 行，用于验证库句柄确实关闭。
 * @note 场景名与张量描述保存在伪库内部，随 dlclose 卸载释放；每次 RegisterModel 都重设，
 *       因此反复加载不会残留上一次的行为。编译宏 MOCK_CVIRUNTIME_OMIT_FORWARD 用于生成缺少
 *       CVI_NN_Forward 的变体。
 */
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "cviruntime.h"
#include "npu_armor_decode.hpp"

namespace {

constexpr std::size_t kImageCount =
    static_cast<std::size_t>(drone_sim::research::kArmorInputWidth) *
    drone_sim::research::kArmorInputHeight * 3u;
constexpr std::size_t kOutputCount =
    static_cast<std::size_t>(drone_sim::research::kArmorFeatureCount) *
    drone_sim::research::kArmorCandidateCount;

const char *const kUint8InputName = "images_raw";
const char *const kFloatInputName = "images";
const char *const kOutputName = "graph_output_cast_0_Concat_f32";
const char *const kModelTarget = "cv181x";

std::string g_scenario;
CVI_TENSOR g_input;
CVI_TENSOR g_output;
// 张量数据只用于返回非空指针，测试不读取内容；容量按最大输入元素数（fp32）与输出元素数分配。
uint8_t g_input_storage[kImageCount * sizeof(float)];
float g_output_storage[kOutputCount];

void Trace(const char *line) {
  const char *path = std::getenv("NPU_RUNTIME_MOCK_TRACE");
  if (path == nullptr || *path == '\0') {
    return;
  }
  std::FILE *file = std::fopen(path, "ab");
  if (file == nullptr) {
    return;
  }
  std::fprintf(file, "%s\n", line);
  std::fclose(file);
}

void TraceHandle(const char *label, const void *handle) {
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%s:%p", label, handle);
  Trace(buffer);
}

void SetName(CVI_TENSOR *tensor, const char *name) { tensor->name = const_cast<char *>(name); }

void ResetTensors() {
  std::memset(&g_input, 0, sizeof(g_input));
  std::memset(&g_output, 0, sizeof(g_output));

  SetName(&g_input, kUint8InputName);
  g_input.shape.dim_size = 4;
  g_input.shape.dim[0] = 1;
  g_input.shape.dim[1] = 3;
  g_input.shape.dim[2] = drone_sim::research::kArmorInputHeight;
  g_input.shape.dim[3] = drone_sim::research::kArmorInputWidth;
  g_input.fmt = CVI_FMT_UINT8;
  g_input.count = kImageCount;
  g_input.mem_size = kImageCount;
  g_input.qscale = 1.0f;
  g_input.zero_point = 0;
  g_input.pixel_format = CVI_NN_PIXEL_RGB_PLANAR;

  SetName(&g_output, kOutputName);
  g_output.shape.dim_size = 4;
  g_output.shape.dim[0] = 1;
  g_output.shape.dim[1] = drone_sim::research::kArmorFeatureCount;
  g_output.shape.dim[2] = drone_sim::research::kArmorCandidateCount;
  g_output.shape.dim[3] = 1;
  g_output.fmt = CVI_FMT_FP32;
  g_output.count = kOutputCount;
  g_output.mem_size = kOutputCount * sizeof(float);
  g_output.qscale = 1.0f;
}

void ApplyScenario(const std::string &scenario) {
  if (scenario == "fp32-ok") {
    SetName(&g_input, kFloatInputName);
    g_input.fmt = CVI_FMT_FP32;
    g_input.mem_size = kImageCount * sizeof(float);
    g_input.pixel_format = CVI_NN_PIXEL_TENSOR;
  } else if (scenario == "bf16-ok") {
    SetName(&g_input, kFloatInputName);
    g_input.fmt = CVI_FMT_BF16;
    g_input.mem_size = kImageCount * sizeof(uint16_t);
    g_input.pixel_format = CVI_NN_PIXEL_TENSOR;
  } else if (scenario == "u8-bad-quant") {
    g_input.qscale = 0.5f;
  } else if (scenario == "u8-bad-format") {
    g_input.pixel_format = CVI_NN_PIXEL_BGR_PLANAR;
  } else if (scenario == "u8-bad-name") {
    SetName(&g_input, kFloatInputName);
  } else if (scenario == "bad-input-count") {
    g_input.count = kImageCount - 1;
  } else if (scenario == "bad-input-shape") {
    g_input.shape.dim[2] = drone_sim::research::kArmorInputHeight + 1;
  } else if (scenario == "bad-input-mem") {
    g_input.mem_size = kImageCount - 1;
  } else if (scenario == "bad-input-fmt") {
    g_input.fmt = CVI_FMT_INT16;
    g_input.mem_size = kImageCount * sizeof(uint16_t);
  } else if (scenario == "long-rank") {
    g_input.shape.dim_size = CVI_DIM_MAX + 1;
  } else if (scenario == "bad-output-fmt") {
    g_output.fmt = CVI_FMT_BF16;
  } else if (scenario == "bad-output-shape") {
    g_output.shape.dim[2] = drone_sim::research::kArmorCandidateCount + 1;
  } else if (scenario == "bad-output-count") {
    g_output.count = kOutputCount - 1;
  } else if (scenario == "bad-output-mem") {
    g_output.mem_size = kOutputCount * sizeof(float) - sizeof(float);
  }
}

}  // namespace

CVI_RC CVI_NN_RegisterModel(const char *model_file, CVI_MODEL_HANDLE *model) {
  g_scenario = model_file == nullptr ? std::string() : std::string(model_file);
  Trace(("register:" + g_scenario).c_str());
  if (g_scenario == "register-fail") {
    // 注册失败但仍给出部分句柄：调用方必须在关闭库句柄前清理它。
    if (model != nullptr) {
      *model = reinterpret_cast<CVI_MODEL_HANDLE>(static_cast<uintptr_t>(0x1234));
    }
    return 7;
  }
  ResetTensors();
  ApplyScenario(g_scenario);
  if (model != nullptr) {
    *model = static_cast<CVI_MODEL_HANDLE>(&g_output_storage);
  }
  return 0;
}

CVI_RC CVI_NN_CleanupModel(CVI_MODEL_HANDLE model) {
  TraceHandle("cleanup", model);
  return g_scenario == "cleanup-fail" ? 3 : 0;
}

CVI_RC CVI_NN_GetModelVersion(CVI_MODEL_HANDLE model, int32_t *major, int32_t *minor) {
  (void)model;
  Trace("version");
  if (g_scenario == "version-fail") {
    return 4;
  }
  if (major != nullptr) {
    *major = 1;
  }
  if (minor != nullptr) {
    *minor = 2;
  }
  return 0;
}

const char *CVI_NN_GetModelTarget(CVI_MODEL_HANDLE model) {
  (void)model;
  Trace("target");
  return g_scenario == "null-target" ? nullptr : kModelTarget;
}

CVI_RC CVI_NN_GetInputOutputTensors(CVI_MODEL_HANDLE model, CVI_TENSOR **inputs,
                                    int32_t *input_num, CVI_TENSOR **outputs,
                                    int32_t *output_num) {
  (void)model;
  Trace("get_tensors");
  if (g_scenario == "get-tensors-fail") {
    return 5;
  }
  if (g_scenario == "null-arrays") {
    // rc 为 0 且计数为 1，但张量数组为空指针。
    *inputs = nullptr;
    *outputs = nullptr;
    *input_num = 1;
    *output_num = 1;
    return 0;
  }
  if (g_scenario == "two-inputs") {
    // 张量数组数量不是 1：调用方必须在解引用前拒绝。
    *inputs = &g_input;
    *outputs = &g_output;
    *input_num = 2;
    *output_num = 1;
    return 0;
  }
  *inputs = &g_input;
  *outputs = &g_output;
  *input_num = 1;
  *output_num = 1;
  return 0;
}

#ifndef MOCK_CVIRUNTIME_OMIT_FORWARD
CVI_RC CVI_NN_Forward(CVI_MODEL_HANDLE model, CVI_TENSOR inputs[], int32_t input_num,
                      CVI_TENSOR outputs[], int32_t output_num) {
  (void)model;
  (void)inputs;
  (void)input_num;
  (void)outputs;
  (void)output_num;
  Trace("forward");
  return g_scenario == "forward-fail" ? 1 : 0;
}
#endif

void *CVI_NN_TensorPtr(CVI_TENSOR *tensor) {
  Trace("tensor_ptr");
  if (g_scenario == "null-input-ptr" && tensor == &g_input) {
    return nullptr;
  }
  if (g_scenario == "null-output-ptr" && tensor == &g_output) {
    return nullptr;
  }
  if (tensor == &g_output) {
    return g_output_storage;
  }
  return g_input_storage;
}

__attribute__((destructor)) void MockCviRuntimeUnload() { Trace("unload"); }
