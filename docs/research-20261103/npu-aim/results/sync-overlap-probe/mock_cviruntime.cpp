#include "cviruntime.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

namespace {

constexpr std::size_t kInputCount = 640u * 480u * 3u;
constexpr std::size_t kOutputCount = 21u * 6300u;

struct MockModel {
  CVI_TENSOR input{};
  CVI_TENSOR output{};
  std::vector<std::uint8_t> input_storage{};
  std::vector<float> output_storage{};
  bool pending{false};

  MockModel() : input_storage(kInputCount * sizeof(std::uint16_t)),
                output_storage(kOutputCount) {
    input.name = const_cast<char *>("images");
    input.shape.dim_size = 4;
    input.shape.dim[0] = 1;
    input.shape.dim[1] = 3;
    input.shape.dim[2] = 480;
    input.shape.dim[3] = 640;
    input.fmt = CVI_FMT_BF16;
    input.count = kInputCount;
    input.mem_size = kInputBytes();
    input.qscale = 1.0f;
    input.zero_point = 0;
    input.pixel_format = CVI_NN_PIXEL_TENSOR;
    input.owner = this;

    output.name = const_cast<char *>("graph_output_cast_0_Concat_f32");
    output.shape.dim_size = 4;
    output.shape.dim[0] = 1;
    output.shape.dim[1] = 21;
    output.shape.dim[2] = 6300;
    output.shape.dim[3] = 1;
    output.fmt = CVI_FMT_FP32;
    output.count = kOutputCount;
    output.mem_size = output_storage.size() * sizeof(float);
    output.qscale = 1.0f;
    output.zero_point = 0;
    output.pixel_format = CVI_NN_PIXEL_TENSOR;
    output.owner = this;
  }

  static constexpr std::size_t kInputBytes() {
    return kInputCount * sizeof(std::uint16_t);
  }

  void compute() {
    for (std::size_t i = 0; i < kOutputCount; ++i) {
      const std::size_t a = (i * 131u + 7u) % input_storage.size();
      const std::size_t b = (i * 17u + 29u) % input_storage.size();
      const std::uint32_t low =
          static_cast<std::uint32_t>(input_storage[a]) |
          (static_cast<std::uint32_t>(input_storage[b]) << 8);
      const std::uint32_t bits = 0x3f000000u | low;
      std::memcpy(&output_storage[i], &bits, sizeof(bits));
    }
  }
};

struct MockTask {
  MockModel *model{nullptr};
};

MockModel *fromModel(CVI_MODEL_HANDLE handle) {
  return static_cast<MockModel *>(handle);
}

MockModel *fromTensor(CVI_TENSOR *tensor) {
  return tensor == nullptr ? nullptr : static_cast<MockModel *>(tensor->owner);
}

}  // namespace

extern "C" {

CVI_RC CVI_NN_RegisterModel(const char *model_file, CVI_MODEL_HANDLE *model) {
  if (model_file == nullptr || *model_file == '\0' || model == nullptr) return 1;
  auto *context = new (std::nothrow) MockModel();
  if (context == nullptr) return 2;
  *model = context;
  return 0;
}

CVI_RC CVI_NN_CleanupModel(CVI_MODEL_HANDLE model) {
  auto *context = fromModel(model);
  if (context == nullptr || context->pending) return 3;
  delete context;
  return 0;
}

CVI_RC CVI_NN_GetInputOutputTensors(CVI_MODEL_HANDLE model,
                                    CVI_TENSOR **inputs, int32_t *input_num,
                                    CVI_TENSOR **outputs,
                                    int32_t *output_num) {
  auto *context = fromModel(model);
  if (context == nullptr || inputs == nullptr || outputs == nullptr ||
      input_num == nullptr || output_num == nullptr)
    return 4;
  *inputs = &context->input;
  *outputs = &context->output;
  *input_num = 1;
  *output_num = 1;
  return 0;
}

CVI_RC CVI_NN_GetModelVersion(CVI_MODEL_HANDLE model, int32_t *major,
                              int32_t *minor) {
  if (fromModel(model) == nullptr || major == nullptr || minor == nullptr)
    return 5;
  *major = 1;
  *minor = 4;
  return 0;
}

const char *CVI_NN_GetModelTarget(CVI_MODEL_HANDLE model) {
  return fromModel(model) ? "cv181x" : nullptr;
}

void *CVI_NN_TensorPtr(CVI_TENSOR *tensor) {
  auto *context = fromTensor(tensor);
  if (context == nullptr) return nullptr;
  if (tensor == &context->input) return context->input_storage.data();
  if (tensor == &context->output) return context->output_storage.data();
  return nullptr;
}

CVI_RC CVI_NN_Forward(CVI_MODEL_HANDLE model, CVI_TENSOR *inputs,
                      int32_t input_num, CVI_TENSOR *outputs,
                      int32_t output_num) {
  auto *context = fromModel(model);
  if (context == nullptr || inputs != &context->input ||
      outputs != &context->output || input_num != 1 || output_num != 1)
    return 6;
  if (context->pending) return 7;
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  context->compute();
  return 0;
}

CVI_RC CVI_NN_ForwardAsync(CVI_MODEL_HANDLE model, CVI_TENSOR *inputs,
                           int32_t input_num, CVI_TENSOR *outputs,
                           int32_t output_num, void **task_no) {
  auto *context = fromModel(model);
  if (context == nullptr || inputs != &context->input ||
      outputs != &context->output || input_num != 1 || output_num != 1 ||
      task_no == nullptr)
    return 8;
  if (context->pending) return 9;
  auto task = new (std::nothrow) MockTask{context};
  if (task == nullptr) return 10;
  context->pending = true;
  *task_no = task;
  return 0;
}

CVI_RC CVI_NN_ForwardWait(CVI_MODEL_HANDLE model, void *task_no) {
  auto *context = fromModel(model);
  auto *task = static_cast<MockTask *>(task_no);
  if (context == nullptr || task == nullptr || task->model != context ||
      !context->pending)
    return 0;
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  context->compute();
  context->pending = false;
  delete task;
  return 1;
}

CVI_RC CVI_NN_SetTensorPtr(CVI_TENSOR *tensor, void *mem) {
  auto *context = fromTensor(tensor);
  if (context == nullptr || mem == nullptr || context->pending) return 11;
  if (tensor->mem_size > context->input_storage.size()) return 12;
  std::memcpy(context->input_storage.data(), mem, tensor->mem_size);
  return 0;
}

}  // extern "C"
