#include "cviruntime.h"
#include "npu_armor_decode.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <dlfcn.h>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 480;
constexpr std::size_t kInputCount =
    static_cast<std::size_t>(kWidth) * kHeight * 3u;
constexpr std::size_t kInputBytes = kInputCount * sizeof(std::uint16_t);
constexpr std::size_t kOutputCount = 21u * 6300u;
constexpr std::size_t kOutputBytes = kOutputCount * sizeof(float);
constexpr std::uint64_t kFnvOffset = 14695981039346656037ull;
constexpr std::uint64_t kFnvPrime = 1099511628211ull;

struct StageClock {
  std::uint64_t wall_ns{0};
  std::uint64_t cpu_ns{0};
  bool wall_valid{false};
  bool cpu_valid{false};
};

struct StageTiming {
  double wall_ms{0.0};
  double cpu_ms{0.0};
};

std::uint64_t clockNs(clockid_t clock_id, bool *valid) {
  timespec value{};
  if (clock_gettime(clock_id, &value) != 0) {
    *valid = false;
    return 0;
  }
  *valid = true;
  return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ull +
         static_cast<std::uint64_t>(value.tv_nsec);
}

StageClock sampleStage(clockid_t cpu_clock) {
  StageClock sample;
  sample.wall_ns = clockNs(CLOCK_MONOTONIC, &sample.wall_valid);
  sample.cpu_ns = clockNs(cpu_clock, &sample.cpu_valid);
  return sample;
}

StageTiming elapsed(const StageClock &begin, const StageClock &end,
                    const std::string &name) {
  if (!begin.wall_valid || !end.wall_valid || end.wall_ns < begin.wall_ns) {
    throw std::runtime_error("invalid wall clock for " + name);
  }
  StageTiming timing;
  timing.wall_ms =
      static_cast<double>(end.wall_ns - begin.wall_ns) / 1000000.0;
  if (begin.cpu_valid && end.cpu_valid && end.cpu_ns >= begin.cpu_ns) {
    timing.cpu_ms =
        static_cast<double>(end.cpu_ns - begin.cpu_ns) / 1000000.0;
  }
  return timing;
}

std::uint64_t fnv1a64(std::uint64_t hash, const void *data,
                      std::size_t bytes) {
  const auto *values = static_cast<const std::uint8_t *>(data);
  for (std::size_t i = 0; i < bytes; ++i) {
    hash ^= values[i];
    hash *= kFnvPrime;
  }
  return hash;
}

std::size_t compareAndHash(const void *actual, const void *expected,
                           std::size_t bytes, std::uint64_t *hash) {
  const auto *left = static_cast<const std::uint8_t *>(actual);
  const auto *right = static_cast<const std::uint8_t *>(expected);
  std::size_t mismatches = 0;
  std::uint64_t value = kFnvOffset;
  for (std::size_t i = 0; i < bytes; ++i) {
    mismatches += left[i] != right[i];
    value ^= left[i];
    value *= kFnvPrime;
  }
  *hash = value;
  return mismatches;
}

std::size_t nonfiniteCount(const std::vector<float> &values) {
  std::size_t count = 0;
  for (const float value : values) count += !std::isfinite(value);
  return count;
}

std::string shapeString(const CVI_TENSOR &tensor) {
  std::ostringstream out;
  const std::size_t rank =
      std::min<std::size_t>(tensor.shape.dim_size, CVI_DIM_MAX);
  for (std::size_t i = 0; i < rank; ++i) {
    if (i != 0) out << ',';
    out << tensor.shape.dim[i];
  }
  return out.str();
}

void require(bool condition, const std::string &message) {
  if (!condition) throw std::runtime_error(message);
}

std::uint64_t monotonicNowNs() {
  bool valid = false;
  const std::uint64_t value = clockNs(CLOCK_MONOTONIC, &valid);
  if (!valid) throw std::runtime_error("monotonic clock unavailable");
  return value;
}

std::vector<std::uint8_t> readFile(const std::string &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) throw std::runtime_error("cannot open " + path);
  stream.seekg(0, std::ios::end);
  const std::streamoff size = stream.tellg();
  if (size < 0) throw std::runtime_error("cannot size " + path);
  stream.seekg(0, std::ios::beg);
  std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));
  if (!bytes.empty()) {
    stream.read(reinterpret_cast<char *>(bytes.data()), size);
  }
  if (!stream || stream.gcount() != size) {
    throw std::runtime_error("cannot read " + path);
  }
  return bytes;
}

void writeFile(const std::string &path, const void *data, std::size_t bytes) {
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  if (!stream) throw std::runtime_error("cannot create " + path);
  if (bytes != 0) {
    stream.write(static_cast<const char *>(data),
                 static_cast<std::streamsize>(bytes));
  }
  if (!stream) throw std::runtime_error("cannot write " + path);
}

struct Api {
  CVI_RC (*RegisterModel)(const char *, CVI_MODEL_HANDLE *) = nullptr;
  CVI_RC (*CleanupModel)(CVI_MODEL_HANDLE) = nullptr;
  CVI_RC (*GetInputOutputTensors)(CVI_MODEL_HANDLE, CVI_TENSOR **, int32_t *,
                                  CVI_TENSOR **, int32_t *) = nullptr;
  CVI_RC (*Forward)(CVI_MODEL_HANDLE, CVI_TENSOR[], int32_t, CVI_TENSOR[],
                    int32_t) = nullptr;
  CVI_RC (*GetModelVersion)(CVI_MODEL_HANDLE, int32_t *, int32_t *) = nullptr;
  const char *(*GetModelTarget)(CVI_MODEL_HANDLE) = nullptr;
  void *(*TensorPtr)(CVI_TENSOR *) = nullptr;
};

template <typename T>
T resolve(void *library, const char *name) {
  void *address = dlsym(library, name);
  if (address == nullptr) {
    throw std::runtime_error(std::string("missing symbol ") + name + ": " +
                             dlerror());
  }
  return reinterpret_cast<T>(address);
}

Api resolveApi(void *library) {
  Api api;
  api.RegisterModel =
      resolve<decltype(api.RegisterModel)>(library, "CVI_NN_RegisterModel");
  api.CleanupModel =
      resolve<decltype(api.CleanupModel)>(library, "CVI_NN_CleanupModel");
  api.GetInputOutputTensors = resolve<decltype(api.GetInputOutputTensors)>(
      library, "CVI_NN_GetInputOutputTensors");
  api.Forward =
      resolve<decltype(api.Forward)>(library, "CVI_NN_Forward");
  api.GetModelVersion = resolve<decltype(api.GetModelVersion)>(
      library, "CVI_NN_GetModelVersion");
  api.GetModelTarget = resolve<decltype(api.GetModelTarget)>(
      library, "CVI_NN_GetModelTarget");
  api.TensorPtr =
      resolve<decltype(api.TensorPtr)>(library, "CVI_NN_TensorPtr");
  return api;
}

struct Args {
  std::string model;
  std::string library;
  std::string cases;
  std::string out_dir;
  int iterations{20};
  bool inject_worker_exception{false};
};

Args parseArgs(int argc, char **argv) {
  Args args;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    auto value = [&]() -> std::string {
      require(i + 1 < argc, "missing value for " + key);
      return argv[++i];
    };
    if (key == "--model") args.model = value();
    else if (key == "--library") args.library = value();
    else if (key == "--cases") args.cases = value();
    else if (key == "--out-dir") args.out_dir = value();
    else if (key == "--iterations") args.iterations = std::stoi(value());
    else if (key == "--inject-worker-exception") {
      args.inject_worker_exception = true;
    } else {
      throw std::runtime_error("unknown argument " + key);
    }
  }
  require(!args.model.empty(), "--model is required");
  require(!args.library.empty(), "--library is required");
  require(!args.cases.empty(), "--cases is required");
  require(!args.out_dir.empty(), "--out-dir is required");
  require(args.iterations >= 1 && args.iterations <= 20,
          "--iterations must be between 1 and 20");
  return args;
}

struct CaseSeed {
  std::string id;
  std::string path;
};

std::vector<CaseSeed> readCases(const std::string &path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("cannot open " + path);
  std::vector<CaseSeed> cases;
  std::string line;
  while (std::getline(stream, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    const std::size_t separator = line.find('\t');
    require(separator != std::string::npos && separator != 0 &&
                separator + 1 < line.size(),
            "invalid case line: " + line);
    cases.push_back({line.substr(0, separator), line.substr(separator + 1)});
  }
  require(cases.size() == 8, "case manifest must contain exactly 8 cases");
  return cases;
}

struct CaseData {
  std::string id;
  std::vector<std::uint8_t> rgb;
  drone_sim::research::ArmorLetterbox box;
  std::vector<std::uint16_t> golden_input;
  std::vector<float> golden_output;
};

void prepareDirect(const CaseData &item, std::uint16_t *destination,
                   std::size_t count) {
  const drone_sim::research::ArmorImage image{
      item.rgb.data(), kWidth, kHeight};
  require(drone_sim::research::writeArmorInputRgbBf16To(
              image, item.box, destination, count),
          item.id + " direct BF16 preparation failed");
}

void preparePrivate(const CaseData &item, std::vector<std::uint16_t> &buffer) {
  require(buffer.size() == kInputCount,
          item.id + " private BF16 buffer has wrong size");
  prepareDirect(item, buffer.data(), buffer.size());
}

struct ForwardJob {
  const Api *api{nullptr};
  CVI_MODEL_HANDLE model{nullptr};
  CVI_TENSOR *inputs{nullptr};
  CVI_TENSOR *outputs{nullptr};
  int32_t input_num{0};
  int32_t output_num{0};
  bool inject_exception{false};
  CVI_RC rc{-999};
  StageTiming forward;
  std::exception_ptr exception;
  std::mutex startup_mutex;
  std::condition_variable startup_cv;
  bool startup_ready{false};
  std::uint64_t startup_signal_ns{0};
  std::uint64_t forward_start_ns{0};
  std::uint64_t forward_end_ns{0};
};

void runForwardJob(ForwardJob *job) noexcept {
  try {
    {
      std::lock_guard<std::mutex> lock(job->startup_mutex);
      job->startup_signal_ns = monotonicNowNs();
      job->startup_ready = true;
      job->startup_cv.notify_one();
    }
    if (job->inject_exception) {
      throw std::runtime_error("injected worker exception");
    }
    const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
    job->forward_start_ns = begin.wall_ns;
    job->rc =
        job->api->Forward(job->model, job->inputs, job->input_num,
                          job->outputs, job->output_num);
    const StageClock end = sampleStage(CLOCK_THREAD_CPUTIME_ID);
    job->forward_end_ns = end.wall_ns;
    job->forward = elapsed(begin, end, "worker Forward");
  } catch (...) {
    job->exception = std::current_exception();
  }
}

class JoinGuard {
 public:
  explicit JoinGuard(std::thread &thread) : thread_(thread) {}

  ~JoinGuard() noexcept {
    if (thread_.joinable()) {
      try {
        thread_.join();
      } catch (...) {
        std::terminate();
      }
    }
  }

  void join() {
    require(thread_.joinable(), "worker thread is not joinable");
    thread_.join();
  }

 private:
  std::thread &thread_;
};

enum class Mode { kSerial, kOverlap };

const char *modeName(Mode mode) {
  return mode == Mode::kSerial ? "serial" : "overlap";
}

struct FrameRow {
  int cycle_index{0};
  char order_label{'?'};
  Mode mode{Mode::kSerial};
  int frame_index{0};
  int repeat_index{0};
  std::string case_id;
  std::string next_case_id;
  int iterations{0};
  std::size_t input_mismatch{0};
  std::uint64_t input_hash{0};
  std::size_t output_mismatch{0};
  std::size_t output_nonfinite{0};
  std::uint64_t output_hash{0};
  StageTiming input_verify;
  StageTiming thread_start;
  StageTiming handshake_wait;
  StageTiming handoff_delay;
  StageTiming forward;
  StageTiming next_prepare;
  StageTiming join;
  StageTiming next_copy;
  StageTiming output_snapshot;
  StageTiming output_verify;
  StageTiming frame_total_process;
  CVI_RC forward_rc{-999};
  bool final_drain{false};
  bool worker_exception{false};
  std::uint64_t worker_signal_ns{0};
  std::uint64_t worker_forward_start_ns{0};
  std::uint64_t worker_forward_end_ns{0};
  std::uint64_t next_prepare_start_ns{0};
  std::uint64_t next_prepare_end_ns{0};
  std::uint64_t actual_overlap_ns{0};
};

struct CycleRow {
  int cycle_index{0};
  char order_label{'?'};
  Mode mode{Mode::kSerial};
  int iterations{0};
  int total_frames{0};
  StageTiming cycle_process;
  StageTiming cycle_main_thread;
  double worker_thread_cpu_ms{0.0};
  double initial_prepare_wall_ms{0.0};
  double initial_prepare_threadcpu_ms{0.0};
  double startup_total_wall_ms{0.0};
  double handshake_wait_total_ms{0.0};
  double handoff_delay_total_ms{0.0};
  double input_verify_total_ms{0.0};
  double forward_total_ms{0.0};
  double thread_start_total_ms{0.0};
  double next_prepare_total_ms{0.0};
  double join_total_ms{0.0};
  double next_copy_total_ms{0.0};
  double output_snapshot_total_ms{0.0};
  double output_verify_total_ms{0.0};
  double final_drain_total_wall_ms{0.0};
  double actual_overlap_total_ms{0.0};
  int overlap_positive_frames{0};
  std::size_t input_mismatch_total{0};
  std::size_t output_mismatch_total{0};
  std::size_t output_nonfinite_total{0};
  int forward_rc_failures{0};
  int worker_exception_failures{0};
  std::uint64_t input_chain{0};
  std::uint64_t output_chain{0};
  bool strict_pass{false};
};

void writeFramesHeader(std::ostream &out) {
  out
      << "cycle_index,order_label,mode,frame_index,repeat_index,case_id,"
         "next_case_id,iterations,input_mismatch_bytes,input_fnv1a64,"
         "output_mismatch_bytes,output_nonfinite,output_fnv1a64,"
         "input_verify_wall_ms,input_verify_threadcpu_ms,"
         "thread_start_wall_ms,thread_start_threadcpu_ms,"
         "handshake_wait_wall_ms,handshake_wait_threadcpu_ms,"
         "handoff_delay_wall_ms,handoff_delay_threadcpu_ms,"
         "forward_wall_ms,forward_threadcpu_ms,"
         "next_prepare_wall_ms,next_prepare_threadcpu_ms,"
         "join_wall_ms,join_threadcpu_ms,"
         "next_copy_wall_ms,next_copy_threadcpu_ms,"
         "output_snapshot_wall_ms,output_snapshot_threadcpu_ms,"
         "output_verify_wall_ms,output_verify_threadcpu_ms,"
         "frame_total_wall_ms,frame_total_processcpu_ms,"
         "forward_rc,final_drain,worker_exception,"
         "worker_signal_mono_ns,worker_forward_start_mono_ns,"
         "worker_forward_end_mono_ns,next_prepare_start_mono_ns,"
         "next_prepare_end_mono_ns,actual_overlap_ns\n";
}

void writeFrame(std::ostream &out, const FrameRow &row) {
  out << std::setprecision(9) << row.cycle_index << ',' << row.order_label << ','
      << modeName(row.mode) << ',' << row.frame_index << ','
      << row.repeat_index << ',' << row.case_id << ',' << row.next_case_id
      << ',' << row.iterations << ',' << row.input_mismatch << ','
      << row.input_hash << ',' << row.output_mismatch << ','
      << row.output_nonfinite << ',' << row.output_hash << ','
      << row.input_verify.wall_ms << ',' << row.input_verify.cpu_ms << ','
      << row.thread_start.wall_ms << ',' << row.thread_start.cpu_ms << ','
      << row.handshake_wait.wall_ms << ',' << row.handshake_wait.cpu_ms << ','
      << row.handoff_delay.wall_ms << ',' << row.handoff_delay.cpu_ms << ','
      << row.forward.wall_ms << ',' << row.forward.cpu_ms << ','
      << row.next_prepare.wall_ms << ',' << row.next_prepare.cpu_ms << ','
      << row.join.wall_ms << ',' << row.join.cpu_ms << ','
      << row.next_copy.wall_ms << ',' << row.next_copy.cpu_ms << ','
      << row.output_snapshot.wall_ms << ',' << row.output_snapshot.cpu_ms
      << ',' << row.output_verify.wall_ms << ','
      << row.output_verify.cpu_ms << ',' << row.frame_total_process.wall_ms
      << ',' << row.frame_total_process.cpu_ms << ',' << row.forward_rc << ','
      << (row.final_drain ? 1 : 0) << ','
      << (row.worker_exception ? 1 : 0) << ',' << row.worker_signal_ns << ','
      << row.worker_forward_start_ns << ',' << row.worker_forward_end_ns
      << ',' << row.next_prepare_start_ns << ','
      << row.next_prepare_end_ns << ',' << row.actual_overlap_ns << '\n';
}

void writeCyclesHeader(std::ostream &out) {
  out
      << "cycle_index,order_label,mode,iterations_per_case,total_frames,"
         "cycle_wall_ms,cycle_process_cpu_ms,cycle_main_thread_cpu_ms,"
         "cycle_worker_thread_cpu_ms,initial_prepare_wall_ms,"
         "initial_prepare_threadcpu_ms,startup_total_wall_ms,"
         "handshake_wait_total_ms,handoff_delay_total_ms,input_verify_total_ms,"
         "forward_total_ms,thread_start_total_ms,next_prepare_total_ms,"
         "join_total_ms,next_copy_total_ms,output_snapshot_total_ms,"
         "output_verify_total_ms,final_drain_total_wall_ms,"
         "actual_overlap_total_ms,overlap_positive_frames,"
         "input_mismatch_total,output_mismatch_total,"
         "output_nonfinite_total,forward_rc_failures,"
         "worker_exception_failures,input_chain_fnv1a64,"
         "output_chain_fnv1a64,strict_pass\n";
}

void writeCycle(std::ostream &out, const CycleRow &row) {
  out << std::setprecision(9) << row.cycle_index << ',' << row.order_label << ','
      << modeName(row.mode) << ',' << row.iterations << ',' << row.total_frames
      << ',' << row.cycle_process.wall_ms << ','
      << row.cycle_process.cpu_ms << ',' << row.cycle_main_thread.cpu_ms << ','
      << row.worker_thread_cpu_ms << ',' << row.initial_prepare_wall_ms << ','
      << row.initial_prepare_threadcpu_ms << ',' << row.startup_total_wall_ms
      << ',' << row.handshake_wait_total_ms << ','
      << row.handoff_delay_total_ms << ','
      << row.input_verify_total_ms << ',' << row.forward_total_ms
      << ',' << row.thread_start_total_ms << ','
      << row.next_prepare_total_ms << ',' << row.join_total_ms << ','
      << row.next_copy_total_ms << ',' << row.output_snapshot_total_ms << ','
      << row.output_verify_total_ms << ',' << row.final_drain_total_wall_ms
      << ',' << row.actual_overlap_total_ms << ','
      << row.overlap_positive_frames << ',' << row.input_mismatch_total << ','
      << row.output_mismatch_total << ',' << row.output_nonfinite_total << ','
      << row.forward_rc_failures << ',' << row.worker_exception_failures << ','
      << row.input_chain << ',' << row.output_chain << ','
      << (row.strict_pass ? 1 : 0) << '\n';
}

void writeMeta(std::ostream &out, const Args &args, int major, int minor,
               const char *target, const CVI_TENSOR &input,
               const CVI_TENSOR &output) {
  out << "model=" << args.model << '\n';
  out << "library=" << args.library << '\n';
  out << "cases=" << args.cases << '\n';
  out << "iterations_per_case=" << args.iterations << '\n';
  out << "cycle_schedule=serial,overlap,overlap,serial\n";
  out << "frames_per_cycle=" << 8 * args.iterations << '\n';
  out << "model_version=" << major << '.' << minor << '\n';
  out << "model_target=" << (target ? target : "") << '\n';
  out << "input_name=" << (input.name ? input.name : "") << '\n';
  out << "input_format=" << static_cast<int>(input.fmt) << '\n';
  out << "input_shape=" << shapeString(input) << '\n';
  out << "input_count=" << input.count << '\n';
  out << "input_mem_size=" << input.mem_size << '\n';
  out << "input_qscale=" << std::setprecision(9) << input.qscale << '\n';
  out << "input_zero_point=" << input.zero_point << '\n';
  out << "input_pixel_format=" << static_cast<int>(input.pixel_format) << '\n';
  out << "output_name=" << (output.name ? output.name : "") << '\n';
  out << "output_format=" << static_cast<int>(output.fmt) << '\n';
  out << "output_shape=" << shapeString(output) << '\n';
  out << "output_count=" << output.count << '\n';
  out << "output_mem_size=" << output.mem_size << '\n';
  out << "output_qscale=" << std::setprecision(9) << output.qscale << '\n';
  out << "output_zero_point=" << output.zero_point << '\n';
  out << "output_pixel_format=" << static_cast<int>(output.pixel_format)
      << '\n';
  out << "forward_api=CVI_NN_Forward\n";
  out << "async_api_used=0\n";
  out << "single_outstanding_forward=1\n";
  out << "startup_handshake=worker_ready_before_forward\n";
  out << "handoff_block_ms=1.000\n";
  out << "raw_rgb_preloaded=1\n";
  out << "bf16_precomputed_for_timing=0\n";
  out << "golden_generation_outside_timing=1\n";
  out << "input_output_validation_inside_timing=1\n";
  out << "cycle_cpu_clock=CLOCK_PROCESS_CPUTIME_ID\n";
  out << "phase_cpu_clock=CLOCK_THREAD_CPUTIME_ID\n";
  out << "fnv1a64_offset_basis=14695981039346656037\n";
  out << "inject_worker_exception="
      << (args.inject_worker_exception ? 1 : 0) << '\n';
}

void requireFrameClock(const StageTiming &timing, const std::string &phase) {
  require(timing.wall_ms >= 0.0 && timing.cpu_ms >= 0.0,
          phase + " clock unavailable");
}

int run(const Args &args) {
  std::filesystem::create_directories(args.out_dir);
  const std::filesystem::path out_dir(args.out_dir);
  std::filesystem::create_directories(out_dir / "goldens");

  std::ofstream meta(out_dir / "probe-meta.txt", std::ios::trunc);
  std::ofstream frames_csv(out_dir / "frames.csv", std::ios::trunc);
  std::ofstream cycles_csv(out_dir / "cycles.csv", std::ios::trunc);
  if (!meta || !frames_csv || !cycles_csv) {
    throw std::runtime_error("cannot create output CSV files");
  }

  void *library = dlopen(args.library.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (library == nullptr) {
    throw std::runtime_error(std::string("dlopen failed: ") + dlerror());
  }
  const Api api = resolveApi(library);

  CVI_MODEL_HANDLE model = nullptr;
  const CVI_RC register_rc = api.RegisterModel(args.model.c_str(), &model);
  if (register_rc != 0 || model == nullptr) {
    dlclose(library);
    throw std::runtime_error("CVI_NN_RegisterModel failed rc=" +
                             std::to_string(register_rc));
  }

  try {
    int major = 0;
    int minor = 0;
    api.GetModelVersion(model, &major, &minor);
    const char *target = api.GetModelTarget(model);

    CVI_TENSOR *inputs = nullptr;
    CVI_TENSOR *outputs = nullptr;
    int32_t input_num = 0;
    int32_t output_num = 0;
    const CVI_RC tensor_rc = api.GetInputOutputTensors(
        model, &inputs, &input_num, &outputs, &output_num);
    require(tensor_rc == 0 && inputs != nullptr && outputs != nullptr,
            "CVI_NN_GetInputOutputTensors failed");
    require(input_num == 1 && output_num == 1,
            "probe requires exactly one input and one output");

    const CVI_TENSOR &input = inputs[0];
    const CVI_TENSOR &output = outputs[0];
    require(input.fmt == CVI_FMT_BF16, "input is not BF16");
    require(input.count == kInputCount, "input count is not 921600");
    require(input.mem_size == kInputBytes, "input mem_size is not 1843200");
    require(input.shape.dim_size == 4 && input.shape.dim[0] == 1 &&
                input.shape.dim[1] == 3 && input.shape.dim[2] == kHeight &&
                input.shape.dim[3] == kWidth,
            "input shape is not 1x3x480x640");
    require(output.fmt == CVI_FMT_FP32, "output is not FP32");
    require(output.count == kOutputCount, "output count is not 132300");
    require(output.mem_size == kOutputBytes,
            "output mem_size is not 529200");

    auto *sdk_input = static_cast<std::uint16_t *>(api.TensorPtr(&inputs[0]));
    auto *sdk_output = static_cast<float *>(api.TensorPtr(&outputs[0]));
    require(sdk_input != nullptr, "SDK input pointer is null");
    require(sdk_output != nullptr, "SDK output pointer is null");

    writeMeta(meta, args, major, minor, target, input, output);
    meta.flush();
    writeFramesHeader(frames_csv);
    writeCyclesHeader(cycles_csv);

    const std::vector<CaseSeed> seeds = readCases(args.cases);
    std::vector<CaseData> cases;
    cases.reserve(seeds.size());
    for (const CaseSeed &seed : seeds) {
      CaseData item;
      item.id = seed.id;
      item.rgb = readFile(seed.path);
      require(item.rgb.size() == kInputCount,
              item.id + " RGB byte count is not 921600");
      const drone_sim::research::ArmorImage image{
          item.rgb.data(), kWidth, kHeight};
      item.box =
          drone_sim::research::armorLetterbox(image, kWidth, kHeight);
      require(item.box.valid && item.box.input_width == kWidth &&
                  item.box.input_height == kHeight,
              item.id + " letterbox geometry is invalid");
      item.golden_input.resize(kInputCount);
      item.golden_output.resize(kOutputCount);
      prepareDirect(item, item.golden_input.data(), item.golden_input.size());
      writeFile((out_dir / "goldens" / (item.id + ".input.bf16")).string(),
                item.golden_input.data(), kInputBytes);

      std::memcpy(sdk_input, item.golden_input.data(), kInputBytes);
      const CVI_RC golden_rc =
          api.Forward(model, inputs, input_num, outputs, output_num);
      require(golden_rc == 0,
              item.id + " golden Forward failed rc=" +
                  std::to_string(golden_rc));
      std::memcpy(item.golden_output.data(), sdk_output, kOutputBytes);
      writeFile((out_dir / "goldens" / (item.id + ".output.f32")).string(),
                item.golden_output.data(), kOutputBytes);
      cases.push_back(std::move(item));
    }

    std::vector<std::uint16_t> private_next(kInputCount);
    std::vector<float> output_snapshot(kOutputCount);
    const std::array<std::pair<char, Mode>, 4> schedule{{
        {'A', Mode::kSerial},
        {'B', Mode::kOverlap},
        {'B', Mode::kOverlap},
        {'A', Mode::kSerial},
    }};

    for (std::size_t cycle_index = 0; cycle_index < schedule.size();
         ++cycle_index) {
      const char order_label = schedule[cycle_index].first;
      const Mode mode = schedule[cycle_index].second;
      const int total_frames = static_cast<int>(cases.size() * args.iterations);
      const StageClock cycle_begin =
          sampleStage(CLOCK_PROCESS_CPUTIME_ID);
      const StageClock cycle_main_begin =
          sampleStage(CLOCK_THREAD_CPUTIME_ID);

      CycleRow cycle;
      cycle.cycle_index = static_cast<int>(cycle_index);
      cycle.order_label = order_label;
      cycle.mode = mode;
      cycle.iterations = args.iterations;
      cycle.total_frames = total_frames;
      cycle.input_chain = kFnvOffset;
      cycle.output_chain = kFnvOffset;

      const CaseData &first_case = cases[0];
      {
        const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
        prepareDirect(first_case, sdk_input, input.count);
        const StageTiming timing =
            elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                    "initial prepare");
        requireFrameClock(timing, "initial prepare");
        cycle.initial_prepare_wall_ms = timing.wall_ms;
        cycle.initial_prepare_threadcpu_ms = timing.cpu_ms;
      }

      for (int frame_index = 0; frame_index < total_frames; ++frame_index) {
        const std::size_t case_index =
            static_cast<std::size_t>(frame_index) % cases.size();
        const bool has_next = frame_index + 1 < total_frames;
        const std::size_t next_index =
            has_next ? (case_index + 1) % cases.size() : case_index;
        const CaseData &current = cases[case_index];
        const CaseData *next = has_next ? &cases[next_index] : nullptr;
        require(!has_next || case_index != next_index,
                "next case is not different");

        FrameRow row;
        row.cycle_index = cycle.cycle_index;
        row.order_label = order_label;
        row.mode = mode;
        row.frame_index = frame_index;
        row.repeat_index = frame_index / static_cast<int>(cases.size());
        row.case_id = current.id;
        row.next_case_id = next != nullptr ? next->id : "";
        row.iterations = args.iterations;
        row.final_drain = !has_next;

        const StageClock frame_begin =
            sampleStage(CLOCK_PROCESS_CPUTIME_ID);

        {
          const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
          row.input_mismatch =
              compareAndHash(sdk_input, current.golden_input.data(),
                             kInputBytes, &row.input_hash);
          row.input_verify =
              elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                      "input verify");
        }
        requireFrameClock(row.input_verify, "input verify");
        cycle.input_verify_total_ms += row.input_verify.wall_ms;
        if (frame_index == 0) {
          cycle.startup_total_wall_ms =
              cycle.initial_prepare_wall_ms + row.input_verify.wall_ms;
        }
        cycle.input_chain = fnv1a64(cycle.input_chain, sdk_input, kInputBytes);

        if (mode == Mode::kSerial) {
          const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
          row.forward_rc =
              api.Forward(model, inputs, input_num, outputs, output_num);
          row.forward =
              elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                      "serial Forward");
          requireFrameClock(row.forward, "serial Forward");
          cycle.forward_total_ms += row.forward.wall_ms;
        } else {
          ForwardJob job;
          job.api = &api;
          job.model = model;
          job.inputs = inputs;
          job.outputs = outputs;
          job.input_num = input_num;
          job.output_num = output_num;
          job.inject_exception = args.inject_worker_exception;

          const StageClock start_begin =
              sampleStage(CLOCK_THREAD_CPUTIME_ID);
          std::thread worker(runForwardJob, &job);
          JoinGuard joiner(worker);
          row.thread_start =
              elapsed(start_begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                      "thread start");
          requireFrameClock(row.thread_start, "thread start");

          {
            const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
            {
              std::unique_lock<std::mutex> lock(job.startup_mutex);
              job.startup_cv.wait(lock, [&job] { return job.startup_ready; });
            }
            row.handshake_wait =
                elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                        "worker startup handshake");
          }
          requireFrameClock(row.handshake_wait, "worker startup handshake");
          cycle.handshake_wait_total_ms += row.handshake_wait.wall_ms;

          {
            const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            row.handoff_delay =
                elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                        "fixed handoff delay");
          }
          requireFrameClock(row.handoff_delay, "fixed handoff delay");
          cycle.handoff_delay_total_ms += row.handoff_delay.wall_ms;

          if (next != nullptr) {
            const StageClock prepare_begin =
                sampleStage(CLOCK_THREAD_CPUTIME_ID);
            row.next_prepare_start_ns = prepare_begin.wall_ns;
            preparePrivate(*next, private_next);
            const StageClock prepare_end =
                sampleStage(CLOCK_THREAD_CPUTIME_ID);
            row.next_prepare_end_ns = prepare_end.wall_ns;
            row.next_prepare =
                elapsed(prepare_begin, prepare_end, "overlap next prepare");
            requireFrameClock(row.next_prepare, "overlap next prepare");
          }

          const StageClock join_begin =
              sampleStage(CLOCK_THREAD_CPUTIME_ID);
          joiner.join();
          row.join =
              elapsed(join_begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                      "Forward join");
          requireFrameClock(row.join, "Forward join");

          if (job.exception != nullptr) {
            row.worker_exception = true;
            std::rethrow_exception(job.exception);
          }
          row.forward_rc = job.rc;
          row.forward = job.forward;
          row.worker_signal_ns = job.startup_signal_ns;
          row.worker_forward_start_ns = job.forward_start_ns;
          row.worker_forward_end_ns = job.forward_end_ns;
          if (next != nullptr && row.worker_forward_end_ns > 0 &&
              row.next_prepare_end_ns > 0) {
            const std::uint64_t overlap_begin =
                std::max(row.worker_forward_start_ns,
                         row.next_prepare_start_ns);
            const std::uint64_t overlap_end =
                std::min(row.worker_forward_end_ns,
                         row.next_prepare_end_ns);
            if (overlap_end > overlap_begin) {
              row.actual_overlap_ns = overlap_end - overlap_begin;
              cycle.actual_overlap_total_ms +=
                  static_cast<double>(row.actual_overlap_ns) / 1000000.0;
              ++cycle.overlap_positive_frames;
            }
          }
          requireFrameClock(row.forward, "worker Forward");
          cycle.forward_total_ms += row.forward.wall_ms;
          cycle.worker_thread_cpu_ms += row.forward.cpu_ms;
          cycle.thread_start_total_ms += row.thread_start.wall_ms;
          cycle.next_prepare_total_ms += row.next_prepare.wall_ms;
          cycle.join_total_ms += row.join.wall_ms;
        }

        require(row.forward_rc == 0,
                current.id + " CVI_NN_Forward failed rc=" +
                    std::to_string(row.forward_rc));

        {
          const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
          std::memcpy(output_snapshot.data(), sdk_output, kOutputBytes);
          row.output_snapshot =
              elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                      "output snapshot");
        }
        requireFrameClock(row.output_snapshot, "output snapshot");

        {
          const StageClock begin = sampleStage(CLOCK_THREAD_CPUTIME_ID);
          row.output_mismatch =
              compareAndHash(output_snapshot.data(),
                             current.golden_output.data(), kOutputBytes,
                             &row.output_hash);
          row.output_nonfinite = nonfiniteCount(output_snapshot);
          row.output_verify =
              elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                      "output verify");
        }
        requireFrameClock(row.output_verify, "output verify");
        cycle.output_chain =
            fnv1a64(cycle.output_chain, output_snapshot.data(), kOutputBytes);

        if (!has_next) {
          cycle.final_drain_total_wall_ms =
              row.output_snapshot.wall_ms + row.output_verify.wall_ms;
          if (mode == Mode::kOverlap) {
            cycle.final_drain_total_wall_ms += row.join.wall_ms;
          }
        }

        if (next != nullptr) {
          if (mode == Mode::kSerial) {
            const StageClock begin =
                sampleStage(CLOCK_THREAD_CPUTIME_ID);
            prepareDirect(*next, sdk_input, input.count);
            row.next_prepare =
                elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                        "serial next prepare");
            requireFrameClock(row.next_prepare, "serial next prepare");
            cycle.next_prepare_total_ms += row.next_prepare.wall_ms;
          } else {
            const StageClock begin =
                sampleStage(CLOCK_THREAD_CPUTIME_ID);
            require(input.mem_size == kInputBytes,
                    "SDK input copy range is invalid");
            std::memcpy(sdk_input, private_next.data(), kInputBytes);
            row.next_copy =
                elapsed(begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                        "overlap next copy");
            requireFrameClock(row.next_copy, "overlap next copy");
            cycle.next_copy_total_ms += row.next_copy.wall_ms;
          }
        }

        row.frame_total_process =
            elapsed(frame_begin, sampleStage(CLOCK_PROCESS_CPUTIME_ID),
                    "frame total");
        requireFrameClock(row.frame_total_process, "frame total");

        cycle.input_mismatch_total += row.input_mismatch;
        cycle.output_mismatch_total += row.output_mismatch;
        cycle.output_nonfinite_total += row.output_nonfinite;
        cycle.forward_rc_failures += row.forward_rc != 0;
        cycle.worker_exception_failures += row.worker_exception;
        cycle.output_snapshot_total_ms += row.output_snapshot.wall_ms;
        cycle.output_verify_total_ms += row.output_verify.wall_ms;

        writeFrame(frames_csv, row);
      }

      cycle.cycle_process =
          elapsed(cycle_begin, sampleStage(CLOCK_PROCESS_CPUTIME_ID),
                  "cycle process");
      cycle.cycle_main_thread =
          elapsed(cycle_main_begin, sampleStage(CLOCK_THREAD_CPUTIME_ID),
                  "cycle main thread");
      requireFrameClock(cycle.cycle_process, "cycle process");
      requireFrameClock(cycle.cycle_main_thread, "cycle main thread");
      cycle.strict_pass =
          cycle.input_mismatch_total == 0 &&
          cycle.output_mismatch_total == 0 &&
          cycle.output_nonfinite_total == 0 &&
          cycle.forward_rc_failures == 0 &&
          cycle.worker_exception_failures == 0;
      writeCycle(cycles_csv, cycle);
      frames_csv.flush();
      cycles_csv.flush();

      std::cout << "cycle_complete=" << cycle.cycle_index
                << " order=" << order_label << " mode=" << modeName(mode)
                << " frames=" << total_frames
                << " wall_ms=" << cycle.cycle_process.wall_ms
                << " process_cpu_ms=" << cycle.cycle_process.cpu_ms << '\n';
    }

    const CVI_RC cleanup_rc = api.CleanupModel(model);
    model = nullptr;
    dlclose(library);
    std::cout << "cleanup_rc=" << cleanup_rc << '\n';
    return cleanup_rc == 0 ? 0 : 3;
  } catch (...) {
    if (model != nullptr) api.CleanupModel(model);
    dlclose(library);
    throw;
  }
}

}  // namespace

int main(int argc, char **argv) {
  try {
    return run(parseArgs(argc, argv));
  } catch (const std::exception &error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return 2;
  } catch (...) {
    std::cerr << "ERROR: unknown failure\n";
    return 2;
  }
}
