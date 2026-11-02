# NPU 运行时 RAII 库与逐帧检测

`RuntimeModel` 通过 `dlopen` 加载 `libcviruntime.so`，注册一个 cvimodel，并持有库句柄、模型句柄
与输入/输出张量引用；构造期校验装甲模型的输入/输出契约，析构时先清理模型再关闭库句柄。

`NpuArmorDetector` 在 `RuntimeModel` 之上提供逐帧接口：构造时注册一次并判定输入 dtype，每帧完成
letterbox 预处理、前向、输出拷贝与 `decodeArmorV8` 解码。

## 组成

| 文件 | 作用 |
| --- | --- |
| `npu_runtime.hpp` / `npu_runtime.cpp` | `RuntimeModel`：拥有 `dlopen` 句柄、模型句柄与输入/输出张量引用 |
| `npu_armor_detector.hpp` / `npu_armor_detector.cpp` | `NpuArmorDetector`：逐帧预处理、前向、输出拷贝与解码 |
| `mock_cviruntime.cpp` | 宿主测试用伪 `libcviruntime.so`，按真实 `cviruntime.h` ABI 导出 `CVI_NN_*` |
| `test_npu_runtime.cpp` | 覆盖构造、前向、析构顺序与各失败路径的宿主测试 |
| `test_npu_armor_detector.cpp` | 覆盖三种输入 dtype、多帧复用、输入平面、参数拒绝与前向失败的宿主测试 |
| `npu_runtime.cmake` | 独立构建片段：`npu_runtime`、`npu_armor_detector` 静态库与宿主 mock 测试 |
| `tests/npu_runtime/CMakeLists.txt` | 宿主 mock 测试的正式构建入口 |

## RuntimeModel 合同

单输入单输出；张量数不是 1 时构造失败，避免把未初始化的额外输入送进 SDK。

输入契约：1x3x480x640，元素数与字节数与 dtype 一致；uint8 输入额外核对张量名 `images_raw`、
qscale 1、zero_point 0、像素格式 `rgb-planar`。输出契约：fp32 的 1x21x6300x1，元素数 132300、
字节数 529200。构造失败抛出 `std::runtime_error`；抛出前先 `CVI_NN_CleanupModel`（含注册失败时
SDK 给出的部分句柄）再 `dlclose`。析构 `noexcept`，清理错误不传播。对象不可拷贝、不可移动。

`registerMs()` 只覆盖 `CVI_NN_RegisterModel`；`rssBeforeRegisterKb()` 取符号解析之后、注册之前的
VmRSS。公共头不包含板端 SDK 头，张量元数据为普通类型快照，SDK 返回的字符串已拷贝。

## NpuArmorDetector 合同

一个实例绑定一个 cvimodel，构造时注册一次，多帧不重新注册；输入 dtype（uint8/bf16/fp32）按模型
元数据判定一次，之后每帧用 `writeArmorInputRgbU8To` / `writeArmorInputRgbBf16To` /
`writeArmorInputRgbFloatTo` 把 letterbox 结果直接写进运行时输入张量，前向完成后把输出张量拷进
实例私有缓冲，再交给 `decodeArmorV8` 还原装甲板。公共头只依赖 `npu_armor_decode.hpp` 与标准库，
不含 SDK 头、Eigen 或 OpenCV。解码输出装甲板的颜色、类别、得分与原图关键点，不做 PnP、点序重排
或时戳；`detect` 写输入、读输出，同一实例上的调用须在同一线程串行执行。

`NpuArmorFrameResult::stage_ms` 顺序为 preprocess、forward、output_copy、decode，单位 ms，未执行
的阶段为 -1。图像为空、宽高非正、`rgb_bytes` 不等于 `width * height * 3`、`features`/`candidates`
不是 21/6300、`tensor_length` 不是 0 或 132300、阈值非有限或落在 [0,1] 之外、`my_color` 不是
`kRed`/`kBlue`/`kBoth` 时，`detect` 返回 `decoded.ok=false`、`decoded.error` 非空、`stage_ms` 全为
-1，且不读取张量、不执行前向。张量指针为空、前向返回非零或输入写出失败抛出 `std::runtime_error`，
调用方可捕获后决定继续下一帧；解码结果原样返回，空检测是合法结果。

## 宿主 mock 场景

`mock_cviruntime.cpp` 按 `model_path`（场景名）决定张量元数据与 `CVI_NN_Forward` 行为，并把
`register:`、`get_tensors`、`forward`、`cleanup:`、`unload` 等调用追加写入 `NPU_RUNTIME_MOCK_TRACE`
指定的 trace 文件，供测试校验生命周期。

| 场景 | 输入张量 | `CVI_NN_Forward` |
| --- | --- | --- |
| `detector-u8` / `detector-bf16` / `detector-fp32` | 合法 1x3x480x640，对应 dtype | 逐元素复算传入的 RGB 平面（u8 原始值、bf16 取 `float(v)/255` 的高 16 位、fp32 为 `v/255`），再写入固定的两个候选输出 |
| `detector-forward-fail` | 同上 | 校验输入后返回非零，覆盖前向失败路径 |
| `tensor-file:<绝对路径>` | 合法 uint8 输入契约，不校验像素内容 | 把文件读入输出张量缓冲 |

`tensor-file:` 供完整链路（预处理 + 前向 + 解码 + PnP）使用：文件为行主序 little-endian float32 的
21x6300 张量，长度须恰好 529200 字节，布局与 `decodeArmorV8` 一致（第 f 特征第 i 候选位于
`data[f * 6300 + i]`）。该场景仍按真实 ABI 核对张量句柄与数量，并照常接收预处理写出的输入，只是
不校验其内容；文件不存在、长度不足或末尾有多余字节时 `CVI_NN_Forward` 返回非零，
`RuntimeModel::forward()` 抛出 `std::runtime_error`。该模型路径只由宿主伪库识别。

## 构建

宿主 mock 测试的正式入口是 `simulation/research/tests/npu_runtime`，它只 include
`simulation/research/npu_runtime.cmake`，该片段注册 `test_npu_runtime`、`test_npu_armor_decode` 与
`test_npu_armor_detector` 三个测试。`NPU_RUNTIME_SDK_INCLUDE_DIR` 指向含 `cviruntime.h` 的目录，
默认取本仓库 `build/npu-handoff/tpumlir/include`。pwsh 7 中用参数数组传 `wsl.exe`，`--cd` 指向
仓库的 Linux 路径，路径含空格也不会被拆分：

```powershell
$ErrorActionPreference = 'Stop'
$wsl = @('-d','Ubuntu-22.04','--cd','/mnt/d/Robomaster code/drone','--exec')
& wsl.exe @wsl cmake -S simulation/research/tests/npu_runtime -B work/npu-runtime-host -G Ninja -DCMAKE_CXX_COMPILER=/usr/bin/g++
if ($LASTEXITCODE -ne 0) { throw "cmake configure failed: $LASTEXITCODE" }
& wsl.exe @wsl cmake --build work/npu-runtime-host --parallel 4
if ($LASTEXITCODE -ne 0) { throw "cmake build failed: $LASTEXITCODE" }
& wsl.exe @wsl ctest --test-dir work/npu-runtime-host --output-on-failure
if ($LASTEXITCODE -ne 0) { throw "ctest failed: $LASTEXITCODE" }
```

该片段不被 `simulation/research/CMakeLists.txt` 引用，纯定位构建不依赖板端 SDK。

板端 runner 交叉编译：

```powershell
$ErrorActionPreference = 'Stop'
python scripts/build_npu_runner.py --output-dir work/npu-runtime-20261025/riscv-runner
if ($LASTEXITCODE -ne 0) { throw "build_npu_runner failed: $LASTEXITCODE" }
```

转换脚本默认 variant 为 FP32 输入的 BF16。运行时由 `NpuVisionConfig.model_path` 显式选择模型。
需要 native BF16 输入并启用层调度策略 1 时，使用独立 work 目录：

```powershell
$ErrorActionPreference = 'Stop'
python scripts/convert_npu_armor.py --variants bf16in --shape-secs-search-strategy 1 `
  --work-dir work/npu-converter-strategy1
if ($LASTEXITCODE -ne 0) { throw "convert_npu_armor failed: $LASTEXITCODE" }
```

输出、中间文件、`conversion-report.json` 和 `conversion-status.json` 位于
`work/npu-converter-strategy1/strategy1`。`conversion-status.json` 记录当前运行状态；失败时保存已执行
步骤、`failed_step` 和错误信息。其中的 `run_id`、`report_path` 与最终报告关联；完整成功步骤的 argv
和退出码在报告中记录。报告还记录实际工具版本与入口 SHA 以及源文件和生成模型 SHA。

逐帧检测适配器只包含 `npu_runtime.hpp` 与 `npu_armor_decode.hpp`，交叉编译不需要 SDK 头，可直接
用 `config/toolchain.json` 中的 musl 工具链产出 RISC-V 目标文件：

```powershell
$ErrorActionPreference = 'Stop'
$wsl = @('-d','Ubuntu-22.04','--cd','/mnt/d/Robomaster code/drone','--exec')
New-Item -ItemType Directory -Force -Path 'work/npu-armor-detector' | Out-Null
$cxx = '/home/devcontainers/.local/share/drone-lab-toolchain/gcc/riscv64-linux-musl-x86_64/bin/riscv64-unknown-linux-musl-g++'
& wsl.exe @wsl $cxx -std=c++17 -O2 -Wall -Wextra -Wpedantic -c simulation/research/npu_armor_detector.cpp -I simulation/research -o work/npu-armor-detector/npu_armor_detector.riscv64.o
if ($LASTEXITCODE -ne 0) { throw "cross compile failed: $LASTEXITCODE" }
```

## 运行

`RuntimeModel` 的库路径默认 `libcviruntime.so`，测试传入伪库路径。模型加载（dlopen、符号解析、
注册、张量获取、契约校验）与前向失败抛出 `std::runtime_error`，由 runner 的 `main` 捕获后打印
`error: ...` 并返回 1；`CVI_NN_CleanupModel` 返回错误不传播。`NpuArmorDetector` 的构造失败与前向
失败同样抛出 `std::runtime_error`。
