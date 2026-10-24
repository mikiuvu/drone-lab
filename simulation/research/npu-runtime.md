# NPU 运行时 RAII 库

`RuntimeModel` 通过 `dlopen` 加载 `libcviruntime.so`，注册一个 cvimodel，并持有库句柄、模型句柄
与输入/输出张量引用；构造期校验装甲模型的输入/输出契约，析构时先清理模型再关闭库句柄。

## 组成

| 文件 | 作用 |
| --- | --- |
| `npu_runtime.hpp` / `npu_runtime.cpp` | `RuntimeModel`：拥有 `dlopen` 句柄、模型句柄与输入/输出张量引用 |
| `mock_cviruntime.cpp` | 宿主测试用伪 `libcviruntime.so`，按真实 `cviruntime.h` ABI 导出 `CVI_NN_*` |
| `test_npu_runtime.cpp` | 覆盖构造、前向、析构顺序与各失败路径的宿主测试 |
| `npu_runtime.cmake` | 独立构建片段：`npu_runtime` 静态库与宿主 mock 测试 |
| `tests/npu_runtime/CMakeLists.txt` | 宿主 mock 测试的正式构建入口 |

## 合同

单输入单输出；张量数不是 1 时构造失败，避免把未初始化的额外输入送进 SDK。

输入契约：1x3x480x640，元素数与字节数与 dtype 一致；uint8 输入额外核对张量名 `images_raw`、
qscale 1、zero_point 0、像素格式 `rgb-planar`。输出契约：fp32 的 1x21x6300x1，元素数 132300、
字节数 529200。构造失败抛出 `std::runtime_error`；抛出前先 `CVI_NN_CleanupModel`（含注册失败时
SDK 给出的部分句柄）再 `dlclose`。析构 `noexcept`，清理错误不传播。对象不可拷贝、不可移动。

`registerMs()` 只覆盖 `CVI_NN_RegisterModel`；`rssBeforeRegisterKb()` 取符号解析之后、注册之前的
VmRSS。公共头不包含板端 SDK 头，张量元数据为普通类型快照，SDK 返回的字符串已拷贝。

## 构建

宿主 mock 测试的正式入口是 `simulation/research/tests/npu_runtime`，它只 include
`simulation/research/npu_runtime.cmake`。`NPU_RUNTIME_SDK_INCLUDE_DIR` 指向含 `cviruntime.h`
的目录，默认取本仓库 `build/npu-handoff/tpumlir/include`。pwsh 7 中用参数数组传 `wsl.exe`，
`--cd` 指向仓库的 Linux 路径，路径含空格也不会被拆分：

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

## 运行

`RuntimeModel` 的库路径默认 `libcviruntime.so`，测试传入伪库路径。模型加载（dlopen、符号解析、
注册、张量获取、契约校验）与前向失败抛出 `std::runtime_error`，由 runner 的 `main` 捕获后打印
`error: ...` 并返回 1；`CVI_NN_CleanupModel` 返回错误不传播。
