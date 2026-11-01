# LicheeRV Nano 装甲视觉链路：BF16 优化与混合 INT8 实验

实验区间：2026-11-01 至 2026-11-02。报告日期：2026-11-02。

正式可视化报告见 [report.html](report.html)。

该实验模型的目标芯片为 CV181x。模型采用 INT8 量化模式，保留 BF16 输入与 FP32 输出；量化表列出 29 条 BF16 pattern，另有独立的输出 cast 行。pattern 对应的实际算子以 qtable 为准，不据此推断其全部位于检测头或输出。该模型不替代生产默认模型；运行时应将它放在明确的 experimental 配置中，并保留现有 BF16 baseline 作为回退选项。

本文记录截至 2026-11-02 的数据拆分、校准、转换、主机离线差异和复现入口。板端时延与吞吐由独立配对测试记录。

## 板端固定帧回放（24 Hz 同输入）

混合 INT8 对比批次位于 `work/npu-aim-fps-20261101/phase3/runs/full-24hz-v2-r2`。回放请求提交调度固定 24 Hz，每组运行 20 s、共 3 次，按 `a,b,c`、`c,a,b`、`b,c,a` 交错执行；测量前每案单独运行 5 s warmup。完成请求/s 为 `vision_pipeline.completed / elapsed_s`；回放循环复用 7 张固定 PPM 帧，不代表新增相机画面率。

| 变体 | completed / polled（3 次） | 完成请求/s（回放 FPS） | frame compute mean / p95 | frame age mean / p95 | 进程 CPU | peak RSS | 温度最高 |
|---|---|---|---:|---:|---:|---:|---:|
| BF16 baseline | 154/153、154/153、154/153 | 7.70 | 129.75–129.80 / 130.52–130.72 ms | 155.95–156.21 / 170–180 ms | 19.27–19.47% | 55,516–55,620 KiB | 64.37–66.82 °C |
| v2 INT8、零拷贝、scalar 预处理 | 429/429、429/429、429/429 | 21.45 | 46.51 / 47.80–47.82 ms | 71.91–72.35 / 90 ms | 40.77–40.95% | 54,820–54,988 KiB | 64.72–66.12 °C |
| v2 INT8、零拷贝、C906 RVV0.7 预处理 | 478/477、479/478、478/477 | 23.90–23.95 | 35.93–36.05 / 35.86–35.94 ms | 40.36–40.50 / 40 ms | 22.04–22.30% | 54,952–55,108 KiB | 65.42–66.47 °C |

`completed` 是 worker 完成的视觉结果数，`polled` 是主循环取用的结果数；两者差额表示进程结束时尚未被主循环取回的结果数，不据此宣称运行期间的 in-flight 状态。`pending_replaced` 表示待处理请求被新请求替换。九次运行的 `errors`、`failed` 和 early stop 均为 0。CPU 为测试进程占用，不是整板总负载；RSS 为单进程峰值。温度取执行期间 `thermal_zone0` 的最大值。

各阶段为三次运行均值范围，单位 ms：

| 阶段 | BF16 baseline | v2 scalar | v2 RVV0.7 |
|---|---:|---:|---:|
| 输入预处理 | 13.56–13.59 | 13.58–13.60 | 3.32–3.37 |
| NPU forward | 111.95–111.96 | 29.70–29.71 | 29.62–29.63 |
| 输出复制 | 0.533–0.537 | 0 | 0 |
| 输出解码 | 1.44–1.47 | 1.40–1.42 | 1.33–1.35 |
| PnP | 2.18–2.25 | 1.75–1.77 | 1.57–1.66 |
| 世界投影 | 0.0128–0.0136 | 0.0132–0.0142 | 0.0126–0.0127 |
| frame compute | 129.75–129.80 | 46.51 | 35.93–36.05 |

| 变体 | detected results | decoded candidates | PnP valid | pending_replaced（待处理请求被新请求替换） |
|---|---:|---:|---:|---:|
| BF16 baseline | 153 / 153 / 153 | 439 / 438 / 438 | 153 / 153 / 153 | 325 / 325 / 325 |
| v2 scalar | 429 / 429 / 429 | 1226 / 1226 / 1224 | 429 / 429 / 429 | 50 / 50 / 50 |
| v2 RVV0.7 | 477 / 478 / 477 | 1363 / 1365 / 1363 | 477 / 478 / 477 | 2 / 1 / 2 |

同口径完成请求/s 从 BF16 baseline 的 7.70 提升到 RVV 的 23.90–23.95，约 3.1 倍。v2 scalar 到 RVV 保持模型和零拷贝实现不变，吞吐提升约 1.11 倍；BF16 到 v2 scalar 同时改变了模型和输出复制方案，不能把这段差值单独归因于模型。纯 forward 的 3.78 倍不用于表述整条视觉链路的提升。

scalar 的进程 CPU 约 40.9%，高于 baseline 的约 19.4%，但同期完成请求/s 从约 7.70 增至 21.45；该数值不表示单帧 CPU 成本变差。RVV 在约 3 倍完成请求吞吐下保持约 22.1% 的进程 CPU。

每次 20 s 测量是独立进程，5 s warmup 也是独立进程，因此 20 s 内的冷启动样本仍计入统计。初始化尖峰可能使 p95 反而低于 mean，例如 RVV 的 frame compute。`frame_compute` 是视觉处理线程的服务时间；`frame_age` 是从回放请求时标到主循环 poll 取回结果的帧龄，包含待处理等待和 poll 时序。回放提交 `VisionRequest` 时赋当前仿真时标，`verify_metadata=false`，原视频 PTS 与当前 poses 未同步；相机未连接，采集与传感器 I/O 时延未测，因此这些数值不是相机曝光到结果的端到端延迟。PnP 使用参考标定，只用于计算成本与相对比较，不是物理精度结论。测试循环使用 7 张固定 PPM 帧，不是摄像头实拍。完整逐次指标见 [phase3-board-24hz-v2-r2-summary.json](results/phase3-board-24hz-v2-r2-summary.json)，运行命令、远端文件哈希与退出码见 [phase3-board-24hz-v2-r2-receipt.json](results/phase3-board-24hz-v2-r2-receipt.json)。

### 原 BF16 模型 + 零拷贝 + C906 RVV

控制组保持原 BF16 模型 `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88`，只采用 zero-copy 输出和 C906 RVV 预处理。24 Hz、20 s、3 次运行均完成并 poll 167 帧，各自提交 480 帧，完成请求/s 为 8.35，较原 BF16 baseline 的 7.70 约 1.08 倍。frame compute 为 119.36–119.40 ms，forward 为 111.94–111.95 ms，输入预处理为 3.69–3.87 ms，输出复制为 0。

| run | completed / polled | submitted | 完成请求/s（回放 FPS） | frame mean / p95 / max | age mean / p95 | 进程 CPU | peak RSS | 温度最高 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 167 / 167 | 480 | 8.34996 | 119.403 / 119.888 / 216.774 ms | 145.509 / 160 ms | 12.115% | 55,528 KiB | 64.373 °C |
| 2 | 167 / 167 | 480 | 8.34996 | 119.359 / 119.733 / 212.546 ms | 145.090 / 160 ms | 12.029% | 55,168 KiB | 65.421 °C |
| 3 | 167 / 167 | 480 | 8.34996 | 119.397 / 120.190 / 208.685 ms | 145.509 / 170 ms | 12.070% | 55,284 KiB | 65.771 °C |

三次运行的 `errors=0`、`failed=0`、early stop 为 false，PnP 均为 167/167 有效。同模型 generic/RVV 的 7 帧同步对照中，20 个检测、选中目标和 PnP 输出逐帧一致；RVV 预处理均值 3.581 ms，generic 为 12.939 ms，forward 最大绝对差 0.0226 ms。fixture 不输出 forward raw tensor，因此该证据证明固定帧的检测与 PnP 输出一致，不证明原始张量逐值相同。数据见 [phase3-board-24hz-bf16-rvv-summary.json](results/phase3-board-24hz-bf16-rvv-summary.json)、[运行 receipt](results/phase3-board-24hz-bf16-rvv-receipt.json)、[同模型同步对照](results/sync-bf16-generic-vs-rvv-comparison.json)和[同步 receipt](results/sync-bf16-generic-vs-rvv-receipt.json)。

保留原模型语义的优先候选是该 zero-copy + RVV 路径；它仍需要实时相机和整车联调验证。混合 INT8 不默认启用。

### 30 Hz 调度容量

另用最佳模型在 30 Hz 调度下运行 20 s、3 次。三次分别提交 600、600、599 帧，完成并 poll 546、546、545 帧；各次有 53、53、52 帧因待处理请求被新请求替换而未处理，均未处理完全部提交帧。本结果描述处理容量，不能写成“30 Hz 全数处理”。

| run | completed / polled | submitted | 完成请求/s（回放 FPS） | frame mean / p95 / max | age mean / p95 | 进程 CPU | peak RSS | 温度最高 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 546 / 546 | 600 | 27.29986 | 36.385 / 37.204 / 146.397 ms | 56.777 / 70 ms | 24.531% | 55,492 KiB | 65.421 °C |
| 2 | 546 / 546 | 600 | 27.29988 | 36.363 / 37.234 / 136.964 ms | 56.538 / 70 ms | 24.447% | 55,324 KiB | 66.470 °C |
| 3 | 545 / 545 | 599 | 27.24986 | 36.350 / 37.178 / 130.664 ms | 56.532 / 70 ms | 24.463% | 55,276 KiB | 66.820 °C |

该批次的 forward 为 29.659–29.665 ms，输入预处理为 3.558–3.568 ms；`errors=0`、`failed=0`、early stop 为 false。max 包含每个独立进程的冷启动尖峰。约 7.7 到 27.3 完成请求/s 的 3.54 倍吞吐来自 24 Hz baseline 与 30 Hz 容量两批不同输入负载，只描述容量提升，不构成严格同负载 A/B；24 Hz 同输入结论仍为约 3.1 倍。逐次指标见 [phase3-board-30hz-rvv-v2-summary.json](results/phase3-board-30hz-rvv-v2-summary.json)，命令和退出码见 [phase3-board-30hz-rvv-v2-receipt.json](results/phase3-board-30hz-rvv-v2-receipt.json)。

### BF16 与 v2 INT8 同步目标差异

同一同步 runner 在 7 张固定帧上分别加载 BF16 baseline 和 v2 INT8，两个进程退出码均为 0。检测身份集合在 7/7 帧一致，每模型总数均为 20；但选中目标只在 5/7 帧一致，frame 842 和 1100 均从 class 3 改为 class 4，且两帧检测顺序发生变化。两模型各 7/7 次 PnP 有效。

| 同步对照指标 | 结果 |
|---|---:|
| 最大 score 绝对差 | 0.03125 |
| 最大关键点单坐标绝对差 | 4.0 px |
| 最大参考 PnP 输出差，全部帧（含换目标帧，不代表同目标误差） | 0.212392 m |
| 最大参考 PnP 输出差，同选中目标（非实物定位误差） | 0.035833 m |

`max_corner_abs_delta_px` 是匹配关键点 x 或 y 单坐标分量的绝对差，不是欧氏像素误差。两帧目标改变是实际部署风险；七帧来自同一源视频，与校准数据只做到时间隔离，PnP 使用参考标定，因此这些差异不形成物理精度结论。实验模型保持 `precision_pass=false`。完整逐帧检测、score、关键点和 PnP 数据见 [model-pair-sync-v2-comparison.json](results/model-pair-sync-v2-comparison.json)，双模型命令与 hash 见 [model-pair-sync-v2-receipt.json](results/model-pair-sync-v2-receipt.json)。

## 输入与预处理

原始视频为 `build/downloads/npu-models/armor_plates.mp4`，SHA-256 `a1e2f8ba8aeed2843bd5e6b6aa6f75aab7089eb061dc8baf0eee2c904c4e8c1d`，共 1684 帧。

原始 ONNX 为 `build/downloads/npu-models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx`，SHA-256 `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e`。TPU-MLIR 转换参数固定为 `[[1,3,480,640]]`、float32 输入声明：

```powershell
$ErrorActionPreference = 'Stop'
& wsl.exe -d Ubuntu-22.04 --cd '/mnt/d/Robomaster code/drone/work/npu-aim-fps-20261101/int8/recalibrated/build-v2' --exec /home/devcontainers/tpumlir-venv/bin/model_transform `
    --model_name infantry_v8n `
    --model_def '/mnt/d/Robomaster code/drone/build/downloads/npu-models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx' `
    --input_shapes '[[1,3,480,640]]' `
    --input_types float32 `
    --mlir infantry_v8n.mlir
if ($LASTEXITCODE -ne 0) { throw "model_transform failed: $LASTEXITCODE" }
```

生成的 MLIR SHA-256 为 `4410f6f4247eab90ba532eaa1b69de359c609db89c1204daaf74a34f8068c28a`，top-F32 权重 SHA-256 为 `bd6884258ac5e6b403588e2174068e8b2198cc30a1f3eb427736cf4d0a697976`。

校准 NPZ 使用 NCHW、RGB、float32，数值为原始像素 `/255` 后的 `[0,1]`。运行时把该 float32 结果的高 16 位截断为 BF16 后写入 `images`，运行时不向模型提交 float32 输入。图像按比例缩放到 640×480 并居中补齐，BGR 背景值为 124。视频源为 BGR 时需要先转 RGB；已有 NPZ 输入直接包含预处理后的 RGB NCHW 张量。

输入 `images` 在 cvimodel 中为 BF16 `1×3×480×640`，占 1,843,200 B。输出 `graph_output_cast_0_Concat_f32` 为 FP32 `1×21×6300`，占 529,200 B。行 `0:4` 为颜色，`4:13` 为类别，`13:21` 为四个装甲关键点的 x/y。

## 校准与验证拆分

数据选择由 `scripts/npu_armor_datasets.py` 生成，回归测试为 `tests/test_npu_armor_datasets.py`。选择器排除以下 heldout 的完整闭区间 `[frame-60, frame+60]`：

```text
6, 300, 700, 842, 1100, 1400, 1600
```

其中 842 固定用于 timing 回放，其他六帧用于离线对照。1684 帧中有 891 帧可用；选择器按可用帧索引的等宽桶中心确定性选取 64 帧，没有固定源视频 step，因此 manifest 中 `calibration_step` 为 `null`。64 帧均唯一，实际相邻最小间距为 13 帧；与六帧验证集的最小距离为 61，与 timing 帧的最小距离为 67。

完整的 64 帧号、逐 NPZ SHA-256、六个验证 RGB/ONNX 参考文件 SHA-256、排除区间和预处理参数见 [calibration-manifest.json](calibration-manifest.json)。定向测试为 5/5 通过；可读结果见 [test-summary.json](results/test-summary.json)，原始进程日志保留在 [results/raw/test_npu_armor_datasets.log](results/raw/test_npu_armor_datasets.log)。

64 个 NPZ 原始输入已按 `.ai-archive/20261102-002018-18ddd680.json` 归档：64 files、235,946,624 B，校验后已清理本地副本。校准 manifest 保留逐文件 SHA-256；`reproduce-v2.ps1 -Mode All` 可从源视频重新生成。需要恢复时执行：

```powershell
$ErrorActionPreference = 'Stop'
$pwsh = (Get-Command pwsh -ErrorAction Stop).Source
& $pwsh -NoLogo -NoProfile `
    -File 'C:\Users\liu\.codex\tools\ai-archive\Invoke-AiArchive.ps1' `
    -Action restore `
    -Receipt 'D:\Robomaster code\drone\.ai-archive\20261102-002018-18ddd680.json'
$nativeExitCode = $LASTEXITCODE
if ($nativeExitCode -ne 0) { throw "restore failed: $nativeExitCode" }
```

## 校准与量化转换

校准使用 TPU-MLIR `v1.30.2-20260831`、KL、2048 histogram 和 64 个样本：

```powershell
$ErrorActionPreference = 'Stop'
& wsl.exe -d Ubuntu-22.04 --cd '/mnt/d/Robomaster code/drone/work/npu-aim-fps-20261101/int8/recalibrated/build-v2' --exec /home/devcontainers/tpumlir-venv/bin/run_calibration `
    infantry_v8n.mlir `
    --dataset '/mnt/d/Robomaster code/drone/work/npu-aim-fps-20261101/int8/recalibrated/calibration' `
    --input_num 64 `
    --chip cv181x `
    --cali_method kl `
    -o infantry_v8n_cv181x_cali_table
if ($LASTEXITCODE -ne 0) { throw "run_calibration failed: $LASTEXITCODE" }
```

当前校准表 SHA-256 为 `ad86f5856ed73d01c3d6686d7132f1de1ebf0355fcc7324193f5c209a78f90a0`，14347 B。校准表包含生成时间，因此跨次运行按去除 `generated time` 行后的 canonical SHA-256 校验；当前值为 `749f6965960fe347745cbc445c73c414106799f06376c60f56d60ceead83410d`。

BF16 pattern 表见 [int8_bf16io_qtable.txt](config/int8_bf16io_qtable.txt)，SHA-256 为 `ae20dca3cffdfa0dd9855efc12335da596ee24afbe858cabe349fcf64c2b4a3d`。部署命令如下：

```powershell
$ErrorActionPreference = 'Stop'
& wsl.exe -d Ubuntu-22.04 --cd '/mnt/d/Robomaster code/drone/work/npu-aim-fps-20261101/int8/recalibrated/build-v2' --exec /home/devcontainers/tpumlir-venv/bin/model_deploy `
    --mlir infantry_v8n.mlir `
    --chip cv181x `
    --quantize INT8 `
    --calibration_table infantry_v8n_cv181x_cali_table `
    --quantize_table int8_bf16io_qtable.txt `
    --quant_input `
    --model infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel
if ($LASTEXITCODE -ne 0) { throw "model_deploy failed: $LASTEXITCODE" }
```

当前实验模型为 `work/npu-aim-fps-20261101/int8/recalibrated/build-v2/infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel`，大小 3,573,792 B，SHA-256 `01b512b47031c4f73ec1194ab13e10a887b1f53dc6a4a2fd7b63e1b642ebfb47`。`model_tool --chip` 返回 `For cv181x chip ONLY`。

`model_deploy` 真实退出码为 0，但保留一条警告：

```text
Warning: inf in calibration result, check your dataset or model! op name: # mlir:
```

64 个校准 NPZ、量化表、源 MLIR 和校准表均未发现非有限值或零阈值。警告显示 `op name: #` 且 MLIR 字段为空；该 token 与 calitable 的 `#` 头部吻合，但当前安装的 `tpuc-tool` 为 stripped 二进制且没有对应源码，warning 的发出点与触发条件无法可靠定位，token 吻合只是线索。v1 INT8 部署日志也出现相同警告。

## 构建与运行

`NPU_ARMOR_DECODE_C906_RVV07` 默认 `OFF`。选项名中的 `decode` 是库 target 名称，不代表 kernel 执行模型输出解码；RVV kernel 位于 `npu_armor_decode` 库，负责把 RGB HWC 输入转换为 NCHW、查 LUT 并写入 BF16 输入缓冲。

启用后，CMake 将 `-mcpu=c906fdv` 仅应用到 `npu_armor_decode` target，其他 target 不继承这个 CPU 参数。configure 需要真实支持 RVV0.7 intrinsic 的 C906FDV toolchain；仅接受 `-mcpu` 参数但不支持相应 intrinsic 时 configure 直接失败。

| 运行变体 | 构建选项 | BF16 输入预处理路径 |
|---|---|---|
| v2 scalar | `NPU_ARMOR_DECODE_C906_RVV07=OFF` | 标量预处理 |
| v2 C906 RVV0.7 | `NPU_ARMOR_DECODE_C906_RVV07=ON` | 地址与 stride 对齐的未缩放输入走 RVV 预处理；存在 padding、resize 或未对齐时回退标量 |

RVV 路径适用于该函数支持的其他对齐、未缩放输入尺寸，640×480 是当前的主要实测 case。该优化不改变模型前向、输出解码/NMS 或 PnP，也不表示其他视觉算子或所有相机尺寸都使用 RVV。

以下配置沿用 RISC-V 构建 cache 中的编译器、Release、OpenCV 和 NPU SDK 参数，启用 C906 RVV0.7，并构建实际可运行的回放入口：

```powershell
$ErrorActionPreference = 'Stop'
$repo = '/mnt/d/Robomaster code/drone'
& wsl.exe -d Ubuntu-22.04 --cd $repo --exec cmake `
    -S "$repo/simulation/companion" `
    -B "$repo/work/npu-aim-fps-20261101/int8/c906rvv-build" `
    -G 'Unix Makefiles' `
    -DCMAKE_SYSTEM_NAME=Linux `
    -DCMAKE_SYSTEM_PROCESSOR=riscv64 `
    -DCMAKE_CXX_COMPILER=/home/devcontainers/.local/share/drone-lab-toolchain/gcc/riscv64-linux-musl-x86_64/bin/riscv64-unknown-linux-musl-g++ `
    -DCMAKE_BUILD_TYPE=Release `
    -DCOMPANION_BUILD_RUNNER=ON `
    -DCOMPANION_BUILD_TESTS=OFF `
    -DCOMPANION_BUILD_LOAD_TEST=ON `
    -DCOMPANION_WITH_OPENCV=ON `
    -DOpenCV_DIR=/home/devcontainers/.cache/drone-nano-opencv-8475a135c75f `
    -DCMAKE_CXX_FLAGS=-I/home/devcontainers/.cache/drone-nano-opencv-8475a135c75f/headers `
    -DCMAKE_EXE_LINKER_FLAGS=-Wl,-rpath-link,/home/devcontainers/.cache/drone-nano-opencv-8475a135c75f/lib `
    -DCOMPANION_WITH_CVI_NPU=ON `
    -DNPU_RUNTIME_BUILD_TESTS=OFF `
    -DNPU_RUNTIME_SDK_INCLUDE_DIR="$repo/build/npu-handoff/tpumlir/include" `
    -DNPU_ARMOR_DECODE_C906_RVV07=ON
if ($LASTEXITCODE -ne 0) { throw "C906 RVV configure failed: $LASTEXITCODE" }

& wsl.exe -d Ubuntu-22.04 --cd $repo --exec cmake `
    --build "$repo/work/npu-aim-fps-20261101/int8/c906rvv-build" `
    --target algorithm_load_test drone_companion_runner `
    --parallel 4
if ($LASTEXITCODE -ne 0) { throw "C906 RVV executable build failed: $LASTEXITCODE" }
```

`npu_armor_decode` 本身只是静态库，单独构建或部署该库不能运行完整视觉链路。`algorithm_load_test` 用于参考帧回放和指标采集，`drone_companion_runner` 用于接入相机、导航和控制链路的实际运行。

`algorithm_load_test` 的 NPU 回放入口如下，参数名称与程序解析一致：

```text
algorithm_load_test
  --vision-backend npu
  --npu-config <NpuVisionConfig JSON>
  --frames-dir <reference PPM frames>
  --frames-preload 1
  --terrain <terrain.sah.rmtmap>
  --poses <poses.json>
  --mode paced
  --camera-hz 24
  --tof-hz 15
  --seconds 20
  --output <result.json>
```

`--npu-config` 可直接使用 `NpuVisionConfig` 对象，也可使用包有 `npu` 或 `companion.vision.npu` 的 JSON。实验模型在现有实际相机配置的 `companion.vision.npu` 对象中替换：

```json
{
  "model_path": "work/npu-aim-fps-20261101/int8/recalibrated/build-v2/infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel",
  "library_path": "libcviruntime.so"
}
```

其余 `NpuVisionConfig` 字段必须保留实际配置值，包括 `width`、`height`、`fx_px`、`fy_px`、`cx_px`、`cy_px`、`distortion`、装甲板物点、相机到机体外参、`position_variance_m2`、`my_color`、`score_threshold` 和 `nms_threshold`。`referencecfg` 只用于回放现有帧；生产运行必须使用真实相机标定和装甲安装外参，不能沿用回放中的示例或未测量值。

生产入口 `drone_companion_runner --vehicle N --config <JSON> --map <JSON> --runtime <DIR> --duration <SECONDS>` 从同一配置路径读取 `companion.vision.backend=cvi_npu` 和 `companion.vision.npu`。只替换 `model_path` 不会改变检测阈值、NMS、PnP 点序或控制链路。

## 主机离线对照

BF16 baseline 为 `build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel`，SHA-256 `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88`。

六帧验证与 timing 842 均使用同一份 NPZ 输入分别运行两个模型，14 次模拟器进程全部退出码 0。七帧的 BF16 与 v2 INT8 均无 NaN/Inf，检测数分别为 20 和 20，按 class/color 与 IoU 匹配 20/20；逐帧类别与颜色计数一致。

| 帧 | class max abs | color max abs | raw keypoint max abs | 检测 baseline/candidate（匹配） | 匹配 score mean abs | 匹配关键点单坐标 mean/max px |
|---|---:|---:|---:|---:|---:|---:|
| 6 | 0.199219 | 0.151611 | 58.000 | 3/3 (3) | 0.013021 | 0.583 / 2.000 |
| 300 | 0.015625 | 0.308594 | 75.000 | 3/3 (3) | 0.009115 | 0.542 / 2.000 |
| 700 | 0.023438 | 0.337891 | 54.000 | 2/2 (2) | 0.017578 | 0.625 / 4.000 |
| 842 | 0.074219 | 0.243652 | 46.000 | 3/3 (3) | 0.022135 | 1.083 / 4.000 |
| 1100 | 0.203125 | 0.076416 | 53.500 | 3/3 (3) | 0.018229 | 0.500 / 4.000 |
| 1400 | 0.209473 | 0.605957 | 46.000 | 3/3 (3) | 0.010417 | 0.542 / 2.000 |
| 1600 | 0.158936 | 0.468750 | 38.250 | 3/3 (3) | 0.026042 | 0.917 / 2.000 |

`matched_keypoint_*_single_coordinate_abs_px` 表示每个关键点 x 或 y 单个坐标分量的绝对差，不是欧氏像素距离。raw keypoint max 统计全部 6300 个候选，包含未形成检测的候选行。完整逐帧指标、输入与输出 SHA-256 见 [offline-comparison.json](results/offline-comparison.json)。

七帧数据来自同一源视频，未使用相机实拍；校准帧与 heldout 只做到样本不交叠和时间隔离。七帧离线相似性不构成精度通过，也不替代板端检测、置信度和配对性能测试。

## 复现入口

从仓库根目录运行。两个模式均启动独立 PowerShell 7 进程；调用后立即保存并检查原生命令退出码：

```powershell
$ErrorActionPreference = 'Stop'
$pwsh = (Get-Command pwsh -ErrorAction Stop).Source
& $pwsh -NoLogo -NoProfile `
    -File '.\docs\research-20261101\npu-aim\reproduce-v2.ps1' `
    -Mode Validate
$nativeExitCode = $LASTEXITCODE
if ($nativeExitCode -ne 0) { throw "validation failed: $nativeExitCode" }

& $pwsh -NoLogo -NoProfile `
    -File '.\docs\research-20261101\npu-aim\reproduce-v2.ps1' `
    -Mode All `
    -OutputRoot '.\work\npu-aim-fps-20261101\int8\reproduced-v2'
$nativeExitCode = $LASTEXITCODE
if ($nativeExitCode -ne 0) { throw "reproduction failed: $nativeExitCode" }
```

`reproduce-v2.ps1 -Mode All` 已在独立输出目录完成一次整链运行，脚本 exit 0，6 个外部步骤均 exit 0，并生成 `reproduced-manifest.json`。该次重建模型为 3,573,792 B，SHA-256 `6634d56e2b2f8afae2b3c0c8b4aac343ef64938b8aa7e32d4467bce415a32db2`，其 SHA 另行记录；已核对目标芯片与张量接口，板端性能测试使用 `01b512b47031c4f73ec1194ab13e10a887b1f53dc6a4a2fd7b63e1b642ebfb47` 模型。日志、产物和退出记录见 [model-manifest.json](model-manifest.json) 的 `reproduction.all_mode.verified_run`。

入口通过 `PSScriptRoot` 定位仓库和文档内 qtable，在已存在的 WSL TPU-MLIR venv 中查找工具，不安装依赖。`Validate` 校验源文件与 dataset 脚本/测试 SHA，并运行 5 项定向测试；`All` 设计为仅接受 `work` 下不存在的空目录，重新生成 64 帧校准集、MLIR、top-F32 权重、校准表、混合量化 cvimodel 和 `model_tool` 元数据。视频、ONNX 和 qtable 可由参数替换，但必须匹配固定 SHA-256。重建模型可能因嵌入构建时间不同而改变文件 SHA；每次重建均检查目标芯片和 BF16/FP32 tensor contract。
