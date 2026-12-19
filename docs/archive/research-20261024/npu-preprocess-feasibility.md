# CV181x 预处理融合可行性

## 结论

- 标准 `Preprocess`（`output = (x - mean) * scale`，scale=1/255）在 BF16 下把 scale 折叠进 1×1 深度卷积的 bf16 权重，无法与现有 `trunc(fp32(k/255))` 高 16 位逐位一致。此结论只针对这条标准 Preprocess 路径。
- 有限输入域恒等式成立：k=0..254 时 `trunc_bf16(fp32(k/255)) = bf16(k/256)`，k=255 特判为 1；`y = (bf16(k) + ReLU(bf16(k) - 254)) × 2^-8` 在 bf16 下每步精确，256 个取值逐位复现目标值。
- 把 `k==255` 掩码写成 `top.CompareConst(Equal, 255)` 无法 lower：cv18xx 的 `CompareConst` 只接受与 ~0 的 `Equal`，`model_deploy` 在 `CompareConst.cpp:32` 触发 `UNREACHABLE`。该失败结论限定于这个表达式。
- 掩码写成 `ReLU(k-254)` 时链可以 lower，归一化算子位于 NPU 图中：默认部署外部输入是 f32（CPU 侧不写 bf16），`--quant_input` 外部输入是 bf16。两者都没有实现 RGB8 字节直接输入；这两个变体的 CPU 与性能收益未测。
- 恒等前处理（`--pixel_format rgb --channel_format nchw --mean 0,0,0 --scale 1,1,1`）加 `--fuse_preprocess --customization_format RGB_PLANAR`（不带 `--quant_input`）时，模型获得真实 u8 外部输入 `images_raw`（1×3×480×640）并生成可运行 cvimodel；主机 7 个固定输入上，其最终 f32 输出与现 BF16_quantinput 契约不一致：132300 个元素中 33429–43770 个元素的 float32 位模式不同，max|Δ| 4–8，无非有限值。该模型不能认定等价，不进板、不替换现模型。
- 精确算子链的数学成立，但不能替代 backend 与图编译等价：同一份数学经 lowering 后输出不再逐位一致，偏差起点尚未定位。

## 证据

本机 `/home/devcontainers/tpumlir-venv` 为 `tpu-mlir 1.30.2`，version string `v1.30.2-gecc9dd6-20260831`；对应上游 commit `ecc9dd6c32e79517807610c51a9bbfdd66c41029`（与 `scripts/build_npu_runner.py` 固定的一致）。

| 证据 | 位置 | 内容 |
| --- | --- | --- |
| CLI | `model_deploy --help` | `--fuse_preprocess`；`--customization_format {RGB_PLANAR,RGB_PACKED,BGR_PLANAR,BGR_PACKED,GRAYSCALE,YUV420_PLANAR,YUV_NV21,YUV_NV12,RGBA_PLANAR,GBRG_RAW,GRBG_RAW,BGGR_RAW,RGGB_RAW}`；`--aligned_input`；`--chip` 含 `cv181x` |
| 官方文档 | `docs/quick_start/source_zh/08_fuse_preprocess.rst` | cv18xx 支持裁剪/归一化/NHWC→NCHW/BGR↔RGB；归一化直接作用于 unsigned int8 图像；VPSS 输入需 `--fuse_preprocess --aligned_input` |
| 格式与对齐 | `python/utils/preprocess.py` | `supported_customization_format` 与属性表；`#fuse_preprocess for cv18xx` 分支设置 VPSS_W_ALIGN/Y_ALIGN/CHANNEL_ALIGN（cv183x 32/32/4096，其余 64/64/64）；YUV 强制 aligned |
| pass | `include/tpu_mlir/Dialect/Top/Transforms/Passes.td` `FusePreprocess` | summary "Fuse preprocess in cvimodels"；`align` 选项注明 "only for cv18xx" |
| 插入 | `lib/Dialect/Top/Transforms/FusePreprocess.cpp:65`、`:148-156` | 未设置 channel/pixel format 时早退并保持 f32 外部输入；`inputOp.getDoPreprocess()` 时把 operand 写成 ui8、result 写成 `!quant.uniform<u8:f32,1.0>`，否则仍写 f32 |
| 降级 | `include/tpu_mlir/Conversion/TopToTpu/LoweringCV18xx.h`；`lib/Dialect/Tpu/Interfaces/CV18xx/Preprocess.cpp` | `LOWERING_CV18XX(Preprocess)`、`(Csc)`、`(ScaleLut)`、`(CompareConst)`；`Tpu.PreprocessOp::codegen_global_cv18xx` 为 Not Implemented，由 canonicalize 展开；宏声明只表示存在 lowering 入口，具体算子实现仍可拒绝输入 |
| 展开 | `lib/Dialect/Tpu/Canonicalize/Preprocess.cpp` | BF16 非 RAW 走 `insertDWConv<uint16_t>`，权重 `f32_to_bf16(scale[i])`，bias `-scale*mean` |
| 舍入 | `lib/Support/Float16.cpp` | cv18xx `f32_to_bf16(src, is_tpu=true)` 为 round-half-to-even；`is_tpu=false` 才是取高 16 位截断 |
| 前端类型 | `python/transform/OnnxConverter.py` `get_input_types` | 非 INT32/INT64 的 ONNX 输入一律写成 `F32`，并覆盖 `model_transform --input_types`；ONNX 的 uint8 输入不会保留 |
| 掩码算子 | `lib/Conversion/TopToTpu/CV18xx/CompareConst.cpp` `is_valid` | 仅当 `mode == "Equal"` 且 `const_val < 1e-5` 时合法，否则 `llvm_unreachable("Not support now.")` |
| 现状 | `simulation/research/npu_forward_runner.cpp:170` | 现有 BF16_quantinput 输入按高 16 位截断；RNE 对 254/256 个取值不同 |

## 输入格式与硬件约束

| customization_format | 布局 | cv18xx | 说明 |
| --- | --- | --- | --- |
| RGB_PLANAR | rgb / nchw | 支持 | — |
| RGB_PACKED | rgb / nhwc | 支持 | 打包宽 = w×3 |
| BGR_PLANAR / BGR_PACKED | bgr / nchw、nhwc | 支持 | 通道顺序不同 |
| GRAYSCALE | gray / nchw | 支持 | 单通道 |
| YUV420_PLANAR / YUV_NV12 / YUV_NV21 | bgr / nchw | 支持 | VPSS 来源，强制 `aligned_input` |
| RGBA_PLANAR | rgba / nchw | 仅 cv18xx | — |
| GBRG/GRBG/BGGR/RGGB_RAW | raw / nchw | 支持 | 走 `PackRawOp` 与 256 项 LUT |

- 对齐：`--aligned_input` 仅 cv18xx，且必须与 `--fuse_preprocess` 同时设置；VPSS_W/Y_ALIGN=64（cv183x 32），CHANNEL_ALIGN=64（cv183x 4096）。640 宽对 64 对齐成立，RGB_PACKED 打包宽 640×3=1920 同样对齐。
- 本实验保持原 ONNX 既有的权重与分辨率；编译阶段仍可能重排或融合算子。

## 标准 Preprocess BF16 路径不可逐位一致

BF16 展开链：uint8 输入 →(permute/slice)→ cast bf16（0–255 精确）→ 1×1 深度卷积（逐通道 weight=`bf16_rne(scale)`，bias=`-scale*mean`）→ bf16。

`scale=1/255` 经 `f32_to_bf16(..., is_tpu=true)` 变为 bf16 近似：`bf16_rne(1/255) = 1.0078125 × 2^-8 = 0.003936767578125`（位模式 `0x3B81`）。乘积再取 bf16，无法等于 `trunc_bf16(fp32(k/255))`。

反例 k=1：`trunc_bf16(fp32(1/255)) = 1.0 × 2^-8 = 0.00390625`；标准 Preprocess 路径给出 `1.0 × 0.003936767578125 = 0.003936767578125`。按展开语义复算 256 个取值，与目标差 254/256。

（INT8 路径用 `ROUNDING_HALF_UP` 的 ScaleLut/Lut，同样不是截断。）

## 精确替代路线与实测结果

有限输入域恒等式：对 k=0..254，`trunc_bf16(fp32(k/255))` 恰等于 `bf16(k/256)`；k=255 的值为 1.0。numpy 探针覆盖全部 256 个取值（含位模式）：k=0 → `0x0000`，k=1 → `0x3B80`，k=254 → `0x3F7E`，k=255 → `0x3F80`，无负零。

自定义前处理 `y = (bf16(k) + mask) × 2^-8`，mask 取 `bf16(k==255)` 或 `ReLU(bf16(k)-254)`，按 bf16 逐 step 舍入复算：

| 步骤 | 结果 | 是否精确 |
| --- | --- | --- |
| `bf16(k)` | 0–255 整数 | 精确（8 位有效位） |
| `bf16(k) - 254` → `ReLU` | 0 或 1 | 精确（整数域 [-254, 1] 均可表示） |
| `bf16(k) + mask` | k，或 255+1=256 | 精确（256 = 1.0×2^8） |
| `× 2^-8` | 指数平移 | 精确（2 的幂，无尾数变化） |

该链对 256 个取值全部等于 `trunc_bf16(fp32(k/255))`（探针 `chain_mismatch: []`）。

主机实测（固定上游 ONNX `8b735d0e…`，输入改 uint8 后接自定义链，`build/npu-preprocess-exact-20261024/`）：

| 变体 | 前端链 | 外部输入 | `model_deploy` | 产物（cvimodel） |
| --- | --- | --- | --- | --- |
| 1 `Equal(255)` | Cast/Equal(255)/Cast/Add/Mul | f32 | 退出 1：`UNREACHABLE at .../CV18xx/CompareConst.cpp:32` | 无 |
| 2 `ReLU(k-254)` 默认 | Cast/Sub(254)/Relu/Add/Mul | f32 | 退出 0 | `infantry_v8n_cv181x_BF16_uint8in_relu.cvimodel`，7721192 B，`083a4558…` |
| 3 变体 2 + `--quant_input` | 同上 | bf16 | 退出 0 | `…_relu_quantinput.cvimodel`，7709712 B，`43679b97…` |
| 4 变体 2 + 恒等前处理 + `--fuse_preprocess` | 同上 | **u8** `images_raw` | 退出 0 | `infantry_v8n_cv181x_BF16_relu_fusedid.cvimodel`，7735016 B，`b39d6e0a…` |

变体 1 的 ONNX 为 6430023 B（`0688ff38…`）；变体 2–4 共用 6429999 B 的 ONNX（`98f26e63…`）。四个变体的 `model_transform` 都退出 0，顶层 MLIR 的函数签名都是 `tensor<1x3x480x640xf32>`——`OnnxConverter.get_input_types` 覆盖了 `--input_types uint8`，只有变体 4 的 `--fuse_preprocess` 路径把外部输入改写成 ui8。

变体 4 的 lowering 结果：`func.func @main(%arg0: tensor<1x3x480x640xui8>)`，`top.Input` 带 `customization_format = "RGB_PLANAR"`、`mean = 0`、`scale = 1`，随后是 `tpu.Cast(u8→bf16)` → 1×1 恒等 `tpu.Conv2D` → `tpu.Add(const_val = -254, do_relu = true)` → `tpu.Add` → `tpu.LutBF16(const_val = 3.906250e-03, lut_mode = Slope)`，再进入网络。运行时确认输入 `images_raw`，dtype `u8`，921600 元素，qscale 1.0，qzero 0；输出 `graph_output_cast_0_Concat_f32`，dtype `f32`，132300 元素。

## 主机对比方法学

- 只比较运行时真正导出的最终张量：`cvi.Model(path, output_all_tensors=False)`，对输入/输出名称、dtype、元素数做硬校验（两侧均为 1 输入 1 输出）。
- 两个模型共用 SharedMem，因此每次 `forward()` 后立即 `np.array(tensor.data, copy=True)` 快照，再运行另一个模型。
- 帧文件是 HWC RGB8，按 `reshape(480, 640, 3).transpose(2, 0, 1)` 转 NCHW；扫描用例按 NCHW 生成并覆盖全部 256 个取值。
- 变体 4 喂原始 NCHW RGB8 字节；现 BF16_quantinput 模型喂 `trunc_bf16(fp32(k/255))`，即当前 CPU 侧契约。
- 同一方法在本机复现已知等价对：基线 f32 输入模型与 BF16_quantinput 模型在 6 帧加扫描上逐位相同（132300/132300，max|Δ| 0）。
- 比较器写完报告后按判定退出：任一用例 `bit_diff` 或 `nonfinite` 非零，输入/输出名称、dtype、元素数不符同样非零（`SystemExit` 退出码 1）；失败判定用现有报告验证，不重跑网络。

变体 4 与现 BF16_quantinput 契约的对比（6 帧 + 1 个全 256 值扫描，逐元素比较 float32 位模式）：33429–43770 个元素的位模式不同（共 132300），max|Δ| 4–8，无非有限值，重复运行结果一致。逐用例数值见归档报告。

## 尚缺的技术验证

- 偏差起点：运行时导出的张量中最早出现差异的是 `/model.22/cvcolor.0/cvcolor.0.0/act/Mul_output_0_Mul`（frame_000006 上 307200 个元素中有 185613 个位模式不同）；bf16 的 `graph_output_cast_0_Concat` 与其 f32 展开位模式不同的元素数同为 42697，说明差异不是最终 cast 引入。前处理链自身的输出张量未被运行时导出，因此无法区分偏差从前处理链还是从网络编译开始，需要只导出前处理链输出的独立模型做 preprocess-only 诊断。
- 板上输出与精度：本机为 x86 cmodel，板上 cvimodel 的 bf16 累加与输出舍入未测。
- 8 位外部输入的可部署性：u8 输入只在 cv181x + `--fuse_preprocess` 路径出现，未验证 VPSS 与 `--aligned_input` 的真实采集链路。

## 归档与复算

归档目录：`docs/research-20261024/results/npu-preprocess-exact-20261024/`，含 `manifest.json`、`scripts/`（生成 ONNX、比较器、张量诊断、数学探针、MLIR 摘录、清单生成）、`logs/`（transform/deploy/比较/探针）、`reports/`（逐用例比较报告与对照）、`mlir/`（各变体模块头、主函数签名、预处理算子链摘录）。

ONNX/npz/cvimodel 等二进制不进归档，按 `manifest.json` 中的 build 路径与 SHA-256 取回；工具版本、部署参数、输入帧 hash 同样记录在清单内。`compare_outputs.py` 及其 `compare-report.json`、`compare.log` 保留在 build 内便于对照，未进入归档。

## 实测命令（pwsh 7）

```powershell
$ErrorActionPreference = 'Stop'
$venv = '/home/devcontainers/tpumlir-venv/bin'
$buildLinux = '/mnt/d/Robomaster code/drone/build/npu-preprocess-exact-20261024'
$stageLinux = "$buildLinux/relu/fused-identity"
$validationLinux = '/mnt/d/Robomaster code/drone/build/npu-handoff/tpumlir-opt-20261024/validation'
$upstreamLinux = '/mnt/d/Robomaster code/drone/build/downloads/npu-models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx'

& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/relu/make_uint8in_relu_onnx.py" --onnx $upstreamLinux --out "$stageLinux/infantry_v8n_uint8in_relu.onnx"
if ($LASTEXITCODE -ne 0) { throw "make onnx failed: $LASTEXITCODE" }

& wsl.exe -d Ubuntu-22.04 --cd $stageLinux --exec "$venv/model_transform" --model_name infantry_v8n_relu_fusedid --model_def infantry_v8n_uint8in_relu.onnx --input_shapes '[[1,3,480,640]]' --input_types uint8 --pixel_format rgb --channel_format nchw --mean 0,0,0 --scale 1,1,1 --mlir infantry_v8n_relu_fusedid.mlir
if ($LASTEXITCODE -ne 0) { throw "model_transform failed: $LASTEXITCODE" }

& wsl.exe -d Ubuntu-22.04 --cd $stageLinux --exec "$venv/model_deploy" --mlir infantry_v8n_relu_fusedid.mlir --chip cv181x --quantize BF16 --fuse_preprocess --customization_format RGB_PLANAR --model infantry_v8n_cv181x_BF16_relu_fusedid.cvimodel
if ($LASTEXITCODE -ne 0) { throw "model_deploy failed: $LASTEXITCODE" }

$frames = @(
  "$validationLinux/frame_000006_rgb.bin", "$validationLinux/frame_000300_rgb.bin",
  "$validationLinux/frame_000700_rgb.bin", "$validationLinux/frame_001100_rgb.bin",
  "$validationLinux/frame_001400_rgb.bin", "$validationLinux/frame_001600_rgb.bin"
)
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$stageLinux/compare_outputs_nchw.py" --new "$stageLinux/infantry_v8n_cv181x_BF16_relu_fusedid.cvimodel" --old '/mnt/d/Robomaster code/drone/build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel' --report "$stageLinux/compare-report-nchw.json" --frames $frames
if ($LASTEXITCODE -ne 0) { throw "compare failed: $LASTEXITCODE" }
```

## 官方源码（固定 commit `ecc9dd6c32e79517807610c51a9bbfdd66c41029`）

- `FusePreprocess.cpp`：<https://github.com/sophgo/tpu-mlir/blob/ecc9dd6c32e79517807610c51a9bbfdd66c41029/lib/Dialect/Top/Transforms/FusePreprocess.cpp>
- `CompareConst.cpp`：<https://github.com/sophgo/tpu-mlir/blob/ecc9dd6c32e79517807610c51a9bbfdd66c41029/lib/Conversion/TopToTpu/CV18xx/CompareConst.cpp>
- `Canonicalize/Preprocess.cpp`：<https://github.com/sophgo/tpu-mlir/blob/ecc9dd6c32e79517807610c51a9bbfdd66c41029/lib/Dialect/Tpu/Canonicalize/Preprocess.cpp>
- `Float16.cpp`：<https://github.com/sophgo/tpu-mlir/blob/ecc9dd6c32e79517807610c51a9bbfdd66c41029/lib/Support/Float16.cpp>
