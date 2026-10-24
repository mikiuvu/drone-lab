# CV181x BF16 归一化链隔离与修复

## 结论

- 与现 BF16_quantinput 契约（外部 bf16 输入 `trunc_bf16(fp32(k/255))`）的偏差发生在 CNN 之前。只保留归一化链的 preprocess-only 模型（真实 u8 输入 `images_raw`，1×3×480×640）自身就不逐元素一致：921600 个元素中 446400 个 float32 位模式不同，max|Δ| 0.0078125，无非有限值。
- 偏差只取决于输入灰阶。256 个灰阶中 124 个偏大、132 个精确；每个灰阶的 3600 个元素结果一致。首个偏差是 k=3，仍在缩放算子 `tpu.LutBF16` 的 `min_range/max_range=[-15,15]` 之内；k=255（超出该范围）反而精确。输入超出该 range 不能单独解释本次偏差，range 是否参与以及舍入的内部机理均未证实。
- 偏差方向单一。输出等于目标在 bf16 网格上再加一个相邻步（float32 位模式差 `0x00010000`），5 个灰阶加两步。把 `MulConst(2^-8)` 降低为 `tpu.LutBF16(lut_mode=Slope)` 后与目标不等价；具体舍入内部机理未证实。
- 两版 lowering 只差末端缩放算子：`tpu.LutBF16(lut_mode=Slope, const_val=2^-8, min_range=-15, max_range=15)` 对 `tpu.Conv2D(group=3, kernel=1×1, weight=2^-8, bias=0)`，前面的 `Cast(u8→bf16)`、恒等 `Conv2D`、`Add(-254, do_relu)`、`Add` 完全一致。把缩放改成显式 1×1 depthwise Conv 后，preprocess-only 逐元素一致（bit_diff 0 / 921600，nonfinite 0），完整 CNN 与现契约模型在 6 个真实帧加 1 个全 256 值扫描共 7 例上逐元素一致（每例 132300 个元素，bit_diff 0，nonfinite 0）。
- 结论范围：x86 cmodel（pyruntime_cvi 1.4.0，cv181x）上的主机结果，输入域为 RGB8 全 256 值加 6 个真实帧。板上运行、全数据精度与性能未测，不据此判定板上等价。

## 偏差定位

preprocess-only 对照模型与上一轮候选同构图：外部 u8 输入经 `Cast(u8→bf16)`、恒等 `Conv2D`、`Add(-254, do_relu)`、`Add(raw, mask)`、`MulConst(2^-8)`，图输出就是归一化结果。模型通过恒等前处理入口生成：`model_transform --pixel_format rgb --channel_format nchw --mean 0,0,0 --scale 1,1,1` 加 `model_deploy --quantize BF16 --fuse_preprocess --customization_format RGB_PLANAR`，外部输入被改写成 `tensor<1x3x480x640xui8>`（`images_raw`），无 `--quant_input`。

lowering 后末端缩放出 `tpu.LutBF16(lut_mode=Slope, const_val=3.906250e-03, min_range=-15, max_range=15)`，输入是 `k + ReLU(k-254)`（0..256），权重表为 `tensor<1x1x32x8xbf16>`。

输入用 NCHW 合成帧 `k = flat_index % 256`，比较对象是 CPU 目标 `trunc_bf16(fp32(k/255))`（float32 位模式 = `fp32_bits & 0xFFFF0000`）。逐元素结果：

| 指标 | 值 |
| --- | --- |
| 元素总数 | 921600 |
| 位模式不同 | 446400 |
| 数值相等 | 475200 |
| max\|Δ\| | 0.0078125 |
| nonfinite | 0 |
| 首个偏差 k | 3 |
| 偏差灰阶 / 精确灰阶 | 124 / 132 |
| 输出不同取值 / 目标不同取值 | 242 / 256 |

偏差灰阶示例（got 与 expected 均为 f32 位模式）：

| k | expected | got | 差 |
| --- | --- | --- | --- |
| 3 | `0x3C400000` | `0x3C410000` | +0x00010000 |
| 6 | `0x3CC00000` | `0x3CC10000` | +0x00010000 |
| 12 | `0x3D400000` | `0x3D410000` | +0x00010000 |
| 52 | `0x3E500000` | `0x3E520000` | +0x00020000 |
| 254 | `0x3F7E0000` | `0x3F7F0000` | +0x00010000 |
| 255 | `0x3F800000` | `0x3F800000` | 0 |

差值单位说明：表中差值直接在 float32 位模式上计算。bf16 是 float32 的高 16 位，所以 f32 位模式加 `0x00010000`（65536）等于 bf16 位模式加 1，即一个相邻可表示值；`0x00020000`（131072）等于两个相邻步。直方图里的 65536/131072 是 f32 位模式距离，不是 65536 倍 bf16 ULP；124 个偏差灰阶中 119 个差 `0x00010000`、5 个差 `0x00020000`。

## 候选修复与实测

修复只有一处：把末端 `MulConst(2^-8)` 换成显式 1×1 depthwise Conv（`group=3`、`weight=2^-8`、`bias=0`）。`2^-8` 在 bf16 中精确，输入 `k + ReLU(k-254)` 是精确整数，单点乘结果仍在 bf16 网格上。lowering 后该缩放是 `tpu.Conv2D(group=3, kernel_shape=[1,1])`，图中不再出现 `tpu.LutBF16` 承载归一化。

| 变体 | 外部输入 | 输出 | 对照 | 结果 |
| --- | --- | --- | --- | --- |
| prep-only LutBF16（对照） | `images_raw` u8 921600 | `scaled_input_Mul_f32` f32 921600 | CPU 目标 `trunc_bf16(fp32(k/255))` | FAIL：bit_diff 446400 / 921600，nonfinite 0 |
| prep-only DWConv（修复） | `images_raw` u8 921600 | `scaled_input_Conv_f32` f32 921600 | 同上 | PASS：bit_diff 0 / 921600，nonfinite 0 |
| 完整 CNN + DWConv（修复） | `images_raw` u8 921600 | `graph_output_cast_0_Concat_f32` f32 132300 | 现 `infantry_v8n_cv181x_BF16_quantinput.cvimodel` | PASS：7/7 例 bit_diff 0，nonfinite 0，max\|Δ\| 0 |

7 例为 `frame_000006`、`frame_000300`、`frame_000700`、`frame_001100`、`frame_001400`、`frame_001600` 六个真实帧（HWC RGB8 → NCHW）加一个覆盖全 256 值的 NCHW 扫描。两个模型共用 SharedMem，比较器在每次 `forward()` 后立即 `np.array(..., copy=True)` 快照，只加载真正导出的张量（`output_all_tensors=False`），并对输入/输出名称、dtype、元素数做硬校验。

完整 CNN 修复模型 7730328 B（现契约模型 7664408 B），外部输入为 u8、qscale 1.0、qzero 0；板端性能与全数据精度未测。

## 复算命令（pwsh 7）

生成与比较脚本以归档副本 `docs/research-20261024/results/npu-normalization-isolation-20261024/scripts/` 为准；先复制到 build 目录（或直接以归档路径调用），即可重建 ONNX、cvimodel 与报告。脚本不依赖生成时的中间产物。

```powershell
$ErrorActionPreference = 'Stop'

# 归档脚本复制到 build 目录。
$archiveScripts = 'D:\Robomaster code\drone\docs\research-20261024\results\npu-normalization-isolation-20261024\scripts'
$buildDir = 'D:\Robomaster code\drone\build\npu-normalization-isolation-20261024'
Copy-Item -Path (Join-Path $archiveScripts '*.py') -Destination $buildDir -Force

$venv = '/home/devcontainers/tpumlir-venv/bin'
$buildLinux = '/mnt/d/Robomaster code/drone/build/npu-normalization-isolation-20261024'
$valLinux = '/mnt/d/Robomaster code/drone/build/npu-handoff/tpumlir-opt-20261024/validation'
$upstreamLinux = '/mnt/d/Robomaster code/drone/build/downloads/npu-models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx'

# prep-only 对照：末端 MulConst(2^-8)
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/make_prep_only_onnx.py" --out "$buildLinux/prep_only.onnx"
if ($LASTEXITCODE -ne 0) { throw "make prep-only onnx failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --cd $buildLinux --exec "$venv/model_transform" --model_name prep_only_fusedid --model_def prep_only.onnx --input_shapes '[[1,3,480,640]]' --input_types uint8 --pixel_format rgb --channel_format nchw --mean 0,0,0 --scale 1,1,1 --mlir prep_only_fusedid.mlir
if ($LASTEXITCODE -ne 0) { throw "model_transform failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --cd $buildLinux --exec "$venv/model_deploy" --mlir prep_only_fusedid.mlir --chip cv181x --quantize BF16 --fuse_preprocess --customization_format RGB_PLANAR --model prep_only_fusedid_cv181x_bf16.cvimodel
if ($LASTEXITCODE -ne 0) { throw "model_deploy failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/compare_prep_only.py" --model "$buildLinux/prep_only_fusedid_cv181x_bf16.cvimodel" --report "$buildLinux/prep-only-report.json" --dump-out "$buildLinux/prep_only_output.npy"
if ($LASTEXITCODE -eq 0) { throw "prep-only 对照应判 FAIL" }
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/analyze_prep_only.py" --report "$buildLinux/prep-only-report.json"
if ($LASTEXITCODE -ne 0) { throw "analyze failed: $LASTEXITCODE" }

# prep-only 修复：末端显式 1x1 depthwise Conv(2^-8)
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/make_prep_only_dwconv_onnx.py" --out "$buildLinux/prep_only_dwconv.onnx"
if ($LASTEXITCODE -ne 0) { throw "make prep-only dwconv onnx failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --cd $buildLinux --exec "$venv/model_transform" --model_name prep_only_dwconv --model_def prep_only_dwconv.onnx --input_shapes '[[1,3,480,640]]' --input_types uint8 --pixel_format rgb --channel_format nchw --mean 0,0,0 --scale 1,1,1 --mlir prep_only_dwconv.mlir
if ($LASTEXITCODE -ne 0) { throw "model_transform failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --cd $buildLinux --exec "$venv/model_deploy" --mlir prep_only_dwconv.mlir --chip cv181x --quantize BF16 --fuse_preprocess --customization_format RGB_PLANAR --model prep_only_dwconv_cv181x_bf16.cvimodel
if ($LASTEXITCODE -ne 0) { throw "model_deploy failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/compare_prep_only.py" --model "$buildLinux/prep_only_dwconv_cv181x_bf16.cvimodel" --report "$buildLinux/prep-only-dwconv-report.json" --dump-out "$buildLinux/prep_only_dwconv_output.npy"
if ($LASTEXITCODE -ne 0) { throw "prep-only 修复应判 PASS: $LASTEXITCODE" }

# 完整 CNN 修复，与现 BF16_quantinput 契约比较
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/make_uint8in_dwconv_onnx.py" --onnx $upstreamLinux --out "$buildLinux/infantry_v8n_uint8in_dwconv.onnx"
if ($LASTEXITCODE -ne 0) { throw "make full dwconv onnx failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --cd $buildLinux --exec "$venv/model_transform" --model_name infantry_v8n_dwconv_fusedid --model_def infantry_v8n_uint8in_dwconv.onnx --input_shapes '[[1,3,480,640]]' --input_types uint8 --pixel_format rgb --channel_format nchw --mean 0,0,0 --scale 1,1,1 --mlir infantry_v8n_dwconv_fusedid.mlir
if ($LASTEXITCODE -ne 0) { throw "model_transform failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --cd $buildLinux --exec "$venv/model_deploy" --mlir infantry_v8n_dwconv_fusedid.mlir --chip cv181x --quantize BF16 --fuse_preprocess --customization_format RGB_PLANAR --model infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel
if ($LASTEXITCODE -ne 0) { throw "model_deploy failed: $LASTEXITCODE" }

$frames = @(
  "$valLinux/frame_000006_rgb.bin", "$valLinux/frame_000300_rgb.bin", "$valLinux/frame_000700_rgb.bin",
  "$valLinux/frame_001100_rgb.bin", "$valLinux/frame_001400_rgb.bin", "$valLinux/frame_001600_rgb.bin"
)
& wsl.exe -d Ubuntu-22.04 --exec "$venv/python" "$buildLinux/compare_outputs_nchw.py" --new "$buildLinux/infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel" --old '/mnt/d/Robomaster code/drone/build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel' --report "$buildLinux/compare-report-nchw.json" --frames $frames
if ($LASTEXITCODE -ne 0) { throw "compare failed: $LASTEXITCODE" }
```

## 归档

归档目录 `docs/research-20261024/results/npu-normalization-isolation-20261024/`：`scripts/`（生成 ONNX、prep-only 比较、逐 k 分析、MLIR 摘录、证据清单）、`logs/`（transform/deploy/比较/分析）、`reports/`（prep-only 逐元素报告、逐 k 分析、完整 CNN 7 例比较）、`mlir/`（三个模型的顶层与 lowering 链摘录）。ONNX/npz/cvimodel 等二进制按 `docs/research-20261024/npu-normalization-isolation-evidence.json` 中的 build 路径与 SHA-256 取回，不进入归档；工具版本、部署参数、输入帧与模型哈希同样记录在该文件内。

## 未覆盖

- 板上 cvimodel 的 bf16 累加与输出舍入未测；本轮为 x86 cmodel。
- 完整 CNN 只比较了 6 个真实帧与 1 个全 256 值扫描，未覆盖全量数据集。
- 修复引入的额外 1×1 depthwise Conv 的板端性能未测。
- 8 位外部输入在 VPSS 采集链路上的部署未验证（`--fuse_preprocess` 路径要求真实 u8 输入）。
