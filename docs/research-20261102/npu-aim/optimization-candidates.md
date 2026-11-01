# RV Nano 视觉优化候选

## Candidate C strategy1 层调度

### 结论

采用为 Candidate C 的可选编译策略。层调度搜索由 `--shape_secs_search_strategy 1` 生成；每版三次、共六次交错对照中，完成视觉结果 FPS 从 **26.017 提高到 26.383**（**+1.41%**），forward 平均耗时从 **33.599 ms 降到 33.243 ms**（**-1.06%**）。CPU 占用略增 **0.15 个百分点**，decode 和 PnP 基本持平。

Candidate C 仍为 experimental，`precision_pass=false`；生产默认模型继续使用 BF16、`pipeline_slots=1`。

### 方法

对照固定为：同一 Release binary `68d960a57db15953aa4bf1eda88200b6987f01607ca5948bead8f84e5f6e7eca`、同一 7 张 PPM 回放帧、pose、terrain、配置与 `pipeline_slots=1`，仅替换模型路径。两版生成配置除 `model_path` 外逐字段相同。运行参数为 camera 30 Hz、ToF 每路 15 Hz、`frames_preload=1`、每跑 20 s；六次进程按 `baseline / strategy1 / strategy1 / baseline / baseline / strategy1` 交错执行。

每次进程独立构造 Workload、加载模型并预载帧；20 s 采样窗口随后开始，首次未 warmup 推理位于窗口内。NPU 利用率未采集。7 张 PPM 是固定回放输入，不代表实机连续相机帧。

原模型为 [Candidate C](../../../work/npu-aim-fps-20261102/quantization-target-shift/candidate-c/infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu.cvimodel)，SHA-256 `c86887e0852f0bcfd86975868409557c4ec80b69abf64cca40a362f9cb020113`；strategy1 模型 SHA-256 为 `60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a`。

编译在 `npu-forward-strategy1/build` 中执行，与 Candidate C 相比唯一新增的编译参数是 `--shape_secs_search_strategy 1`。完整命令见 [model_deploy.argv.json](../../../work/npu-aim-fps-20261102/npu-forward-strategy1/model_deploy.argv.json)，固定输入与帧清单见 [inputs.manifest.json](../../../work/npu-aim-fps-20261102/npu-forward-strategy1/inputs.manifest.json) 和 [fixtures.manifest.json](../../../work/npu-aim-fps-20261102/npu-forward-strategy1/fixtures.manifest.json)。

### 正确性

板端 forward 输出对 7/7 帧逐 `uint32` 位模式一致，每帧 132300 个元素，共 **926100** 个元素、零差异。14 次 runner 调用和 14 次 helper 调用均以 exit 0 完成；helper 对每帧的 baseline 与 strategy1 各调用一次。

原始输出为 FP32；host OpenCV 4.5.4 下 helper JSON 浮点按 binary64 位模式比较，PnP 保留 `double` 精度。该离线检查覆盖固定 7 帧，检测与 PnP 字段、NMS 后顺序及 selected 结果均 7/7 一致；板端 PnP 逐位结果不在该检查范围内。

### 板端对照

数值为三跑均值与单跑范围；CPU 是按进程 CPU 时间除以 elapsed 计算的单核 100% 基准。

| 指标 | Candidate C baseline | strategy1 | 变化 |
|---|---:|---:|---:|
| 完成视觉结果 FPS | 26.017（25.900–26.100） | 26.383（26.350–26.400） | +0.367（+1.41%） |
| CPU | 18.433%（18.415–18.447%） | 18.582%（18.499–18.726%） | +0.149 pp |
| forward mean | 33.599 ms（33.597–33.600） | 33.243 ms（33.238–33.247） | -0.356 ms |
| decode mean | 0.321 ms（0.315–0.326） | 0.328 ms（0.318–0.334） | +0.007 ms |
| PnP mean | 1.709 ms（1.574–1.795） | 1.729 ms（1.707–1.760） | +0.019 ms |
| frame compute mean | 38.206 ms（38.088–38.270） | 37.849 ms（37.838–37.859） | -0.357 ms |
| frame age mean | 60.089 ms（59.903–60.365） | 59.734 ms（59.696–59.772） | -0.355 ms |
| frame age p95 | 三跑均为 80 ms | 80 / 80 / 70 ms（70–80） | 分布重叠 |
| 各跑峰值 RSS 均值 | 54654.7 KiB（53740–55204） | 55192.0 KiB（55140–55224） | +537.3 KiB |
| 最高温度 | 64.373 °C | 64.722 °C | +0.349 °C |

六次运行均无 errors、fatal、deadline miss、future 或 result replacement。baseline 第 1 跑为 `skipped_ticks=1`、`stale=1`，其余两跑均为 0；strategy1 三跑的 skipped 与 stale 均为 0。

该对照中，strategy1 三次的 forward 均值为 **33.238–33.247 ms**，均低于 baseline 三次的 **33.597–33.600 ms**；完成视觉结果 FPS 也高于 baseline。frame compute 仍为 **37.849 ms**，高于 30 Hz 的 **33.333 ms** 周期，未达到完整 30 Hz。

### 证据

| 证据 | SHA-256 |
|---|---|
| [模型构建与固定输入回执](../../../work/npu-aim-fps-20261102/npu-forward-strategy1/receipt.json) | `026b0916ff1b06c3ed952a287c8e53ff3d4b3808e0d6ef9e843493c439c93057` |
| [7 帧 raw 与运行门禁汇总](../../../work/npu-aim-fps-20261102/npu-forward-strategy1/runtime-gate/final-summary.json) | `09d7d24c3fcc91efee4dde096aa8f4516a2cfc64897eeaddc1007794f49c44c8` |
| [host 下游 double 比较](../../../work/npu-aim-fps-20261102/npu-forward-strategy1/runtime-gate/downstream-comparison-v2.json) | `852114451795685867a4fae10819be9d1be98637bdfe2e20f99e31c740a417b9` |
| [六跑 final index](../../../work/npu-aim-fps-20261102/strategy1-board-ab/sessions/20261102T070916-strategy1-ab/final-index.json) · [artifact manifest](../../../work/npu-aim-fps-20261102/strategy1-board-ab/sessions/20261102T070916-strategy1-ab/artifact-manifest.json) | `5630d53f80dbbf11910f6747e9350db8ff90e2946eb0742a3df28aba12da0c12` · `505b83019b95b2d7cd3a689743fb5e767f7a1f45b7d6b762830e3c77cb2a94c1` |

## PnP 四点栈容器

### 结论

当前不采用。固定四点求解器改用栈容器后，板端单次 PnP 的平均耗时下降约 **2.83%**，但单个候选平均只节省 **35.58 µs**；没有跨会话方差或整链 A/B 证明该差异能转化为可辨识的 FPS 收益。

### 方法

原型冻结生产 `rm_auto_aim.cpp`，分别编译 `frozenold` 和 `frozennew`。`frozenold` 保留 `std::vector<cv::Point3d>`、`std::vector<cv::Point2d>` 和 `std::vector<cv::Point2d>` 的投影数组；`frozennew` 仅将这些固定四点容器改为 `std::array<..., 4>`。IPPE 调用、解顺序、深度检查、重投影误差、解选择、阈值、相机矩阵和畸变系数均保持不变。

输入来自 BF16、INT8 v2 和 candidate C 三个模型的固定 7 帧输出，共 **60 个 candidate、21 个 frame/model 组**。另覆盖 8 个合成 case：无畸变、带畸变、大装甲、共线对象点、自交像素、NaN 畸变、NaN 像素和缺失几何。板端使用既有 RV-musl GCC 10.2.0 与 OpenCV 4.9.0 target sysroot，Release 参数为 `-O3 -DNDEBUG`。

### 正确性

现有 `test_armor_corner_pnp` 在 OpenCV 4.9.0 运行时通过。旧新实现在 candidate 层逐一比较：

- `valid`；
- position 的 x、y、z；
- `reprojection_error_px`；
- 四个角点的 x、y。

在 21 个 frame/model 组层面，另行比较 selected index 以及 class、color、size、score。全部 60 个真实 candidate、21 个 selected 结果及 8 个合成 case 逐字段一致；数值以 `double` 位模式比较，不使用结构体 `memcmp`。板端 parity 输出为 pass，真实进程 exit 0。

### 板端 micro

基准为单线程交错执行，60 个 case 各完成 100 对 old/new，共 **6000 对**；先做 10 轮 warmup。计时仅包围单次求解，结果比较与 FNV hash 在计时窗口外执行。

| 指标 | vector 版 | array 版 | 变化 |
|---|---:|---:|---:|
| mean | 1255.31 µs | 1219.73 µs | -35.58 µs（-2.834%） |
| p50 | 1232.72 µs | 1199.36 µs | -33.36 µs（-2.706%） |
| p95 | 1316.84 µs | 1281.56 µs | -35.28 µs（-2.679%） |
| max | 5422.24 µs | 2295.60 µs | 单会话最大值，未作为稳定收益依据 |
| input hash | 15507199783631720130 | 15507199783631720130 | 相同 |
| result hash | 1861283683627599571 | 1861283683627599571 | 相同 |

首次调用按 old→new 顺序记录为 1875.80 µs 和 1328.60 µs。由于 old 先执行并共享了 OpenCV 初始化，该数据仅标记为 `first_invocation_ordered`，不作为冷启动或公平 cold-start 收益。

### 证据

| 证据 | SHA-256 |
|---|---|
| [final-index.json](../../../work/npu-aim-fps-20261102/pnp-stack-prototype/board-runs/20261102T065243-6b6e364c/final-index.json) | `ae4cc358f613485797e4c3ec0812fa55377f8aef79658c8d6ba3ed4d3cca4cb1` |
| [board receipt](../../../work/npu-aim-fps-20261102/pnp-stack-prototype/board-runs/20261102T065243-6b6e364c/receipt.json) | `1cb007658081e7a3e91d452bdf76c6a632fd36f68ef760ab4f4f39f674ddad0f` |
| [micro stdout](../../../work/npu-aim-fps-20261102/pnp-stack-prototype/board-runs/20261102T065243-6b6e364c/micro.stdout.txt) | `5f40db7e0cfee3d354b5d4973c07b256c6b382e56905e140bc08f949c36d2fa5` |
| [parity stdout](../../../work/npu-aim-fps-20261102/pnp-stack-prototype/board-runs/20261102T065243-6b6e364c/parity.stdout.txt) | `03f1a5f64940b5dbeb7b4c399de40064efff06befb2e7fae0da2a74291211e5c` |
