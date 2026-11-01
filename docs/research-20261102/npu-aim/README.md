# Candidate C：局部 BF16 保留与单槽板端筛查

实验日期：2026-11-02。

Candidate C 仅作为 `experimental` 模型提供，`precision_pass=false`，不替代生产默认模型。它针对已测 INT8 v2 在 frame 842/1100 的目标选择反转做局部 BF16 保留。本报告范围：单槽 24 Hz 回放。

## 精度与速度权衡

| 变体 | fixed 7 选中目标一致 | development 14 选中目标一致 | 冻结 evaluation 14 选中目标一致 | 单槽 24 Hz 完成请求/s | forward mean | frame compute mean |
|---|---:|---:|---:|---:|---:|---:|
| INT8 v2 | 5/7 | 9/14 | 12/14 | 23.899868–23.899871 | 29.6266–29.6288 ms | 35.958–35.977 ms |
| Candidate C | 7/7 | 14/14 | 14/14 | 23.649895–23.699865 | 33.6847–33.6871 ms | 40.386–40.407 ms |

冻结 14 帧中，v2 与 C 都关联到 32/32 个同类别同颜色且正 IoU 的检测。v2 的选中目标一致为 12/14，差异帧为 51, 1445；C 为 14/14。IoU 关联是启发式，不是物理真值身份；PnP 使用同一参考标定，其输出差不代表实物定位精度。

C 的冻结集最小关联 IoU 为 0.845884，最大 bbox 中心距为 2.828427 px，匹配 score 最大绝对差为 0.015625，关键点最大单坐标绝对差为 4.0 px。这里的关键点指标是 x 或 y 单坐标分量绝对差，不是欧氏像素误差。

最终 14 帧的选中 class/color/size 在每帧内均唯一；fixed 7、development 14 和 evaluation 14 的歧义计数均为 0。这排除了本数据集内的 class/color/size 重名歧义，但不把选中结果提升为物理目标真值。逐帧数据见 [final-evaluation-per-frame.json](results/final-evaluation-per-frame.json)。

新预冻结 evaluation14 中，INT8 v2、Candidate C 与 Candidate D 的选中目标一致分别为 8/14、13/14、12/14；默认 BF16 保持不变。D 的实验路径、差异帧和证据见 [候选 D：SiLU 激活 BF16 实验](candidate-d.md)。

## 首因与候选机制

INT8 v2 的差异不是同一候选自身类别翻转，而是两个候选的置信度排序反转：

| 帧 | BF16 候选得分 | v2 候选得分 | 结果 |
|---:|---:|---:|---|
| 842 | class 3 = 0.96484375；class 4 = 0.953125 | class 3 = 0.9453125；class 4 = 0.96875 | class 4 升到首位 |
| 1100 | class 3 = 0.9609375；class 4 = 0.953125 | class 3 = 0.9296875；class 4 = 0.953125 | class 4 升到首位 |

生产选择路径按 score 降序稳定排序，并返回首个 allowed 且 PnP valid 的候选，因此上述排序变化会改变 selected target。选择策略、阈值、NMS 和分辨率均未修改。

C 在 v2 固定量化表和校准表基础上，只追加三条局部 BF16 pattern：

```text
/model.22/cvarmor.0/cvarmor.0.1/conv/Conv_output_0_Conv BF16
/model.22/cvarmor.0/cvarmor.0.1/act/Sigmoid_output_0_Sigmoid BF16
/model.22/cvarmor.0/cvarmor.0.1/act/Mul_output_0_Mul BF16
```

编译后 tensor 记录显示，`.1` Conv 权重为 73728 B BF16，`.2` Conv 权重为 1152 B BF16；`.1` Conv 输入与 SiLU 输出进入 `.2` Conv 时为 BF16，最终结果再 cast 为 FP32。C 的 qtable 文件包含 30 条既有 active pattern 行和 3 条 C 追加 pattern，实际 active BF16 pattern 行数为 33；这些是逐个 pattern 的 dtype 记录，不表示全部检测头或输出算子均为 BF16。模型输入仍为 BF16，输出仍为 FP32。qtable 原文见 [candidate-c-qtable.txt](config/candidate-c-qtable.txt)。

候选 A/B 均未通过冻结筛选 gate：

| 候选 | fixed 7 选中一致 | development 14 选中一致 | development 检测关联 | 结论 |
|---|---:|---:|---:|---|
| A | 5/7 | 12/14 | 38/38 | 拒绝 |
| B | 4/7 | 11/14 | 38/38 | 拒绝 |
| C | 7/7 | 14/14 | 38/38 | 通过并冻结 |

完整 A/B/C gate、模型与 qtable hash 见 [screening-development-summary.json](results/screening-development-summary.json)。

## 输入、输出与验证边界

校准和评测的 dataset 输入为 BGR 视频帧转 RGB、NCHW `1x3x480x640`、float32、`value/255`；保持比例 resize 并在中心补边 124。cvimodel runtime 输入改为 BF16，几何仍为 `1x3x480x640`。runtime output 为 `graph_output_cast_0_Concat_f32`，逻辑 `1x21x6300`，FP32；runner 记录的数组形状为 `1x21x6300x1`，检测路径读取 132300 个值。

21 次 fixed 7 + development 14 的 C 输出扫描非有限值数量为 0。原始 `model_deploy.log` 保留如下 warning：

```text
Warning: inf in calibration result, check your dataset or model! op name: # mlir:
```

发出点及触发条件无法由现有源码可靠定位；首 token `#` 与 header 吻合只是线索，不能据此判定该 warning 无害。

所有 fixed 7、development 14 和 evaluation 14 共 35 帧均来自 `armor_plates.mp4`。development 与 evaluation 时间分离，但 calibration/development/evaluation 不是跨场景独立验证；guard 60 只描述原七个 heldout 中心的闭区间。实际 development 到最近校准帧的最小距离为 18 帧，evaluation 为 16 帧。最终 14 帧在选择 C 前封存，只用于一次最终比较。冻结索引见 [frozen-heldout-index.json](manifests/frozen-heldout-index.json)，距离审计见 [heldout-distance-audit.json](results/heldout-distance-audit.json)。

## 单槽 24 Hz 板端对照

三次 20 s 运行均使用同一板端 `algorithm_load_test` 可执行文件 `15a24ab718a8fb087e1a8d96005fc22f495ba228f133ec26d6b6543bd2129f53`，只替换模型路径；每组前后交错执行，20 s 进程含本进程冷启动。C 的完成请求/s 为 23.649895–23.699865，forward mean 为 33.6847–33.6871 ms。该值高于 30 Hz 周期 33.333 ms，因此 C 当前不满足完整 30 Hz 的 forward 时间预算。

| 模型 | run | completed / polled | submit rejected | pending replaced | 完成请求/s | forward mean | frame compute mean / p95 | frame age mean / p95 | CPU | peak RSS | temp max |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| v2 | 1 | 478/477 | 0 | 2 | 23.899871 | 29.6266 ms | 35.958 / 35.893 ms | 40.252 / 40.000 ms | 22.023% | 55244 KiB | 63.324 °C |
| candidate_c | 1 | 473/473 | 4 | 2 | 23.649895 | 33.6847 ms | 40.395 / 41.169 ms | 47.273 / 50.000 ms | 22.348% | 55236 KiB | 64.722 °C |
| v2 | 2 | 478/477 | 0 | 2 | 23.899868 | 29.6288 ms | 35.960 / 35.893 ms | 40.273 / 40.000 ms | 22.120% | 55116 KiB | 65.421 °C |
| candidate_c | 2 | 474/474 | 3 | 2 | 23.699865 | 33.6871 ms | 40.407 / 41.153 ms | 47.468 / 50.000 ms | 22.228% | 55064 KiB | 65.421 °C |
| v2 | 3 | 478/477 | 0 | 2 | 23.899870 | 29.6273 ms | 35.977 / 35.923 ms | 40.273 / 40.000 ms | 22.126% | 54852 KiB | 65.421 °C |
| candidate_c | 3 | 473/473 | 4 | 2 | 23.649896 | 33.6861 ms | 40.386 / 41.173 ms | 46.596 / 50.000 ms | 22.181% | 55124 KiB | 65.771 °C |

`completed` 是 worker 完成的视觉结果数，`polled` 是主循环取回的结果数。`pending_replaced` 表示待处理请求被新请求替换。`frame_age` 是从回放请求时标到 poll 取回结果的帧龄；它不是相机曝光到结果的真实传感器端到端延迟。七张固定 PPM 循环回放，不是独特新相机画面率或实物精度测试。

单槽逐 run 指标、来源与 SHA 见 [single-slot-board-summary.json](results/single-slot-board-summary.json)。

同 runner 的 BF16 与 C 七帧同步对照中，每模型检测总数 20，检测身份集合一致；selected target 一致 7/7，PnP 均 7/7 有效。匹配 score 最大绝对差 0.03125，关键点最大单坐标绝对差 4.0 px，同 selected target 的参考 PnP 输出差最大 0.035111 m。后者是参考 PnP 输出差，不是物理定位误差。逐帧见 [sync-7frame-summary.json](results/sync-7frame-summary.json)。

双槽 worker 的 14 次板端 A/B、正确性范围和时标缺陷见 [RV Nano 双槽 NPU 视觉管线板端评估](two-slot-board.md)。

C906 RVV0.7 BF16 预处理使用一次分段读取，保持 33/33 production 输入逐字节一致。Candidate C 固定七帧、单槽 30 Hz 回放的完成视觉结果 FPS 为 24.817→25.133，进程 CPU 为 23.232%→20.564%（-2.67 pp）；frame-age p95 为 70→80 ms，不能表述为延迟降低。C 保持 experimental，默认仍为 BF16、单槽。详见 [RV Nano C906 RVV0.7 BF16 预处理优化评估](rvv-preprocess.md)。

两次板端 trace 中 queue 与 poll 分量均变化；trace 开销不能作为无 trace 性能 A/B，也不足以证明旧六 run 帧龄差异的因果。详见 [RV Nano 帧龄 trace 诊断](frame-age.md)。

同 C 模型下，RVV 候选预筛将固定七帧回放的完成视觉结果率从 25.083 提升到 26.083 FPS，进程 CPU 从 20.541% 降至 18.481%，frame-age p95 均为 80 ms。C 保持 experimental，默认仍为 BF16、单槽。详见 [RVV 候选预筛：生产实现与回放测量](rvv-decode.md)。

## 模型、复现与证据

- 原始 ONNX
  - path: `build/downloads/npu-models/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx`
  - SHA-256: `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e`
- BF16 baseline
  - path: `build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel`
  - SHA-256: `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88`
- INT8 v2
  - path: `work/npu-aim-fps-20261101/int8/recalibrated/build-v2/infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel`
  - SHA-256: `01b512b47031c4f73ec1194ab13e10a887b1f53dc6a4a2fd7b63e1b642ebfb47`
- Candidate C
  - path: `work/npu-aim-fps-20261102/quantization-target-shift/candidate-c/infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu.cvimodel`
  - SHA-256: `c86887e0852f0bcfd86975868409557c4ec80b69abf64cca40a362f9cb020113`
- Candidate C qtable
  - path: [candidate-c-qtable.txt](config/candidate-c-qtable.txt)
  - SHA-256: `39b1b3298de392ef2b91e25026ff6e960090db62dfa3ce8c5280e56800087d10`

完整转换 argv、源 MLIR/权重/calibration table、qtable pattern、dtype 证据、退出码和日志 hash 见 [candidate-c-experimental.json](manifests/candidate-c-experimental.json)。转换使用现有 TPU-MLIR 环境中的 `model_deploy`，目标为 `cv181x`，未重新校准，未改张量输入校验。

冻结最终评测包含 42 次模型 runner 和 42 次 C++ decode/PnP runner，退出码均为 0；结果汇总见 [final-evaluation-summary.json](results/final-evaluation-summary.json)。候选 C 的原始离线 runner 为 21/21 退出 0。原始大文件保留在 `work/`：

- [A/B/C development evaluation](../../../work/npu-aim-fps-20261102/quantization-target-shift/evaluation.json)
- [Candidate C selection receipt](../../../work/npu-aim-fps-20261102/quantization-target-shift/candidate-c.selection-receipt.json)
- [Frozen final comparison](../../../work/npu-aim-fps-20261102/quantization-target-shift/evaluation/final-comparison.json)
- [Single-slot board receipt](../../../work/npu-aim-fps-20261102/candidate-c-full/full-24hz-v2-vs-c/receipt.json)
- [BF16/C sync receipt](../../../work/npu-aim-fps-20261102/candidate-c-full/sync-bf16-vs-c/receipt.json)
- [Candidate C conversion directory](../../../work/npu-aim-fps-20261102/quantization-target-shift/candidate-c)

两个 64 帧复现副本目录共 128 个 NPZ 已按归档索引写入 NAS，并在本地 prune；模型、规范 calibration 表、heldout 帧和活动证据仍保留。归档指针与恢复索引见 [archive-index.json](manifests/archive-index.json)。源文件与交付文件 SHA 清单位于 [checksums.json](results/checksums.json)。
