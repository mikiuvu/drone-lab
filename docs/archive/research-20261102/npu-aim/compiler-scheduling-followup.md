# 编译调度后续验证

表内“均值（范围）”均为三次运行均值和单跑最小–最大值；CPU 为进程 CPU 时间/elapsed，以单核 100% 为基准。

## Candidate C strategy2

### 结论

不采用 Candidate C strategy2。固定七帧回放上，strategy2 与 strategy1 的 raw 输出完全一致；六跑完整管线中，完成视觉结果 FPS 仅从 26.316516 变为 26.333201（+0.016685，+0.0634%），两组单跑范围重叠。forward、CPU、帧龄和 RSS 没有形成一致收益。Candidate C 继续使用 strategy1，保持 `experimental`、`precision_pass=false`；转换脚本默认 BF16，部署模型由 `model_path` 指定，`pipeline_slots` 默认 1。

### 编译与等价门

strategy2 使用 Candidate C 的固定 MLIR、权重、校准表和 qtable，仅将层调度搜索改为 `--shape_secs_search_strategy 2`。编译为 TPU-MLIR 1.30.2、MLIR v1.30.2-20260831、cvimodel 1.4.0，`model_deploy` exit 0，日志确认 `sc_method_search_better_v2` 生效。模型 SHA-256 为 `bd531f1d18ef35ed57678165c43cfa82dc01995d96bc8e85f89ee3fedaf02fa3`，输入 BF16 `1x3x480x640`，输出 FP32 `1x21x6300x1`，输入输出 qscale 均为 1.0。编译器估算 cycle 从 31,227,137 变为 31,136,370；估算值不作为运行时性能证据。

板端 raw gate 使用 `npu_forward_runner` SHA-256 `849391a17808fbf88f9b72af717fdd69be0028b77bb825053861a6d6def3ead4`。输入是 RGB HWC uint8，每帧 921600 B，通过 `--image-rgb` 转换。每帧输出 132300 个 FP32 值，按 little-endian `uint32` 比较；7/7 帧、共 926100 个元素零差异。14 次 runner 与 14 次 host helper 均 exit 0。helper SHA-256 为 `a626c7e62d0780bffe585d4a5d86c6beb12bb346ca6a86a1b37f59ec6157fa05`，在 OpenCV 4.5.4 下按 binary64 比较 detection、NMS 后顺序、selected target 和 PnP 字段，7/7 一致。该检查不代表实机泛化精度或板端 PnP 逐位一致。

### 完整管线六跑

完整管线对照固定 Release binary `68d960a57db15953aa4bf1eda88200b6987f01607ca5948bead8f84e5f6e7eca`、七张 PPM、pose、terrain、配置和 `pipeline_slots=1`，仅替换模型路径。每组三次，按 ABBAAB 运行，每次独立进程 20 s；camera 30 Hz、ToF 每路 15 Hz、`frames_preload=1`。case 别名固定为 `baseline = C strategy1`、`strategy1 = C strategy2`。

| 指标 | C strategy1 | C strategy2 | 变化 |
|---|---:|---:|---:|
| 完成视觉结果 FPS，均值（范围） | 26.316516（26.199861–26.399829） | 26.333201（26.299873–26.349871） | +0.016685（+0.0634%） |
| CPU，均值（范围） | 18.5893%（18.5196–18.7247%） | 18.6358%（18.5469–18.7864%） | +0.0465 pp |
| forward mean（范围） | 33.24498 ms（33.23941–33.25120） | 33.24628 ms（33.23411–33.25246） | +0.00130 ms |
| frame age mean（范围） | 59.51790 ms（59.33586–59.65844） | 59.61393 ms（59.54459–59.67742） | +0.09603 ms |
| 帧龄 p95 范围 / 最大值 | 70–80 ms / 150 ms | 80 ms / 140 ms | 分布重叠 |
| 峰值 RSS，均值（范围） | 54802.7 KiB（53792–55356） | 55252.0 KiB（54944–55492） | +449.3 KiB |

六次运行均 exit 0；cleanup 和最终进程检查通过。errors、fatal、deadline miss、skipped tick、future 和 result replacement 均为 0。`pending_replaced` 在 strategy1 为 75/71/71，在 strategy2 为 71/71/71。strategy1 第 1 跑记录 `stale=1`，其余五跑为 0。

## BF16 strategy1

### 结论

BF16 strategy1 可作为可选编译策略：固定七帧 raw 输出与历史模型一致，六跑完成视觉结果 FPS 从 8.483295 变为 8.549961（+0.066665，+0.7858%），forward mean 降低 0.635761 ms。收益较小，历史模型和默认文件保持不变。该结果只覆盖固定七帧回放、单槽和 20 s 进程窗口。

### 编译依据与等价门

历史模型为 [infantry_v8n_cv181x_BF16_quantinput.cvimodel](../../../build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel)，SHA-256 `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88`；strategy1 模型为 [infantry_v8n_cv181x_BF16_quantinput_strategy1.cvimodel](../../../work/npu-aim-fps-20261102/bf16-forward-strategy1/build/infantry_v8n_cv181x_BF16_quantinput_strategy1.cvimodel)，SHA-256 `ce6bfed41ef0fb263c026f70b0a9e4e2d637e9a715d6ecd4b241949d5b1f42e6`。两者使用同一 BF16 源材料：ONNX `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e`、顶层 MLIR/quantinput MLIR `4410f6f4247eab90ba532eaa1b69de359c609db89c1204daaf74a34f8068c28a`、权重 NPZ `bd6884258ac5e6b403588e2174068e8b2198cc30a1f3eb427736cf4d0a697976`。新模型仅增加 `--shape_secs_search_strategy 1`；完整 argv 见 [BF16 build receipt](../../../work/npu-aim-fps-20261102/bf16-forward-strategy1/receipts/build-receipt.json)。编译 exit 0，host 模型接口一致：输入 BF16 `1x3x480x640`，输出 FP32 `1x21x6300x1`。

工具版本同为 v1.30.2-20260831；历史 tool executable 的 SHA-256 未保存，因此历史构建的可复现性仅由版本、mtime、参考文件和源材料约束。

板端 raw gate 使用同一 `npu_forward_runner` `849391a17808fbf88f9b72af717fdd69be0028b77bb825053861a6d6def3ead4`，输入为 RGB HWC uint8 并经 `--image-rgb` 转换。7/7 帧逐 `uint32` 位模式一致，共 926100 个元素、零差异；14 次 runner 与 14 次 host helper 均 exit 0，helper 按 binary64 比较后 7/7 一致。TPU 模拟器另行验证 7/7 帧数值一致；模拟器结果只作初筛，不用于速度结论。

### 完整管线六跑

完整管线固定同一 Release binary `68d960a57db15953aa4bf1eda88200b6987f01607ca5948bead8f84e5f6e7eca`、七张 PPM、pose、terrain、配置和 `pipeline_slots=1`，按 ABBAAB 各跑三次，每次 20 s；camera 30 Hz、ToF 每路 15 Hz、`frames_preload=1`。

| 指标 | historical BF16 | BF16 strategy1 | 变化 |
|---|---:|---:|---:|
| 完成视觉结果 FPS，均值（范围） | 8.483295（8.449964–8.499961） | 8.549961（8.549959–8.549963） | +0.066665（+0.7858%） |
| CPU，均值（范围） | 10.5235%（10.4178–10.6558%） | 10.5175%（10.4065–10.7046%） | -0.0060 pp |
| forward mean（范围） | 111.95128 ms（111.94401–111.96060） | 111.31552 ms（111.29723–111.34987） | -0.63576 ms |
| frame age mean（范围） | 139.05369 ms（138.69048–139.52941） | 138.26511 ms（138.12866–138.47953） | -0.78858 ms |
| 帧龄 p95 范围 / 最大值 | 150–160 ms / 230 ms | 160 ms / 220 ms | 分布重叠 |
| 峰值 RSS，均值（范围） | 54700.0 KiB（53568–55300） | 55473.3 KiB（55324–55596） | +773.3 KiB |

六次运行均 exit 0；cleanup 和最终进程检查通过。errors、fatal 与 result replacement 均为 0。historical 第 1 跑为 `skipped_ticks=1`、`deadline_misses=1`、`stale=1`，其余五跑为 0；最高温度两边均为 65.072 °C。

## BF16 strategy2

### 结论

BF16 strategy2 可作为可选编译策略：固定七帧 raw 输出与 strategy1 一致；六跑完成视觉结果 FPS 从 8.533296 变为 8.799960（+3.1250%），forward mean 从 111.308727 ms 降至 108.243171 ms（-2.7541%）。候选不替换历史 BF16 文件；结果只覆盖固定七帧回放、单槽和 20 s 独立进程窗口。

### 编译依据与等价门

沿用 strategy1 的 BF16 源材料：ONNX `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e`、MLIR `4410f6f4247eab90ba532eaa1b69de359c609db89c1204daaf74a34f8068c28a`、权重 `bd6884258ac5e6b403588e2174068e8b2198cc30a1f3eb427736cf4d0a697976`，仅改 `--shape_secs_search_strategy 2`。模型为 [strategy2 cvimodel](../../../work/npu-aim-fps-20261102/bf16-forward-strategy2/build/infantry_v8n_cv181x_BF16_quantinput_strategy2.cvimodel)，SHA-256 `b3eff88e23a7267b277aabb28fe47f52885f15e89f859a3739a1419248f989d0`；构建 exit 0，argv 见 [build receipt](../../../work/npu-aim-fps-20261102/bf16-forward-strategy2/receipts/build-receipt.json)。输入 BF16 `1x3x480x640`，输出 FP32 `1x21x6300x1`。

板端 raw gate 使用 `npu_forward_runner` `849391a17808fbf88f9b72af717fdd69be0028b77bb825053861a6d6def3ead4` 和 RGB HWC uint8 `--image-rgb` 输入。7/7 帧逐 `uint32` 一致，共 926100 个元素、零差异；14 次 runner 与 14 次 host helper 均 exit 0，OpenCV 4.5.4 下 binary64 比较 7/7 一致。该门只覆盖这七帧。

### 完整管线六跑

固定同一 Release binary `68d960a57db15953aa4bf1eda88200b6987f01607ca5948bead8f84e5f6e7eca`、七张 PPM、pose、terrain、配置和 `pipeline_slots=1`，仅替换模型。两模型各三次 ABBAAB，每次独立进程 20 s；camera 30 Hz、ToF 每路 15 Hz、`frames_preload=1`。

| 指标 | BF16 strategy1 | BF16 strategy2 | 变化 |
|---|---:|---:|---:|
| 完成视觉结果 FPS，均值（范围） | 8.533296（8.499963–8.549963） | 8.799960（8.799960–8.799960） | +0.266664（+3.1250%） |
| CPU，均值（范围） | 10.5470%（10.4015–10.7754%） | 10.5129%（10.4814–10.5342%） | -0.0342 pp |
| forward mean（p95 范围） | 111.308727 ms（111.39052–111.46776 ms） | 108.243171 ms（108.29492–108.33720 ms） | -3.065556 ms（-2.7541%） |
| frame age mean | 138.159567 ms | 135.359848 ms | -2.799719 ms |
| 帧龄 p95 范围 / 最大值 | 160 ms / 220 ms | 150 ms / 230 ms | 分布重叠 |
| 峰值 RSS，均值（范围） | 54533.3 KiB（52756–55440） | 55352.0 KiB（55252–55412） | +818.7 KiB |

六次运行均 exit 0；cleanup 和最终进程检查通过。errors、fatal、result replacement 均为 0。strategy1 第 1 跑为 `skipped_ticks=3`、`stale=1`、`deadline_misses=1`；strategy2 第 3 跑 `deadline_misses=1`。`pending_replaced` 各为 428/427/427 和 422/422/422；最高温度 65.072/65.421 °C，NPU 利用率 `null`，编译器 cycle 估算不作为运行时性能证据。

## 证据

| 证据 | SHA-256 |
|---|---|
| [C strategy2 证据索引](../../../work/npu-aim-fps-20261102/npu-forward-strategy2/fullchain-ab/index.json) | `86ce29e209d572bc7aaf6f43dbc9e4dcbede1cbf81109e1977af3f8ddf4d15c6` |
| [C strategy2 六跑 annotated receipt](../../../work/npu-aim-fps-20261102/npu-forward-strategy2/fullchain-ab/sessions/strategy1-vs-strategy2-abbaab/receipt.json) | `4bca8bbe1c30449e7cde4b78d7e814f916d771ef8e337fdadf3340fa166e20e9` |
| [BF16 strategy1 七帧 raw 与 host 下游门](../../../work/npu-aim-fps-20261102/bf16-forward-strategy1/board-gate/sessions/20261102T081439-646a60d4/receipt.json) | `27d97c056f94f3139e08c46f3a4188fae749b586152b5a349166766d0c108050` |
| [BF16 strategy1 模拟器初筛](../../../work/npu-aim-fps-20261102/bf16-forward-strategy1/offline-gate/results-v2/gate-summary.json) | `6a95612dcaaaa94547d0827422bcad5bf2a793da694ea6f7b1898e4546800cec` |
| [BF16 strategy2 最终索引与六跑摘要](../../../work/npu-aim-fps-20261102/bf16-forward-strategy2/fullchain-ab/sessions/20261102T103024-bf16s1-s2/final-manifest.json) | `9dbbd70efff7e2d72898cbbcd1c409971397e2675b421241a7f3cf67abafb95b` |
| [BF16 strategy2 独立校验回执](../../../work/npu-aim-fps-20261102/bf16-forward-strategy2/fullchain-ab/sessions/20261102T103024-bf16s1-s2/validation-receipt.json) | `4e5ab3cccafd9763044940a64ae7aabf9e1c427a5f4ae935523f3c92a31349a2` |

## 输出合同与运行库接口

`v8-21` 的 21 行由颜色 4 行、类别 9 行和四个关键点坐标 8 行组成。固定 ONNX 图审计确认输出前四行来自 `cvcolor`，其后是 `cvarmor` 和 `cv4`，与上游提交 `ccb5dfe` 的 README 中的输出合同一致；图证据见 [ONNX 图审计](../../../work/npu-aim-fps-20261102/unused-head-onnx-audit/graph-receipt.json)（`04c24b5e…`）。

前四行参与颜色 argmax、有限值和己方颜色过滤。bbox 由关键点行 `13..20` 重新生成，不是 raw 前四行；删除颜色分支或将其置零会改变候选过滤和最终检测。本地解码与下游消费路径见 [consumer audit](../../../work/npu-aim-fps-20261102/unused-head-consumer-audit/consumer-audit.md)。

板端 idle 快照中，CPU `cpufreq` 和 `/sys/class/devfreq/*` 路径不存在；`clk_tpu` 为 700 MHz，`clk_tpu_fab` 为 900 MHz，二者使能计数均为 0。`soc_thermal_0` 为 55.982 °C，cooling 当前状态为 0。该快照不能推断负载下的限频或额定最大值，证据见 [clock receipt](../../../work/npu-aim-fps-20261102/board-frequency-audit/receipt.json)（`f7a51f84…`）。

公开且非弃用的 `CVI_NN_SetConfig` varargs 合同为 all-tensor（`bool`）和 program index（`unsigned int`），未包含 PMU 枚举。PMU 名称只出现在运行库二进制字符串中，缺少开关值、读取时机、buffer 格式、单位和 CV181X 支持合同，因此 NPU 利用率保持 `unavailable`；接口证据见 [runtime profile receipt](../../../work/npu-aim-fps-20261102/runtime-profile-interface-audit/interface-receipt.json)（`7565f57d…`）。
