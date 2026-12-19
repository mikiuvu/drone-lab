# 候选 D：SiLU 激活 BF16 实验

## 结论

候选 D 保持 `experimental`，`precision_pass=false`；默认模型仍为 BF16。D 未进行板端性能测试，不提供吞吐、延迟或部署结论。

## 检测差异

目标选择一致要求 BF16 参考模型与候选模型的 PnP 均有效、各自选中的 `class/color/size` 在帧内唯一且完全相同。检测关联采用同类别、同颜色和正 bbox IoU。

| 数据集 | 变体 | 目标选择一致 | 检测关联 | score 最大绝对差 | 关键点单坐标最大绝对差 | 网格变化 | 同目标 PnP 输出最大差 |
|---|---|---:|---:|---:|---:|---:|---:|
| fixed7 | INT8 v2 | 5/7 | 20/20 | 0.03125 | 4 px | 0 | 0.0358326091 m |
| fixed7 | C | 7/7 | 20/20 | 0.03125 | 4 px | 0 | 0.0358326091 m |
| fixed7 | D | 7/7 | 20/20 | 0.01953125 | 4 px | 0 | 0.0358326091 m |
| development14 | INT8 v2 | 9/14 | 38/38 | 0.09765625 | 4 px | 2 帧 | 0.0407802767 m |
| development14 | C | 14/14 | 38/38 | 0.0234375 | 4 px | 0 | 0.0407802767 m |
| development14 | D | 12/14 | 38/38 | 0.02734375 | 4 px | 1 帧 | 0.0407802767 m |
| 预冻结 evaluation14 | INT8 v2 | 8/14 | 34/34 | 0.1796875 | 4 px | 3 次 / 2 帧 | 0.0944440979 m |
| 预冻结 evaluation14 | C | 13/14 | 34/34 | 0.13671875 | 4 px | 1 帧 | 0.0944440979 m |
| 预冻结 evaluation14 | D | 12/14 | 34/34 | 0.12890625 | 4 px | 2 帧 | 0.0944440979 m |

关键点误差是单个 x 或 y 坐标分量的绝对差。PnP 数值是同目标帧上的参考模型输出差，不是实物定位误差。

候选 D 的目标选择差异：

| 数据集 | 帧 | BF16 选中 `(class,color,size,score)` | D 选中 `(class,color,size,score)` |
|---|---:|---|---|
| development | 1055 | `(3,0,0,0.953125)` | `(4,0,0,0.9375)` |
| development | 1070 | `(3,0,0,0.953125)` | `(4,0,0,0.94921875)` |
| evaluation | 822 | `(3,0,0,0.9609375)` | `(4,0,0,0.953125)` |
| evaluation | 1120 | `(3,0,0,0.9375)` | `(4,0,0,0.93359375)` |

所有参与比较的实际选中 `class/color/size` 均唯一，没有空、缺失或歧义身份。D 在开发集和新 evaluation 中仍出现目标选择差异，因此不能以 34/34 的 IoU 检测关联推导自瞄语义或精度不变。

## 数据范围

- fixed7：`[6, 300, 700, 842, 1100, 1400, 1600]`，用于候选选择。
- development14：`[18, 24, 255, 270, 655, 670, 797, 812, 1055, 1070, 1355, 1370, 1555, 1570]`，用于候选选择。
- 预冻结 evaluation14：`[0, 26, 280, 320, 680, 720, 822, 862, 1080, 1120, 1380, 1420, 1580, 1620]`。

预冻结 evaluation 与 64 个校准帧、35 个已见帧均无交集，距校准帧 41–73，距已见帧 2–10。所有数据来自同一视频，时间隔离不代表独立物理场景验证。旧 C evaluation14 已在 C 评估中使用，不作为 D 的独立最终集。

## 量化机制与 dtype

D 以 INT8 v2 的固定 MLIR、权重和校准表为基础，仅追加以下两个 BF16 pattern：

```text
/model.22/cvarmor.0/cvarmor.0.1/act/Sigmoid_output_0_Sigmoid BF16
/model.22/cvarmor.0/cvarmor.0.1/act/Mul_output_0_Mul BF16
```

未追加 Conv 权重 BF16 pattern。编译产物的实际 dtype 为：

- `.1` split Conv 权重为 INT8。
- `.1` Conv 输出为 INT8，QSCALE 为 `0.36063123700787403`。
- `.1` Conv 输出随后转换为 BF16。
- SiLU 的两个 slope table 为 BF16，`LutBF16` 输出为 BF16。
- `.2` logits Conv 权重和输入均为 BF16。
- SiLU 结果到 `.2` Conv 之间没有 BF16→INT8 回转。

转换日志保留一条 warning：

```text
Warning: inf in calibration result, check your dataset or model! op name: # mlir:
```

现有明文源码无法可靠确定该 warning 的发出函数和触发条件；`#` 与 header 文本吻合只是线索。

## 构建与接口

| 操作 | 结果 |
|---|---:|
| `model_deploy` | exit 0 |
| `model_tool --info` | exit 0 |
| `model_tool --chip` | exit 0，`For cv181x chip ONLY` |
| D 模型 runner，21 个选择帧 | 21/21 exit 0 |
| D actual C++ decode/PnP，21 个选择帧 | 21/21 exit 0 |
| 新 evaluation runner，4 模型 × 14 帧 | 56/56 exit 0 |
| 新 evaluation actual decode/PnP，56 个输出 | 56/56 exit 0 |

| 项目 | 契约 |
|---|---|
| 模型输入 | `images`，BF16，`1x3x480x640`，QSCALE 1.0 |
| 离线输入 | RGB、NCHW float32 NPZ，`/255`，双线性缩放，保持比例居中 padding 124 |
| 模型输出 | `graph_output_cast_0_Concat_f32`，FP32，`1x21x6300x1`，QSCALE 1.0 |
| 解码布局 | feature-major `21x6300`，132300 个 FP32 值 |

全部 77 份 D/新 evaluation 原始输出均为 132300 个有限 FP32 值，NaN、正无穷和负无穷均为 0。

## 模型与证据

| 对象 | SHA-256 |
|---|---|
| D 模型，3,587,160 bytes | `086043c3a6ea40147c9198873ce02c04feb1de37728287656b6f6edbb3775909` |
| D qtable，1,863 bytes | `6deba0d5a317d60bd77f20af924e77fd06fcb684bed8e82947f03b2356b400cb` |
| INT8 v2 模型 | `01b512b47031c4f73ec1194ab13e10a887b1f53dc6a4a2fd7b63e1b642ebfb47` |
| BF16 baseline 模型 | `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| C 模型 | `c86887e0852f0bcfd86975868409557c4ec80b69abf64cca40a362f9cb020113` |
| 源视频 | `a1e2f8ba8aeed2843bd5e6b6aa6f75aab7089eb061dc8baf0eee2c904c4e8c1d` |
| 原始 ONNX | `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e` |
| 固定 MLIR | `4410f6f4247eab90ba532eaa1b69de359c609db89c1204daaf74a34f8068c28a` |
| 固定权重 | `bd6884258ac5e6b403588e2174068e8b2198cc30a1f3eb427736cf4d0a697976` |
| 校准表 | `ad86f5856ed73d01c3d6686d7132f1de1ebf0355fcc7324193f5c209a78f90a0` |

完整原始退出码、命令和日志 SHA 见 [candidate-d-receipt.json](manifests/candidate-d-receipt.json)；dtype 行证据见 [dtype-audit.json](results/dtype-audit.json)；选中身份审计见 [selection-identity-audit-summary.json](results/selection-identity-audit-summary.json)；冻结帧索引见 [evaluation-index-frozen.json](manifests/evaluation-index-frozen.json)；紧凑指标见 [candidate-d-summary.json](results/candidate-d-summary.json)。
