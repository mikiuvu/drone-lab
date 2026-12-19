# 无人机装甲检测 NPU 迁移预研

## 研究问题

把无人机自瞄的装甲检测从 CPU 迁移到 LicheeRV Nano 的 CVITEK TPU，需要回答三件事：板卡与运行时能否真正执行上游装甲模型转换出的 cvimodel；转换后模型对输入的通道、归一化与布局要求是什么；迁移后预处理、推理与解码各阶段的实际耗时、整链频率与资源占用是多少。

## 板卡与运行时核验

| 项目 | 实测值 |
| --- | --- |
| SoC | 设备树 `cvitek,cv181x`，型号 `LicheeRv Nano`，`rv64imafdvcsu` |
| 内核 | `Linux 5.10.4-tag- #14 PREEMPT Thu Jan 22 14:08:28 CST 2026 riscv64` |
| 板卡镜像 | `2026-01-22-14-17-d4003f.img` |
| 可见内存 | `MemTotal 130868 kB`（128 MiB）；内核记录 `present:260096kB managed:130868kB` |
| CMA | `CmaTotal 0 kB`，`nr_free_cma 0`，dmesg `0 pages cma reserved` |
| NPU 内存机制 | CVITEK ION 堆，非 CMA；ION 保留区 `size=0x06900000`（105.0 MiB） |
| TPU 驱动 | 模块 `soph_tpu`，设备 `/dev/cvi-tpu0`（246:0），寄存器 `0c100000 tdma`、`0c101000 tiu` |
| 运行时库 | `/usr/bin/lib/libcviruntime.so`(505536 B)、`libcvikernel.so`、`libcvimath.so`、`libcnpy.so` |
| SDK 标记 | `/mnt/system/sdk-release` 内容 `SDK_VERSION=musl_riscv64` |
| 板端头文件 | 无 `cviruntime.h`、无 `cvikernel*.h` |

板卡自带样例 `/usr/bin/nn_yolov5` 加载 `/usr/bin/yolov5s_224_int8.cvimodel` 成功，日志给出 `version: 1.4.0`、`Build at 2024-01-25 18:52:31 For platform cv181x`，检测输出 `cat score 0.561159`。该 `1.4.0` 与本次转换产物一致：`CVI_NN_GetModelVersion` 在本板读出 `model_version=1.4`，即它是 cvimodel 文件格式版本，由 `model_deploy.py --model_version` 控制，本板 `libcviruntime.so` 接受该格式版本。

## 上游模型与固定 commit

上游仓库 `SZURPVision/26_NNDeployment_Lib_and_Detection_Models` 按固定 commit 浅克隆。许可证原文见同目录 `SZURPVision-LICENSE.txt`。

| 项目 | 实测值 |
| --- | --- |
| commit | `ccb5dfe09696edeea445ffb8f99adaa7c383ec3a`（2026-08-31，`main`） |
| 许可证 | 根目录 `LICENSE`，MIT，版权 `SZURPVision` (2026) |
| 后端 | 构建时二选一：OpenVINO（默认）或 TensorRT；README 声明 Linux x86_64、Ubuntu 22.04 已验证 |
| 装甲模型 | `Infantry-v5n-20250725`（`1x3x640x640` → `1x25200x22`）与 `Infantry-v8n-20260726`（`1x3x480x640` → `1x21x6300`） |

本次使用 v8 模型的 ONNX 文件：

| 项目 | 实测值 |
| --- | --- |
| 路径 | `所有模型/onnx/Infantry-v8n-fp16-20260726-D1.8w-B16.onnx` |
| 大小 / SHA256 | 6,429,469 字节 / `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e` |
| IR / opset / producer | `ir_version 10` / `ai.onnx 22` / `pytorch 2.9.1` |
| 输入 | `images` `[1, 3, 480, 640]` FLOAT |
| 输出 | `output0` `[1, 21, 6300]` FLOAT |
| 初始化张量 | 147 个 FLOAT16、8 个 INT64、1 个 FLOAT |

上游 README 声明的 v8-21 契约：每候选 21 通道，`0-3` 蓝/红/白/紫颜色 Sigmoid 得分，`4-12` 9 类装甲板 Sigmoid 得分，`13-20` 四关键点 `(x,y)`；预处理为等比缩放 `s = min(Wt/Wo, Ht/Ho)`、居中填充 BGR `(124,124,124)`、关键点逆变换到原图坐标；装甲板 NMS IoU 阈值 0.2。README 性能表来自 Intel NUC13 与 RTX 4090，与本板卡无关。

## 转换链

使用官方 TPU-MLIR wheel `tpu-mlir==1.30.2`（PyPI，TPU-MLIR Team，BSD-2-Clause），对应仓库 tag `v1.30.2` = `ecc9dd6c32e79517807610c51a9bbfdd66c41029`；该版本 `model_deploy.py --chip` 选项包含 `cv181x`。运行头文件取自同一 commit 的 `third_party/CV18xx/include/cviruntime.h`。复现入口为 `scripts/convert_npu_armor.py`，命令等价于：

```bash
model_transform --model_name infantry_v8n --model_def <onnx> \
  --input_shapes '[[1,3,480,640]]' --input_types float32 --mlir infantry_v8n.mlir
run_calibration infantry_v8n.mlir --dataset <calibration_dir> --input_num 64 \
  --chip cv181x --cali_method kl -o infantry_v8n_cv181x_cali_table
model_deploy --mlir infantry_v8n.mlir --chip cv181x --quantize BF16 --model <bf16.cvimodel>
model_deploy --mlir infantry_v8n.mlir --chip cv181x --quantize INT8 \
  --calibration_table infantry_v8n_cv181x_cali_table --model <int8.cvimodel>
```

校准集为固定上游测试视频 `测试视频/装甲板.mp4` 的 64 帧，步长 24 自 0 起，验证帧 842 前后 60 帧被排除（帧号在 768 之后直接跳到 913），末帧 1633；按上游契约预处理为 RGB NCHW 0..1 的 npz，不经图像预处理直接作为网络输入。验证集为互不相交的 6 帧：6、300、700、1100、1400、1600。校准与验证帧索引记录在 `build/npu-handoff/tpumlir/dataset-manifest.json`。

## 产物

| 产物 | 大小 | SHA256 |
| --- | ---: | --- |
| BF16 cvimodel | 7,675,896 | `75ad536cfd395481061023f900dc902e57f19f019901c221cdaca4bc8ae46e1a` |
| INT8 cvimodel | 3,501,512 | `b6c497fe1342880d3ef271b777bcbb0dd6eb352014fb5b3c1e8c7d0d541c0ca2` |
| INT8 + BF16 头 cvimodel | 3,514,544 | `193027486331907a914620ef30aafe8eb3b16c9531b845c1dbc74caceb8c8b90` |
| 常驻 runner（riscv64 musl） | 79,272 | `8c458cec596d4d7232a12ac4dcf668e4ba3d1a12d0b801da4bb2138ef6ccd8a4` |

模型与 runner 二进制保存在 `build/npu-handoff/tpumlir/`，不入库。

上表的 runner 由 `scripts/build_npu_runner.py` 生成。下节的计时与检测数据由上一版 runner 采集，其二进制 SHA256 为 `7f80fc08b812334308b0ceb377aa9e40260ca5d2214b7d2a6c66c388322c9486`；两版仅 `pnp` 字段的说明文字不同，代码路径一致。

复现验证：在全新的工作目录用默认参数运行 `scripts/convert_npu_armor.py`，生成的校准帧索引与验证帧索引和上表所用集合完全一致，产物张量表逐行相同（2566 行），两个 cvimodel 大小相同且仅 21 个字节不同（头部构建时间戳区域），因此 cvimodel 的 SHA256 随构建时间变化，图结构与量化配置不随构建变化。

## 输入输出合同

合同由转换产物与实机张量共同确定，不依赖 `top.Input` 的元数据推断。

`infantry_v8n_cv181x_bf16_final.mlir` 中 `top.Input` 带 `do_preprocess = true`、`pixel_format = "bgr"`、`mean = [0,0,0]`、`scale = [1,1,1]`、`pad_value = 0`，但该算子的结果没有被任何后继使用；实际数据路径是 `%arg0 : tensor<1x3x480x640xf32>` 直接进入 `tpu.Cast` 转 `bf16`。这些预处理元数据未生效。

板端 `CVI_NN_GetInputOutputTensors` 实测：

| 张量 | name | shape | fmt | count | mem_size |
| --- | --- | --- | --- | --- | --- |
| 输入 | `images` | `1,3,480,640` | `fp32` | 921600 | 3686400 |
| 输出 | `graph_output_cast_0_Concat_f32` | `1,21,6300,1` | `fp32` | 132300 | 529200 |

唯一合同：调用方按上游契约在 CPU 侧完成等比缩放、居中填充 BGR `(124,124,124)`、`BGR→RGB`、除以 255，提供 `RGB NCHW float 0..1`；运行时只做 `f32→bf16` 转换，不做通道交换、均值方差或填充。输出为 `fp32` 的 `21x6300` 行主序张量，特征顺序为颜色(4)|类别(9)|关键点(8)。

## 数值验证

6 个验证帧，每帧 132300 个输出元素，按输出分组比较板端 cvimodel 与 ONNX 参考。分组比较避免大坐标值主导整张量指标。

BF16（板端 vs ONNX）：

| 分组 | 最大绝对差 | 平均绝对差 | P99 绝对差 | 余弦相似度 |
| --- | ---: | ---: | ---: | ---: |
| 颜色 `[0,4)` | 0.004 – 0.031 | ≈5e-06 | ≈2e-05 | ≥0.99988 |
| 类别 `[4,13)` | 0.003 – 0.033 | ≈9e-06 | ≈2e-04 | ≥0.99984 |
| 关键点 `[13,21)` | 6.6 – 15.8 px | 0.56 – 0.70 px | 2.5 – 5.0 px | ≥0.99999 |

高分候选（ONNX 类别得分 > 0.5）在 6 帧上共 32 个，BF16 板端类别 argmax 与 ONNX 全部一致（32/32），检测数分别为 3、3、2、3、3、3，与 ONNX 参考解码结果一致。误差集中在关键点回归通道，颜色与类别分支基本一致，符合 bf16 精度特征。最佳线性拟合斜率 `0.99989`，排除系统性缩放偏差；颜色通道按原序比较的平均绝对差 `4.77e-06`，按对调比较为 `7.15e-04`，相差约 150 倍，排除通道置换。BGR 负对照除数值误差更大外，颜色判别从 `color_id 0`（蓝）翻转为 `color_id 1`（红），确认输入按 RGB 解释。

INT8（板端 vs ONNX）：

| 分组 | 最大绝对差 | 平均绝对差 | 余弦相似度 |
| --- | ---: | ---: | ---: |
| 颜色 `[0,4)` | 0.92 – 0.94 | ≈3e-04 | 0.000000 |
| 类别 `[4,13)` | 0.95 – 0.96 | ≈1e-04 | 0.000000 |
| 关键点 `[13,21)` | 214 – 284 px | ≈28 px | ≈0.9928 |

INT8 输出的颜色与类别通道余弦为 0，高分候选的板端类别得分全为 0.0，6 帧全部 0 检测。根因是输出拼接张量使用单一 int8 尺度：`graph_output_cast_0_Concat` 的 `qscale` 为 `4.935777`，而颜色与类别分支取值在 0..1、关键点取值到数百 px，`0.95 / 4.935777` 量化后为 0，概率被压成零。`/model.22/Sigmoid_output_0_Sigmoid`（颜色）与 `/model.22/Sigmoid_1_output_0_Sigmoid`（类别）的 int8 尺度同为 `4.935777`，`/model.22/Concat_2_output_0_Concat`（类别）为 `8.253506`，均与 0..1 值域不符。

按官方 `--quantize_table`（格式 `<op_name> <quantize_mode>`，取自同 commit `regression/cali_tables/yolov8s_qtable`）把尾部保持 BF16：

```
/model.22/Sigmoid_output_0_Sigmoid BF16
/model.22/Sigmoid_1_output_0_Sigmoid BF16
/model.22/Concat_output_0_Concat BF16
/model.22/Concat_1_output_0_Concat BF16
/model.22/Concat_2_output_0_Concat BF16
graph_output_cast_0_Concat BF16
```

转换产物张量表确认这些算子已为 `bf16`。混合精度结果：6 帧检测数恢复为 3、3、2、3、3、3，类别 argmax 与 ONNX 一致（32/32），关键点平均绝对差 3.7 – 4.8 px、P99 29 – 44 px。但类别得分被截断为恒定 `0.5000`，未选中类别出现 `0.0003` 串扰，概率失去区分度。本次未采集该分支的中间 logits，因此只能确认现象，不能据此断定成因；一种推测是产生 Sigmoid 输入的量化使其预激活饱和。混合精度恢复了检测判定，未恢复置信度，因此同样不作为可用方案。阈值保持默认 0.5，未通过降低阈值规避该失效。

结论：BF16 是当前唯一可用基线；INT8 在本模型与本运行时上不可用，限制为输出拼接共享 int8 尺度与 Sigmoid 前 int8 饱和，保持尾部 BF16 只能恢复类别判定、不能恢复置信度。

## 常驻推理实测

离线回放，非相机实时采集。板端 `npu_forward_runner` 常驻加载模型一次，10 次预热后统计 200 次循环，逐阶段计时（单位 ms）：

| 模型 | 预处理 平均 | TPU 前向 平均 | 解码 平均 | 整链 平均帧 | 整链 Hz | 进程 CPU 占单核 | 整机 busy | RSS 峰值 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| BF16 | 36.72 | 113.46 | 1.58 | 152.29 | 6.566 | 25.67% | 25.84% | 8312 kB |
| INT8 | 36.81 | 96.65 | 1.55 | 135.55 | 7.377 | 80.51% | 80.81% | 8272 kB |
| INT8 + BF16 头 | 36.85 | 97.24 | 1.59 | 136.22 | 7.341 | 80.20% | 80.49% | 8268 kB |

整链 Hz 为 `iterations / 测量窗口墙钟`，不是前向阶段频率。BF16 前向阶段频率 8.81 Hz，整链 6.566 Hz。测量窗口内采样点：BF16 温度 62.6 → 65.8 °C，INT8 温度 65.1 → 65.4 °C；三者 ION carveout 高水位均恒为 16,650,240 字节；loadavg 在 3.0 – 3.5 之间。这些为窗口前后采样点，非峰值。

预处理在 letterbox 缩放比例为 1.0、无填充时由 258.69 ms 降至 36.72 ms。前向在 BF16 与 INT8 之间仅相差约 15%，且 INT8 的进程 CPU 占比升至约 80%，说明 INT8 并未带来接近线性比的加速。

前向本身为 96.6 – 113.5 ms（8.8 – 10.3 Hz），所测配置（480x640、单进程、离线回放）整链未达到 15 Hz。本报告不据此推断该硬件在其他实现下的上限；要提升频率可考虑降低输入分辨率并重新评估精度代价。

## 检测输出

BF16 在固定回放帧（上游 `测试视频/装甲板.mp4` 第 842 帧）上输出 3 个装甲板：`class_id 3 score 0.9648`、`class_id 4 score 0.9531`、`class_id 1 score 0.9219`，颜色均为 `color_id 0`。6 个验证帧上分别输出 3、3、2、3、3、3 个目标，类别与 ONNX 参考一致。

PnP 未接入。当前检测链在 2D 上成功输出四关键点；模型训练所用的物理点定义尚未确认，它与既有 `companion::RmArmorDetection::corners`（灯条中心端点）的对应关系需要显式相机与物理点配置来确认，因此不用未确认的对象点硬接。`npu_forward_runner` 提供可直接调用的检测观测（类别、颜色、尺寸、置信度、四角原图坐标），空检测帧明确标注 PnP 阶段未运行。

## 复现入口

| 用途 | 入口 |
| --- | --- |
| 交叉编译板端 runner | `scripts/build_npu_runner.py` |
| 生成校准集与验证集 | `scripts/npu_armor_datasets.py` |
| ONNX 到 cvimodel 转换 | `scripts/convert_npu_armor.py` |
| 板端常驻前向与负载采集 | `scripts/run_npu_forward.py` |
| 分组张量比较 | `scripts/compare_npu_tensors.py` |

运行环境为 Windows 主机加 WSL2 Ubuntu 22.04（x86_64）；交叉工具链为 `riscv64-unknown-linux-musl-g++`（GCC 10.2.0）。板端经 `root@10.132.85.1` 以 paramiko 连接，主机密钥来自 `downloads/nano-ram-recovery/known_hosts`。

## 局限

- 结论来自固定测试视频的离线回放，未覆盖多帧序列、相机链路与飞控闭环。
- 前向延迟在 BF16 与 INT8 之间差距有限，未定位 TPU 侧瓶颈的具体来源。
- INT8 与混合精度方案不可用，本报告不给出可用的量化加速结论。
- PnP 与跟踪未接入，本报告不含姿态解算结果。
- 主机模拟器前向约 5016 ms，是仿真器性能，不代表板端。
- 所有结论来自 LicheeRV Nano 实机，未使用其他硬件数据。

## 下一步

1. 以 BF16 作为可用基线接入项目视觉结果接口，并对空检测帧标注后续阶段未运行。
2. 需要更高频率时评估降低输入分辨率的精度代价，与 BF16 基线在相同验证帧上比较检测与关键点变化。
3. 确认模型训练物理点定义并提供显式相机/物理点配置后接入 PnP。
4. 在同一输入下与 CPU 路径对比精度与耗时，明确不同检测算法的精度差异，不声称等精度加速。
