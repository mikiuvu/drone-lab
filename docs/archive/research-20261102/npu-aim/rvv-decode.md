# RVV 候选预筛：生产实现与回放测量

## 结论

生产提交 `f9b89a7d6a7ee08978ea0ffd07efda84ee8a1190` 采用候选预筛与标量回退，源文件 `simulation/research/npu_armor_decode.cpp` 的 SHA-256 为 `BEF4B9B233ED12C41C8996EDCD0F71CFB242339E7F2A040C15E78282C211F6B0`。C 候选模型保持 experimental，生产默认模型仍为 BF16，默认 `pipeline_slots=1`。

固定 7 帧回放的 3 组 20 s 测量中，优化前后分别为 25.083 和 26.083 完成请求/s，提升约 3.99%；进程 CPU 均值从 20.541% 降至 18.481%，减少 2.06 个百分点。decode 均值从 1.459 ms 降至 0.321 ms，输出复制阶段保持 0 ms。运行仍未达到 30 Hz：forward 均值约 33.6 ms，是主要时间项。

优化前后使用同一 C 模型。Candidate C 在新增冻结 14 帧中与 BF16 的选中结果一致 13/14，frame 1080 不同；模型保持 experimental 和 `precision_pass=false`。本报告只评价同一模型下的软件路径一致性，不评价物理定位精度。

## 实现

- 以 32 个候选为一个块，一次检查 9 个类别行是否存在 `score >= threshold`。
- 命中的候选仍需经过原有 `armorCandidateConfidence`、颜色、关键点、几何和 NMS 后处理；误命中的候选由原有路径拒绝。
- 每块命中数达到 `ceil(VL/4)` 时才选择标量回退。该门限只决定预筛是否继续，不改变 score、颜色、几何、NMS 或检测阈值。
- 首个 dense 块直接执行原有标量完整扫描；较晚首次 dense 时保留已生成的 prefix，剩余 suffix 按原顺序标量处理一次。
- `threshold == 0`、非 RVV 构建、tensor 未按 16 B 对齐或候选数不是 4 的倍数时走原有标量路径。
- 类别最大值保持原严格 `>` 比较，NaN、同分、signed zero、稳定顺序和 NMS 语义不变。

## 构建与输入

优化前后是两个不同的板端 `algorithm_load_test` 可执行文件。两版 17 条编译命令与缓存完全相同，仅 `npu_armor_decode.cpp` 变化后重新链接；Release 编译参数包含 `-O3 -DNDEBUG -mcpu=c906fdv -std=c++17`，未引入新的 NPU 模型或检测参数。

| 对象 | 路径或名称 | SHA-256 |
|---|---|---|
| before binary | `work/npu-aim-fps-20261102/rvv-decode-board/before/algorithm_load_test.a8fce10b` | `A8FCE10B252616D9FA394B8CAFBE9B5C5AC3E2A2FB46450C42E523C1E961C806` |
| after binary | `work/npu-aim-fps-20261102/rvv-decode-board/after-build/artifacts/algorithm_load_test.68d960a5` | `68D960A57DB15953AA4BF1EDA88200B6987F01607CA5948BEAD8F84E5F6E7ECA` |
| C model | `work/npu-aim-fps-20261102/quantization-target-shift/candidate-c/infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu.cvimodel` | `C86887E0852F0BCFD86975868409557C4EC80B69ABF64CCA40A362F9CB020113` |

输入为固定 7 张 PPM 的循环回放，模型输入和输出接口未变。板端环境为 riscv64 Buildroot，`libcviruntime.so` SHA-256 为 `805BC676D86923653D0693257D420E5980019B38F6F354774B19D352883B244F`，OpenCV 运行时 4.9.0、单线程。

## 正确性

- 宿主 49/49 例与冻结旧实现逐字段位级一致，全部 guard 通过；覆盖 22 个 raw、6 个 invalid 和 21 个 synthetic case，包括 4 B 对齐非 16 B raw、6300 sparse→dense suffix。
- 板端生产 49/49 例逐字段一致，全部 guard 通过；目标 probe exit 0，cleanup 和 postflight 均为 exit 0。
- 7 帧同步门通过：检测数量、selected class/color/size/score、selected PnP 与 error 按请求顺序一致。

## 实测回放

板端按 before/after 交错顺序执行各 3 次，每轮 20 s，以 30 Hz 提交循环固定的 7 帧。图像和请求时标来自回放，完成/取回吞吐不是独特相机新画面率。

| Run | exit | completed / polled | 完成请求/s | 取回请求/s | age mean / p95 / max ms | CPU % | peak RSS KiB | Tmax °C | skip / miss |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| before-1 | 0 | 500 / 499 | 24.999871 | 24.949872 | 60.902 / 80 / 80 | 20.484 | 53860 | 61.576 | 1 / 0 |
| before-2 | 0 | 503 / 502 | 25.149862 | 25.099862 | 61.873 / 80 / 150 | 20.550 | 55268 | 64.023 | 0 / 0 |
| before-3 | 0 | 502 / 502 | 25.099868 | 25.099868 | 61.355 / 80 / 130 | 20.588 | 55196 | 64.373 | 0 / 0 |
| after-1 | 0 | 521 / 521 | 26.049883 | 26.049883 | 60.345 / 80 / 150 | 18.502 | 55412 | 62.974 | 0 / 0 |
| after-2 | 0 | 522 / 522 | 26.099878 | 26.099878 | 60.211 / 80 / 140 | 18.432 | 55228 | 63.673 | 0 / 0 |
| after-3 | 0 | 522 / 521 | 26.099869 | 26.049870 | 59.789 / 80 / 140 | 18.510 | 55240 | 64.722 | 0 / 0 |

CPU 为进程 CPU 时间 / elapsed，以单核 100% 为基准。RSS 是各轮进程 peak RSS；表中均值对应 3 个峰值，不是平均内存占用，也不包含 ION 物理内存总量。NPU 利用率为 `null`，本次没有可用 NPU 利用率数据。

所有轮次 deadline miss、errors、fatal 均为 0，且未提前停止。completed 与 polled 分开报告；少数轮次相差 1 表示采样窗口末尾有已完成结果未取回。frame-age 是回放请求提交时标到主循环取回结果的时间，包含排队与 poll 时序，不是相机曝光到结果的传感器端到端时延。

## 阶段耗时

表中为每轮均值 / p95，单位 ms，统计范围为已取回结果。p95 是分位点，少量极大值可抬高均值。

| 阶段 | before-1 | before-2 | before-3 | after-1 | after-2 | after-3 |
|---|---:|---:|---:|---:|---:|---:|
| preprocess | 2.555 / 3.652 | 2.672 / 3.757 | 2.595 / 3.673 | 2.507 / 3.658 | 2.523 / 3.640 | 2.502 / 3.590 |
| forward | 33.579 / 33.889 | 33.595 / 33.889 | 33.592 / 33.869 | 33.604 / 33.791 | 33.594 / 33.776 | 33.601 / 33.831 |
| output copy | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| decode | 1.465 / 2.569 | 1.444 / 2.497 | 1.468 / 2.585 | 0.321 / 0.396 | 0.313 / 0.398 | 0.330 / 0.421 |
| PnP | 1.793 / 2.933 | 1.943 / 2.876 | 2.007 / 3.015 | 1.793 / 2.798 | 1.753 / 2.633 | 1.778 / 2.740 |
| world | 0.018 / 0.013 | 0.015 / 0.013 | 0.016 / 0.013 | 0.014 / 0.014 | 0.016 / 0.014 | 0.014 / 0.014 |
| frame compute | 39.465 / 40.255 | 39.728 / 40.271 | 39.742 / 40.310 | 38.290 / 39.091 | 38.248 / 39.104 | 38.277 / 39.127 |

`frame_compute` 是处理线程服务时间；`frame_age` 还包含待处理等待与 poll 时序。PnP 使用参考标定参数，结果表示软件路径输出差，不是实物定位误差。

## 早期机制对照

单 tensor work probe 用于确定回退规则，不能作为生产完整管线证据。v1 在 dense 与 NaN-dense 上分别出现 13.90% 和 29.83% 的均值回归；v2 使用首块直接标量完整扫描、晚到 dense 后仅处理 suffix，消除了重复扫描。v1 的 45/45、v2 的 47/47 例均逐字段一致且 guard 通过。

| 版本 | 场景 | 候选数 | pair 数 | baseline mean / p95 ms | 候选 mean / p95 ms | mean 变化 |
|---|---|---:|---:|---:|---:|---:|
| v1 work | dense | 6300 | 30 | 2.616 / 2.653 | 2.980 / 3.016 | +13.90% |
| v1 work | NaN-dense | 6300 | 30 | 1.131 / 1.218 | 1.468 / 1.571 | +29.83% |
| v2 work | sparse | 6300 | 20 | 1.320 / 1.394 | 0.309 / 0.355 | -76.59% |
| v2 work | dense | 6300 | 20 | 2.715 / 2.796 | 2.629 / 2.677 | -3.19% |
| v2 work | NaN-dense | 6300 | 20 | 1.119 / 1.145 | 1.125 / 1.185 | +0.51% |
| v2 work | mixed | 192 | 20 | 0.489 / 0.511 | 0.518 / 0.581 | +6.06% |

混合 192 候选仍有正向均时差，不能外推为普遍提速。生产路径没有 work 原型的统计计数，生产性能只采用上表六轮完整回放。

## 证据

汇总统计见 [rvv-decode-summary.json](results/rvv-decode-summary.json)（SHA-256 `ce176c86553482a3bc424bf1f1bf9e37874909586e5cb803d6b5850ea1f90a2c`）；逐轮索引见 [rvv-decode-final-index.json](results/rvv-decode-final-index.json)（SHA-256 `35384db261114c6b035b5979d782ced0b6cb256e93b00b75fd2d94f26c0b89e1`）。work 源路径与 SHA 见 [checksums.json](results/checksums.json)。

| 内容 | 路径 | SHA-256 |
|---|---|---|
| 最终索引，含逐轮 stage/raw/exit | `work/npu-aim-fps-20261102/rvv-decode-board/ab-c-decode-6runs/final-index.json` | `35384DB261114C6B035B5979D782CED0B6CB256E93B00B75FD2D94F26C0B89E1` |
| 六轮板端 receipt | `work/npu-aim-fps-20261102/rvv-decode-board/ab-c-decode-6runs/receipt.json` | `A2DEBF5A5C513E822F97AE4FEEABCFB1F28223785E3B67128C54AE156E94C6C8` |
| 生产构建与目标验证 receipt | `work/npu-aim-fps-20261102/rvv-decode-production/receipt.json` | `2D618FD282C1A57531CD01048357DA505A5FAA66D25ED7C3AB12ABA7C0FD9300` |
| 宿主 49 例等价结果 | `work/npu-aim-fps-20261102/rvv-decode-production/host-equivalence.json` | `F89345F83594A2AE67D192C2923B03000C4D29A8BC5B5EC44699C53DA7DE3FDD` |
| v1 原始结果 | `work/npu-aim-fps-20261102/rvv-decode-proto/board-runs/npu-rvv-decode-20261101T212346Z-3a8e64cf/result.json` | `77BDDE68FF7AE52E391219D4F4BE675948FF93DDBC3E8BD064C0CCA0F8431A2A` |
| v1 规范表示 | `work/npu-aim-fps-20261102/rvv-decode-proto/board-runs/npu-rvv-decode-20261101T212346Z-3a8e64cf/result.normalized.json` | `374370D0EA87188A40CD6C493808A4061D591DDE319BEBF8A5F475ABB3F9DEE2` |
| v1 汇总 | `work/npu-aim-fps-20261102/rvv-decode-proto/board-runs/npu-rvv-decode-20261101T212346Z-3a8e64cf/summary.json` | `C25DC9E4D2EE28FF6FBCD54EE6C0C1EB039E5C41DDD7DD1B740FE89F4EF73DA6` |
| v2 原始结果 | `work/npu-aim-fps-20261102/rvv-decode-proto/board-runs/npu-rvv-decode-20261101T213854Z-8daf26a4/result.json` | `65990AAFA95916A7A3CD9F27E33159C3DD71C5CB0DE906AE1CE3B6D454141BD7` |
| v2 汇总 | `work/npu-aim-fps-20261102/rvv-decode-proto/board-runs/npu-rvv-decode-20261101T213854Z-8daf26a4/summary.json` | `85C7C95BE884D5E359A516FCE6C29BB97599518AFAA6791E74EE9668AE700935` |

v1 `result.json` 含裸 `nan`，不满足严格 JSON 的数值表示；`result.normalized.json` 仅将非有限数值改为规范表示，原始结果字节未变。
