# RV Nano 双槽 NPU 视觉管线板端评估

## 范围与条件

测量对象是 `c6297064…` Release binary，在 LicheeRv Nano 上使用七帧 640×480 PPM 回放；完整 SHA-256 见证据索引。模型保持分离：默认 BF16 `dab544…`、实验 INT8 v2 `01b512…`、实验 Candidate C `c86887…`。相机和物理标定未接入，PnP 仅用于算法路径、成本和软件一致性，不构成实物定位精度结论。

每次运行都是独立进程。`elapsed_s` 的 20 s 分母从 `Workload` 构造完成后开始；模型加载、fixture 构造和七帧预加载发生在计时前。外层进程耗时约 26 s，不能拿来除以完成帧数。测量窗口内没有额外 warmup，首次推理和惰性 PnP 初始化留在样本中。

`stage_ms` 和 `frame_compute_ms` 均只来自成功 `poll` 的结果。单槽 `compute_ms` 从 worker 开始预处理计到 decode/PnP 完成；双槽同样从任务进入内部槽位开始，并包含 ready 队列和线程交接等待、decode/PnP，但不包含外部 latest-pending 等待和帧龄。NPU 利用率没有可用的真实接口，因此记为 `null`。

## 正确性范围

七个固定输入的同步基线按 request sequence 关联到原始帧 SHA。normalized 对照覆盖检测数量、selected class/color/size/score、selected PnP 与 corners；不覆盖未选检测列表或 raw tensor。因此结论只支持 selected 输出的一致性，不支持“全部检测逐值相同”。

原始 `correctness-r1` 的 burst 时间戳混用了 seven 段继承值和 burst 局部原点，部分时间戳仅递增 1 µs。该缺陷不影响按 sequence/SHA 的像素与 selected 输出对照，但这些时间戳不能用于总帧龄、曝光间隔或实时性结论。修复 helper 仅交叉编译，未作为板端实时性证据。

## 板端结果

| Case | FPS | completed / polled | pending / result replaced | age mean / p95 / max (ms) | process CPU | peak process RSS | max inflight / ready | overlap samples |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| v2-slots1 | 27.200–27.350 | 544–547 / 543–547 | 52–55 / 0 | 57.464 / 70.000 / 230.000 | 24.505–24.701% | 53492–55016 KiB | 1 / 0 | 0 |
| v2-slots2 | 27.550–27.600 | 551–552 / 550–552 | 46–48 / 0–1 | 61.089 / 80.000 / 130.000 | 25.516–25.612% | 55348–55436 KiB | 2 / 1 | 22–25 |
| c-slots1 | 24.800–24.850 | 496–497 / 495–497 | 102–103 / 0 | 60.873 / 70.000 / 160.000 | 23.273–23.473% | 55028–55188 KiB | 1 / 0 | 0 |
| c-slots2 | 24.900 | 498 / 497–498 | 101 / 0 | 65.650 / 80.000–90.000 / 150.000 | 23.767–23.992% | 55344–55412 KiB | 2 / 1 | 1–18 |
| bf16-slots1 | 8.350 | 167 / 167 | 311 / 0 | 146.407 / 170.000 / 220.000 | 12.341% | 55192 KiB | 1 / 0 | 0 |
| bf16-slots2 | 8.450 | 169 / 169 | 309 / 0 | 146.391 / 170.000 / 210.000 | 12.196% | 55604 KiB | 2 / 1 | 0 |

FPS 是各自包含未 warmup 首帧的 20 s 窗口内 `worker_completed / elapsed_s`；`completed` 与 `polled` 分开列出。双槽只带来 1–8 个额外完成帧，并伴随更大的服务时间和帧龄，不能视为稳定的吞吐提升。帧龄 p95 从 70 ms 增加到 80–90 ms。v2 单槽 run 1 的 `deadline_misses=1`、`skipped_ticks=1`；v2 双槽 run 1 的 `result_replaced=1`。其余运行没有 error、fatal 或 early stop。

CPU 是 `/proc` 进程 CPU 时间除以进程墙钟，以单核 100% 为基准；不是整机占用率。peak RSS 是本进程常驻内存峰值，不包含无法归属到进程的全部 ION 物理内存。

## 阶段耗时

| Case | Preprocess mean / p95 / max (ms) | Forward mean / p95 / max (ms) | Decode mean / p95 / max (ms) | PnP mean / p95 / max (ms) | Frame compute mean / p95 / max (ms) |
|---|---:|---:|---:|---:|---:|
| v2-slots1 | 3.588 / 4.539–4.739 / 7.617 | 29.681 / 29.800–29.939 / 33.292 | 1.423 / 1.844–2.453 / 5.251 | 1.722 / 1.691–2.591 / 182.596 | 36.481 / 37.258–37.343 / 220.506 |
| v2-slots2 | 6.085 / 7.570–7.675 / 12.457 | 29.787 / 30.023–30.649 / 35.005 | 1.465 / 1.785–2.646 / 6.279 | 1.900 / 4.098–5.431 / 89.026 | 41.495 / 44.552–45.045 / 126.607 |
| c-slots1 | 3.407 / 3.539–3.545 / 8.524 | 33.742 / 34.103–34.509 / 38.510 | 1.352 / 1.424–1.471 / 5.346 | 1.657 / 1.706–1.756 / 109.546 | 40.220 / 40.415–40.816 / 150.739 |
| c-slots2 | 6.160 / 6.539–7.608 / 9.352 | 33.662 / 33.721–34.105 / 37.142 | 1.327 / 1.302–1.776 / 5.437 | 1.866 / 1.959–5.506 / 103.165 | 45.241 / 46.657–48.708 / 146.975 |
| bf16-slots1 | 3.844 / 4.809 / 7.893 | 111.956 / 112.052 / 113.231 | 1.399 / 1.503 / 3.877 | 2.143 / 2.748 / 89.913 | 119.410 / 120.117 / 210.099 |
| bf16-slots2 | 5.794 / 7.444 / 8.533 | 112.031 / 112.155 / 114.980 | 1.465 / 1.788 / 4.467 | 1.845 / 1.591 / 80.672 | 123.594 / 126.155 / 202.588 |

表中的 case 值由既有运行汇总：mean 是各 run mean 的均值；p95 用 run 间范围表示；max 取该 case 的最坏 run 最大值。

| Case | compute − accounted stage mean | 解释 |
|---|---:|---|
| v2 slots1 | 0.055 ms | 串行阶段和少量函数间隙 |
| v2 slots2 | 2.245 ms | ready/decode 交接等待与并发造成的阶段间隙 |
| C slots1 | 0.050 ms | 串行阶段和少量函数间隙 |
| C slots2 | 2.210 ms | ready/decode 交接等待与并发造成的阶段间隙 |
| BF16 slots1 | 0.053 ms | 串行阶段和少量函数间隙 |
| BF16 slots2 | 2.445 ms | ready/decode 交接等待与并发造成的阶段间隙 |

“accounted stage” 指 preprocess、forward、output copy、decode、PnP 和 world 的 mean 之和。它不等于 compute 的准确机械拆分：间距、排队和线程交接仍包含在余量中。`overlap_samples` 只表示采样时 decode 活跃的次数，不是重叠毫秒。

## 瓶颈与结论

v2 的 forward 平均约 29.7 ms，C 约 33.7 ms，BF16 约 112 ms；decode 只有约 1.3–1.5 ms，PnP 约 1.6–2.0 ms。双槽允许 decode 与下一 forward 重叠，但只有一个线程执行串行 SDK forward，且双槽下 preprocess 从约 3.6 ms 增至约 5.8–6.2 ms。结果是吞吐只小幅增加，内部等待和服务时间反而变大。C 的 forward 均值已经超过 33.333 ms，即使 CPU 后处理完全隐藏，也不能支撑完整 30 Hz。

因此 `pipeline_slots=1` 保持默认，默认模型不替换；C 继续作为 experimental 模型。未实测 NPU 利用率，报告不给出利用率百分比。所有 14 次进程的模型、fixture、binary、raw JSON 和 SHA 见 [two-slot-board-review.json](results/two-slot-board-review.json)。

## 清理与非性能结论

测试会话临时目录已清理；`ps` 复核无遗留 benchmark 进程，证据见 `postflight-direct.json`。

## 证据索引

- performance receipt: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\performance-r1\receipt.json`，SHA-256 `c97be4dd900e8335feca34eb1356424c68247b41a21223ded8a0c09d52ed2647`
- measured binary: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\build-rvv\algorithm_load_test`，SHA-256 `c6297064dc3bdea03d1412e34361774377db5121d7905b574fe619f3811521d7`
- correctness receipt: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\correctness-r1\receipt.json`，SHA-256 `59a7df37041eacad8c54430d9d329b9fdfe0273d38eb54beef79c472949af78e`
- correctness supplement: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\correctness-r1\comparison-supplement.json`，SHA-256 `872fcbb4f38825ef6614e7e973836923980ad151363a08ee0d14eaada9565337`
- helper source: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\scripts\worker_frame_probe.cpp`，SHA-256 `72715f2ac7dd9beb8cdf892e14baf7d98c212ee531604b475d7d202472d8e878`
- helper fixed binary（仅交叉编译，未上板）: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\report-review\worker_frame_probe-fixed`，SHA-256 `103273ec2c00b7b507595689664f38e76d5a64192d258742390db29c59be266e`
- helper fix receipt: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\report-review\helper-fix-receipt.json`，SHA-256 `4b768c4556ab0371591e7f7c0724d8bfedcb1feee201376729333b3fcca60a57`
- direct postflight receipt: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\report-review\postflight-direct.json`，SHA-256 `79838a3b2657000c2bcf79f1586890695e0d6c3b963e1fec6977d821df714f01`
- compute-scope comment patch: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\report-review\algorithm-load-test-compute-scope-comment.patch`，SHA-256 `82f7702f96af5b7dccbd70e05249af31fc78f066a05cfcaa4c1d5c0649fc39af`
- build receipt: `D:\Robomaster code\drone\work\npu-aim-fps-20261102\two-slot-board\build-receipt.json`，SHA-256 `3bcedfed9538228f982134dbb3ff88547e4e9e9fcf738db3c4873ae54dd3284c`
