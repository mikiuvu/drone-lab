# RV Nano C906 RVV0.7 BF16 预处理优化评估

## 结论

当前 C906 RVV0.7 分段读取实现保持 BF16 输入逐字节等价，适用于完整 unscaled、无 padding，且行、平面、输入和输出指针均满足 16 字节对齐的快速路径；其他输入继续走原有回退路径。板端 Candidate C、单槽、30 Hz 输入的六次交错测量显示：进程 CPU 从 `23.232%` 降至 `20.564%`，降低 `2.67` 个百分点；完成视觉结果率从 `24.817` 增至 `25.133 FPS`，提高 `1.28%`。

这项改动不能表述为延迟降低。frame age 均值从 `60.75 ms` 增至 `61.23 ms`，三次 before 的 p95 均为 `70 ms`，三次 after 的 p95 均为 `80 ms`。现有统计没有逐请求 accepted-to-polled 时间线，不能把 p95 增大归因于请求或轮询相位。

完整 worker 仍约 `25.13 FPS`。Candidate C 的 NPU forward 均值约 `33.61 ms`，已经超过 30 Hz 周期 `33.333 ms`，因此不能称为 30 Hz 达标。Candidate C 保持 experimental；默认仍是 BF16 模型、`pipeline_slots=1`。

## 变更范围

生产改动仅位于 `simulation/research/npu_armor_decode.cpp`，源 SHA-256 为 `52514e49edd0ea30ca2def4a1a9233439e7f41dfd6b02232f30cb2d63b2cf521`。C906 快速路径使用一次 `vlseg3e.v` 分段读取三个字节通道，再经原有 256 项 BF16 LUT 写入 NCHW 输出。

| 项目 | 验证结果 |
|---|---|
| 快速路径条件 | `NPU_ARMOR_DECODE_C906_RVV07`；完整 unscaled、无 padding；行、平面、输入和输出指针均 16B 对齐 |
| 回退行为 | 保留；不满足对齐或其他条件时走标量路径 |
| LUT 与归一化 | 不变 |
| 公共接口 | 不变 |
| 模型与输入布局 | BF16 NCHW `1×3×480×640`，FP32 输出 `1×21×6300×1` |
| 目标编译 | Xuantie GCC 10.2，`-O3 -DNDEBUG -mcpu=c906fdv` |
| 目标对象 | `vlseg3e.v=1`，`vlse*=0`，whole-register spill `0` |

host 定向测试使用 `-O2 -Wall -Wextra -Wpedantic -UNDEBUG`，compile exit `0`、test exit `0`，测试二进制 SHA-256 为 `d0dec34153454647a5034a5ef8282c701704e62dd9481aaf3ed82ba46c5b431e`。目标对象 SHA-256 为 `1f55af924238b527a730e7bc52c5a3f96d7461a010321c603c850b30f870c1dc`；production-linked 板端 probe SHA-256 为 `6e0bc520a1d79bb1c7809d063dc7d4430854fe4f4bc829145eaba0826b72fb2a`，compile、link、objdump 均 exit `0`。

## 测量身份

| 对象 | SHA-256 |
|---|---|
| before `algorithm_load_test` | `c6297064dc3bdea03d1412e34361774377db5121d7905b574fe619f3811521d7` |
| after `algorithm_load_test` | `a8fce10b252616d9fa394b8cafbe9b5c5ac3e2a2fb46450c42e523c1e961c806` |
| before helper | `8193cbc8abe1ea363d87be29eaf88cdecb12e433dffe3b61428ee08ff0000f4d` |
| after helper | `350e605bebd975e468bc91fddf284e6ea23f9fc02d44bbcf5b86bd6e953b4761` |
| Candidate C model | `c86887e0852f0bcfd86975868409557c4ec80b69abf64cca40a362f9cb020113` |
| board `libcviruntime.so` | `805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f` |
| config template | `4debed60741b1b457e5547487f96282c1a78ad4b4cbf03a0b71f4edd848126da` |
| poses | `434676823c2793466884e1330b233e8a4c25a4d0d7e551d8a5795ac870e0e95f` |
| terrain | `97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6` |

正式 runner 的 `readelf -A` 和 `readelf -d` 均 exit `0`，证据见 after Release 构建回执。

七张固定输入的 SHA-256：

| Frame | SHA-256 |
|---|---|
| `frame_000006.ppm` | `dba75dfee0e06cac017e0815849728d8c66f73b160462e5c002a4da19aab2ef1` |
| `frame_000300.ppm` | `3ab82383bef85eb90c7f69b63597d209540fefddb79ff5fc058db7e47e97b463` |
| `frame_000700.ppm` | `74209a6e17ad73f2727fa7df014331b664d0063f548413603cb322b2556d9150` |
| `frame_000842.ppm` | `142d622fed74d5a9861100c23de42baf4b35735d39dec5667c071d9ee3946f9d` |
| `frame_001100.ppm` | `51a731a287d7d4dd6728b24915c829ce178cc9a2918c78ccc113b405073e2721` |
| `frame_001400.ppm` | `9743932d8b73c4f9b6439d16ac93b16bec3b212dfcae670430a9d9558690c860` |
| `frame_001600.ppm` | `684d92f8206cc6b8d9368ff2804f1451fe283c3221557dbe21bc6ef6860b44bb` |

## 等价性与微基准

板端 production-linked probe 对 33 个受支持案例逐字节比较 old/new 和生产函数输出，结果为 `33/33` 一致；全部 256 个 LUT 码值覆盖，guard 与 canary 通过，1 个不支持输入保持 no-write。100 对普通 aligned RAM 预处理计时如下。

| 项目 | 旧实现 | 新实现 | 变化 |
|---|---:|---:|---:|
| mean | 3.8388 ms | 2.5128 ms | -34.54% |
| p95 | 3.8697 ms | 2.5575 ms | — |
| max | 4.1104 ms | 2.7001 ms | — |

该微基准只说明普通 RAM 条件下的预处理成本，不代表 NPU 输入缓冲或完整管线 FPS。

## 七帧同步对照

使用相同的 Candidate C 模型、七张 PPM、poses、terrain、640×480 输入和 `pipeline_slots=1`，before/after helper 均 exit `0`。按 request sequence 和帧名关联后，`7/7` 帧的检测数量、selected class/color/size/score、selected PnP 与错误字段一致。

该对照覆盖 selected 输出，不覆盖全部未选检测或原始 tensor。PnP 使用 benchmark reference calibration，只用于软件路径和阶段成本一致性，不构成物理定位精度结论。

## 完整 A/B

正式测试为 Candidate C、`pipeline_slots=1`、30 Hz 输入、ToF 15 Hz、七帧预加载和独立 20 s 进程，顺序为 before、after、after、before、before、after。20 s 统计窗口从 `Workload` 构造、模型加载和七帧预加载完成后开始；首次未预热推理和惰性 PnP 初始化仍位于窗口内。

| 顺序 | Run | exit | FPS | completed / polled | pending replaced | age mean / p95 / max (ms) |
|---:|---|---:|---:|---:|---:|---:|
| 1 | before-1 | 0 | 24.800 | 496 / 496 | 103 | 61.169 / 70 / 160 |
| 2 | after-1 | 0 | 25.150 | 503 / 502 | 96 | 61.275 / 80 / 150 |
| 3 | after-2 | 0 | 25.150 | 503 / 503 | 95 | 61.193 / 80 / 140 |
| 4 | before-2 | 0 | 24.800 | 496 / 496 | 102 | 60.625 / 70 / 140 |
| 5 | before-3 | 0 | 24.850 | 497 / 497 | 102 | 60.463 / 70 / 140 |
| 6 | after-3 | 0 | 25.100 | 502 / 502 | 96 | 61.215 / 80 / 150 |

六次运行均提交 `600` 个请求；`result_replaced=0`，errors、failed、fatal、deadline misses 和 skipped ticks 均为 `0`。实际 backend 字段路径为 `vision_backend.backend`，值为 `"npu"`；`vision_backend.npu_compiled=true`。单槽运行的 `max_inflight=1`、`max_ready=0`，`forward_decode_overlap_samples=0`。

| 汇总指标 | before | after | 变化 |
|---|---:|---:|---:|
| 完成视觉结果 FPS | 24.817 | 25.133 | +1.28% |
| 进程 CPU，单核 100% 基准 | 23.232% | 20.564% | -2.67 pp |
| 各 run 峰值 RSS 的均值 | 55,276 KiB | 55,261 KiB | 基本不变 |
| 最高温度 | 64.722°C | 64.722°C | 不变 |
| frame age mean | 60.75 ms | 61.23 ms | +0.48 ms |
| frame age p95 | 三次均为 70 ms | 三次均为 80 ms | +10 ms |
| frame age median / p99 | 60 / 80 ms | 60 / 80 ms | 不变 |
| frame age 最坏 max | 160 ms | 150 ms | -10 ms |

RSS 是本进程常驻内存峰值，不含无法归属到进程的全部 ION 物理内存。

## 阶段耗时

表内 mean 为三次运行 mean 的均值；p95 为三次运行 p95 的区间；max 为该组最坏运行的最大值。

| Stage | before mean / p95 / max (ms) | after mean / p95 / max (ms) |
|---|---:|---:|
| preprocessing | 3.436 / 3.525–3.577 / 9.161 | 2.549 / 3.636–3.669 / 8.264 |
| NPU forward | 33.696 / 33.982–34.581 / 35.364 | 33.607 / 33.880–34.416 / 35.655 |
| output copy | 0 / 0 / 0 | 0 / 0 / 0 |
| decode | 1.352 / 1.436–1.469 / 5.322 | 1.492 / 2.574–2.609 / 4.887 |
| PnP | 1.679 / 1.640–1.701 / 112.462 | 1.995 / 2.963–2.988 / 107.096 |
| world | 0.0126 / 0.0128–0.0131 / 0.0343 | 0.0134 / 0.0131–0.0132 / 0.4305 |
| frame compute | 40.226 / 40.417–40.848 / 152.572 | 39.716 / 40.252–40.317 / 148.298 |

`stage_ms` 与 `frame_compute_ms` 均来自成功 poll 的结果。单槽 `frame_compute_ms` 从预处理开始计到 decode/PnP 完成；0 的输出拷贝对应现有零拷贝路径。NPU 利用率没有真实接口，记为 unavailable。

## 帧龄与边界

两组 before/after 分布的中位数均为 `60 ms`，p99 均为 `80 ms`；变化集中在 p95 桶，由三次均 `70 ms` 变为三次均 `80 ms`。均值只增加 `0.48 ms`。现有结果没有逐请求 accepted-to-polled 时间线，因此只能确认聚合分位数变化，不能证明其由请求/轮询相位造成。

Candidate C 的 forward 均值高于 30 Hz 周期，即使 CPU 后处理进一步缩短，也不能据此推断可达到 30 Hz。默认配置保持 BF16 模型和单槽；Candidate C 继续作为 experimental 模型。

## 证据索引

- 六跑与逐 run/stage/raw 总索引：[final-index.json](results/rvv-preprocess-final-index.json)，SHA-256 `1e21a10406a38f9c4567e6e664cc672cdd9c94409f257f7ebc094df11d320c1a`；work 源 SHA-256 `999a8a40eb9bde1baa31e9934f4c3c07aaeb5b5689648bfb09858d6c69e0f0af`
- 完整六跑 receipt：[receipt.json](../../../work/npu-aim-fps-20261102/rvv-segment-board/ab-c-30hz-r2/receipt.json)，SHA-256 `d64b49bce10d585259c4e9759d7934a5ecf4c00b6d9fe1745f0fcc4fd7720d57`
- after Release 构建：[after-build-receipt.json](../../../work/npu-aim-fps-20261102/rvv-segment-board/ab-build-after-20261102/after-build-receipt.json)，SHA-256 `3e486428b64496a3825519a58b2ec71abf75c2237cc8230c66a752f36eea94a5`
- 生产集成与 host/target：[production-segment-receipt.json](../../../work/npu-aim-fps-20261102/rvv-segment-prototype/production-segment-receipt.json)，SHA-256 `57566744cc87f151c546ef11c5b85ff1bb1658c28d7ac540e530da0ed949a90d`
- 原始 100-pair micro：[receipt.json](../../../work/npu-aim-fps-20261102/rvv-segment-board/sessions/20261102T041749-9f78a2a6/receipt.json)，SHA-256 `f3926c76f1d538ea2a56b7398ffa4252337a4ee09cba8a1870ed75e383f7635a`
- 新生产函数 33-case 板端 probe：[receipt.json](../../../work/npu-aim-fps-20261102/rvv-segment-board/sessions/20261102T042804-76cf90b4/receipt.json)，SHA-256 `e6bff57934ae8d97e8311390cdfaa8499bcc391d95776b2e1f1985e5a71e2199`

排除说明：另一次 harness 因 `vision_backend.backend` 字段校验路径错误而中止，其唯一有效进程样本不纳入上述六组平均，原始 [receipt.json](../../../work/npu-aim-fps-20261102/rvv-segment-board/ab-c-30hz-r1/receipt.json) 保留。
