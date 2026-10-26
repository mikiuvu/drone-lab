# LicheeRV Nano 定位 SAH 与 NPU 单模型负载预研

本报告测量 LicheeRV Nano（CV181x，RISC-V64）上的两类独立负载：一是四组定频算法文件回放的 CPU 负载与调度；二是定位文件回放、单个装甲检测模型的 NPU 推理，以及二者同板并发。地图自变量仅为旧 median BVH 与当前 SAH BVH 之差。

关键结果：

- 在同一新 NPU helper、同一定位二进制、同一 ToF 与轨迹输入下，仅把地图从中位数 BVH 换成 SAH 后，并发定位由 `90.039 Hz` 提高到 `99.999 Hz`，进程 CPU 占墙钟时间由 `81.00%` 降到 `12.21%`，10 ms 计算超限 tick 由 `151` 降到 `54`，调度 deadline miss 由 `1001` 降到 `64`，最大调度滞后由 `2906.61 ms` 降到 `36.33 ms`。
- SAH 仍有 `41/1001`（solo）和 `54/1001`（并发）个 tick 超过 10 ms，并分别出现 `44` 和 `64` 次 deadline miss，不能称为 100 Hz 实时通过。
- NPU 单模型在 SAH 并发中测得端到端 `7.59 Hz`，`CVI_NN_Forward` 平均 `112.20 ms`。PnP 未运行；NPU 利用率不可测。
- 同一 host 构建的 median/SAH 两次 trace 均为 1454 行、SHA-256 完全相同；板端仅能以汇总字段与 host 校准，未扩大为所有轨迹或实物结论。

表中显示值按列取整：Hz 保留 3 位小数，百分比与毫秒保留 2 位小数，RMSE 保留 4 位小数。`summary.json` 与 manifest 保留原始精度，原始 phase5/6/7 报告未重写。

## 1. 证据边界

本报告不等同于生产自瞄全链路验证。相机和 ToF 均未连接；算法回放读取录制帧、三路 ToF 文件和录制视觉位姿，定位读取 ToF 量测文件，NPU 对同一张离线 RGB 帧重复推理。算法回放的 CPU 视觉/PnP 路径与 NPU runner 的模型推理是两条独立测量，NPU runner 的 `pnp.ran=false`。

定位回放沿用既有夹具：初始位姿由 trajectory truth 加固定偏移得到，IMU 与高度辅助由同一 trajectory 合成，误差用 trajectory truth 离线评估。真值不进入飞控控制路径，也不是冷启动或实物传感器精度结论。

## 2. 平台与身份

| 项 | 实际值 |
| --- | --- |
| 主机名 | `licheervnano-8455` |
| 板端地址 | `10.132.85.1` |
| 内核 | `Linux 5.10.4-tag- #14 PREEMPT Thu Jan 22 14:08:28 CST 2026 riscv64` |
| 系统 | Buildroot 2023.11.2，`riscv64`，单 hart |
| CPU ISA | `rv64imafdvcsu`，MMU `sv39` |
| 设备模型 | `LicheeRv Nano`，compatible `cvitek,cv181x` |
| 内存 | `MemTotal: 130868 kB` |
| NPU 节点 | `/dev/cvi-tpu0`，`246:0`；驱动 `soph_tpu` |
| NPU runtime | `/usr/bin/lib/libcviruntime.so`，SHA-256 `805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f` |
| boot ID | `ba9d0ef2-8154-4b4e-bfaa-fa662bb9c73b` |
| SSH host key | `SHA256:SlxnDOeQoFunLSOMW9tch6nRiAfVplHvDZpmRXuMOfQ` |
| 主机键校验 | 项目 `downloads/nano-ram-recovery/known_hosts`，`RejectPolicy` |

板端身份、NPU 节点和 runtime 哈希来自只读检查。重复运行均核对为同一个物理板与同一个 boot ID。SSH 认证沿用既有本地安全入口，报告和复现脚本不记录凭据。

## 3. 构建与二进制

本文全部板端测量在源码修订 `ec058584f7c29b7df6200a6149641b539e15f2be` 上完成。报告定稿时的示例路径修正提交为 `2ae5cf4`，只改脚本文档示例，不涉及被测算法。新 NPU runner 从 `ec05858` 的干净源码在 WSL 中构建，编译器为 Xuantie GCC 10.2.0：

| 项 | 值 |
| --- | --- |
| 构建时间 | `2026-10-26T11:14:09.525Z` 至 `2026-10-26T11:14:16.723Z` |
| 编译退出码 | `0` |
| 宿主 argv | `.venv/Scripts/python.exe -X utf8 scripts/build_npu_runner.py --output-dir work\uwb-free-validation-20261026\board\phase6-npu-rebuild --include-dir work\uwb-free-validation-20261026\board\phase6-npu-rebuild\include` |
| 编译器 | `riscv64-unknown-linux-musl-g++ 10.2.0` |
| ELF | `ELF64 little-endian UCB RISC-V EXEC, RVC, double-float ABI` |
| loader | `/lib/ld-musl-riscv64xthead.so.1` |
| RPATH | `/usr/bin/lib` |
| runner SHA-256 | `849391a17808fbf88f9b72af717fdd69be0028b77bb825053861a6d6def3ead4` |
| build receipt SHA-256 | `2927822ab6dc3ab19eaaee3ad0de9483f94e944cf28253e7ba92d27425f3901d` |

编译器完整 argv 记录在 build receipt。参与构建的文件 SHA-256：

| 文件 | SHA-256 |
| --- | --- |
| `simulation/research/npu_forward_runner.cpp` | `8e1418b312ae0c9b07e8684483d48d3d9a2a1b2f2758dd7d329266136287a216` |
| `simulation/research/npu_runtime.cpp` | `048effcd43b6aecba203ab0473b32c751ff18bcc8a15759430104d95d8448d7c` |
| `simulation/research/npu_runtime.hpp` | `9653dca4c05ab6ea6dc7c33a650d942cd46c0fc941e0e9c729e4f74949566ffe` |
| `simulation/research/npu_armor_decode.cpp` | `671b98572251295938d74c4e6a6aac732429660a60b2a7b163f089dbdc13ebb6` |
| `simulation/research/npu_armor_decode.hpp` | `7408637ffa700fead9f8c71a589ff4ab76f0fd08eea36ca0a2de33eb3a32241d` |
| `scripts/build_npu_runner.py` | `ab57600e8b2ecab8e4595e638bcb493ec199ee3f3b234b724e1790790d850585` |
| `config/toolchain.json` | `98994c86f6c27a43635848e3ff92da35b06c56b70e40a4ffe10195832aaa6db8` |
| `cviruntime.h` | `2de3d90c64b0e450ddbd7a9b78f0c322dee53d55734e9881c2ffe78eabe9aef1` |
| `cvitpu_debug.h` | `7a32bb7298a0ff7998b9e6d08c62ef9539a18838dbf1400fbc8264a63a7be212` |

旧阶段 `55bb42cd5fd2b37a567cbe466e92edc1457e4106a6e8d3d905cd921be7c24666` 保留为版本对照。该产物没有完整源码构建 receipt，不能归因到 `ec05858`。NPU 测量使用 runner `849391a17808fbf88f9b72af717fdd69be0028b77bb825053861a6d6def3ead4`，输出与旧 runner bitwise 相同。

## 4. 输入与实际版本

| 输入 | 路径 | 字节数 | SHA-256 |
| --- | --- | ---: | --- |
| 定位二进制 | `build/board-coexistence-riscv64/loc/board_localization_replay` | 385296 | `db3146a0caca4e01e16426bba04f449e58696ea08c40415fe64488c31c13d0f0` |
| 旧 median 地图 | `build/board-localization-20261024/terrain_rmuc2027.rmtmap` | 40461668 | `fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb` |
| 当前 SAH 地图 | `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap` | 40881892 | `97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6` |
| ToF 量测回放 | `build/localization-realtime-host/recompute/frames.jsonl` | 325222 | `ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5` |
| 轨迹真值 | `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` | 2722432 | `245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa` |
| BF16 模型 | `build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel` | 7664408 | `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| NPU 帧 | `build/npu-handoff/tpumlir/armor_frame_rgb.bin` | 921600 | `62c47fe710194f8382e7e9252e27ac7c345f48163abe97fe21dec7c7a42e432f` |
| 算法回放二进制 | `build/nano-algorithms/algorithm_load_test` | 526056 | `7504d47064aba51de2ab46beedca00f96aacb1895815374b7a3ec0cb155f1fbd` |

定位和并发输入在本地与板端均逐文件核对 SHA-256。ToF 文件为 453 帧，定位运行窗口是 `start=7.0 s`、`seconds=10.0 s`、`eval_start=3.0 s`、`tof_hz=15.0`、`seed=2027`、`vehicles=1`、`paced=1`。两种地图都声明 728933 个三角形。

算法回放 suite 的四个输入 SHA-256 为：

| 输入 | SHA-256 |
| --- | --- |
| `armor.ppm` | `9e43dd96682fe51c502447b32440cfcd3bb22620c23e137d3e93516cb7a14072` |
| `guide.ppm` | `2c435779df3e94ceebf779770c219ca26bb81023b059694336c357aeaef9dcc3` |
| `terrain.f32` | `06a8d137e7f78831a339144f720cbb2b97404b2edbb3bb2ba1f9759a22920742` |
| `poses.json` | `c524f2bc54e83d0204cdefd5fc2918522d6dd61b9f47a5779bb8f4aa1baf1ba4` |

## 5. CPU 算法文件回放

四组共 360 s，全程退出码为 `0`，未触发温控或内存停止条件。`deadline miss` 是主循环的调度截止超限次数；`tick p99/max` 是单 tick 工作耗时。

| profile | 请求/实际 Hz | 墙钟 s | 完成 tick | 进程 CPU | 峰值 RSS | tick p99/max ms | deadline miss | skip | 替换待处理视觉帧 | 温度端点 °C | periodic ready |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 5 Hz | 5 / 5.000 | 60.00 | 6000 | 30.16% | 21828 KiB | 9.72 / 18.21 | 50 | 0 | 0 | 57.73 → 57.38 | false |
| 15 Hz | 15 / 15.000 | 60.00 | 5998 | 57.22% | 21612 KiB | 12.83 / 30.21 | 119 | 2 | 0 | 57.73 → 58.08 | false |
| 30 Hz | 30 / 27.067 | 60.00 | 5999 | 89.90% | 21664 KiB | 5.88 / 17.59 | 10 | 1 | 174 | 58.43 → 59.13 | false |
| sustained 15 Hz | 15 / 14.994 | 180.00 | 17999 | 58.36% | 21828 KiB | 13.36 / 21.09 | 393 | 1 | 0 | 59.13 → 60.18 | true |

30 Hz 组没有完成真实 30 Hz 流水：视觉帧提交 1799、完成 1624、替换 174 个待处理帧，实际处理率为 `27.067 Hz`。因此该组较低的 10 次 deadline miss 不能解释为 30 Hz 通过。

前三组 `periodic_model_ready=false` 来自周期运动学习器的观测窗保护。回放任务在 `48.092 s` 改变运动，学习器以 `reset_error_m=-0.2629 m` 重置；重置后至少需要 `12.0 s`、200 个样本。60 s 组结束时只跨过 `11.76 s`，看到 529 个样本，因此拒绝文本为“观测窗太短”。180 s 组在 `62.26 s` 恢复 ready。后台线程在 60 s 组均为 submitted 39、completed 38、failed 0、publication rejected 0。

整个 suite 的板端采样温度范围是 `57.03–60.18 °C`，最低 `MemAvailable` 为 67792 KiB。停止门限保持为温度 `>=85.00 °C` 连续 3 个采样、`MemAvailable <=15000 KiB` 连续 3 个采样，全程无停止动作。

## 6. 定位与 NPU 同板并发

定位二进制在所有案例中均为 `db314...`。旧 median 地图与 SAH 地图的定位性能主对照使用同一新 NPU helper：phase6 为“新 helper + 旧地图”的并发，phase7 为“同一新 helper + SAH 地图”的 solo/并发。phase5 的旧地图 solo `97.140 Hz` 仅用于“旧地图 solo 无 NPU”的定位基线。

### 6.1 定位主循环

| 案例 | 墙钟 s | tick | ticks/s | 进程 CPU/墙钟 | 峰值 RSS | >10 ms | deadline miss | 最大滞后 ms | ToF tick mean/p95 ms | ToF attempted 均值 ms | 接受/帧 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| phase5 旧地图 solo（无 NPU） | 10.30 | 1001 | 97.140 | 84.80% | 41464 KiB | 151 | 936 | 1459.16 | 9.70 / 77.19 | 21.44 | 269/453 |
| phase5 旧地图并发 | 12.54 | 1001 | 79.839 | 72.91% | 42312 KiB | 151 | 1001 | 3745.47 | 12.47 / 103.09 | 27.56 | 269/453 |
| phase6 新 helper + 旧地图并发 | 11.12 | 1001 | 90.039 | 81.00% | 42168 KiB | 151 | 1001 | 2906.61 | 11.05 / 81.29 | 24.42 | 269/453 |
| phase7 同 helper + SAH solo | 10.01 | 1001 | 99.999 | 12.03% | 42616 KiB | 41 | 44 | 22.16 | 1.17 / 8.81 | 2.59 | 269/453 |
| phase7 同 helper + SAH 并发 | 10.01 | 1001 | 99.999 | 12.21% | 42624 KiB | 54 | 64 | 36.33 | 1.35 / 10.08 | 2.99 | 269/453 |

所有案例的 XY RMSE 均为 `0.0246 m`，最大 XY 误差均为 `0.0671 m`，XY 有效率均为 `1.0`，全精度见 `summary.json`；输入指纹均为 `2042c5553cb39432`，ToF 指纹均为 `df613bc18183bcbf`。phase5 的温度范围是 `58.08–61.58 °C`；phase6 并发案例是 `59.83–63.32 °C`；phase7 solo 是 `59.13–59.48 °C`，phase7 并发是 `59.83–63.32 °C`。这些是案例资源采样范围，不是精确到单个进程的温度。

ToF 的平均耗时按实际 attempted 调用统计：拒绝帧同样进入 `fuseTof`，所以分母是 453。phase5 原始报告给出的总耗时分别为 solo `9711.97 ms`、并发 `12483.31 ms`；phase6 并发由原始 per-tick mean 乘 1001 得 `11063.99 ms`，即 `24.42 ms/attempted`；phase7 solo 为 `1173.93 ms`，即 `2.59 ms/attempted`；phase7 并发为 `1354.88 ms`，即 `2.99 ms/attempted`。`p95` 仍是包含零工作 tick 的 per-tick 分位，不能从该聚合恢复每次调用的 p95；现有报告没有 per-call 分位。接受率 `269/453` 是独立的接受指标。

### 6.2 NPU 单模型与重叠区间

NPU runner 使用 5 次 warmup 和 40 次测量迭代，共完成 45 次调用的正常执行。下表 `Forward` 是 `CVI_NN_Forward` 阶段耗时，`E2E` 包含预处理、Forward、decode 和输出拷贝。

| 案例 | Forward mean/p95 ms | 预处理 mean ms | decode mean ms | 输出拷贝 mean ms | E2E Hz | NPU 进程 CPU/墙钟 | 峰值 RSS | NPU 采样温度 °C |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| phase5 旧 helper solo | 112.19 / 112.92 | 14.42 | 1.50 | 0.55 | 7.77 | 11.73% | 4780 KiB | 58.43–60.18 |
| phase5 旧 helper 并发 | 113.47 / 116.78 | 29.22 | 1.49 | 0.54 | 6.91 | 10.51% | 4764 KiB | 58.78–61.23 |
| phase6 新 helper solo | 112.05 / 112.72 | 13.89 | 1.49 | 0.58 | 7.81 | 11.79% | 4808 KiB | 58.78–62.28 |
| phase6 新 helper 并发 | 113.00 / 113.32 | 27.59 | 1.50 | 0.53 | 7.01 | 10.62% | 4708 KiB | 60.53–63.67 |
| phase7 新 helper + SAH 并发 | 112.20 / 113.05 | 17.49 | 1.56 | 0.55 | 7.59 | 11.56% | 4668 KiB | 60.53–63.32 |

实际并发窗口：

| 案例 | 定位循环 s | NPU 测量循环 s | 实测重叠 s | 定位进程 CPU/墙钟 | NPU 进程 CPU/墙钟 | 整机采样 CPU | 关系 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| phase5 旧 helper + 旧地图 | 12.54 | 5.79 | 5.79 | 72.91% | 10.51% | 98.48% | NPU 窗口严格位于定位窗口内 |
| phase6 新 helper + 旧地图 | 11.12 | 5.71 | 5.71 | 81.00% | 10.62% | 100.00% | NPU 窗口严格位于定位窗口内 |
| phase7 新 helper + SAH | 10.01 | 5.27 | 5.27 | 12.21% | 11.56% | 34.04% | NPU 窗口严格位于定位窗口内 |

`整机采样 CPU` 来自 `/proc/stat`，采样窗与 NPU 循环不完全重合；它不能解释为 NPU 利用率，也不能把定位和 NPU 的两个进程百分比直接相加当作整机负载。

### 6.3 NPU 执行路径和成功计数

runner 运行时通过 `dlopen`/`dlsym` 解析 `CVI_NN_RegisterModel`、`CVI_NN_Forward`、`CVI_NN_GetInputOutputTensors`、`CVI_NN_GetModelTarget`、`CVI_NN_GetModelVersion`、`CVI_NN_CleanupModel` 和 `CVI_NN_TensorPtr`。`CVI_NN_Forward` 返回非零时直接抛出并让进程非零退出；`npu_runtime.cpp` 没有 CPU 推理 fallback。

| 指标 | 结果 |
| --- | --- |
| 模型目标/版本 | `cv181x` / `1.4` |
| 输入 | 640x480 RGB 离线帧，BF16 tensor，同一张帧重复 40 次 |
| warmup / measured / total calls | 5 / 40 / 45 |
| measured Forward 成功计数 | 40 |
| 每 call 返回码 | runner JSON 未记录；不能逐个声称返回 0 |
| 进程退出码 | phase5 solo/并发、phase6 solo/并发、phase7 并发均为 `0` |
| PnP | `false`，模型物理点与既有模型匹配关系未核实 |
| NPU 设备 | `/dev/cvi-tpu0` 存在，major/minor `246:0` |
| NPU 利用率 | 不可测：`/proc/tpu/usage_profiling` 返回 `profiling is disabled`，sysfs 只暴露设备身份 |

成功证据是：每次运行的 45 次调用均完成、进程退出码为 0，且源码对非零 `CVI_NN_Forward` 抛异常。没有逐 call 返回码日志，因此不把 `40` 次测量计数扩展为 45 个独立的返回码样本。

## 7. 旧 helper 版本对照

| 版本 | 来源状态 | 模型 SHA-256 | 输出 SHA-256 | 检测数 | Forward mean solo/并发 ms | E2E solo/并发 Hz |
| --- | --- | --- | --- | ---: | ---: | ---: |
| `55bb42cd...` 旧 helper | 无源码构建 receipt；不可归因到 `ec05858` | `dab544c5...` | `5389ec02e763e824540a6b92f67776ab37ca8f3dc99d417d1c8fe42d90ab25d7` | 3 | 112.19 / 113.47 | 7.77 / 6.91 |
| `849391a1...` 新 helper | 干净源码在 `ec05858` 构建，exit 0 | `dab544c5...` | `5389ec02e763e824540a6b92f67776ab37ca8f3dc99d417d1c8fe42d90ab25d7` | 3 | 112.05 / 113.00 | 7.81 / 7.01 |

两版输出均为 529200 字节、132300 个 fp32 元素，全部有限，changed element count 为 0，最大绝对差为 0；检测结果相同。phase7 SAH 并发也用新 helper 得到同一输出 SHA 和同一组 3 个检测。旧 helper 的短时延差只作版本对照，不用来推断 map 的因果。

## 8. 地图因果与逐样本等价性

### 8.1 板端 map-only 性能对照

对比固定为 phase6“新 helper + 旧 median 地图”与 phase7“同一新 helper + 当前 SAH 地图”，定位二进制、ToF 文件、轨迹、模型和帧均不变。

| 指标 | phase6 旧地图并发 | phase7 SAH 并发 | 变化 |
| --- | ---: | ---: | --- |
| ticks/s | 90.039 | 99.999 | 提升 |
| 进程 CPU/墙钟 | 81.00% | 12.21% | 明显下降 |
| >10 ms tick | 151 | 54 | 减少 97 |
| deadline miss | 1001 | 64 | 减少 937 |
| 最大调度滞后 | 2906.61 ms | 36.33 ms | 明显下降 |
| ToF tick mean | 11.05 ms | 1.35 ms | 明显下降 |
| ToF tick p95 | 81.29 ms | 10.08 ms | 明显下降 |
| 峰值 RSS | 42168 KiB | 42624 KiB | +456 KiB |
| 地图加载 | 1.00 s | 3.95 s | +2.95 s |

SAH solo 与 phase5 旧地图 solo 的对照为：`97.140 → 99.999 Hz`，CPU `84.80% → 12.03%`，>10 ms tick `151 → 41`，deadline miss `936 → 44`，最大滞后 `1459.16 → 22.16 ms`。phase5 solo 是无 NPU 的定位基线；phase6 没有新的旧地图 solo，因此不构造不存在的对照。

板端两种地图的可用汇总字段完全一致：453 个 ToF 帧、接受 269、28992 个 cell、7907 个有效 cell、0 个消费顺序违规，XY RMSE 仍为 `0.0246 m`。这不等于该二进制导出了逐 tick 状态。

### 8.2 Host 逐 call / 逐 tick 等价性

host-only 等价性探针用当前 core 构建了一份带 trace 的回放副本。生成器只新增 115 行、替换 2 行（usage 字符串和把 `fuseTof` 返回值绑定到局部 `FusionReport`），没有改变调用次数、顺序或输入。探针二进制 SHA-256 为 `e7ebad173161ecb29589b86054cbdf94e6614cdda0b97508b38bad8a2f6fab90`。等价性 receipt 为 11378 字节，SHA-256 `ed2a87f36ea71bbba07b8b1d834e7dcd7edff943562d64284a7724c43281a875`。

两次运行仅 `--map` 不同。两份 trace 均为 1454 行，其中 453 条为逐 `fuseTof` call 记录，1001 条为逐 tick 记录；逐 call 记录包括完整 `FusionReport`、pose/速度、49 元协方差和有效性标志。两份 trace 的 SHA-256 均为 `7d17b90140ec982a1d5d47055118c196150045f080aaea3443bc4927206c2c12`，比较器输出 `lines 1454 1454 / identical`、exit 0，`cmp -s` exit 0。汇总差异只有 `map.path`、`map.load_s`、`loop` 和 `timing`。

该等价性限定为同一 host 构建、当前输入和当前调度下的两次运行。板端 `db314...` 没有逐样本导出，只能核对汇总字段；host 与 RV64 的旧地图数值存在末位浮点差。不能把该结论扩大到所有轨迹、实际传感器或所有 SAH 构建。

## 9. 入口地图解析现状

仿真入口 `simulation/maps/rmuc_2027.json:8` 声明：

```json
"terrain_index_file": "terrain.sah.rmtmap"
```

`scripts/run_board_localization.py:31,52-57,120-145` 在省略 `--map` 时调用 `terrain_paths()` 读取该配置，解析 `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap`，并用 `<index>.manifest.json` 核对原始网格与索引。

`scripts/run_board_coexistence.py:450` 的 `--map` 为 `required=True`，没有默认值，调用方始终显式传入地图路径。该文件的用法示例已由提交 `2ae5cf4` 改为 `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap`，程序接口、参数和验证逻辑均未改变。

本报告的复现命令全部显式传入 `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap`，不依赖任何入口默认值。旧 median 案例在定位表中以地图路径与 SHA-256 单独标注。

## 10. 复现

在报告目录内执行 `reproduce.ps1`。脚本以 `$PSScriptRoot` 定位报告目录，默认以报告目录向上四级作为仓库根，也可用 `-RepoRoot` 指定。`verify` 逐一核对 manifest `files` 中的字节数与 SHA-256，拒绝本目录内未登记的文件；记录 `copied_from` 的副本还会与原始文件比对，外部输入在本地存在时校验哈希，缺失时标记 skipped；`traceability.entries` 的每条 pointer 都会在本目录的原始文件中重新解析并比对取值。

`algorithm-suite` 显式传入 `--host 10.132.85.1` 与 `--run simulation\runtime\run_20261010_201647`，并校验该 fixture 的 `benchmark-armor.ppm`、`camera\camera_0.ppm`、`original_base\terrain_fixed.f32` 三份输入哈希。`phase7-map-suite` 显式传入 `--image-width 640 --image-height 480 --my-color 2 --input-write direct --iters 40 --warmup 5 --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 1 --sample-interval 0.5 --ready-timeout 90 --co-timeout 240`，不依赖脚本默认值。

写阶段默认输出到 `work\board-repro\<时间戳>-<随机后缀>\<阶段>`，也可用 `-OutputDir` 指定。输出目录位于 `work` 之外、或落在报告目录、`docs`、phase5/6/7 原始证据目录内时直接拒绝；目录非空同样拒绝。

```powershell
$ErrorActionPreference = 'Stop'
$pwsh = 'C:\Users\liu\.cache\codex-runtimes\codex-primary-runtime\dependencies\native\powershell\pwsh.exe'
$report = if ($PSScriptRoot) { $PSScriptRoot } else { (Get-Location).Path }
if (-not (Test-Path -LiteralPath (Join-Path $report 'reproduce.ps1') -PathType Leaf)) {
    throw "run this block from the report directory: $report"
}
$repo = (Resolve-Path -LiteralPath (Join-Path $report '..\..\..\..')).Path
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$outRoot = Join-Path $repo ('work\board-repro\' + $stamp + '-' + [guid]::NewGuid().ToString('N').Substring(0, 8))
$npuOut = Join-Path $outRoot 'npu-build'

& $pwsh -NoLogo -NoProfile -File (Join-Path $report 'reproduce.ps1') -Stage verify
if ($LASTEXITCODE -ne 0) { throw "verify exit $LASTEXITCODE" }

& $pwsh -NoLogo -NoProfile -File (Join-Path $report 'reproduce.ps1') -Stage algorithm-suite `
    -Execute -OutputDir (Join-Path $outRoot 'algorithm-suite')
if ($LASTEXITCODE -ne 0) { throw "algorithm-suite exit $LASTEXITCODE" }

& $pwsh -NoLogo -NoProfile -File (Join-Path $report 'reproduce.ps1') -Stage npu-build `
    -Execute -OutputDir $npuOut
if ($LASTEXITCODE -ne 0) { throw "npu-build exit $LASTEXITCODE" }

& $pwsh -NoLogo -NoProfile -File (Join-Path $report 'reproduce.ps1') -Stage phase7-map-suite `
    -Execute -OutputDir (Join-Path $outRoot 'phase7-map-suite') `
    -NpuRunner (Join-Path $npuOut 'npu_forward_runner')
if ($LASTEXITCODE -ne 0) { throw "phase7-map-suite exit $LASTEXITCODE" }

& $pwsh -NoLogo -NoProfile -File (Join-Path $report 'reproduce.ps1') -Stage host-map-trace `
    -Execute -OutputDir (Join-Path $outRoot 'host-map-trace')
if ($LASTEXITCODE -ne 0) { throw "host-map-trace exit $LASTEXITCODE" }
```

整块在报告目录内粘贴执行即可，路径全部由 `$outRoot` 与 `$npuOut` 派生。`npu-build` 输出到 `$npuOut` 并打印 runner 路径与 SHA-256；`phase7-map-suite` 用 `-NpuRunner (Join-Path $npuOut 'npu_forward_runner')` 指向本次构建产物，不回退到历史二进制。远端阶段要求既有的 `NANO_SSH_PASSWORD` 环境入口已由安全环境提供，并使用项目 known_hosts。板上已有进程、boot ID 变化或认证入口缺失时应先停止并报告。

## 11. 限制

相机与 ToF 未连接，定位和算法负载均为文件回放，NPU 输入是同一张离线帧重复推理；NPU runner 的 PnP 未运行。NPU 利用率没有可读计数器，设备节点存在不代表利用率。SAH 下定位仍有 54/1001 个 tick 超过 10 ms、64 次 deadline miss，不是 100 Hz 实时通过。median/SAH 逐 call 与逐 tick 等价性只覆盖同一 host 构建、当前输入与调度下的单次窗口，板端只有汇总字段可核对。

## 12. 证据索引

本目录按原始字节存储以便 SHA 核验，`.gitattributes` 内以 `* -text` 关闭换行转换。`manifest.json` 是证据清单：`files` 记录本目录内每个文件的字节数与 SHA-256，`copied_from` 给出原始路径并声明字节一致；`traceability.entries` 把主表每个数字对应到本目录内的文件和 JSON pointer；`external_sources` 记录未复制的 40 MB 级地图、模型、帧和二进制的位置与 SHA-256。原始 phase5/6/7 报告逐字节复制，未重写或重新取整。

| 阶段 | 文件 | 内容 |
| --- | --- | --- |
| 平台与探测 | [board-auth-identity.json](raw/phase5/board-auth-identity.json) | host key、boot ID、uname/arch/os-release、CPU、内存、NPU 节点的只读核对 |
| | [npu-util-probe.json](raw/phase5/npu-util-probe.json) | `/proc/tpu/usage_profiling` 与 sysfs 探测结果 |
| 算法回放 | [algorithm-full-analysis.json](raw/phase5/algorithm-full/algorithm-full-analysis.json) | 四 profile 汇总、periodic ready 解释、温控与内存采样 |
| | [camera-5hz.json](raw/phase5/algorithm-full/camera-5hz.json) · [camera-15hz.json](raw/phase5/algorithm-full/camera-15hz.json) · [camera-30hz.json](raw/phase5/algorithm-full/camera-30hz.json) · [sustained-15hz.json](raw/phase5/algorithm-full/sustained-15hz.json) | 四个 profile 的原始运行报告 |
| | [manifest.json](raw/phase5/algorithm-full/manifest.json) | 输入 SHA-256、远端 argv、runner 与参数 |
| phase5 并发 | [coexistence-analysis.json](raw/phase5/coexistence-analysis.json) | 旧地图 solo/并发定位汇总与 NPU 汇总 |
| | [manifest.json](raw/phase5/coexistence/manifest.json) | 板端运行清单、四次运行退出码、资源采样 |
| | [solo-loc.json](raw/phase5/coexistence/solo-loc.json) · [co-loc.json](raw/phase5/coexistence/co-loc.json) | 定位报告 |
| | [solo-output.bin.json](raw/phase5/coexistence/solo-output.bin.json) · [co-output.bin.json](raw/phase5/coexistence/co-output.bin.json) | NPU 报告与输出 |
| phase6 重建 | [build-receipt.json](raw/phase6/build-receipt.json) | 编译器 argv、源码与 SDK 头 SHA-256、ELF、loader、RPATH |
| | [test-receipt.json](raw/phase6/test-receipt.json) | 新旧 helper 输出对照、solo/并发退出码、资源采样 |
| | [cleanup-recheck.json](raw/phase6/cleanup-recheck.json) | 精确 PID 清理核对 |
| | [manifest.json](raw/phase6/runs/20261026-192141/manifest.json) · [co-loc.json](raw/phase6/runs/20261026-192141/co-loc.json) · [solo-output.bin.json](raw/phase6/runs/20261026-192141/solo-output.bin.json) · [co-output.bin.json](raw/phase6/runs/20261026-192141/co-output.bin.json) | 旧地图并发的原始运行清单与报告 |
| phase7 SAH | [receipt.json](raw/phase7/receipt.json) · [summary.json](raw/phase7/summary.json) | 地图上传、不变参数、运行状态与汇总 |
| | [solo/manifest.json](raw/phase7/solo/manifest.json) · [solo-loc.json](raw/phase7/solo/solo-loc.json) · [solo-samples.jsonl](raw/phase7/solo/solo-samples.jsonl) | SAH solo 定位清单、报告与采样 |
| | [co/manifest.json](raw/phase7/co/manifest.json) · [co-loc.json](raw/phase7/co/co-loc.json) · [co-output.bin.json](raw/phase7/co/co-output.bin.json) · [co-samples.jsonl](raw/phase7/co/co-samples.jsonl) | SAH 并发的清单、定位报告、NPU 报告与采样 |
| Host 等价 | [equivalence-receipt.json](raw/host/equivalence-receipt.json) · [RESULTS.md](raw/host/RESULTS.md) | 两次 map-only trace 的生成、比较与限制 |
| | [median.trace.jsonl](raw/host/median.trace.jsonl) · [sah.trace.jsonl](raw/host/sah.trace.jsonl) | 各 1454 行的逐 call / 逐 tick trace，字节数 2172201 |
| 源参数 | [rmuc_2027.json](sources/rmuc_2027.json) · [terrain.sah.rmtmap.manifest.json](sources/terrain.sah.rmtmap.manifest.json) · [toolchain.json](sources/toolchain.json) | 入口地图配置、SAH 网格索引清单、工具链配置 |

未复制的外部输入共 9 项，位置与 SHA-256 见 `manifest.external_sources`：定位二进制、旧 median 地图、SAH 地图、ToF 量测文件、轨迹真值、BF16 模型、NPU 离线帧、算法回放二进制和 phase6 新构建的 NPU runner。`summary.json` 与 `sources/build_report.py` 分别存放 curated 结果及其生成器。
