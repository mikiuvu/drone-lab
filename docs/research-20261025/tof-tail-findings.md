# SAH 后 ToF 融合长尾归因与采集错相对照

既有板端窗口的 tick 长尾主要落在 `Estimator::fuseTof`。主机计数显示，峰值工作量由同一 tick
三路调用、门限拒绝后重新扫描缓存帧、最多五轮线性化累加形成。采集错相候选将每 tick raycast
峰值从 775 降至 375，但 seed 2027 有效率与最大误差回退；phase 不采纳为生产默认。

证据来自固定回放与仿真 ToF 量测，相机和 ToF 未接入。结果不代表真实传感器精度。

## 输入与统计窗口

实验源码起点为 `efbb24d`，归档时 HEAD 为 `f2be1313b0733dd5afb4d5a2f7eeffab1434bf70`。
涉及的生产 companion/replay 源码在这两个版本间无差异。本实验使用独立副本，未修改生产算法。
完整输入哈希与文件清单见 [tof-tail-evidence.json](tof-tail-evidence.json) 和
[manifest.json](results/tof-tail-20261025/manifest.json)。

| 输入 | 仓库路径 | bytes | SHA-256（缩写） |
| --- | --- | ---: | --- |
| SAH map | `build/tof-bvh-sah-20261024/sah-map/terrain_rmuc2027.sah.rmtmap` | 40881892 | `97c4700f…fedb6` |
| 真值轨迹 | `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` | 2722432 | `245328ff…d54aa` |
| 默认同步量测 | `build/localization-realtime-host/recompute/frames.jsonl` | 325222 | `ee7ca242…729f5` |

公共参数：`--start 7 --eval-start 3 --tof-hz 15 --vehicles 1`。
`--eval-start 3` 是绝对仿真时间 3 s，整个运行窗口均计入主结果。

| 运行 | seconds | tick | ToF 帧 | paced | seed |
| --- | ---: | ---: | ---: | ---: | --- |
| 长尾诊断 | 10 | 1001 | 453 | 1 | 2027 |
| 默认同步等价控制 | 10 | 1001 | 453 | 0 | 2027 |
| phase 主对照 | 9.99 | 1000 | 450（每路 150） | 0 | 2027、4099、6151 |

主表统计全窗口 1000 tick。分析输出中的 `t>=10 s`、700 tick 是单独标明的二级诊断窗口。
带探针的 `duration_ns` 只用于归因，不作为优化性能跑分；本记录没有 phase 板端性能结果。

## 长尾归因

既有板端固定文件回放与 NPU 并发记录为
`docs/research-20261024/results/current-board-smoke-20261024/20261024-233428/manifest.json`，
其原件亦存于本归档的 `raw/reference/current-board-manifest.json`。

| 指标 | 既有板端窗口 |
| --- | ---: |
| 定位频率 | 99.99694 Hz |
| 定位 / 整机 CPU | 12.2063% / 32.0378% |
| NPU | 7.7121 FPS |
| tick compute p99 / max | 15.47372 / 22.42828 ms |
| ToF fuse p99 / max | 15.37508 / 22.30588 ms |
| overbudget / late | 56 / 62（1001 tick） |

tick 与 ToF fuse 的 p99/max 相差约 0.1 ms，表明本窗口的长尾主要位于 ToF 融合。
主机探针复现既有 SAH 工作量：453 次调用、151 个曝光 stamp，每 stamp 三次调用；
raycast 50299、三角形测试 957356、出栈节点 2081324。控制输出输入指纹为
`de64c59c27a8162a`，ToF 指纹 `df613bc18183bcbf`，XY RMSE 0.0369268057652118 m。
这里的主机指纹用于同平台对照，不与 RISC-V 指纹作位等价断言。

| 项目 | 分布 |
| --- | --- |
| 缓存新鲜帧数 1 / 2 / 3 | 271 / 128 / 54 次调用 |
| 五轮线性化 | 259 次调用（57.2%）；全部线性化共 1852 轮 |
| 每（帧 × 线性化） | 平均 17.06 次 raycast |
| 每调用 raycast | p50 85 / p90 235 / p99 305 / max 375 |
| 每 tick raycast | min 138 / p50 311 / p90 502 / max 775 |
| accepted / gated | 271 / 182 |
| 单射线三角形测试 | 平均 19.03；87.1% 低于 32，0.030% 至少 256 |
| 每调用内最重射线的三角形测试 | p50 47 / p90 124 / p99 282 / max 384 |

门限拒绝原因包括 `terrain_update_trust_region` 127 次与
`terrain_normals_not_independent` 55 次。拒绝调用不写 `assimilated_tof_us_`，
下一路调用再次扫描尚未吸收的缓存帧。最重 stamp 为 16333333 µs，三路调用分别使用
1/2/3 帧、各五轮、执行 140/260/375 次 raycast，形成 `GATE → GATE → ACC`，合计 775 次。
7066667 µs 的三路合计 660 次 raycast，三次均被 gate。

三角形测试最多的一次调用含 250 条射线、9769 次测试，其中最重单射线为 115 次（1.18%）。
本窗口的主要工作量峰值由多次调用与迭代累加构成；计数不能证明单射线耗时不存在长尾。
完整分布与逐调用数据见 `raw/diag/tail-attribution.txt`、`raw/diag/tail-calls.json`。

## 采集错相的测量与调度

实验源为 `sources/phase/board_localization_replay_phase.cpp`，新增 `--tof-phase-frac F`。
传感器 k 的曝光时刻为 `start + (frame_index + k*F)*T`，`T=1/15 s`：
同步使用 F=0，错相使用 F=1/3，即 0、T/3、2T/3。

每路在自己的曝光时刻从 `Trajectory` 插值得到位置与偏航，重新 raycast，并施加相同 ToF
误差模型生成距离与无效样本。噪声以标称帧时刻作为随机键，使相同 sensor/frame 序号共用
随机抽取。IMU/height 保持相同轨迹、named seed 与 100/50 Hz。曝光按实际 stamp 排序，
100 Hz delivery tick 处理所有已到达曝光；`attitudeDelta` 使用真实曝光 stamp。
没有复用旧 distance、挪旧 timestamp、丢帧、降频或调整门限。

9.99 s 窗口按各路曝光时刻计算帧数，六份文件均为每路 150、总计 450 帧，保留 28800 个
原始 cell。同步最后曝光为 16.933333 s，错相为 16.977778 s，均落在运行窗口内；
下一周期始于 17 s，超出窗口。每个文件的 seed、phase、时间戳 schedule 和哈希可在
`board-prepared/local-ready.json` 复核。同步与错相的输入指纹不同。

### 默认同步控制

同平台 phase=0 与生产参照的 1454 条核心记录全部一致，其中 1001 条 tick、453 条
FusionReport；pose、velocity、49 项 covariance 与全部 FusionReport 字段均保留。
比较只排除三个新增输入字段 `imu_yaw`、`imu_acc`、`height_z`，与旧归档主机 trace
的核心字段也完全一致。phase=0 生成量测与生产量测文件逐字节一致。

两份默认 trace、旧归档 trace、规范化 coretrace 与量测原件均完整保留在 `raw/`。
`raw/core-comparison.txt` 和 `raw/control-checks.json` 记录 1454 条、0 差异、cov 宽度 49；
比较脚本对未知 kind、非 49 项 covariance 或字段差异返回非零。
三种子同步/错相的 IMU 与 height 均为 1000 tick 逐位一致；输入不一致时分析脚本返回非零。

### 三种子主结果

以下为全窗口 1000 tick；每个组合 file 与 synth 的主指标、ToF 计数和输入指纹一致。
完整精度值与输入指纹见 `raw/main-results.json`，六份完整 trace 均保留。

| seed | 模式 | XY 有效率 | accepted / 450 | 有效 cell / 28800 | XY RMSE (m) | 最大 XY 误差 (m) |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 2027 | sync | 1.000000 | 268 | 7815 | 0.0369428995 | 0.1372554561 |
| 2027 | phase | 0.989000 | 266 | 7822 | 0.0368323933 | 0.1748453452 |
| 4099 | sync | 0.993000 | 267 | 7848 | 0.0892521990 | 0.3741172433 |
| 4099 | phase | 0.995000 | 272 | 7860 | 0.0580764253 | 0.2214738339 |
| 6151 | sync | 0.993000 | 261 | 7838 | 0.0376971473 | 0.1015111547 |
| 6151 | phase | 0.995000 | 270 | 7840 | 0.0362948684 | 0.1104517767 |

seed 2027 的 phase 在 7.00–7.04 s 有 5 个初始化失效 tick，并在 12.88–12.93 s 有连续
6 个失效 tick；sync 全窗口无失效。phase 最大误差出现在 tick 437（11.37 s），仍为
`STRUCTURAL` 且 `xy_valid=true`。该回退不能解释为仅启动现象，也不能由平均 RMSE 略降消除。

### 工作量变化（seed 2027，带计数探针）

| 每 tick raycast | sync | phase |
| --- | ---: | ---: |
| 峰值 | 775 | 375 |
| 至少 350 次的 tick | 50 | 1 |
| 至少 400 次的 tick | 45 | 0 |
| 至少 500 次的 tick | 15 | 0 |
| 总数 | 49899 | 49730 |

缓存帧数 1/2/3 的调用分布为 268/128/54 → 266/133/51；单次调用峰值仍为 375。
有 ToF 的 tick 从 150 增至 450，总 raycast 数略有变化。该候选降低每 tick 工作量峰值，
同时改变实际测量与融合结果，属于有精度 tradeoff 的调度实验，不属于保持结果的等价优化。

## 板端准备材料

`board-prepared/phase_replay_riscv` 为同一份 sync/phase 二进制，SHA-256：

`ddf437284709e62c28274fdbaf1faf0c29426d75d4cb479520a47ef78d07f5a8`

ISA 为 `rv64i2p0_m2p0_a2p0_f2p0_d2p0_c2p0_zfh1p0_xtheadc2p0`，解释器为
`/lib/ld-musl-riscv64xthead.so.1`，均与现有板端 replay 一致。
构建采用 Xuantie musl GCC 10.2.0、Release `-O3 -DNDEBUG`、既有 SDK include 路径；
CMakeCache/build.ninja 与两份 readelf 输出均已归档。

co driver 的 solo/co 共用定位命令构造函数，均传入 phase。`--help` 和本地命令构造校验通过。
NPU 配置为 U8 runner `59b04f…`、model `cc6010…`，明确使用 `--iters 40 --warmup 5
--my-color 2 --image-width 640 --image-height 480 --input-write direct`。完整资源哈希、四条
构造命令及 driver diff 见 `board-prepared/local-ready.json`、`board-prepared/co-driver.diff`。

## 复核与状态

[归档说明](results/tof-tail-20261025/README.md) 提供路径、重建环境和现有 raw 的复算命令。
`manifest.json` 对 results 内每个证据文件记录 bytes、SHA-256 与来源；六份精度 trace
完整保留，重算精度无需依赖 NAS。原 work 保留，生产默认未采用 phase。

板端 phase co 尚未执行（SSH 连接未恢复）。
