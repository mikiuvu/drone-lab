# ToF 融合更新的固定开销分解与候选判定

## 结论

主机（x86-64）实测：在 `Estimator::terrainObservation` 内部，`TerrainMap::raycast` 约占采集
周期的 98.2%。这是近似热点定位，不是 `Estimator::fuseTof` 总耗时占比。

候选一（按传感器上移安装平移）已完成逐 tick 等价验证与无探针 A/B：30 组 `--paced 0` 配对的
`loop.estimator_s` 差为 +0.13%，t = 0.08，与运行间波动不可区分，不构成可测收益。

候选二（推迟交点与法向到最近命中确认后）只有工作量估算：每次 `raycast` 平均 1.339 次 best
更新、0.989 次命中，净可省 17621 次重算，占 6655957 次三角形求交的 0.26%。未编写源码、未做
无探针 A/B，因此不给出实测收益。

两项结论都只覆盖 x86-64 主机与上述固定输入窗口。现有主机数据不支持采用候选一，未测板端收益。

## 固定输入

与 [ToF 融合优化的最小可复现实验方案](tof-fusion-validation-plan.md) 同一组输入，运行前复核
SHA-256：

| 输入 | 路径 | bytes | SHA-256 |
| --- | --- | ---: | --- |
| 地形 map | `build/board-localization-20261024/terrain_rmuc2027.rmtmap` | 40461668 | `fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb` |
| 真值轨迹 truth | `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` | 2722432 | `245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa` |
| 预生成 ToF 量测 file | `build/localization-realtime-host/recompute/frames.jsonl` | 325222 | `ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5` |

回放参数 `--start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1`，量测走
`--measurements`（file 模式），无光流、无 UWB。该窗口产出 `tof.frames` 453、
`tof.fused_accepted` 271、`tof.cells` 28992、`tof.cells_valid` 7907，水平
`xy_rmse_m` 0.03692680576521179、`max_xy_error_m` 0.13725545609129491。

## 阶段分解

分解用归档的 `sources/diag` 诊断构建：`estimator_probe.cpp` 是 `estimator.cpp` 的计数与
`__rdtsc` 副本，`terrain_probe.cpp` 是 `terrain.cpp` 的计数副本，回放主程序仍链接
`simulation/research/board_localization_replay.cpp`。

| 计数 | 值 | 每单位 |
| --- | ---: | --- |
| `terrainObservation` 调用 | 188672 | — |
| `raycast` 调用 | 50299 | 每次 `terrainObservation` 0.267 |
| `raycast` 命中 | 49724 | 每次 `raycast` 0.989 |
| 叶子三角形求交 | 6655957 | 每次 `raycast` 132.3 |
| best 更新（写 `hit` 的位置） | 67345 | 每次 `raycast` 1.339 |

`valid[cell]` 与量程检查先于任何几何计算，因此只有 26.7% 的 `terrainObservation` 调用进入
`raycast`。单帧的 `raycast` 次数由「有效单元数 × 线性化迭代数」决定：`fuseTof` 最多 5 轮，
每轮 3 个新鲜传感器 × 64 单元，该窗口平均 2.17 轮。

| 采集周期 | 值 | 占 `terrainObservation` |
| --- | ---: | ---: |
| `terrainObservation` | 564698342 | 100% |
| `raycast` | 554360193 | 98.2% |
| `terrainObservation` 其余部分 | 10338149 | 1.8% |

周期用 `__rdtsc` 采集。该指令未序列化，也不绑定 CPU，两次读数相减不构成可靠的分阶段耗时；
上表只用于说明热点比例，不能用来给 `terrainObservation` 内部各项定出周期数。可比较的是工作量
计数：每次 `raycast` 调用对应 132.3 次三角形求交，而候选一可搬出的安装平移是每次 `raycast`
调用一次 3×3 乘 3×1。

反汇编侧证据（`build/tof-fusion-optimization-20261024/baseline/estimator.o.asm.txt`）：
`terrainObservation` 未被内联，`off` 与 `origin` 每次调用重新计算；单元循环内只有一次跨函数
调用（`terrainObservation`），`huber` 已内联，`std::pow(tof_sigma_m, 2)` 已折叠为乘法。

## 候选一：按传感器上移安装平移

改动方向：`r*m.translation_body_m` 在同一传感器的一次线性化内不变，按传感器计算一次后传入
`terrainObservation`；`origin = pose + off` 仍按单元计算。

等价性由独立 driver 逐条验证。driver 是 `board_localization_replay.cpp` 的副本加 `--trace`，
输出逐 tick 的 pose（x/y/z/roll/pitch/yaw）、速度、7×7 协方差、全部有效性标志、
`localization_mode` 与参考字段，以及每条 `FusionReport` 全字段；baseline 与候选链接同一份
driver，输出格式一致。

两侧轨迹逐字节相同：1583109 字节、1454 行（1001 条 tick 记录 + 453 条 tof 记录），SHA-256 同为
`413804d46512d9e093bb5750bd416360944b8c058e8b95529a97743605996ef0`。归档只保留一份
`trace/candidate.trace.jsonl`，两侧原始路径与哈希记在 `manifest.json` 的 `trace` 段。

无探针 Release A/B，判据为 `loop.estimator_s` 与 `loop.wall_s`（不含地图载入）：

| 项 | baseline | candidate |
| --- | ---: | ---: |
| `--paced 0`，30 组，`estimator_s` 均值 | 0.220748 | 0.221028 |
| `--paced 0`，30 组，`estimator_s` 标准差 | 0.019494 | 0.003921 |
| `--paced 0`，30 组，`estimator_s` 最小 / 最大 | 0.208354 / 0.322644 | 0.210098 / 0.227183 |
| `--paced 0`，`tof_fuse_ms` p95 均值 | 1.7622 | 1.7546 |
| `--paced 0`，`tof_fuse_ms` max 均值 | 4.3336 | 4.8613 |
| `--paced 1`，5 组，`estimator_s` 均值 | 0.232830 | 0.236018 |
| `--paced 1`，5 组，`loop.wall_s` 均值 | 10.00209 | 10.00222 |

配对差（candidate − baseline）：`--paced 0` 为 +0.000279 s（+0.13%，t = 0.08）；`--paced 1` 为
+0.003188 s（t = 1.38）。两组 `over_budget_ticks` 均为 0。baseline 出现一次 0.322644 s 的
离群样本，没有同时采集的资源证据，原因未确定。

边界、无效传感器、陈旧与恢复用例分别链接 baseline 与候选估计器（RelWithDebInfo，同一份用例
源码）：`test_tof_bounded_recovery`、`test_estimator_stability`、`test_flow_cooperation`、
`test_companion` 四次运行在两棵构建上都返回 0。

## 候选二：推迟交点与法向到最近命中确认后

`raycast` 在每次 best 更新时计算 `hit.point = origin + d*ray` 与
`hit.normal = e1.cross(e2).normalized()`，只有最后一次更新会进入返回值。推迟写法在循环内记录
胜出三角形下标与 `d`，循环后重算一次，净可省次数 = 67345 − 49724 = 17621，占 6655957 次三角形
求交的 0.26%。

推迟后仍需为最终命中重算一次，`e1`/`e2` 由同一三角形按同一顺序重算，`d` 与 `origin` 不变，
成功路径的交点与法向逐位相同；失败路径按 `TerrainMap::raycast` 既有契约不使用 `hit` 内容，
因此推迟不改契约。该候选位于 `simulation/companion/src/terrain.cpp`，本次只有上述工作量估算。

## 限制

1. 阶段分解的周期用 `__rdtsc` 采集，未序列化也不绑定 CPU，只用于定位热点，不作分阶段耗时。
2. 无探针 A/B 结论只覆盖 x86-64 主机与固定输入窗口。目标板为有序核且无双精度 SIMD，算术与
   访存占比不同，本记录不给出板端结论，也不据此判定该方向在目标板上不可优化。
3. 预生成量测模式只把传感器合成移出计时，不改变估计器输入与曝光时刻。
4. 逐 tick 等价只覆盖该固定输入窗口。
5. 诊断与 trace driver 是仓库源码的副本，位于归档 `sources/` 下，不是 production API。

## 归档入口

主机证据归档在 `docs/research-20261024/results/tof-fusion-host-20261024/`，与 [基线锚点
`5810faa`](tof-fusion-validation-plan.md) 的仓库源码配合使用：
仓库源码锚点为 `5810faa8a396fd8cb2f9492a913f2af09ac13c31`，`estimator.cpp`、`terrain.cpp`、
`board_localization_replay.cpp` 等被引用源码的哈希记在 `manifest.json` 的 `repo_sources` 段。

| 目录 | 内容 |
| --- | --- |
| `sources/diag/` | 计数与 `__rdtsc` 诊断副本及其 CMake 配置 |
| `sources/trace/` | `--trace` driver 副本及 baseline/candidate 双目标 CMake 配置 |
| `sources/candidate/` | 候选一的 `estimator.cpp` 与 `estimator.hpp` |
| `sources/candidate-tests/` | 边界/无效传感器/陈旧/恢复用例的双链接 CMake 配置 |
| `sources/verify_manifest.ps1` | 按 `manifest.json` 核对归档字节数与 SHA-256 |
| `raw/ab/` | 无探针 A/B 的 30 组 `--paced 0` 与 5 组 `--paced 1` 原始 JSON |
| `raw/diag/`、`raw/trace/`、`raw/tests/` | 诊断运行输出、两侧聚合输出、用例返回码 |
| `trace/` | 逐 tick 轨迹（两侧相同，只留一份） |
| `manifest.json` | 输入、仓库源码、构建产物、归档文件的哈希与复算命令 |

归档内不包含构建产物。`manifest.json` 的 `binaries` 段记录本次使用的构建产物哈希，可由
`sources/` 下的配置与仓库源码重建。

## 复算命令

命令经 pwsh 7 启动 WSL 中的构建产物；`$archive` 为归档目录的 Linux 路径。

```powershell
$ErrorActionPreference = 'Stop'
$repo     = '/mnt/d/Robomaster code/drone'
$archive  = "$repo/docs/research-20261024/results/tof-fusion-host-20261024"
$work     = "$repo/build/tof-fusion-optimization-20261024/reproduce"

& wsl.exe -d Ubuntu-22.04 --exec cmake -S "$archive/sources/diag" -B "$work/diag" -G Ninja -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "configure failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --exec cmake --build "$work/diag" --target diag_replay
if ($LASTEXITCODE -ne 0) { throw "build failed: $LASTEXITCODE" }

& wsl.exe -d Ubuntu-22.04 --exec cmake -S "$archive/sources/trace" -B "$work/trace" -G Ninja -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "configure failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --exec cmake --build "$work/trace"
if ($LASTEXITCODE -ne 0) { throw "build failed: $LASTEXITCODE" }

& wsl.exe -d Ubuntu-22.04 --exec cmake -S "$archive/sources/candidate-tests" -B "$work/candidate-tests" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
if ($LASTEXITCODE -ne 0) { throw "configure failed: $LASTEXITCODE" }
& wsl.exe -d Ubuntu-22.04 --exec cmake --build "$work/candidate-tests"
if ($LASTEXITCODE -ne 0) { throw "build failed: $LASTEXITCODE" }
```

逐 tick 轨迹与无探针 A/B（`$variant` 取 `baseline` 或 `candidate`；A/B 的 `--paced` 取 `0` 或 `1`）：

```powershell
$ErrorActionPreference = 'Stop'
$variant = 'baseline'
$exe     = "/mnt/d/Robomaster code/drone/build/tof-fusion-optimization-20261024/reproduce/trace/${variant}_trace"

& wsl.exe -d Ubuntu-22.04 --cd '/mnt/d/Robomaster code/drone' --exec $exe --map build/board-localization-20261024/terrain_rmuc2027.rmtmap --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl --output "build/tof-fusion-optimization-20261024/reproduce/${variant}.json" --trace "build/tof-fusion-optimization-20261024/reproduce/${variant}.trace.jsonl" --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 1 --measurements build/localization-realtime-host/recompute/frames.jsonl
if ($LASTEXITCODE -ne 0) { throw "trace run failed: $LASTEXITCODE" }
```

归档哈希核对：

```powershell
$ErrorActionPreference = 'Stop'
& pwsh -NoProfile -File 'D:\Robomaster code\drone\docs\research-20261024\results\tof-fusion-host-20261024\sources\verify_manifest.ps1'
if ($LASTEXITCODE -ne 0) { throw "manifest verification failed: $LASTEXITCODE" }
```
