# ToF 射线求交的前置 u 拒绝候选：等价与代价

## 结论

候选在 `TerrainMap::raycast` 叶子三角形循环里加了一个保守前置拒绝门，先算 `u_numerator=s.dot(p)`
再做符号与量级判断，命中时跳过 `1/det`、`q`、`w`、`d` 的计算。它与 baseline 逐条等价：主机 trace
1,583,109 B / SHA-256 `413804d4…96ef0`（与上一轮归档 trace 相同），板端两侧 trace 1,582,872 B /
SHA-256 `84f96075…a54cb6` 逐字节相同。

两侧都变慢：主机 8 对 AB/BA 无探针 A/B 的 `loop.estimator_s` 均值 0.221383 s → 0.234972 s，配对差
+6.14%（t = 11.25）；板端 2 对 AB/BA solo 定位 8.5455 s → 8.9524 s，配对差 +4.76%。本窗口内
「少算一次 double 除法」不等于更快：前置门在每个叶子三角形上都增加了比较与一次数据相关的分支。
候选不采纳，`simulation/companion/src/terrain.cpp` 未改，production 源码 SHA-256 保持
`bd8a04a44c2eb7e3bbe49404e62010c37640f5f5289d987a0508419e90fb0d7a`。

## 候选与数值论证

baseline 叶子循环按 Möller–Trumbore 求解：`p = ray×e2`、`det = e1·p`、平行门
`|det| < parallel_thresholds_[i]*ray_norm`，随后 `inverse_det = 1/det`、`u = s.dot(p)*inverse_det`，
再判 `u < -1e-7`。候选只把 `s.dot(p)` 存成同顺序的 double 临时值 `u_numerator`，在除法之前插入：

```cpp
if (std::isfinite(det) && std::isfinite(u_numerator) && std::fpclassify(det) == FP_NORMAL &&
    (u_numerator < 0) != (det < 0) && std::abs(u_numerator) >= 1e-6 * std::abs(det)) continue;
```

不成立时执行与 baseline 逐字相同的原式（`inverse_det = 1/det`、`u = u_numerator*inverse_det`、
`u < -1e-7`）。论证：候选只在明确为负且留有余量时提前拒绝。前置条件要求 `det` 与 `u_numerator`
有限、`det` 为规格化数、两者符号相反、且 `|u_numerator| ≥ 1e-6*|det|`。符号相反说明实数商
`u_numerator/det` 为负；量级条件给出 `|u_numerator/det| ≥ 1e-6`。原式 `u = fl(u_numerator*fl(1/det))`
的两次舍入只带来数个 `2^-53` 的相对偏差，不足以把量级 1e-6 的负值抬过阈值 `-1e-7`（门槛相对原阈值
留 10 倍余量），故原式会在同一条 `if (u < -1e-7) continue;` 处跳出，与直接跳过等价。乘积若极端大而
负向溢出，`u` 为 `-inf`，同样满足 `u < -1e-7` 而被拒绝，等价性不受影响；`det` 非有限、零或次正规，
以及 `u_numerator` 非有限时前置条件不成立，一律回原式。判据用乘法比较，不把除法改写成乘法去逼近
阈值。既有阈值、遍历与最近命中规则（`d > best` 仅拒绝严格更远，`d == best` 仍会更新 `best`，等距时
后到者覆盖先到者）、交点与法向计算、地图与 ToF 噪声均未改动。

## 计数

计数构建（`terrain_probe.cpp`，候选实现加叶子三角形判定计数，不用于性能比较）在该固定窗口给出：

| 计数 | 值 |
| --- | ---: |
| 叶子三角形 | 6655957 |
| 平行门拒绝 | 1 |
| 前置门拒绝 | 3221109（48.39%） |
| 前置门重算原式后违反 `u < -1e-7` | 0 |
| 回原式 | 3434847 |
| 回原式后 `u < -1e-7` 拒绝 | 1 |
| `w` 拒绝 | 3286128 |
| 深度拒绝 | 81373 |
| best 更新 | 67345 |

前置门覆盖了本窗口几乎全部 `u < -1e-7` 拒绝（回原式后只剩 1 次），即省下 3,221,109 次 double 除法；
代价是每个叶子三角形都多一次比较与分支。计数构建的 trace 与 baseline 同 SHA，说明计数未扰动结果。

## 主机 A/B

固定输入（map/truth/file，`--start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1`），
8 对 AB/BA 交替、`--paced 0`、无探针，判据 `loop.estimator_s`（不含地图载入）：

| 项 | baseline | candidate |
| --- | ---: | ---: |
| `estimator_s` 均值 | 0.221383 | 0.234972 |
| 配对差 | — | +0.013589 s（+6.14%） |
| 配对差标准差 / t | — | 0.003415 s / 11.25 |
| 该窗口 16 次运行合计 `compute_over_budget_ticks` | — | 1（candidate 第 3 对，单 tick 12.2 ms） |

8 对逐对差均为正（+0.0065 至 +0.0168 s，+2.90% 至 +7.64%）。逐对精度、指纹与融合计数一致：`xy_rmse_m` 0.03692680576521179、
`tof_frames` 453、`tof_fused_accepted` 271、`tof_fingerprint_fnv1a64` `df613bc18183bcbf`。
该主机为 24 核共享机器，同期另有离线 BVH 诊断任务，运行间地图载入 0.14–0.94 s，AB/BA 交替只抵消
线性漂移，不构成完全隔离的统计测量。

## 板端 A/B

riscv64-musl Release 构建，两侧同一 CMake 配置、唯一差异是 `terrain.cpp`；solo 定位、`--paced 1`、
无 `--trace`（避免 trace 写盘进入计时），2 对 AB/BA：

| 对 | 顺序 | baseline `estimator_s` | candidate `estimator_s` | 差 |
| ---: | --- | ---: | ---: | ---: |
| 1 | baseline → candidate | 8.579794 | 8.928812 | +0.349018（+4.07%） |
| 2 | candidate → baseline | 8.511217 | 8.975966 | +0.464749（+5.46%） |

均值 8.545505 s → 8.952389 s（+4.76%）。尾延迟与截止期同步劣化：`tick_compute_ms` p99
102.878 / 102.710 → 106.562 / 107.180 ms，p95 66.73 / 65.72 → 69.71 / 70.47 ms，max
135.50 / 134.42 → 139.85 / 140.23 ms；`ticks_per_second` 98.58 / 98.50 → 98.18 / 98.14；
`schedule_lag_ms` p99 718.90 / 687.37 → 876.05 / 914.70 ms；`deadline_misses` 821 / 812 → 855 / 859。
`compute_over_budget_ticks` 四次均为 151（该窗口 ToF 突发固定，计数不随候选变化）。
进程 CPU（`timing.cpu_user_plus_sys_s`）8.605 / 8.519 → 8.935 / 8.996 s，
`cpu_fraction_of_wall` 0.847 / 0.838 → 0.876 / 0.882，`peak_rss_kib` 42068 / 42352 → 42176 / 42292。
四次 solo 运行未记录温度（结果脚本只取 `free` 输出），板端 trace 两次运行结束时读数为 60.9 ℃ 与 61.6 ℃。
两侧精度与指纹逐项相同：`xy_rmse_m` 0.03692680576521158、
`input_fingerprint_fnv1a64` `2042c5553cb39432`、`tof_fingerprint_fnv1a64` `df613bc18183bcbf`、
`tof_frames` 453、`tof_fused_accepted` 271、`order_violations` 0。

## 反汇编确认

riscv64 Release 目标文件（`riscv64-unknown-linux-musl-objdump -d --demangle`）里，baseline 在平行门
之后立即算除法（`1d52: fdiv.d fa5,fs3,fa5`），随后才做 `u` 的乘与 `u < -1e-7` 判断；candidate 把
`u_numerator` 与前置条件放在前面，`1db8: bnez a5,2342 <.L779>` 命中前置门时直接跳向下一三角形，
`1dc2` 才是 `fdiv.d`，即除法没有被提前，源码上减少的除法在目标码里同样被跳过。片段见
`results/tof-ray-prefilter-20261024/asm/`。

## 限制

1. 未做单独的合成几何边界用例（NaN/Inf、`det` 符号翻转、次正规 `det` 与倒数溢出、近平行、边缘/
   等距/miss），这些情形明确未覆盖。等价依据是固定输入上的验证：固定窗口 3,221,109 次前置拒绝中
   0 次违反 `u < -1e-7`，主机与板端同平台两侧 trace 逐字节一致，并有反汇编核对。候选只在明确为负
   且 10 倍余量成立时提前拒绝，上述论证不构成对任意输入的严格数值证明。
2. 主机 A/B 在共享主机上进行，与其它任务并行，不是隔离统计；结论只覆盖该固定窗口与 x86-64。
3. 板端只做 solo 定位：候选已明确变慢，未做 coexistence 与 NPU 并发，也未复用上一轮
   UINT8 模型与 runner。
4. 板端与主机 trace 不逐位一致；不同架构之间的舍入差异未归因，本次等价判据是同平台两侧对照一致。

## 复现

`sources/` 是复制到新目录后即可用的版本，`sources/original/` 为实际测量脚本的字节副本，仅作记录。

1. 把 `sources/` 复制到新的 `build/tof-ray-prefilter-20261024/`，保持 `trace/`、`riscv64/`、`diag/`、
   `board/` 的相对层级。
2. 把三份 `CMakeLists.txt` 的 `REPO` 指向本机仓库，在 WSL 里配置并构建 baseline/candidate：
   `cmake -S trace -B trace/build -G Ninja -DCMAKE_BUILD_TYPE=Release` 后 `cmake --build trace/build -j 8`；
   `riscv64/` 加 `-DCMAKE_CXX_COMPILER=<riscv64-unknown-linux-musl-g++>`，`diag/` 同 trace。
3. 用 PowerShell 跑 A/B，`-Root` 指向新目录（脚本拒绝覆盖已存在的输出，并要求 `-Root` 下已有对应构建）：
   `pwsh -File <新目录>/run-host-ab.ps1 -Root <新目录>`；
   `pwsh -File <新目录>/board/run-board-ab.ps1 -Root <新目录>`。

## 归档

证据归档在 `docs/research-20261024/results/tof-ray-prefilter-20261024/`：`sources/` 为 baseline、
candidate、计数副本、三份 CMake 与运行脚本（`original/` 为实际测量脚本的字节副本），`raw/` 为 8 对主机
A/B 原始 JSON、计数输出、两侧聚合输出与板端各次 `manifest.json`/`result.json`，`trace/` 为每个平台一份
trace（同平台两侧相同，两侧 SHA 记在 `manifest.json`），`asm/` 为关键分支片段。`manifest.json` 记录
输入、仓库源码、构建产物与板端占用检查、归档文件的 bytes/SHA-256 及实际命令，是完整证据入口；
`verify_manifest.ps1` 可复算核对。

板卡占用检查用 `scripts/run_npu_forward.py --preflight-only` 采一次，确认 `licheervnano-8455` 上没有
其它研究线测试进程与残留 runner；原始 `device-before.txt`、`processes-before.txt` 归档在
`raw/board-process-check/`，未运行测量或算法。
