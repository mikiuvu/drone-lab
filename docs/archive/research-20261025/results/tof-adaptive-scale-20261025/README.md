# ToF 地形自适应鲁棒尺度：9 用例与 bounded recovery 回归

候选在生产 `simulation/companion/src/estimator.cpp` 的地形点到面分支改为先收集既有观测、再按残差
中位尺度自适应加权（两遍遍历 + 绝对残差排序），非地形（点到线）分支保持原 Huber 的即时累计。
本目录保存候选与基线（HEAD + 迭代探针）在 9 个静态用例和原 `test_tof_bounded_recovery` 场景下的
源码快照、原始日志与逐 case 机器指标。

## 候选改动

地形分支的鲁棒尺度由本轮已收集观测的残差中位数换算：

```
c = max(sigma, median(|r|) / Φ⁻¹(0.75))
Φ⁻¹(0.75) = 0.6744897501960817
sigma     = 0.035
w         = 1 / (sigma^2 * (1 + (r/c)^2))
```

非地形分支保持 `huber(r, sigma)/sigma^2`。信任域（0.15 m / 0.10 rad）、80% 支持保留门限、
普通 ICP 5 轮循环、bounded recovery 的独立曝光一致性确认流程（候选一致、曝光递增、间隔 ≤ tof_timeout、
累计跨度 ≥ 50000 µs，无固定帧数要求）与 `test_tof_bounded_recovery.cpp` 的断言均未改。
基线两份：`sources/base-estimator.cpp`（原文件，用于角点探针与恢复回归），
`sources/base-instrumented-estimator.cpp`（追加探针计数，用于 9 用例指标）。

## 9 用例（后验 XY 误差，单位 m）

| case | 基线 accepted / reason | 基线后验 XY | 候选 accepted / reason | 候选后验 XY |
| --- | --- | --- | --- | --- |
| reject-regional-far-echo | 0 / terrain_support_retention_gate | 0 | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.00706176 |
| counterexample-regional-far-echo | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.115689 | 0 / terrain_support_retention_gate | 0 |
| accept-biased-initial-x | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.00287927 | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.00287927 |
| accept-clean-unbiased | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0 | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0 |
| accept-biased-initial-y | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.0155489 | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.00369233 |
| foreground-2cell-110mm | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.00945552 | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.00109629 |
| recovery-corner-160mm | 0 / terrain_update_trust_region | 0.16（状态未更新） | 0 / terrain_update_trust_region | 0.16（状态未更新） |
| sparse-12cell-clean | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0 | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0 |
| sparse-12cell-foreground | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.0691612 | 1 / terrain_point_to_plane_rank_3_cumulative_3 | 0.00923836 |

两个区域偏差反例的保留门限结果发生互换（基线拒绝前三行污染、接受左三列污染；候选相反），
门限本身未改，触发取决于自适应权重影响下的收敛支持。稀疏两例的独立重算计数与残差 RMS 与报告一致
（`check=pass`）。

## 恢复场景

`recovery-corner-160mm`：先验 x 偏 +0.16 m，真值在原点，输入与地图一致，单帧 `fuseTof`。
基线与候选同为 `accepted=0 gated=1 degenerate=1 reason=terrain_update_trust_region`，
位移 -0.16 m 越过 0.15 m 信任域，状态、协方差、绝对参考与融合时间均未更新（后验 XY 保持 0.16）。
角点探针的恢复序列（B 组三次曝光）基线与候选同样在第三次曝光接受为
`terrain_bounded_recovery_rank_3_cumulative_3`：基线后验 XY=12.835 mm（x=0.012502678, y=0.002900279），
候选后验 XY=13.010 mm（x=0.012665547, y=0.002975187）。原 `test_tof_bounded_recovery.cpp`
在基线与候选下均 exit 0，恢复语义与断言不变。

## 迭代与容量计数口径

- 普通 ICP 循环 `for(iteration=0; iteration<5; ...)` 每次 `fuseTof` 最多 5 轮 linearize。
- 超信任域的 bounded recovery 会按原逻辑在截断位姿额外执行 1 次 linearize（`clipped_linearization`），
  因此单次 `fuseTof` 的 linearize 调用可到 6 次。
- 稀疏两例在同一个探针区间内先后调用两次 `fuseTof`（先 sensor 2 后 sensor 0），
  `probe_linearize` 是两次之和：clean=2（1 次退化 `too_few_structural_returns` + 1 次普通主调用收敛），
  foreground=6（1 次退化 + 5 次普通主循环未收敛）。
- 每轮 linearize 最多访问 192 个 cell（3 个缓存 × 64 cell，实际取决于缓存新鲜度与姿态）。观测收集数组
  `std::array<LineObservation,192>`（sizeof 56，192×56=10752 字节）与排序数组 `std::array<double,192>`
  （192×8=1536 字节）两数组 sizeof 合计 12288 B，未计其它局部对象与编译器栈布局。`sensor_index` 已在
  `fuseTof` 入口校验为 0..2，越界帧直接以 `tof_invalid_or_duplicate` 返回，构成数组边界依据。

## 自适应 trace

三份候选 stderr 的 `adaptive iter=... m=... c=...` 行数（按子串计数）：

| 文件 | trace 行数 |
| --- | --- |
| logs/cases-candidate.stderr.log | 31 |
| logs/corner-candidate.stderr.txt | 38 |
| logs/recovery-candidate.stderr.txt | 46 |
| 合计 | 115 |

逐行核对 `c == max(0.035, m/0.6744897501960817)`（容差 1e-8），115 行不匹配 0。
三个文件的首条 trace 行前各有 1 个 NUL 字节：wsl.exe 的 localhost 警告是 UTF-16LE，与程序的
ASCII stderr 混在同一原始字节流，故按行首 `^adaptive` 匹配会漏这 3 行（得 112），按子串匹配为 115。
原始字节保留未改。

## host 计时限制

`elapsed_us` 是 WSL 内 `g++ -O1` host build 的仪器化单次计时，包含探针计数指令，
只用于同一 host 上的相对观察，不构成板端性能结论，也不能据此总结提升。

## 未覆盖

- 不是完整 EKF 回放，不是飞行验收，不含板端性能。
- 9 例为合成走廊与静态合成稀疏点，不足以判断整体定位稳定性，不覆盖动态任务。

## 文件

- `metrics/`：基线、候选的逐 case 机器指标（`cases-*-metrics.txt`）与输入字节转储
  （`cases-*-inputs.txt`）。
- `logs/`：编译、运行与退出码原始输出，含三份完整候选 stderr trace。
- `sources/`：基线与候选 `estimator.cpp` 快照、A/B fixture（`adaptive_harness.cpp`）、
  角点恢复探针（`corner_probe.cpp`）与运行脚本。
- `manifest.sha256`：本目录逐文件 SHA-256 与字节数。
- `copy-origins.json`：每个文件在 `work/tof-adaptive-scale-20261025/` 的原始路径。

## 来源

| 项 | SHA-256 |
| --- | --- |
| 基线 `estimator.cpp`（`sources/base-estimator.cpp`） | d11ae9c0fd36f5cbaeb5e1fa658ccdba3141854738f3f009765e8219d86e08da |
| 插桩基线（`sources/base-instrumented-estimator.cpp`） | e389952c28650654a936ce76e88be1bf81615ec24bc0b68dc116165f69fce887 |
| 候选（`sources/candidate-estimator.cpp`） | 957c7a9375db7dc737203628540b4444e45b61bb0143f56a49a37d37d10ea0b4 |
| 输入转储 `cases-base-inputs.txt` / `cases-candidate-inputs.txt` | 2ab77c6d8141f8f414be377c959e27c64ed35fccc19e7daefb3a0fb7190aca48 |
| 地形索引 `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap` | 97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6 |

编译：WSL Ubuntu-22.04，`g++ -std=c++17 -O1 -I <production include> -I /usr/include/eigen3`，
命令与真实退出码见 `sources/run-cases.ps1`、`sources/run-first.ps1` 与 `logs/`。
