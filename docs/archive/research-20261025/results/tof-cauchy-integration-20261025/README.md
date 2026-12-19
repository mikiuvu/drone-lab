# ToF 地形重尾权重集成：8 用例收益与 bounded recovery 回归

把 `docs/research-20261025/results/tof-robust-loss-20261025` 的候选权重直接合入生产估计器后，
8 个静态用例的收益复现，但既有的地形信任域与 bounded recovery 语义出现回归。直接 Cauchy 替换未采用，
生产 `simulation/companion/src/estimator.cpp` 与 `simulation/tests/test_companion.cpp` 保持在 HEAD
`d0a2d6b` 内容；候选 diff 完整保存在 `sources/`。

## 候选改动

只有地形点到面匹配的信息权重一行：

```
huber(r, sigma)/sigma^2   ->   config.terrain ? 1/(sigma^2 + r^2) : huber(r, sigma)/sigma^2
```

`tof_sigma_m` 仍为 0.035 m，非地形（点到线）分支保持 Huber，80% 支持保留门限、信任域
（0.15 m / 0.10 rad）、恢复流程、任务与噪声配置均未改，接口与状态维度不变。完整 diff 见
`sources/production-estimator.diff`，测试改动见 `sources/production-test_companion.diff`。

## 恢复场景回归

场景：走廊角点，先验 x 偏 +0.16 m，真值在原点，输入与地图一致（64 个有效 cell）。
该偏差恰好越过 0.15 m 信任域，是 `test_tof_bounded_recovery.cpp` 用于触发 bounded recovery 的场景。

默认 5 次迭代预算下：

| 版本 | linearize | raycast 调用 | 末次混合步长 | 收敛 | accepted | reason | 后验 XY m | fit yaw rad |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Huber（HEAD） | 3 | 192 | 0 | 是 | 0 | terrain_update_trust_region | 0.16（状态未更新） | 0 |
| Cauchy 候选 | 5 | 320 | 0.0103512 | 否 | 1 | terrain_point_to_plane_rank_3_cumulative_3 | 0.0398754 | -0.0374667 |

「末次混合步长」是 `probe_last_step`，即末次 linearize 的 [x, y, yaw] 步长向量范数，平移与航向混合
计权，沿用生产 `1e-5` 的数值收敛阈值，不表示米。

Huber 在 3 次 linearize 内收敛到真值（末次残差 0），0.16 m 位移超出信任域，按原语义拒绝并进入
3 帧确认的 bounded recovery；位姿、协方差、绝对参考与融合时间不变。

候选在 5 次预算内未收敛，位移 0.145320 m 落在信任域内，被当作普通更新接受，后验 XY 误差
39.9 mm、航向被拉偏 37.5 mrad。`corner-trace.txt` 与 `logs/trace-candidate-stderr.txt` 记录了逐次
linearize：第 1 次步长为 (-0.091370927, 0, 0)（纯 x，与 Huber 相同，可按米读），第 2 次起方向变为
(-0.0342065, +0.0635388, -0.0639689)——重尾权重把 40 个残差 0.0686 m 的 cell 压到约 0.21 倍权重后，
信息矩阵由 24 个近零残差 cell 主导，梯度被投影成 y/yaw 串扰，其后每步只衰减约 0.4 倍。

迭代预算对比（同一输入，重复 5 次）：

| 预算 | linearize | raycast 调用 | 末次混合步长 | 收敛 | accepted | reason | 后验 XY m | fit yaw rad | 宿主耗时中位（最小–最大）µs |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 5 | 5 | 320 | 0.0103512 | 否 | 1 | terrain_point_to_plane_rank_3_cumulative_3 | 0.0398754 | -0.0374667 | 45.9（45.6–51.0） |
| 8 | 8 | 512 | 0.0016874 | 否 | 1 | terrain_point_to_plane_rank_3_cumulative_3 | 0.0274064 | -0.0243641 | 72.2（71.1–76.6） |
| 12 | 12 | 768 | 8.24399e-05 | 否 | 0 | terrain_update_trust_region | 0.16（状态未更新） | -0.0223447 | 106.1（104.0–112.6） |

预算扩到 12 次时位移重新越过信任域、门限再次触发，但末次混合步长仍为 8.24e-5 > 1e-5 收敛门限，
只能说明有限预算内未恢复到期望解；本实验不区分“收敛过慢”与“重尾权重本身的多峰局部极小”。
预算只用于诊断，生产迭代预算仍为 5。

## 8 用例（Huber 对 Cauchy，预算 5）

同一 fixture（走廊 6 例 + 真实地形索引 12 点静态合成 2 例）逐 case 记录，后验 XY 误差单位 m：

| case | Huber accepted / 后验 XY | Cauchy accepted / 后验 XY |
| --- | --- | --- |
| reject-regional-far-echo（前三行 24 cell +0.15 m） | 0（terrain_support_retention_gate） / 0 | 1 / 0.00706176 |
| counterexample-regional-far-echo（左三列 24 cell +0.15 m） | 1 / 0.115689 | 0（terrain_support_retention_gate） / 0 |
| accept-biased-initial-x（x 初偏 0.12 m） | 1 / 0.00287927 | 1 / 0.00287927 |
| accept-clean-unbiased | 1 / 0 | 1 / 0 |
| accept-biased-initial-y（y 初偏 −0.11 m） | 1 / 0.0155489 | 1 / 0.00369233 |
| foreground-2cell-110mm（64 点，2 点短 0.11 m） | 1 / 0.00945552 | 1 / 0.00109629 |
| sparse-12cell-clean | 1 / 0 | 1 / 0 |
| sparse-12cell-foreground（12 点，2 点前景污染） | 1 / 0.0691612 | 1 / 0.00923836 |

两个区域偏差反例的保留门限结果发生互换（Huber 拒绝前三行污染、接受左三列污染；候选相反），
门限本身未改，触发取决于权重影响下的收敛支持。稀疏两例的独立重算计数与残差 RMS 与报告一致
（`check=pass`）。

## 测试状态

官方 host build `/home/devcontainers/drone-sim/build-companion`（RelWithDebInfo、OpenCV ON、NPU OFF、TESTS ON）：

| 版本 | test_companion | test_tof_bounded_recovery | drone_companion_runner |
| --- | --- | --- | --- |
| Cauchy 候选（含 3 个新测试函数接入 main） | exit 0 | exit 134（`test_tof_bounded_recovery.cpp:34` 断言失败） | 未构建 |
| HEAD 基线 | exit 0 | exit 0 | 构建通过 |

候选失败原因：`requiresIndependentConsistentExposuresAndKeepsStepBound` 期望 0.16 m 偏差被信任域拒绝，
候选却接受为普通更新。原始输出见 `logs/target-candidate-*`，基线复查见 `logs/target-baseline-*`。

## 代价

`raycast 调用` 是估计器实际调用 `TerrainMap::raycast` 的次数，`cell 访问` 是 linearize 循环遍历的
cell 数（每次 linearize 64）。角点场景单次 `fuseTof` 的宿主耗时：Huber 26.9 µs（3 次 linearize，
192 raycast），候选 45.9 µs（5 次），预算 12 时 106.1 µs（768 raycast）。计时在 WSL 内的
g++ -O1 host build 上测得，包含探针计数指令，只用于相对比较，不代表板端速度。

## 限制

- 角点场景是合成走廊，0.16 m 偏差恰好越过 0.15 m 门限，初始支持只有 24 个 cell（16 个近零残差
  侧墙 cell 与 8 个 0.09 m 残差 cell），40 个前墙 cell 被点到面门限排除。
- 8 用例中两个区域偏差反例是对抗注入；稀疏 12 点是静态合成，不是原始动态事件的 EKF 重放。
- 9 个用例与单次恢复场景不足以判断整体定位稳定性，本结果不覆盖动态任务。
- 迭代预算只扩到 12 次，未证明存在多峰局部极小，也未测板端耗时。

## 文件

- `budget-summary.csv`：4 个 binary × 9 个 case 的 accepted、reason、后验误差、linearize 次数、
  raycast 数、末次步长、收敛标志与 5 次重复的耗时最小/中位/最大。
- `budget-runs-all.csv`：上述汇总的逐次原始记录（4 binary × 5 次运行）。
- `corner-trace.txt`：角点场景首帧逐次 linearize 的 step/count/rank/特征值（Huber 与候选）。
- `report-base.txt` / `report-candidate.txt`：角点场景四个子场景（严格拒绝、恢复序列、大跳变、
  候选变化）的完整报告字段。
- `logs/`：候选与基线的构建、两个 target 的运行输出与真实退出码，以及两份完整 stderr trace。
- `sources/`：候选 production diff、测试 diff、探针与插桩 diff、探针源码、估计器副本、运行脚本，
  以及 `work-raw-sha256.txt`（work 侧逐次原始证据的 SHA-256 与字节数）。

## 来源

| 项 | SHA-256 |
| --- | --- |
| `simulation/companion/src/estimator.cpp`（HEAD d0a2d6b） | d11ae9c0fd36f5cbaeb5e1fa658ccdba3141854738f3f009765e8219d86e08da |
| 候选 `estimator.cpp`（保存的候选快照） | 6ad540260be41cd0ef10f4c3cf83091aa1206e48bbf2ee33e64cb42658e4b81c |
| 候选 `test_companion.cpp`（保存的候选快照） | 0464bf978f5f25edabc57071b1e52b24de7ddc922f4ffa54a23796379b43fca0 |
| 地形索引 `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap` | 97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6 |

编译：WSL Ubuntu-22.04，`g++ -std=c++17 -O1 -I <production include> -I /usr/include/eigen3`，
命令与退出码见 `sources/run-probe.ps1`、`sources/run-budget.ps1`、`sources/build-targets.ps1`、
`sources/run-targets.ps1`。逐次运行的原始 metrics 文件（含输入转储）保留在
`work/tof-cauchy-integration-20261025/probe/`。
