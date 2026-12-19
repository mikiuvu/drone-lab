# ToF 地形观测损失 A/B：Huber 对 Cauchy

验证当前 Huber 对 2 个约 10 cm 前景返回只轻微降权时是否仍会拉偏位姿，并对比重尾 Cauchy 观测损失。
两个 binary 由同一 fixture 与同一 terrain 构建，只差链接的 `estimator.cpp`。

## 改动

实验副本只改 terrain 分支的信息权重：

```
huber(r, sigma)/sigma^2   ->   config.terrain ? 1/(sigma^2 + r^2) : huber(r, sigma)/sigma^2
```

`sigma` 仍为 0.035 m。非地形（点到线）分支保持 Huber；80% 支持保留门限、恢复流程、任务与噪声
配置均未改，接口与状态维度不变。源码差异见 `sources/estimator-loss.diff`。

在 r = 0.11 m、sigma = 0.035 m 处：Huber 因子 `2.5/(r/sigma)` = 0.7955；Cauchy 相对因子
`sigma^2/(sigma^2+r^2)` = 0.09193。

## 用例与结果

后验 XY 误差为 `sqrt((x-x_truth)^2+(y-y_truth)^2)`，单位 m。

| case | accepted 基线→候选 | support 基线→候选 | 后验 XY 基线→候选 |
| --- | --- | --- | --- |
| reject-regional-far-echo（前三行 24 cell +0.15 m） | 0→1 | 48/64→64/64 | 0 → 0.00706176033 |
| counterexample-regional-far-echo（左三列 24 cell +0.15 m） | 1→0 | 56/64→48/64 | 0.115688808 → 0 |
| accept-biased-initial-x（x 初偏 0.12 m） | 1→1 | 64/64→64/64 | 0.0028792706 → 0.00287927075 |
| accept-clean-unbiased | 1→1 | 64/64→64/64 | 0 → 0 |
| accept-biased-initial-y（y 初偏 −0.11 m） | 1→1 | 48/48→48/48 | 0.0155489495 → 0.00369233009 |
| foreground-2cell-110mm（64 点，2 点短 0.11 m） | 1→1 | 64/64→64/64 | 0.00945552257 → 0.00109629468 |
| sparse-12cell-clean | 1→1 | 12/12→12/12 | 0 → 0 |
| sparse-12cell-foreground | 1→1 | 10/12→12/12 | 0.0691611579 → 0.00923836434 |

稀疏 12 点静态合成用真实 `terrain.sah.rmtmap` 与 as-run 安装外参，位姿取
`landing-foreground-20261025/frames.json` 中 sensor 0 的曝光真值位姿；同一真值位姿为 sensor 0
渲染 56–63、为 sensor 2 渲染 36/44/52/60，sensor 1 无有效点，合计 12 点。sensor 2 先 fuse
（4 点通常 `too_few_structural_returns`）再 fuse sensor 0，同一时间戳 1000000 us，IMU 姿态与
真值位姿一致。前景版把 sensor 0 的 cell 59/60 分别比该真值地图深度短 0.102237618 / 0.113270357 m，
其余 10 点保持地图深度。12 点全部命中地图，无 miss。

## 测量结果

- 稀疏 12 点：clean 两版均 0 误差 accepted，rank 3，support 12/12，未被错误阻断。
- 稀疏 12 点前景污染：Huber 后验 69.161 mm、support 10/12；Cauchy 9.238 mm、support 12/12。
  基线的 support 10/12 与该 run 实际事件的 10/12 一致，但这是静态合成的幅度与掩码一致，
  不是事件重放。
- 64 点场景：Huber 9.456 mm → Cauchy 1.096 mm。
- 正常纠偏保留：x 初偏 0.12 m 两版后验均 2.879 mm；y 初偏 −0.11 m 由 15.549 mm 降到 3.692 mm，
  两版均 accepted。
- 两个区域偏差对抗注入的保留门限结果发生互换：前三行污染由拒绝变为 accepted（后验 7.06 mm），
  左三列污染由 accepted 变为拒绝。门限本身未改，但其触发取决于权重影响下的收敛支持。

## 独立核对

每个 case 的独立重算按该 case 实际缓存帧合计，而不是只看单帧。稀疏两例断言
`重算 count == report.inliers` 且残差 RMS 一致（两版均 `check=pass`）；sensor 0 单帧小表以
`obs0_*` / `rms0_*` 单列。两版输入字节 SHA-256 相同（`8e3b8097…4460c7`）。

## 限制

- 稀疏 12 点是静态合成：地形、valid 掩码与幅度取自真实 run，但输入、安装缓存与曝光序列与原始
  动态帧不同，不是 110.609 s 事件的 EKF 重放。
- 两个区域偏差反例是对抗注入，不是默认噪声。
- 8 个用例不足以判断整体定位稳定性。
- 静态合成结果不覆盖动态任务。

## 来源

| 项 | SHA-256 |
| --- | --- |
| `sources/base/estimator.cpp`（production 副本） | d11ae9c0fd36f5cbaeb5e1fa658ccdba3141854738f3f009765e8219d86e08da |
| `sources/base/terrain.cpp`（production 副本） | bd8a04a44c2eb7e3bbe49404e62010c37640f5f5289d987a0508419e90fb0d7a |
| `sources/base/types.hpp`（production 副本） | 5c596b31dbbdc387b63836f782719ea1a1384c8be989b9372e8aa23c48917d44 |
| `sources/candidate/estimator.cpp` | 248313007fe98eea10a0083266643a7e995975f9b3564bb9730fde8449b10ad1 |
| `sources/tof_robust_loss_ab.cpp` | 41583c9ba723dcd99426b76445632aeafb5c85b3ab0b4ebcdfefd53f311306cf |
| 地形索引 `terrain.sah.rmtmap` | 97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6 |

编译：`g++ -std=c++17 -O1 -I simulation/companion/include -I /usr/include/eigen3`，命令行见
`build.log`，运行记录见 `run.log`。

## 文件

- `ab-comparison.json`：逐 case 的基线/候选指标与差值、输入 SHA、字段适用范围。
- `run_base-*` / `run_candidate-*`：两版二进制的指标、输入转储与原始标准输出/错误字节。
- `build.log` / `run.log` / `compare.log`：编译、运行与汇总记录。
- `sources/`：不可变 base 副本、候选副本、fixture、对比脚本与源码差异。
- `manifest.json`：本目录文件的字节数与 SHA-256，以及输入来源的 SHA-256。
