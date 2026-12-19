# 110.609 s 坏更新的真值几何前景返回诊断

对 `run_20261025_154938` 中融合状态时刻 110.609 s 的 0 号 ToF 地形更新，在真值曝光位姿下把该帧
每个 valid cell 的实测轴向深度与静态地图命中面比较，判断哪些返回明显在地图表面前方。只做这 3 帧。

## 帧与来源

按 `companion_0.jsonl` 原始 `tof_input` 日志顺序推进到第 69908 行处理完即停止，取当时每 sensor
的最新帧：

| sensor | 输入行 | 曝光 s | valid cell | 地图命中 |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 69908 | 110.551 | 8（56–63） | 8 |
| 1 | 69869 | 110.485 | 0 | 0 |
| 2 | 69885 | 110.485 | 4（36、44、52、60） | 4 |

sensor 1 与 2 的最新帧曝光为 110.485 s，与目标帧的 110.551 s 不同，因此 peer 对照只用 sensor 0
的曝光时刻。这些帧是记录顺序下的缓存候选，不是估计器内部缓存的重放。

## 方法

位置取 `truth_evaluation_only` 车辆 0 在曝光时刻的线性插值；姿态取 ULog
`vehicle_attitude_groundtruth` 在该时刻的四元数 slerp，
`R_world_from_body = NED_TO_ENU · R_FRD_to_NED · diag(1,-1,-1)`；覆盖范围外直接报错，不夹末帧。
安装外参取 as-run `companion_config.json`；射线用生产 `Estimator::tofRayBody` 的同一公式
（未归一化的轴向参数），`origin = 真值位置 + R · mount.translation`。

查询用现有 helper（production `TerrainMap`，加载地形一次）对每个 valid cell 同时做
maxdistance 4 m 与 `d + 0.35 m` 两个范围；miss 保留为 miss，不当 0。

真值航向交叉校验：旋转得到的航向与真值航向相差 −2.776e−06 / +1.249e−07 / +1.249e−07 rad，
门限 1e−3 rad。

## 结果

sensor 0 八个 cell（曝光 110.551 s）：

| cell | 实测 d m | 地图 d m | d − d_map mm | n·ray | 平面残差 mm | 分类 |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 56 | 0.287957774 | 0.288131323 | −0.17 | −0.3288 | +0.06 | 与地图一致 |
| 57 | 0.304534259 | 0.301906803 | +2.63 | −0.8930 | −2.35 | 与地图一致 |
| 58 | 0.334392784 | 0.329342513 | +5.05 | −0.8186 | −4.13 | 与地图一致 |
| 59 | 0.247060597 | 0.349298215 | −102.24 | −1.0097 | +103.23 | 前景返回 |
| 60 | 0.236613582 | 0.349883939 | −113.27 | −1.0080 | +114.18 | 前景返回 |
| 61 | 0.324977603 | 0.325199273 | −0.22 | −0.8277 | +0.18 | 与地图一致 |
| 62 | 0.301993908 | 0.299175830 | +2.82 | −0.8997 | −2.54 | 与地图一致 |
| 63 | 0.276374299 | 0.277008741 | −0.63 | −0.9717 | +0.62 | 与地图一致 |

sensor 2 四个 cell（曝光 110.485 s）全部 |d − d_map| ≤ 5.37 mm，均为与地图一致。sensor 1 无
valid cell。

合计 12 个 valid cell：10 个与地图一致（最大 |d − d_map| 5.36 mm），2 个明显前景返回。
分类阈值为 |d − d_map| ≤ 20 mm 一致、−50 mm < d − d_map ≤ −20 mm 略前景、≤ −50 mm 前景返回。

## 掠射角不构成解释

对平面命中点有恒等式 `n·(endpoint − point) = (d − d_map)·(n·ray)`，即平面残差只是轴向深度差乘上
`n·ray`；`n·ray` 接近 0 时残差必然很小，不能读成深度一致。两个前景 cell 的 `n·ray` 为
−1.0097 / −1.0080，接近法向入射，没有掠射衰减：残差绝对值 103.23 / 114.18 mm 约为轴向差的
1.0097 / 1.0080 倍且符号相反，与恒等式一致。`|n·ray|` 略大于 1 是因为射线保持未归一化的轴向
参数。因此角度掩盖不成立。

## peer 3 端点对照

两个前景 cell 的端点（`origin + d · ray`）到同曝光 peer 3 真值中心：

| cell | 3D mm | XY mm | dz mm |
| ---: | ---: | ---: | ---: |
| 59 | 45.7 | 29.6 | +34.8 |
| 60 | 56.0 | 41.4 | +37.8 |

同一帧其余六个 cell 的端点到 peer 3 中心为 73.5–105.2 mm。45.7 / 56.0 mm 且 dz +34.8 / +37.8 mm
只与 peer 3 上部几何相符，支持「可能机体遮挡」，但未建模机体表面，不能据此确定精确遮挡物。

## 限制

- 诊断在真值位姿下进行。生产关联从更新前估计位姿出发并在迭代中不断变化；本次更新前/后 XY 误差
  分别为 0.004684 m / 0.068087 m，生产门限的通过与否以该过程的位姿为准，本文真值位姿几何不替代
  生产关联。
- 真值只用于评估对照，不进入控制路径。
- 只覆盖这 3 帧 12 个 valid cell，不外推到其他帧或其他传感器。

## 来源

| 项 | SHA-256 |
| --- | --- |
| `companion_0.jsonl` | cdf730a917a108e776ae44f9cf3a0fc80a705d1267a18efa63990e386bb62239 |
| `truth_evaluation_only.jsonl` | 9143329dd68898d51ebf7381072cf879777ea7bafad40cef4cc5634e83e1de44 |
| `companion_config.json` | defd69e6cfbd4d7d77f140b108442504e9a059c23843449f803236dad31b4174 |
| ULog `px4_0/log/2026-10-25/07_49_55.ulg` | 22d88cb703dbf0ab936aef734b4f4d88e8761d95ec41081f3ad69e619f3ae70c |
| 地形索引 `terrain.sah.rmtmap` | 97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6 |
| helper 二进制 `raycast_query`（62232 B） | 5614b11351d469021002c44d8c39913766d75a214eabee7396f973d9a453bd04 |
| helper 源码 `raycast_query.cc` | e042c1ddf0f69ddcedce8a4f5234f3b758b18da9bd85d8c1f89deafc4d0aa8c7 |
| 生产 `simulation/companion/src/estimator.cpp` | d11ae9c0fd36f5cbaeb5e1fa658ccdba3141854738f3f009765e8219d86e08da |

## 文件

- `frames.json`：三帧的曝光时刻、真值左右样本、四元数左右覆盖与插值比例、安装外参、origin 与
  valid cell 明细。
- `queries.txt` / `helper-stdout.txt` / `helper-stderr.bin`：helper 的原始查询、标准输出与标准
  错误字节（24 条查询，ID 集合与结果 ID 集合逐条核对一致）。
- `foreground-analysis.json`：逐 cell 的深度差、`n·ray`、平面残差、分类与 peer 3 端点距离。
- `prepare.log` / `analyze.log`：两个脚本的标准输出。
- `scripts/`：帧准备与汇总脚本。
- `sources/raycast_query.cc`：所用 helper 的原始源码。
- `manifest.json`：本目录文件的字节数与 SHA-256，以及输入来源的 SHA-256。
