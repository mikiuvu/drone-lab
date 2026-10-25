# 0 号首次错误更新的离线关联核对

## 目的与范围

对 `run_20261025_133204` 中 0 号第一次错误 ToF 地形更新做离线几何关联核对：该次更新发生在
融合状态时刻 109.361 s（曝光 109.297 s），把模式从 `PEER_REFERENCE` 切到 `STRUCTURAL`，
状态 XY 一次移动 0.1087 m，真值插值误差由 0.0246 m 变为 0.0880 m。真值只用于诊断对照，不进入
控制路径。

## 方法

位置按记录速度回推到曝光时刻、姿态取记录状态姿态（近似，见限制），再调用生产
`TerrainMap::raycast`（与运行估计器同一份 `simulation/companion/src/terrain.cpp`）逐有效 cell
求静态地图轴向深度，并按生产门限判断该 cell 是否形成观测：`|d - hit.depth| <= terrain_range_gate_m`（0.35 m，
`types.hpp:170`）且 `|normal·(endpoint - hit.point)| <= terrain_plane_gate_m`（0.15 m，
`types.hpp:171`）。门限直接读当前头文件默认值；运行的 `map.json` 与 `companion_config.json`
均未覆盖它们。

估计器缓存按原始 `tof_input` 日志顺序确定：在目标 `accepted` 的 sensor 0 行处停止增长，取此前
各传感器最近一帧。缓存为 sensor 0 于 109.297 s（age 64 ms，19 个有效 cell）、sensor 1 于
109.231 s（age 130 ms，0 个）、sensor 2 于 109.231 s（age 130 ms，5 个）。

四组位姿：

| 组 | 位姿 |
| --- | --- |
| 0 | 曝光近似：状态位置按记录速度回退 64/130 ms，姿态取记录状态姿态 |
| 1 | 融合位姿，不回退 |
| 2 | 真值位置 + ULog 地面真值姿态（仅诊断） |
| 3 | 更新后位姿，同组 0 的回退与姿态口径 |

## 结果

| 组 | 有效 cell | 命中 | 形成观测 | 残差 RMS m | 最大 \|残差\| m |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0 曝光近似 | 24 | 21 | 21 | 0.0622 | 0.1471 |
| 1 融合位姿 | 24 | 21 | 21 | 0.0507 | 0.1248 |
| 2 真值位姿 | 24 | 24 | 24 | 0.0361 | 0.1245 |
| 3 更新后位姿 | 24 | 10 | 10 | 0.0175 | 0.0417 |

日志记录的该次更新：`inliers=11`、`fit_rank=3`、`fit_translation_m=0.1108`、
`fit_yaw_rad=-0.00346`、`residual_rms_m=0.0139`。

真值位姿下 24 个 cell 全部命中，其中 20 个与静态地图一致到毫米量级；其余 4 个是 sensor 0 最下面
一行 cell 58–61，测量深度 0.2352–0.2852 m 比真值位姿下的地图深度 0.3334–0.3600 m 近
48–125 mm，四格连续。

更新前后对比（组 0 → 组 3）：形成观测的 cell 由 21 降到 10，丢失 12 个、新增 1 个；20 个与真值
一致到毫米量级的 cell 中有 11 个在更新后失去支持（0:0、0:8、0:16、0:24、0:32、0:40、0:50、
0:51、0:52、0:62、0:63），而 cell 59、60 在更新后反而以 15.9 mm、11.9 mm 残差与静态地图吻合。
即更新把与地图一致的支持让出，同时让四个近距离返回变得"可解释"。

## 遮挡核对

对 cell 58–61 取各队友位置与姿态：位置用同刻真值；姿态取自各机 ULog，但队友已着陆停机，其 ULog
姿态都在曝光时刻 109.297 s 之前结束，只能取末帧作为静止机体近似，不是同曝光姿态。各机末帧与
曝光时刻的差为：1 号 105.620 s（差 3.677 s）、2 号 98.738 s（差 10.559 s）、3 号 91.990 s
（差 17.307 s）。结果四格测量端点均落在 3 号机体中心上方约 17–35 mm、距中心 45–60 mm；四条射线
在该近似姿态下都穿过 3 号的碰撞圆柱（r=0.052 m、半高 0.016 m），但观测深度都落在圆柱区间之外。
碰撞圆柱与末帧姿态都是近似，桨叶与视觉网格不在其中。因此这四格与"3 号上部视觉几何造成的近距
返回"相符，不能据此认定碰撞圆柱已精确解释测量深度。

## 限制

- 组 0、1、3 是常值姿态近似：曝光位置按记录速度回退，但旋转取记录状态姿态，没有生产
  `Estimator::attitudeDelta`。运行记录不含估计器使用的 IMU 姿态历史，因此该 `delta` 无法从记录
  还原；这些组用于给出线索，不是该次更新的逐位重放。
- ULog 时间映射：`vehicle_attitude_groundtruth.timestamp` 与 `truth_evaluation_only.jsonl` 共用
  已验证的同一时钟，探针按同刻直接取样并对四元数做 slerp。0 号 ULog 姿态覆盖 0.306–115.605 s，
  包含曝光与融合时刻（同刻插值比例 0.67）；请求时刻超出覆盖范围时探针直接报错，不夹取末帧。
  ULog 四元数为机体系 FRD→当地 NED，转成仿真 ENU 与估计器 FLU 机体系后，同刻欧拉角为
  roll -0.0066、pitch +0.0051、yaw +0.0208 rad；仅做世界坐标变换时 roll 会翻到 3.135 rad，
  与记录状态姿态不符，因此右乘了 FRD→FLU 的 `diag(1,-1,-1)`。
- 记录不含估计器内部缓存与线性化中间量，`estimate_before/after` 只能定位单次更新，不是逐位
  完整的 EKF 重放输入。
- 表格中的组 0 计数（21）是近似口径，不等于生产该次线性化的初始 inlier 数。

## 文件

- `scripts/probe_firstframe.py`：重建四组位姿、批量调用 raycast helper、汇总对比。
- `scripts/probe_occlusion.py`：cell 58–61 的队友位置/姿态与碰撞圆柱核对。
- `scripts/dump_ulog_attitude.py`：从各机 ULog 导出地面真值姿态与本地位置 CSV（WSL venv 的 pyulog）。
- `scripts/raycast_query.cc`：批量 raycast helper 源码，链接生产 `terrain.cpp`。
- `data/firstframe-probe.json`、`data/firstframe-occlusion.json`：逐 cell 与逐队友结果。
- `raw/firstframe-queries.txt`、`raw/firstframe-helper-stdout.txt`、`raw/firstframe-helper-stderr.bin`：
  helper 输入与原始输出字节。
- `manifest.json`：打包文件、外部输入与派生输入的 SHA-256，以及 helper 编译命令。
