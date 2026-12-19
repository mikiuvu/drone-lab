# 现行默认配置 baseline 复现：0 号归位失败

## 目的与范围

一次现行默认配置的 SITL baseline（软件仿真，不是硬件飞行），检验
`simulation/maps/rmuc_2027.json` 默认降落配置下整队物理验收能否通过，并为 0 号归位失败保留
可复查的版本、输入与有界原始片段。

## 验收结果

`run_20261025_133204` 独立物理验收未通过，失败项 `mission_not_complete`、
`vehicle_0_truth_home_not_confirmed`。0 号 `xy_error=0.0971 m`（限 0.05）、
`z_error=0.039997 m`（限 0.035）；1/2/3 号通过，z 误差约 0.001 m。机间接触样本 0，
无 unrecoverable 事件，四机触压达标。任务在 145.421 s 以 `ABORTED` 结束，原因
`降落阶段超时，等待着地停机反馈`。

与 `run_20261016_230101` 属同一失败模式：失败项相同，机间接触 0，0 号 z 误差同为 0.040 m，
xy 误差 0.097 m 对 0.083 m。

## 失败窗口

时间域：`truth_evaluation_only.jsonl`、`companion_0.jsonl`、`truth_evaluation_only_contacts.jsonl`
与 PX4 ULog 共用同一时钟。

| 时刻 s | 事件 |
| ---: | --- |
| 108.90 | 模式 `PEER_REFERENCE`，XY 误差 0.013 m，真值距 home 0.011 m，z=1.810 m |
| 109.36 | 窗口内首个 `accepted` 地形更新：模式 `PEER_REFERENCE`→`STRUCTURAL`，XY 误差 0.0246→0.0880 m，`xy_uncertainty` 0.283→0.037；真值仍距 home 0.011 m，z=1.719 m |
| 109.4–110.9 | 误差稳定约 0.09 m，`xy_uncertainty` 收敛到 0.010，`xy_structural_valid` 全程为真 |
| 110.90 | 真值距 home 0.097 m，z=1.666 m |
| 111.0–145.4 | 真值固定在 `(-1.277, -0.984, 1.656)`；估计自认在 home 中心，误差约 `(+0.09, -0.02)` |
| 145.421 | `ABORTED`，降落阶段超时 |

0 号真值 z=1.656 m 与「机体停在比支撑面高 40 mm 的凸边上」的高度一致；落在支撑面时的期望
高度是 1.616 m（`home_ground_z_m` + 机体半高 0.016）。接触日志记录的对象是
`rmuc_2027::terrain` 单一碰撞体，不能据此判定所接触的具体三角或部件，凸边只是与高度一致的候选。

### 首次错误更新

`jump-verification.json` 用记录行定位窗口内第一个 `accepted` 帧：曝光时刻 109.297 s、融合状态
时刻 109.361 s 的 0 号 ToF，`reason=terrain_point_to_plane_rank_3_cumulative_3`。该次更新在
`STRUCTURAL` 方向一次把状态 XY 移动 0.1087 m，并把模式从 `PEER_REFERENCE` 切到 `STRUCTURAL`；
按融合时刻的真值插值（真值约 31 Hz，插值比例 0.87）XY 误差由 0.0246 m 变为 0.0880 m。更早的
accepted 帧（融合时刻 105.521 s 传感器 0、106.481 s 与 106.541 s 传感器 2）同样把误差推高
0.03–0.09 m，其中 106.541 s 也切到 `STRUCTURAL`。

真值在该窗口是单条连续轨迹的插值采样，不是独立重复；`estimate_before/after` 只确定这一次更新，
不含估计器内部缓存与线性化中间量，因此不是逐位完整的 EKF 重放。

## 关键更新过程

108.90 s 采样点上 0 号模式为 `PEER_REFERENCE`，XY 误差约 0.013 m。窗口内第一个 `accepted` 的
地形更新在融合时刻 109.361 s（曝光 109.297 s）：该次更新把模式从 `PEER_REFERENCE` 切到
`STRUCTURAL`，XY 一次移动 0.1087 m，误差由 0.0246 m 变为 0.0880 m；0.013 m 与 0.088 m 分属
不同时刻，不是同一次更新的前后值。此后误差稳定约 0.09 m，`xy_uncertainty` 由 0.283 降到 0.037
再收敛到 0.010、`xy_structural_valid` 全程为真。同期 `independent_map_preferred` 从 109.5 s
持续到结束，抑制队友约束。真值在 109.4 s 仍距 home 0.011 m、z=1.719 m，说明偏差先出现在
估计侧，随后机体才被引导外移。

## 与 230101 的差异

- 偏差出现更早、更高：109.4 s / z=1.719 m，对 113.25 s / z 约 1.69 m。
- 最终 XY 误差略大（0.097 m 对 0.083 m），z 误差相同（0.040 m）。
- 两者都在 `xy_structural_valid` 成立期间由 `independent_map_preferred` 丢弃队友约束。

## 输入覆盖与限制

`companion_0.jsonl` 记录 `tof_input` 2929 帧（80.917–145.333 s，三路各约 976）、`imu_input` 6444、
`attitude_input` 3222、`uwb_input` 9479。`tof_input` 含 `distance_m`（64 cell）、`valid`、
`accepted`、`reason`、`estimate_before/after`、`peers`（3 个）与 `team_command`。

记录自 `mission_phase=LAND_ALL` 开始，不含起飞与巡航段，也不含估计器内部缓存与线性化中间量；
`estimate_before/after` 足以定位单次错误更新，不是逐位完整的 EKF 重放输入。

首次偏差窗口 `108.5–110.5 s` 有 93 帧（每路 31），单帧有效 cell 最多 39，其中 19 帧 `accepted`。

## 基线

- git HEAD `86567267e57acd2cb0f695eb0311108934efb422`。
- 地图 `simulation/maps/rmuc_2027.json`：`landing_alignment_height_m=0.08`、
  `descent_speed_mps=0.2`、`landing_order=[3,2,1,0]`、`landing_alignment_tolerance_m=0.025`、
  `landing_alignment_stable_s=0.5`、`landing_require_structural=true`、
  `bounded_landing_relocalization=true`，sha256 `ED82EFE0…A548`。
- host `drone_companion_runner` 由当前源码重建，sha256 `50ed6d63…0721`；`team_coordinator`
  cmake 报为最新、未重编译，sha256 `e6b4fab9…5765`。
- 地形 SAH index `97C4700F…FEDB6` 与 manifest、raw mesh `A5184E52…C6`。
- 试验命令见 `baseline-summary.json`，退出码 0；`verify_shutdown` 返回
  `manager_stopped=true, alive=[]`，独立 `pgrep` 对
  `gz sim|px4|drone_companion_runner|team_coordinator|sensor_gateway|evaluate_linux` 无匹配。
- 物理：`world.sdf` 的 `<physics type="ignored">` 未声明引擎，`gz-sim-physics-system` 插件
  也未传 engine 参数，使用该插件默认引擎；步长 0.001 s，`real_time_factor` 1，重力 `0 0 -9.80665`。
  引擎不保证逐位可复现，本条为同配置单样本。

## 传感器剖面与来源

`manager.json` 记录的 sensors 命令只传 `--runtime-dir` 与 `--vehicle-count`，未传任何研究噪声参数，
因此使用 `sensor_gateway` 自带缺省剖面，不是 nominal 噪声实验。

as-run 二进制 `/home/devcontainers/drone-sim/build-sensors/sensor_gateway`，sha256 `ec820dbc…d311`，
1518960 字节，mtime `2026-10-06 05:18:33 +0800`。它早于当前源码，未由当前源码重建。其自身
`--help`（实际退出码 2，Configure 帮助约定）列出缺省：noise std 0.003 m、invalid 0.03、
mixed-pixel 0.05（阈值 0.10 m）、seed `0x544f465f53494d`；未列出 range-sigma / bias / scale /
frame-bias 选项，说明该二进制只做白噪声、失效与混合像素处理。

当前源码工作树 sha256：`simulation/gazebo/src/sensor_gateway.cc` `9E45254B…B679`、
`simulation/research/tof_error_model.hpp` `149F752C…FFCA`。共享缺省为 noise std 0.003、invalid 0.03、
mixed-pixel 0.05/0.10，range-sigma / bias / scale / frame-bias 均为 0.0。可核范围仅限上述记录，
未重建二进制。

## 文件

- `baseline-summary.json`：版本、配置、二进制与地形哈希、验收、停止记录。
- `tof-input-coverage.json`：记录开关、覆盖区间与窗口帧数。
- `bounded-slices.json`：每个有界原始片段的来源日志、源文件 SHA-256、过滤条件、行数、字节与
  片段 SHA-256。
- `bounded-raw/`：`tof_input`、`estimate`、`contacts`、`truth`、`fusion(uwb/independent_map_preferred)`
  的有界原始行（保持原始字节）。
- `jump-verification.json`：首次错误更新的曝光/融合时刻、前后状态与真值插值核对。
- `scripts/`：片段抽取、首次错误更新核对、汇总与时间线分析脚本。
