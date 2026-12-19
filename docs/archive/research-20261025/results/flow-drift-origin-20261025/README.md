# 2 号机 XY 漂移起点：估计 yaw 与真值 yaw 的分歧

对 `run_20261025_221944`（候选 caa358e，四机 SITL，2 号机降落阶段失败）做有界只读诊断，
定位 53 s 前后 XY 漂移的更早因子。只读已采集 raw，不进入控制回路，真值仅用于评分。

## 数据与口径

- raw：`work/landing-adaptive-20261025/run_20261025_221944/{companion_2.jsonl,
  truth_evaluation_only.jsonl,team_mission.jsonl}`；PX4 ULog：
  `work/landing-adaptive-20261025/wsl-px4/run_20261025_221944/px4_2/log/2026-10-25/14_19_58.ulg`。
- 真值时间基准：`truth_evaluation_only` 2 号机行按 `sim_time_us` 线性插值（yaw 最短弧），
  评分点包围区间 gap 断言 ≤ 0.1 s，落在真值区间外即报错。参考速度取包围区间割线速度。
- 窗口 40–57 s；下表时间为该窗口内首次越阈，非全程最早。

## 事实：估计/真值 yaw 与 XY 误差

| t (s) | XY 误差 (m) | yaw 误差 (deg) | 速度差 (m/s) | 模式 | xy_uncertainty (m) |
| --- | --- | --- | --- | --- | --- |
| 48.001 | 0.0044 | -0.089 | 0.017 | STRUCTURAL | 0.0089 |
| 50.001 | 0.0027 | -0.071 | 0.025 | STRUCTURAL | 0.0070 |
| 51.001 | 0.0027 | -0.188 | 0.030 | STRUCTURAL | 0.0107 |
| 52.001 | 0.0117 | -0.068 | 0.103 | STRUCTURAL | 0.0198 |
| 53.001 | 0.0988 | +0.485 | 0.040 | STRUCTURAL | 0.0233 |
| 54.001 | 0.4699 | +32.389 | 0.426 | FLOW_DRIFT | 0.0530 |
| 55.001 | 0.5472 | +32.245 | 0.022 | FLOW_DRIFT | 0.0704 |
| 56.001 | 1.1509 | +31.902 | 1.270 | FLOW_DRIFT | 0.1276 |
| 56.981 | 1.5220 | +32.910 | 0.060 | FLOW_DRIFT | 0.1631 |

窗口内首次越阈：

| 量 | 阈值 | 时间 | 值 | 模式 |
| --- | --- | --- | --- | --- |
| XY 误差 | 0.05 m | 52.481 s | 0.0502 | STRUCTURAL |
| XY 误差 | 0.10 m | 52.921 s | 0.1068 | STRUCTURAL |
| XY 误差 | 0.20 m | 53.441 s | 0.2019 | STRUCTURAL |
| XY 误差 | 0.50 m | 54.101 s | 0.5056 | FLOW_DRIFT |
| yaw 误差 | 5 deg | 53.181 s | +7.24 | STRUCTURAL |
| yaw 误差 | 30 deg | 53.521 s | +30.34 | STRUCTURAL |

XY 误差先增长（52.481 s 越过 5 cm），yaw 误差随后急剧放大（53.181 s 越过 5 deg），
53.5 s 前仍在 STRUCTURAL。估计 yaw 在 53.0–53.4 s 继续向正向增长，而真值 yaw 同期转为
负向，二者方向相反。46.301 s 有一次孤立 2.1 deg 的 yaw 瞬变，XY 误差始终 < 0.01 m。
相邻 `estimate` 最大包角差 2.30 deg（53.101 s），未记录 > 5 deg 的相邻差。

## 关联：窗口内融合决策

逐行 `fusion` 和 `estimate` 记录（窗口内无原始 tof/flow 输入记录）：

- 光学流 `optical_flow_velocity` 接受 434 次；`flow_quality_gate` 拒绝 16 次，其中
  52.761–52.941 s 连续拒绝 10 次，与 XY 误差从 0.05 m 增至 0.11 m 同期；55.541–55.621 s 再连续拒绝 5 次。
- UWB 在本窗口几乎全被门控/过期（`reference_path_loop` 759 次、`reference_stale` 566 次）。
- ToF 结构拟合接受 149 次（rank_2 76、rank_3 69、rank_1 4），拒绝 235 次
  （`too_few_structural_returns` 174、`terrain_normals_not_independent` 39、`terrain_update_trust_region` 22）。

平面运动学检验 `predicted_dv = (R2(yaw_err) - I)·v_truth`（精确旋转）在 dv>0.05 m/s 的
292 个样本上：平均 |dv| 0.351、平均 |pred| 0.301、平均残差 0.075 m/s、平均夹角余弦 0.649。

## ULog 交叉核对（2 号机）

- 时间轴：ULog boot `timestamp` 与 `sim_time_us` 偏移 0（`vehicle_attitude_groundtruth` yaw
  对 json 真值全程平均 |Δyaw| = 0.00055 deg）；yaw 换算 `yaw_enu = wrap(pi/2 - yaw_ned)`。
- 52.912 s `vehicle_attitude` 的 `quat_reset_counter` 由 1 变 2，`delta_q_reset` =
  (0.9653543, ~0, 0, 0.2609429)，约 +30.25 deg 的 NED yaw 重置。
- 该重置后 PX4 姿态 yaw 误差从约 -37.0 deg（53.0 s）逐步回到 -4.6 deg（54.0 s）；
  同期 companion 估计 yaw 误差从约 +0.5 deg 增长到约 +32.4 deg 并保持；
  `est - PX4 attitude` 由约 +6 deg（52.9 s 前）变为约 +37 deg（53.0 s 起）。
- `EKF2_EV_CTRL = 7`（未核对本地源码位义，仅记录参数值 7）。

## 未证因果

- 估计 yaw 与真值 yaw 的分歧与 XY 漂移同期，运动学投影平均残差 0.075 m/s 仍有明显余量，
  属相关证据而非因果结论。
- 光学流原始输入未记录（`flow_input` 不存在），无法从 raw 验证该输入；`tof_input` 最早 80.653 s，
  `uwb_input` / `imu_input` / `attitude_input` 从 80.801 s 起记录，窗口内均不可得。
- companion 估计 yaw 的分歧与 PX4 姿态重置在时间上相邻、量级相近，与"保留补偿量"一致，
  但窗口内 MAVLink 原始姿态报文缺失，不能声称精确还原内部补偿路径或重置量。
- `tof_fit_candidates` 是逐行结构拟合候选参数，不是 EKF 前后状态配对。

## 文件

- `scripts/flow_drift_origin.py`：主诊断，输出窗口表、越阈、关键事件与运动学检验。
- `scripts/ulog_attitude_check.py`：ULog 姿态/yaw 与时间轴核对。
- `data/window_table_40_57.csv`：40–57 s 逐 estimate 行（XY/yaw/速度差/模式/不确定度）。
- `data/named_table_48_57.json`、`data/onsets.json`、`data/summary.json`：具名时刻、越阈与汇总。
- `data/events_window_48_57.json`、`data/key_raw_lines.json`：关键事件行号/字节偏移/片段与完整关键 raw 行。
- `data/meta_sources.json`、`data/mission_phases.json`、`data/tof_fit_candidates_48_57.json`、
  `data/projection_test.json`、`data/ulog_attitude_check.json`。
- `manifest.json`：本目录逐文件 SHA-256 与字节数。
