# 2 号机 50–57 s 陀螺-only 姿态回放

对 `run_20261025_221944` 的 2 号机 ULog 做有界离线回放：只用 50.0 s 的 PX4 姿态估计做
初始四元数，之后仅用 `vehicle_angular_velocity`（FRD 三轴）积分，不加任何姿态或 yaw
修正。用于判断 52.912 s 的 PX4 姿态重置前后"companion 估计与 PX4 姿态相差约 37 deg"是
PX4 重置伪迹还是估计误差。这是候选代表性验证，不是全 runner 回放或因果证据。

## 数据与口径

- ULog：`work/landing-adaptive-20261025/wsl-px4/run_20261025_221944/px4_2/log/2026-10-25/14_19_58.ulg`
  （sha256 `5c74e042e2224939925b3e2532b63430b20480ace33c8c72ac28e0f6d058deb6`）。
- 真值：`run_20261025_221944/truth_evaluation_only.jsonl` 2 号机行，按 `sim_time_us` 线性插值
  （yaw 最短弧）；`vehicle_attitude_groundtruth` 作独立交叉核对。
- 初始参考：50.000000 s 的 `vehicle_attitude`（EKF 估计，不是真值），
  q = [0.6692925, -0.0015786, 0.000474, 0.7429972]，yaw_ned 95.9748 deg，yaw_enu -5.974779 deg。
- 积分：`q[k+1] = normalize(q[k] ⊗ exp(0.5*(w_k + w_{k+1}) * dt))`，梯形速率，逐步归一；
  不用 gyro_z 当 yaw，yaw 由完整四元数给出。
- 时间基准：该 ULog 的 `timestamp` 与 `sim_time_us` 偏移 0；`vehicle_angular_velocity` 的
  `timestamp` 与 `timestamp_sample` 相同。
- yaw 换算：`yaw_enu = wrap(pi/2 - yaw_ned)`；ULog groundtruth 四元数先转 ENU 再 unwrap。
- 评分：每条参考各自在 50.0 s 重置，只评初始相对 yaw 增量。

## 硬校验

- 初始参考一致：integ seed = att seed = -5.974779 deg ENU。
- 各路径在 seed 处增量严格为 0，评分误差为 0。
- ULog groundtruth ENU yaw 与 json 真值 50–57 s 逐点 |Δ|：max 0.001947 deg、mean 0.000526 deg（容差 0.2 deg）。
- coverage：700 样本，dt 4–16 ms（中位 8 ms），无 gap > 20 ms，无非有限值。
- 起始段：seed 在 50.000 s，首个 gyro 样本在 50.004 s，初段 4 ms 以首样本速率恒速填充。

## 结果

各参考在同一评估时刻的 yaw 增量（deg，ENU）与相对 gyro-only 全四元数路径的增量误差：

| t 目标 (s) | 评估时刻 (s) | gyro 增量 | PX4 姿态增量 | 真值增量 | groundtruth 增量 | 误差 vs PX4 | 误差 vs 真值 | 误差 vs groundtruth | quat_reset |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 51.000 | 51.0040 | -0.190 | -0.145 | -0.156 | -0.156 | -0.045 | -0.034 | -0.034 | 1 |
| 52.000 | 52.0040 | -5.299 | -5.259 | -5.297 | -5.272 | -0.040 | -0.002 | -0.027 | 1 |
| 52.912 | 52.9120 | +3.058 | -27.726 | +3.066 | +3.055 | +30.784 | -0.008 | +0.003 | 2 |
| 53.000 | 53.0040 | +3.735 | -26.915 | +4.067 | +4.045 | +30.651 | -0.332 | -0.309 | 2 |
| 54.000 | 54.0040 | -27.349 | -25.838 | -27.266 | -27.267 | -1.511 | -0.083 | -0.083 | 2 |
| 57.000 | 56.9920 | -32.506 | -31.010 | -32.171 | -32.171 | -1.495 | -0.335 | -0.335 | 2 |

全采样（701 个评估时刻，含 seed）RMS / max：

| 路径 vs 参考 | RMS (deg) | max (deg) | max 时刻 (s) |
| --- | --- | --- | --- |
| gyro 全四元数 vs 真值 | 0.2190 | 0.7584 | 52.344 |
| gyro 全四元数 vs groundtruth | 0.2181 | 0.6576 | 52.364 |
| PX4 姿态 vs 真值 | 6.3087 | 31.0553 | 52.972 |
| PX4 姿态 vs groundtruth | 6.3093 | 31.0191 | 53.044 |
| gyro 全四元数 vs PX4 姿态 | 6.2931 | 30.8681 | 52.944 |

`PX4 姿态 vs 真值` 是 PX4 姿态本身的准确度；`gyro 全四元数 vs PX4 姿态` 是两者差异，
不是准确度指标。在 51.004 s 与 52.004 s 两个评估时刻，gyro-only 与 PX4 姿态的增量差约
-0.04 deg（仅这两个时刻，不是全窗口上界）；52.912 s 的 `quat_reset_counter` 跳变对应 ULog
`delta_q_reset` 记录的约 30.25 deg yaw 重置，此后 53.004 s、54.004 s 该差为 +30.7 deg 与
-1.5 deg。gyro-only 与真值的增量差在全部 701 个评分采样点上 |Δ| ≤ 0.76 deg（RMS 0.22 deg，
采样口径，不构成连续时间保证）：gyro-only 路径与真值一致，支持该差异来自 52.912 s 的 PX4 姿态重置。

## 组件数学路径

Euler 路径：在每个 gyro 时刻取同一 ULog 的 `vehicle_attitude` 估计 roll/pitch，换算到 FLU
（r = roll_FRD，p = -pitch_FRD，gyro = (x, -y, -z)），令
`psi_dot = (gy*sin(r) + gz*cos(r)) / cos(p)`，梯形积分，增量初值 0，不使用真值或绝对 yaw。
评估时刻与全四元数路径相同（700 个 gyro 样本 + seed）。

- 采样覆盖：PX4 姿态最近样本 |Δ| ≤ 1000 us；min|cos(p_flu)| = 0.7519（无奇异）。
- 结果：vs 真值 RMS 0.5558 deg、max 1.2579 deg（53.004 s）；vs groundtruth RMS 0.5554 deg、
  max 1.2363 deg（53.012 s）。
- 两路径使用的 roll/pitch 演化不同，误差来源尚未单独分解；需独立核对后再接入生产。
- 复用输入：`data/component_path_inputs_50_57.csv`，700 行，列为
  `sample_us, t_s, roll_flu_rad, pitch_flu_rad, gyro_flu_x/y/z_radps, psi_dot_flu_radps,
  truth_inc_enu_rad`（truth 列仅用于评分）；seed 时刻 50.000000 s，增量初值 0。

## 限制

- 初始参考是 EKF 估计不是真值：50.0 s 绝对 yaw 误差 -6.0294 deg（ENU）。
- gyro bias 未去除：EKF 估 bias_z = -2.49e-4 rad/s；按 z 恒偏的近似量纲估计，7 s 约
  -0.0999 deg，非实测 yaw 漂移。
- 速率源是 ULog 记录的 `vehicle_angular_velocity`（该 topic 约 100 Hz），与实际 runner 的
  HIGHRES_IMU 角速度链路不同，也未记录其原始高速率输入；本回放是代表性离线验证，不是 runner 链路的复现。
- gyro_z-only 诊断（仅说明不可替代）：`sum(w_z*dt)` 与四元数 NED yaw 增量在 57 s 相差 34.15 deg。

## 文件

- `scripts/gyro_yaw_replay.py`：回放、评分与组件输入 CSV 生成。
- `data/gyro_yaw_replay.json`：完整结果。
- `data/gyro_yaw_replay.stdout.txt`：原始 stdout。
- `data/component_path_inputs_50_57.csv`：组件数学路径输入/评分表。
- `manifest.json`：本目录逐文件 SHA-256 与字节数。
