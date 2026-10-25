# 四机 SITL 验收：ToF 地形自适应鲁棒尺度未通过

对候选 caa358e（地形点到面自适应鲁棒尺度）执行一次默认四机 SITL 验收，复用
landing-support-guard 的 as-run trial 命令与配置。物理判定未通过，候选据此被撤回
（撤回过程见 `docs/research-20261025/results/tof-adaptive-integration-20261025`）。

## 运行

`run_20261025_221944`，mission `team_contact`，4 机，Gazebo 刚体物理仿真。sim_seconds=138.517，
flight_elapsed_s=134.6。团队完成四机接触（`completed=[0,1,2,3]`）后于降落阶段超时：
`phase=ABORTED`，`reason=降落阶段超时，等待着地停机反馈`。

退出码与停机：`bounded_trial=0`、`verify_shutdown=0`（`manager_stopped=true`、`alive=[]`）、
`pgrep=1`（无残留）、`collect=0`、`physical_validation=1`（源码约定 1 = 物理判定不通过）。
trial 退出码 0 只表示仿真按时收尾，不构成验收通过。

## 真值物理判定（XY 0.05 m / Z 0.035 m / truth age 0.2 s）

`passed=false`，`failures=[mission_not_complete, vehicle_0_truth_home_not_confirmed,
vehicle_1_truth_home_not_confirmed, vehicle_2_truth_home_not_confirmed]`。四机触压
297.1758 / 307.4688 / 308.6666 / 305.1329 N，无机间接触对（`drone_contact_pair_samples=0`），
无 `unrecoverable`。归位 XY 误差 v0=1.4946、v1=1.0053、v2=7.8479、v3=0.0277 m（仅 v3 通过）。

## 有界只读诊断（2 号机）

`diagnostic-v2-divergence.txt`：全程逐真值行与最近邻 estimate 行配对，最大对齐差 20 ms。
该口径下 2 号机估计与真值 XY 分歧首次记录越阈的时间：

| 阈值 | 时间 | 分歧 | 模式 |
| --- | --- | --- | --- |
| 0.2 m | 53.480 s | 0.2205 m | STRUCTURAL |
| 0.5 m | 54.073 s | 0.5002 m | FLOW_DRIFT |
| 1.0 m | 55.922 s | 1.0454 m | FLOW_DRIFT |
| 2.0 m | 72.421 s | 2.0242 m | FLOW_DRIFT |
| 5.0 m | 76.613 s | 5.0639 m | FLOW_DRIFT |

LAND_ALL 起点 80.781 s，>5 m 的记录（76.613 s）早于降落阶段。模式时间线显示 2 号机长时间处于
FLOW_DRIFT / PEER_REFERENCE（`xy_uncertainty`≈0.28），STRUCTURAL 窗口短暂；全程融合原因计数：
`uwb_innovation_gated` 7592、`SIM_HEIGHT_ASSIST` 6925、`optical_flow_velocity` 6764、
`reference_stale` 5357、`too_few_structural_returns` 5254。

上表时间是"逐真值采样 + 20 ms 最近邻对齐"口径下的首次记录，不是精确物理越阈时刻。本次诊断
未把某条 ToF/融合更新与某次分歧配对（那需要 fusion 前后估计与真值插值），因此不归因于任何单条
融合。一次运行轨迹不同不能证明严格因果，只说明候选没有动态通过证据。

## 未覆盖

- 单次运行不提供受控 A/B 因果结论，不把静态 9 例收益当作动态结果。

## 文件

- `as-run-evidence.txt`：commit、候选源码与二进制 SHA-256、配置、trial 命令与结果。
- `team-physical-validation.json`：四机触压、归位误差与失败项。
- `verify-shutdown.txt`：exitcodes、`verify_shutdown`（`manager_stopped=true`、`alive=[]`）与 pgrep。
- `diagnostic-v2-divergence.txt`：2 号机分歧诊断原始输出。
- `logs/`：trial、verify_shutdown、pgrep、physical validation、collect 与 diagnostic 的原始 stdout/stderr 及 exitcodes。
- `collect-manifest.json`：raw 运行目录与 PX4 ULog 的逐文件 SHA-256 复制清单。
- `scripts/run-trial.ps1`、`scripts/collect_run.py`、`scripts/diagnose_v2_landing.py`：运行、采集与诊断脚本。
- `scripts/wsl-capture.ps1`：`wsl.exe --exec` 参数数组捕获封装，`run-trial.ps1` 依赖它。
- `manifest.sha256`：本目录逐文件 SHA-256 与字节数。

完整 raw 运行目录与 WSL PX4 ULog 已按字节采集在 `work/landing-adaptive-20261025/`
（`run_20261025_221944` 与 `wsl-px4/run_20261025_221944`），逐文件 SHA-256 见该目录
`collect-manifest.json`。
