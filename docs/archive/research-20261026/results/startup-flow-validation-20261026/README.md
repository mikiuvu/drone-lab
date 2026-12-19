# 无 UWB 定位：启动、光流门控与终端可观测性验证

覆盖四类改动及其验证：启动就绪判定（`3855d03`，回归 `239e56f2`）、光流协方差感知新息门（`059a5766`）、测量扰动事件期间的不确定度传播（`44fc223`）、光流与 IMU 诊断记录及本机事件注解接线（`812aa8a`）。每项检查标注其适用源码版本。两次 Gazebo/PX4 四机仿真：`run_20261026_122520`（启动修复验证）与 `run_20261026_135852`（统一版本）。两处修复消除了启动失联与接触后光流误拒，但统一版本整任务仍未通过：当前传感器配置、航线与该 home 悬停窗口缺少可用的绝对 XY 观测。

## 问题与效果

### 启动未就绪被记成任务中失联

就绪阶段把尚未上线的成员写入历史 `skipped_`，接触轮次随之越过全部成员；四机全被跳过时任务仍推进到接近阶段，最终以阶段超时中止。

修复：就绪阶段只等待成员上线，不累计失效时间，也不产生失联记录；就绪屏障要求所有配置成员满足就绪条件。TAKEOFF 进入航路时额外要求参与成员集合非空，避免全员被跳过时推进零成员任务。飞行中的失联判定与安全门限不变。提交 `3855d03`。

回归提交 `239e56f2` 把 `missingVehicleAndRecovery` 的断言从「缺员启动即 partial」改为就绪阶段保持 `WAIT_READY` 且不产生 partial，成员上线后全员就绪进入起飞，接触轮次未被越过。

### 光流速度异常未设门

`fuseOpticalFlow` 原先只检查时效、有限性、quality 范围与 variance 为正，并只对 `quality < 0.5` 设门；它计算 `innovation_norm` 但不据此拒绝。光流给出机体速度约束，其误差通过速度积分与状态交叉协方差传到位置，一帧高 quality 的错误速度会被直接接受并写入状态。

修复：以 `S=HPHᵀ+R` 归一化残差（NIS）超过门限即拒绝，不执行测量更新，也不刷新最近有效光流时间与 `flow_valid_`。`advanceTo` 在门控前已推进状态，拒绝帧之后的状态时间是预测后的时间。门限取 2 自由度卡方 99.9% 分位（13.816）。提交 `059a5766`，新增 `simulation/tests/test_flow_outliers.cpp`。

`innovation_norm` 在门控前赋值，`FusionReport` 保留真实新息幅度，由离线探针验证。`059a5766` 版本的 `runner.cpp` fusion 记录只对 ToF 写 `residual_rms_m`，光流只写 `accepted`/`gated`/`stale`/`degenerate`/`inliers`/`reason`，也不记录 `flow_input`，因此 `run_20261026_122520` 的日志无法还原原始光流与预测残差；该限制只适用于这次运行。`812aa8a` 已加入 `DRONE_RECORD_FLOW_INPUT` 开关，可按需记录原始光流帧、融合前后状态与 `innovation_norm`/`innovation_nis`。

### 测量扰动期间的预测不确定度

runner 在本机确认测量扰动后 400 ms 内把 IMU 加速度标为无效（`acceleration_valid=false`），估计器速度被冻结，而光流仍给出真实减速或反向速度；新息门会把合法速度阶跃当作异常拒绝，被拒帧不修正状态，位置持续越过真实停点。

修复：由本机测量扰动检测事件（压力/IMU 碰撞/加速度阈值，不读真值）驱动，在事件时间起 400 ms 窗口内按连续白加速度谱密度给速度加入有物理依据的过程不确定度，按真实 `dt` 分段推进（`Qpp=q·dt³/3`、`Qpv=q·dt²/2`、`Qvv=q·dt`），窗口终点在步内拆分；事件注解只增加协方差，常规均值预测继续，重复事件按事件时间去重。重叠按同一扰动区间取最大尺度，独立多次冲击的统计叠加未覆盖，σ 尚未实测校准。事件字段为 `ImuSample::impulse_time_us`（0 表示无）与 `impulse_uncertainty_mps`。`FusionReport` 新增 `std::optional<double> innovation_nis`（`nullopt` 表示未得到有限 NIS）。提交 `44fc223`。

## 测量条件

host 为 WSL Ubuntu-22.04，g++ 11.4.0，Eigen 3.4，cmake 3.22.1；RV 为 riscv64-musl 交叉工具链。门限 13.816 是理论统计阈值，不是实测精度或误拒率。

光流异常对照为隔离合成复现：50 Hz，每步 `predict(IMU: attitude_valid, accel=0, yaw=0)` → `fuseHeightAssist(z=1.0)` → `fuseOpticalFlow(0.5 m/s, quality 0.95, variance 4e-4)`，第 200 步单帧替换为错误速度；IMU 理想、光流恒定，无传感器噪声分布模型。前后两次使用同一份 `flow_anomaly_probe.cpp`、同一输入，仅链接库不同：修复前为 `build/companion-tests/libcompanion_core.a`，修复后为独立构建库。

## 验证

| 检查 | 命令 | 结果 |
| --- | --- | --- |
| 全量 CTest（`059a5766`） | `wsl.exe -d Ubuntu-22.04 --exec /usr/bin/ctest --test-dir /home/devcontainers/drone-sim/build-companion --output-on-failure` | exit 0，24/24 通过，78.08 s |
| 光流 harness（`059a5766`） | `pwsh -File work/uwb-free-validation-20261026/flow-review/build-and-run.ps1` | 8 步全 exit 0：配置、构建、4 个测试、探针编译、探针运行 |
| 测量扰动事件回归（`44fc223`） | `pwsh -File work/uwb-free-validation-20261026/flow-review/build-and-run-final.ps1` | 12 步全 exit 0：配置、构建、4 个测试、无事件异常探针、v2 接触探针 before/after 编译与运行 |
| 负向对照（`44fc223`） | `pwsh -File work/uwb-free-validation-20261026/flow-review/build-regression-check.ps1` | 当前实现 exit 0；旧 overlap-Q 变体与旧 late-event 变体各 exit 134（断言失败） |
| 统一 host/RV 构建与全量 CTest（`812aa8a`） | `flight/logs/run3-unified/{exitcodes.txt, ctest.stdout.log}` | `build_host`/`build_rv`/`ctest` 均 exit 0；24/24 CTest 通过，89.54 s |
| 5 个 operational 二进制重建（`812aa8a`） | `pwsh -File work/uwb-free-validation-20261026/flow-review/build-operational-812aa8a.ps1` | 4 次 `cmake --build` 全 exit 0，架构不变（3 riscv64-musl + 2 x86-64） |

表中第一行全量 CTest 在提交 `059a5766` 上执行，不对应当前提交；`44fc223` 与 `812aa8a` 的构建与测试见其后各行与 `manifest.json`。

### 光流异常前后对照

| 场景 | 注入 NIS | 修复前结果 | 修复后结果 | 修复前相对对照位置偏移 m | 修复后相对对照位置偏移 m |
| --- | ---: | --- | --- | ---: | ---: |
| 0.5 m/s 基线 +3 | 1548.6 | 接受 | 拒绝 | 0.060 | 0.000 |
| 0.5 m/s 基线 +5 | 4301.7 | 接受 | 拒绝 | 0.100 | 0.000 |
| 原地 +3 | 1548.6 | 接受 | 拒绝 | 0.060 | 0.000 |

表中的位置偏移是该注入运行相对无异常对照运行的位置差，不是绝对定位误差或实物精度；修复后的 0 只表示该合成注入帧未污染同一时刻的预测。修复前该帧 `accepted=true`、`gated=false`，速度峰值误差 2.783 / 4.638 m/s，位置在暂态后留下永久偏移（约等于错误速度在暂态内的积分），`xy_valid` 与 `flow_valid` 全程为 true，协方差无变化。修复后该帧 `accepted=false`、`gated=true`、`reason="flow_innovation_gated"`，位置、速度、协方差与航向均与同一时刻的预测一致，离线探针的拒绝报告 `innovation_norm` 显示 3.0 / 5.0（离线探针输出，非飞行日志）。对照运行正常帧 NIS 最大 0.000121，全部接受；正常启动、合法加速（2 m/s²）与延迟姿态的接受由 `test_flow_outliers` 覆盖。

### 离线定位 study 前后对照

同一份 `localization_study` 输入（terrain、trajectory、scenarios）在改动前后各跑一次，12 组 = 6 场景（ideal、noise、occluders、combined、adverse、blackout）× 2 融合模式（`tof_imu_height`、`tof_flow_imu_height`），transit 窗口，seed 2027。

| 检查 | 结果 |
| --- | --- |
| input_checksum | 12/12 匹配 |
| XY RMSE / p50 / p95 | 各组 delta abs=0、rel=0 |
| xy_valid_fraction / tof_accept_fraction | 各组 delta 0 |
| regressions | 0 |
| study 进程退出码 | exit 0（12 runs） |
| localization-study.json | 与改动前逐字节一致（SHA-256 `1e2a009a…`，52495 字节） |

改动前的同一输入来自 `work/remove-uwb-20261026/core/localization-study.json`（SHA-256 相同），作为本次同输入对照的基线。离线 study 不输出 flow gate 计数；本窗口 12 组融合输出与改动前逐位一致，无回退，gate 的效果由 `test_flow_outliers` 覆盖。

## 真实四机运行

两次 Gazebo/PX4 物理仿真都使用 `rmuc_2027` 地图、`team_contact` 任务、`real_physics=true`、四机。

### run2（`run_20261026_122520`）：启动修复

tag `run2-fixed`，仿真预算 220 s，飞行 85.92 s：

| 项目 | 结果 |
| --- | --- |
| 启动修复效果 | `WAIT_READY` 到 `TAKEOFF`（2.0 s）期间 `skipped` 为空，启动延迟不再产生历史 `skipped_` |
| 触压完成 | `completed=[0,1,2,3]`，四机均完成触压 |
| 任务终态 | `ABORTED`，`partial=true`，`skipped=[1]` |
| 物理判定 | `passed=false`：`mission_not_complete`、`vehicle_0..3_truth_home_not_confirmed`、`unrecoverable_protection` |

1 号在 40.761 s、`RETREAT` 阶段被判 unrecoverable（`source=ESTIMATE`，`z_m=-0.080`，`speed=0.976 m/s`，`target_range=3.05 m`），落在中场（估计 `x6.91 y2.04 z-0.035`）；其余三机转入中止降落，经 `RETURN_ALL`、`LAND_ALL` 到 `ABORTED`。任务以部分结果继续的原因是「成员已落地且无法复飞」。

1 号的 36–41 s 窗口内共 250 条光流融合记录：172 条接受、61 条 `flow_innovation_gated`（首条 36.981 s，末条 39.901 s）、17 条 `flow_quality_gate`。`flow_quality_gate` 分支在计算新息之前返回，这些帧没有计算新息，日志中的 innovation 是该分支的默认 0，不代表新息为零。原因字段里只有 `flow_innovation_gated` 是新息门拒绝，`flow_quality_gate` 属于质量门；被门拒绝不能据此判定测量错误。本窗口落在 1 号真实碰撞后的动态段，需原始光流与残差才能区分。该次运行的日志（`059a5766` 版 runner）不记录原始光流与光流新息，因此无法从该次日志重构该窗口的残差。

离线最小反例：按 runner 在测量扰动后 400 ms 内令 IMU 加速度无效的行为，估计器速度被冻结，而光流给出真实减速/反向速度。

- 反例 v1（`flow_contact_probe`，真值位置按右端累加，比滤波状态超前一个采样步，control 因此有 0.024 m 固定偏置）：1.2 m/s 停止时位置误差 0.012 m；1.5 m/s 停止与 1.2 m/s 反弹时首帧被拒后不再修正状态，最大误差约 0.87 m、最终约 0.41 m。保留为历史记录，不作为最终数字。
- 反例 v2（`flow_contact_probe_v2`，真值位置按采样时间定义、分段线性速度梯形积分）：修复前 1.5 m/s 停止与 1.2 m/s 反弹在 250 帧中各有 32 帧被新息门拒绝，相对真值最大误差 0.884973 / 0.884978 m、最终 −0.419973 / −0.419978 m；1.2 m/s 停止未被拒（最大 2.09e-4 m）。
- 修复后（`44fc223`）：接触用例 250 帧全部融合，最大误差 2.38e-3 / 2.98e-3 m、最终同量级反向；control 与无扰动单帧错误光流用例误差 2.2e-5 m。该约 3e-3 m 的残余是无噪声离散回放的实际估计误差（含积分/模型近似），不从结果扣除，也不代表实物精度。

对照的单帧错误光流（+3 m/s、IMU 正常）在该组测试中仍被拒绝，该检查只覆盖无测量扰动事件的情形。窗口内速度方差增大是承认预测未知，不等于对所有错误光流保持同等拒绝能力；门限 13.816 未变，也不表示窗口内的误拒/误接率已校准。

该反例只证明机制可能：`run_20261026_122520` 的日志（`059a5766` 版 runner）不含原始光流与光流新息，无法确认该次飞行是否由该机制导致。原始结果见 `raw/flow-contact-counterexample.json`（v1）、`raw/flow-contact-counterexample-note.json`、`raw/flow-contact-v2-before.json`、`raw/flow-contact-v2-after.json`。

### run3（`run_20261026_135852`）：统一版本与终端定位

统一 host/RV 构建与 24 项 CTest 通过后运行。四机压力全部合格，机间碰撞 0，`unrecoverable` 0；任务以降落阶段超时中止，新修复未使整任务通过。

| 项目 | 结果 |
| --- | --- |
| 合格压力 N | 307.08 / 302.93 / 310.66 / 309.14 |
| 机间碰撞 / unrecoverable | 0 / 0 |
| 触压完成 | `completed=[0,1,2,3]`，`skipped=[]` |
| 任务终态 | `ABORTED`，`partial=false`，`reason=降落阶段超时，等待着地停机反馈` |
| 飞行时长 | 127.96 s（仿真 220 s 预算内） |
| 物理判定 | `passed=false`：`mission_not_complete`、`vehicle_0..3_truth_home_not_confirmed` |

启动修复继续生效：`WAIT_READY`（0–2.0 s）到 `TAKEOFF` 无 `skipped`，四机按 0→1→2→3 顺序完成接近、触压、撤退。

接触后光流门控（新日志）：各机接触后最长连续拒绝全部是 `flow_quality_gate`，长度 11 / 19 / 12 / 20 帧（0.20 / 0.36 / 0.22 / 0.38 s），`flow_valid` 全程未掉，恢复速度 2.40 / 2.88 / 2.30 / 2.94 m/s。`flow_quality_gate` 分支在计算新息之前返回，这些帧没有计算新息，日志中的 innovation 是该分支的默认 0，不代表新息为零。run2 的 `flow_innovation_gated` 长链未复现。

#### 首因：该 home 悬停窗口缺少绝对 XY 观测

返航（73.50–83.76 s）期间 v0/v2 间歇得到 `STRUCTURAL`（误差维持 0.004–0.19 m），v1/v3 全程 `FLOW_DRIFT`，误差由 0.34 / 0.09 m 涨到 2.37 / 1.56 m。按设计，`sequential_landing: true` 时返航末段在编队位置等待、逐架对准起点再降落，LAND_ALL 入口本就不要求各机已接近 home（team_mission.hpp:43）；LAND_ALL 起始（83.76 s）四机停在 (-1.8, -1.8) 编队待机点，符合该设计，缺入口 near-home 门不是本次根因。LAND_ALL 内首机被指到本机 home，87.8–124 s 悬停在 alignment 高度 1.68 m；alignment 门要求 `xy_reason=="STRUCTURAL"`（`landing_require_structural`）+ 0.025 m 位置容差，期间四机 `localization_mode` 只有 `FLOW_DRIFT`，门从未满足。40 s 阶段超时后走中止分支就地下降到地面，132.381 s 全队落地停机进入 `ABORTED`。四机首次接触均为地面 `terrain_collision`，落在距 home 1.17–3.26 m 处，无托盘边缘接触或滑落。

84–124 s 各机 ToF 结构帧 1817–1818 条，`accepted=0`、`degenerate≈1809`、rank 全 0，原因 `too_few_structural_returns`；本 run 三个 ToF 深度相机俯仰为 0（`tof_pitch_down_deg: 0.0`，水平安装），home 上方得不到足够结构返回。融合来源只有 `height_assist`、`optical_flow`、`tof`，无视觉/地标/绝对 XY 输入。终端 XY 只能靠光流积分外推。

| 机 | 相对 home 落点真值 XY 误差 m | 相对 home 落点真值 Z 误差 m | 停机时最后 `localization_mode` | `flow_valid` 占比 | 全程定位 RMSE / 最大误差 m |
| --- | ---: | ---: | --- | ---: | --- |
| 0 | 1.378 | 1.354 | STRUCTURAL | 0.9995 | 0.092 / 0.466 |
| 1 | 3.257 | 1.416 | FLOW_DRIFT | 0.9995 | 1.516 / 2.535 |
| 2 | 1.166 | 1.337 | FLOW_DRIFT | 0.9995 | 0.089 / 0.293 |
| 3 | 1.376 | 1.363 | FLOW_DRIFT | 0.9995 | 0.909 / 1.571 |

落点容差为 XY 0.05 m、Z 0.035 m，真值 age 0.015 s。表中的全程定位 RMSE 与最大误差是整段轨迹估计对真值的定位误差，与相对 home 落点误差不是同一量；v0 停机时的最后模式为 `STRUCTURAL`（取自停机后最后样本），与 84–124 s 区间四机均为 `FLOW_DRIFT` 属不同时间。`flow_valid` 表示最近一次有效光流观测仍新鲜且通过协方差门限，中间的拒绝帧不影响它保持为真（`flow_validity≈0.9995`）；这不代表 5 cm 绝对精度：LAND_ALL 悬停期 v1 预测 σ_xy 0.41–0.89 m 对真实 2.37–2.44 m、v3 σ_xy 0.25–1.10 m 对真实 1.43–1.57 m，滤波器明显过自信，`xy_valid` 全程为真。

`rejected_datagrams=12118` 未按原因分类计数：`team_coordinator.cpp` 的该统计可能涵盖非回环/空报文、非法/未知报文与语义拒绝（非有限字段、车号越界、时间或 `impact_seq` 回退）。本次不据此断言各原因占比或「主要为重复」；`telemetry_errors=0`、`send_errors=0`。

原始证据：`raw/run3-team_status.json`、`raw/run3-team-physical-validation.json`、`raw/run3-localization-metrics.json`、`raw/run3-diagnosis.json`、`raw/run3-observability.txt`、`raw/run3-localization-modes.json`、`raw/run3-landing-timeline.txt`、`raw/run3-bounded_trial.json`、`raw/run3-summary.json`、`raw/run3-unified-summary.json`。

### 二进制同步

5 个 operational 二进制按提交 `812aa8a` 重建，架构保持 3 riscv64-musl + 2 x86-64。

| 二进制 | 缓存 / 目标 | 架构 | SHA-256（前 8 位） |
| --- | --- | --- | --- |
| `algorithm_load_test` | `build/nano-algorithms` | riscv64-musl | `40efda70` |
| `board_localization_replay` | `build/board-coexistence-riscv64/loc` | riscv64-musl | `55211407` |
| `board_localization_replay` | `build/localization-realtime-riscv64` | riscv64-musl | `55211407` |
| `drone_companion_runner` | `build/companion-tests` | x86-64 | `8326a34e` |
| `test_companion` | `build/companion-tests` | x86-64 | `06d10ec2` |

每个二进制 `nm` 退出码 0。按已删除 UWB 实现的标识（`fuseUwb`、`fuseAnchorRange`、`parseUwbDatagram`、`parseAnchorRangeDatagram`、`UwbPeerSample`、`uwb_anchors`、`uwb_range/bearing/xy/innovation/geometry/or_peer`、`last_uwb_us_`、`last_anchor_us_`）检索符号表与字节均为 0 命中；5 个二进制都含新门字符串 `flow_innovation_gated`。`drone_companion_runner` 中的 `breakAnchor`、`anchor_valid` 等命中属于陀螺仪 yaw 连续性、装甲与 NPU 锚点，不是 UWB。`build/nano-algorithms/build-manifest.json` 的 `binary_sha256` 已同步为 `40efda70…`。`059a5766` 的对应二进制 SHA 见 `manifest.json` 的 `binary_sha256_full_059a5766`。完整 SHA 与逐文件证据见 `manifest.json` 与 `raw/`。

## 板端连接与实际性能缺项

2026-10-26T05:54Z（本地 13:54）单次只读复核（`raw/board-recheck-phase3.json`）：两块 USB 网卡均 Up，RNDIS `以太网 8`（ifIndex 6）主机地址 10.132.86.100/24，CDC NCM `以太网 7`（ifIndex 17）主机地址 10.132.85.100/24；邻居 10.132.85.1 = `48-DA-35-6E-84-55`、10.132.86.1 = `48-DA-35-6F-84-55`（均 Reachable），ICMP 各 1/1 回包。每地址单次 TCP 22（无重试）：连接成功，读 0 字节 EOF，无 SSH banner。更早的 2026-10-26T04:17Z 复核结果相同。

板端测试因此未执行：无法登录，未部署 `algorithm_load_test`，未运行健康基线或压力 profile。SSH 阻塞在 banner 阶段，根因未确定。实际性能缺项：无板端帧率、整机/进程 CPU、RSS、可用内存与温度数据，无 NPU 负载实测；算法精度与运行结果均来自 host 仿真与离线复现，板端仅有两块 USB 网卡的连接记录。

## 后续方案

结论限于本次运行的传感器配置、航线与该 home 悬停窗口：该窗口缺少可用的绝对 XY 观测，现有结果不支持 5 cm 落点；单纯放宽容差或延长等待时间不会产生观测，因此不能解决。`sequential_landing` 的 LAND_ALL 入口本就不校验各机已接近 home（返航末段在编队位置等待、逐架对准起点再降落，team_mission.hpp:43）。

可能改变观测条件的候选，尚未验证，按只读证据评估：

- 用现有水平 ToF 主动 yaw 扫描并接近可观测结构，配合短程归位，在托盘附近获得足够的 [x,y,yaw] 结构返回；尚需视线/信息秩及误差验证。只读证据（`raw/run3-structure-coverage.txt`、`raw/run3-terrain-near-home.txt`、`raw/run3-tof-raw.txt`）显示起飞 home 曾有 rank3 接受、附近有几何候选，但面数不代表可见性，当前 return 窗口 valid cells 极少。
- 新增向下视觉与标记/降落板检测：`home_marker` 已是真实 world 模型（每机一个静态 `home_{i}`，4 条 0.1 m 红色薄边、无 collision，仅视觉），但机上没有向下视野，companion 也没有标记检测接口；需要新增向下相机与检测/位姿接口。
- 改变 ToF 安装俯仰/朝向或托盘结构，使 home 上方有可观测结构返回。
- 用机械导向保证落点，把验收目标改为可观测指标：5 cm 仅在结构可观测时要求。

`home_overview` 向下相机是操作者相机（`/operator/home_overview`，2 Hz），不供 companion，不能作为传感器使用。

## 文件

- `sources/059a5766/`：光流新息门与启动修复适用版本的快照（`estimator.cpp`、`team_mission.cpp`、`test_flow_outliers.cpp`，以及探针 `flow_contact_probe.cpp`、`build-and-run-contact.ps1`）。
- `sources/812aa8a/`：测量扰动事件模型与诊断记录适用版本的快照（`estimator.cpp`、`estimator.hpp`、`types.hpp`、`test_flow_outliers.cpp`、`runner.cpp`，以及探针 `flow_contact_probe_v2.cpp`）。
- `raw/`：24 项 CTest（`059a5766`）、统一 host/RV 构建与 24 项 CTest（`812aa8a`）、光流异常前后 harness、接触反例 v1 与 v2 前后结果、测量扰动事件 receipt 与指纹、离线定位 study 前后对照、两次真实四机运行记录（run2、run3）、operational 二进制验证（`812aa8a`）、板端复核（2026-10-26T04:17Z 与 2026-10-26T05:54Z）的原始 stdout/stderr/JSON。
- `manifest.json`：逐文件 bytes 与 SHA-256、按版本命名的源文件 git blob SHA、源码行号引用。
