# 导航槽卡顿：035253 失败与 043700 阶段计时臂

两次 220 sim s 的 `team_contact` 全任务，同一隔离 1000-equal-density 模型（树锁 `3f2d0f28…ab72b`）、同一地图 `simulation/maps/rmuc_2027.json`、同两个二进制（gateway `982ad115…`、runner `02d5839e…`）。差异只有一次运行启用了已有的 `DRONE_PROFILE_RUNTIME=1`。

两次 run 冻结记录的 10 个仓库输入、两个 WSL 二进制、模型树锁与 6 个 record 旗标逐项相同（`evidence/frozen-inputs-043700.json`；035253 的对照快照为 `work/uwb-free-validation-20261026/native-failsafe-review/full-mission-1000-equal-density-next/frozen-inputs.json`，值一致）。

| 项 | run_20261027_035253 | run_20261027_043700 |
|---|---|---|
| HEAD | `784b4f6` | `97ea5b8`（相对 784b4f6 仅新增 `docs/research-20261026/` 文档） |
| 阶段计时 | 关闭 | `DRONE_PROFILE_RUNTIME=1` |
| 结果 | `ABORTED`，team_status sim 85.961 s | `COMPLETE`，118.998 sim s |
| 首接触 s（0–3 机） | 21.384 / 36.285 / 52.666 / 65.663 | 21.114 / 35.889 / 49.353 / 63.966 |
| 压力合格 N | 301.95 / 307.14 / 310.45 / 294.64 | 294.05 / 308.25 / 305.34 / 305.04 |
| 导航槽 >100 ms | 每机 8–10 次（sim 间隔，墙钟只有括界） | 0（直接墙钟） |
| 500 ms 看门狗锁存 | 四机全部锁存 | 0 |
| `unrecoverable` | 4 条 `OFFBOARD_STREAM_GAP` | 无 |

## 1. 500 ms 门与打点代码

源码锚定到运行时的提交 blob，避免按后续漂移的行号引用：`simulation/companion/include/companion/flight_feedback.hpp` blob `b311b73b`（`784b4f6` 与 `97ea5b8` 相同 139 行）、`simulation/companion/src/runner.cpp` blob `077b8dfe`（两提交相同，138886 B）。

- `flight_feedback.hpp:25` `using Clock = std::chrono::steady_clock;`
- `flight_feedback.hpp:46-50` `setpointSent()`：只在成功提交后记录时刻
- `flight_feedback.hpp:124-127` `armedSetpointGap()`：`now - setpoint_tx_ >= std::chrono::milliseconds(500)`，监控量是**单调墙钟**，与 `sim_time_us` 无关
- `runner.cpp:1529-1532`：`sendMav` 成功后才调用 `native_feedback.setpointSent(submitted)`
- `runner.cpp:917`、`1531`、`1546-1548`：`DRONE_PROFILE_RUNTIME=1` 时记录 `navigation_wall_us`（导航槽入口）与 `setpoint_submit_wall_us`（`sendMav` 返回后）并逐槽输出 `navigation_timing`
- `runner.cpp:69-70、91-93、100-106`：`Metric` 只有 `samples / over_100ms / max_wall_us / begin_sim_us / end_sim_us` 与该次线程 CPU，`report()` 按此输出，**没有累计墙钟**
- `runner.cpp:583`：`runtime_profile.armed = flight.armed && flight.heartbeat_fresh`，计时只覆盖解锁飞行段
- `runner.cpp:623`：观测 drain 为 `for(int n=0;n<256;++n)`，每轮最多 256 包、无墙钟预算，仅在 `receive()` 返回空时提前退出
- `runner.cpp:919-1544`：`if(navigation_due)` 导航块；`runner.cpp:1492` 在该块内无条件 `emit(control)`，`kind` 由 `protocol.cpp:226` 固定为 `control_intention`（`protocol.cpp` blob `2ebbd2bb`）
- `setpointSent` 在 `runner.cpp` 的 `077b8dfe` blob 里只有 `1530` 一个调用点，且位于 `1495-1532` 的发送块、`sendMav` 成功分支内

## 2. 035253：只有间接时基

该 run 没有开阶段计时，因此**没有** `navigation_wall_us`、`setpoint_submit_wall_us`，也没有任何导航槽或 setpoint 提交的墙钟打点。可用证据只有两类间接量：

1. `receive_wall_us` 括界（`nav-gap-census-035253.py`）：取缺口前后最近两条带该字段的记录，两值之差是缺口时长的**上界**，取样边界落在包的读取时刻。
2. IMU/attitude 到达间距（`direct-timing-035253.py`）：3 号机 72.261→72.681 的相邻 `receive_wall_us` 差为 **563.827 ms**（姿态通道 563.845 ms）。这仍是收包侧间距，不是发送时刻。

| 机 | 导航槽数 | sim 间隔 >100 ms | ≥500 ms 墙钟（括界上界） | 72.3 s 窗口 | 触发锁存窗口 |
|---:|---:|---:|---:|---|---|
| 0 | 6085 | 10 | 1 | 72.321→72.661，448.2 ms | 81.321→81.901，748.1 ms |
| 1 | 6081 | 8 | 1 | 72.321→72.661，440.2 ms | 81.361→81.901，689.5 ms |
| 2 | 6072 | 8 | 1 | 72.361→72.681，399.7 ms | 81.321→81.901，743.5 ms |
| 3 | 6090 | 10 | 2 | 72.261→72.681，括界 645.4 ms；IMU/姿态间距 563.827 ms | 81.441→81.901，602.5 ms |

同一缺口在 sim 时基上是 420 ms，与 500 ms 门的时间基准不同（sim 时钟与单调墙钟），不能直接比较；与门同一时间基准的是上表中的墙钟量。563.827 与 645.4 是两个不同取样口径的估计，两者不能混用，也不取其一作为"精确发送间隔"。

该 run 确定成立的是锁存本身：`acceptance-035253-aborted.json` 中 3 号机在 sim 72.681 s、0/1/2 号机在 sim 81.901 s 各有一条 `unrecoverable`，`reason=OFFBOARD_STREAM_GAP`、`setpoint_gap_latched=true`，`native_failsafe_latched=false`、`heartbeat_gap_latched=false`、`attitude_inverted_latched=false`。同一时段四机导航槽一起缺失，先越过 500 ms 的是 3 号机。

该二进制的代码路径可以确定两点：`control_intention` 在 `runner.cpp:1492` 于导航块内无条件写出，`kind` 固定为 `control_intention`（`protocol.cpp:226`）；`setpointSent()` 只有 `runner.cpp:1530` 一个调用点，位于 `1495-1532` 发送块的 `sendMav` 成功分支内。emit 在发送之前，同一线程可能在两者之间被调度切走或阻塞，因此缺口内未记录新的控制意图，只说明该窗口内没有写出新的 `control_intention`；旧 run 没有成功提交的直接墙钟打点，无法据此恢复精确发送时间。可确定的是 500 ms steady setpoint watchdog 实际锁存。

## 3. 043700：直接墙钟打点

四机 `navigation_timing` 行数与 `setpoint_submit_wall_us` 非空行数相同，逐槽都有提交记录：

| 机 | 导航槽 | 间隔 p50 / p99 / max ms | >100 ms | ≥500 ms | submit 间隔 max ms | 锁存行 |
|---:|---:|---|---:|---:|---:|---:|
| 0 | 7398 | 20.0 / 21.1 / 34.7 | 0 | 0 | 34.7 | 0 |
| 1 | 6914 | 20.0 / 21.1 / 32.2 | 0 | 0 | 32.2 | 0 |
| 2 | 6450 | 20.0 / 21.3 / 34.7 | 0 | 0 | 34.7 | 0 |
| 3 | 5401 | 20.0 / 21.2 / 30.0 | 0 | 0 | 30.0 | 0 |

最坏槽集中在 sim 18.9 s、39.1 s、78.46 s（0 号机还有 103.52 s）。另按 035253 的 `control_intention` + `receive_wall_us` 夹逼口径重算本 run，四机 sim 间隔 >100 ms 的计数同样为 0，说明差异不是口径造成。

本 run 的 500 ms 门、Q/R/NIS 与落点门限均未改动，四机全部未锁存。

## 4. 阶段耗时

`RuntimeProfile` 只提供样本数、`over_100 ms` 计数与最大值（附最大值所在 sim 窗口与该次线程 CPU）。没有累计墙钟，因此不能给出各阶段占比，也不能把某个具体槽归到某个函数。

| 阶段 | 样本数（0/1/2/3 机） | 最大 wall ms | over_100 ms |
|---|---|---:|---:|
| loop | 68988 / 64571 / 59998 / 50240 | 25.6–28.5 | 0 |
| observations | 68988 / 64571 / 59998 / 50240 | 15.2–18.5 | 0 |
| log_emit | 90728 / 85057 / 79449 / 66689 | 9.6–11.4 | 0 |
| log_flush | 7398 / 6915 / 6450 / 5401 | 7.8–9.3 | 0 |
| tof | 5161 / 4843 / 4524 / 3794 | 8.5–11.7 | 0 |
| sleep | 68988 / 64571 / 59998 / 50240 | 3.3–6.9 | 0 |
| camera | 7398 / 6915 / 6450 / 5401 | 0.10–0.27 | 0 |
| camera_request | 7397 / 6915 / 6451 / 5400 | 0.08–0.12 | 0 |
| mavlink | 68988 / 64571 / 59998 / 50240 | 0.33–0.57 | 0 |

loop 最大值出现在 sim 18.90–19.00 s，四机同为启动后的首个高分位，该次线程 CPU 为 0.68–1.13 ms。035253 的 564 ms 缺口在哪个阶段消耗，本 run 没有复现同类缺口，因此没有对应样本可比。

## 5. 物理验收

| 机 | 035253 home XY / Z m | 035253 判定 | 043700 压力 N | 043700 home XY / Z m | 043700 truth age s |
|---:|---|---|---:|---|---:|
| 0 | 0.799 / 1.200 | 不合格 | 294.0534 | 0.025731 / 0.000994 | 0.031 |
| 1 | 0.686 / 1.349 | 不合格 | 308.2487 | 0.011742 / 0.000999 | 0.031 |
| 2 | 0.868 / 1.345 | 不合格 | 305.3396 | 0.024047 / 0.000999 | 0.031 |
| 3 | 9.697 / 1.640 | 不合格 | 305.0439 | 0.022713 / 0.000999 | 0.031 |

门限 XY ≤ 0.05 m、Z ≤ 0.035 m、truth age ≤ 0.2 s。043700 四机 native `fresh=true / landed=true / armed=false`，`drone_contact_pair_samples=0`（无机间接触），`unrecoverable_events=[]`。035253 的 home 不达标是 72.68 s 与 81.90 s 中止后就地降落的后果，其中 3 号机 9.70 m 来自中止位置，不能当作定位漂移证据。

## 6. 不能得出的结论

- 043700 没有复现 035253 的导航槽卡顿，这不等同于卡顿已修复：源码未改，两 run 的轨迹、接触时刻与运行长度都不同，本 run 还带 profiler 自身的观测开销，不构成同条件对照。
- 阶段计时没有累计量，`loop`/`observations`/`log_*` 的最大值也不能用于估算 035253 那 564 ms 的构成。
- 035253 的 563.827 ms 与 645.4 ms 都是间接估计，不能当作 setpoint 实际发送间隔的精确值。
- 图像时序诊断在两次 run 中都没有数据：`DRONE_IMAGE_TIMING_PATH` 的父目录不存在，`sensors.log` 记录网关诊断关闭。
- 本组是隔离 1000-equal-density 模型的 SITL，不等同 Nano 或实物板端；单次运行不构成统计结论。

## 7. 文件

小体积 JSON 与脚本副本在 `evidence/`，逐件 SHA 见 `SHA256SUMS.txt`：

- [commands.md](commands.md)：复现命令
- [SHA256SUMS.txt](SHA256SUMS.txt)：`evidence/` 小文件逐件 SHA-256
- [evidence/manifest.json](evidence/manifest.json)：运行目录大文件与桥接输入的路径、大小、SHA

manifest 登记但未复制的大文件：

- `simulation/runtime/run_20261027_043700/companion_0..3.jsonl`、`team_mission.jsonl`、`truth_evaluation_only.jsonl` 等
- `/home/devcontainers/drone-sim/runtime/run_20261027_043700/px4_0..3/log/2026-10-26/*.ulg`
- `/home/devcontainers/drone-sim/runtime/run_20261027_035253/px4_3/log/2026-10-26/19_53_12.ulg`（035253 只有 3 号机 ULog 已登记哈希）
