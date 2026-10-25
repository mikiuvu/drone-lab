# 四机 SITL 降落支持保留门限证据包

单次四机 SITL（软件仿真）`run_20261025_154938` 的分析证据：降落窗口内 0 号一次 ToF 地形更新
把真值 XY 误差推高 0.063 m，而 80% 支持保留门限未拦下该次更新。

## 运行与验收

地图 `simulation/maps/rmuc_2027.json`，mission `team_contact`，4 机，仿真 147.403 s。
物理验收未通过：`mission_not_complete`、`vehicle_0_truth_home_not_confirmed`；任务在
`ABORTED` 结束，`flight_elapsed_s` 142.96，原因「降落阶段超时，等待着地停机反馈」。
四机触压 292.4877 / 301.4843 / 307.8032 / 309.5404 N，机间接触样本 0，无 unrecoverable 事件。

归位 XY / Z 误差（限 0.05 / 0.035 m）：0 号 0.072168 / 0.039997，未通过；
1 号 0.008198 / 0.000998；2 号 0.018661 / 0.000999；3 号 0.019171 / 0.000998，通过。

0 号 XY 误差与 `run_20261025_133204` 的 0.097136 m 是两次不同轨迹的单样本，不能据此判定
支持保留门限带来改善或稳定成功。

## 关键事件

融合状态时刻 110.609 s、曝光 110.551 s 的 0 号 ToF 地形更新：

| 项 | 值 |
| --- | --- |
| 结果 | `accepted`，`reason=terrain_point_to_plane_rank_3_cumulative_3` |
| 支持 | `support_retained/support_initial = 10/12`（83.3%） |
| 模式 | `PEER_REFERENCE` → `STRUCTURAL` |
| 真值插值 | 车辆 0 样本 110.595 s 与 110.618 s，比例 14/23 = 0.608695652174 |
| XY 误差 | 0.004684 → 0.068087 m（+0.063403 m） |

保留门限为 80%，10/12 = 83.3% 不低于门限，该次更新被接受并已作用于状态，误差在此时发生。

## 门控拒绝

同一曝光 110.617 s 的三次 ToF 更新被 `terrain_support_retention_gate` 拒绝：

| 融合状态 s | 传感器 | 保留/初始 | 比例 |
| ---: | ---: | ---: | ---: |
| 110.681 | 0 | 12/16 | 75.0% |
| 110.701 | 1 | 13/17 | 76.5% |
| 110.709 | 2 | 13/17 | 76.5% |

三次拒绝都发生在 110.609 s 的错误更新之后。

## 真值误差增大的 accepted 修正

窗口 83.227–147.313 s 内 2913 帧地形融合、568 次 `accepted`，其中把真值误差推高的有 252 次。
最早一次在融合状态时刻 107.461 s（曝光 107.383 s，传感器 1），误差 0.0507 → 0.0558 m（+0.0051），
同样由 `PEER_REFERENCE` 切到 `STRUCTURAL`；增幅为 5 mm 量级，与 110.609 s 的 63 mm 不同量级。

## 配对与断言

按原始行序把 `tof_input` 与其后紧跟的同曝光 tof `fusion` 行配对并保留原始行号：2913 对；
另有 3754 条 tof `fusion` 没有配套的 `tof_input`，未参与误差统计。`scripts/guard_analysis_20261025.py` 在统计前核对五条前提，
任一条不成立即失败退出：

| 前提 | 本次 |
| --- | --- |
| `tof_input` 与 `fusion` 曝光时刻一致 | 2913 检查，0 违反 |
| `accepted` / `reason` 一致 | 2913 检查，0 违反 |
| `estimate_before/after` 状态时刻一致 | 2913 检查，0 违反 |
| 行号唯一，input 与 fusion 不重叠 | 通过 |
| pending 输入未被覆盖，文件结束不悬空 | 覆盖 0，悬空 0 |

`scripts/selftest_guard_asserts.py` 用构造的违规样本逐条触发上述断言，输出见
`scripts/selftest-guard-asserts.log`。

## 时间口径

融合时刻取 `estimate_before.sim_time_us`，即更新施加的状态时刻；`fusion` 记录的 `sim_time_us`
是曝光时刻。110.609 s 与 110.551 s 是同一帧的状态时刻与曝光时刻，相差 58 ms。

## 真值用途

真值只用于评估对照，不进入控制路径。窗口内真值以约 31 Hz 采样，是单条连续轨迹的插值采样，
不是独立重复。插值只在相邻样本区间内进行，区间外的行跳过误差统计并计数，不外推、不夹取；
本次 2913 行全部落在真值区间 0.021–147.383 s 内。

## 有界原始片段

- `bounded-raw/tof-input-69908.fusion-69909.jsonl`：`companion_0.jsonl` 第 69908、69909 行原始字节。
- `bounded-raw/truth-vehicle0-13697-13701.jsonl`：`truth_evaluation_only.jsonl` 第 13697、13701 行
  （车辆 0）原始字节。
- `bounded-raw/event-110609-recompute.json`：来源 SHA-256、行号、字节偏移、逐行 SHA-256、重算误差，
  以及与 `guard-analysis-20261025.json` 同一 `input_line` 行的逐项比对。

## 来源

源码算法提交 `23baab1`；as-run 记录的 HEAD 为 `a0c2cee`，在算法提交之后还包含文档提交。
`drone_companion_runner` 由当前源码重建，`team_coordinator` 与 `sensor_gateway` 与 baseline 相同；
as-run 二进制、地图、地形索引、CMake 配置与试验命令见 `as-run-evidence.txt`。

## 文件

- `as-run-evidence.txt`：版本、脏文件清单、相关文件 SHA-256、CMake 配置、二进制与试验命令。
- `team-physical-validation.json`：四机触压、归位误差与失败项。
- `verify-shutdown.txt`：`verify_shutdown exit=0`、`manager_stopped=true`、`alive=[]`、`pgrep exit=1`；
  保留捕获时的原始字节，其中 WSL 的 localhost 警告为控制台原始编码。
- `guard-analysis-20261025.json` / `guard-analysis-20261025.log`：配对结果、门控拒绝、误差增大的
  accepted 修正与断言计数。
- `scripts/`：配对分析脚本、关键事件抽取脚本与其断言自检。
- `bounded-raw/`：关键事件的原始行与重算记录。
- `manifest.json`：本目录文件的字节数与 SHA-256。
