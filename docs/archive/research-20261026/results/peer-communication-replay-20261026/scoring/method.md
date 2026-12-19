# 邻机通信 off/on 配对精度评分方法

## 目的

读取 `comm_pairing` 两臂 `state-trace.jsonl` 中 publish 槽位的估计，与同一次仿真的
`truth_evaluation_only.jsonl` 对齐，对 off、on 两臂分别计算绝对精度。真值只用于离线
评分，不进入回放输入、估计器状态或控制输出。

## 输入

| 角色 | 路径 | 说明 |
| --- | --- | --- |
| off 臂 | `<comm-pairing>/out/off/state-trace.jsonl` | `rec=state, kind=estimate, phase=publish` 行 |
| on 臂 | `<comm-pairing>/out/on/state-trace.jsonl` | 同上，投递同一次运行的邻机估计数据报 |
| 真值 | `simulation/runtime/run_20261026_195953/truth_evaluation_only.jsonl` | 被回放的同一次运行 |
| 输入一致性 | `<arm>/summary.json` 的 `local_input_checksum_fnv1a64` | 两臂本地输入流指纹 |
| 输入事实 | `simulation/runtime/run_20261026_195953/` 的 `companion_config.json`、`world.sdf`、`manager.json` | 仿真夹具来源与噪声参数见 `results.md` 的“输入事实” |

真值文件实测：SHA-256 `a92e67cae5d81aa196ebb86f973be7d334fcdb8add72d6c7082ac7fe35a28c87`，
2,281,723 B；`kind=truth_evaluation_only`，车 3 共 2,803 行，其余 8,409 行为其它车辆；
`sim_time_us` 严格递增，跨度 0.021–90.681 s；相邻间隔最小 20 ms、中位 32 ms、最大 36 ms，
共 17 种取值；字段为 `sim_time_us, vehicle, x_m, y_m, z_m, yaw_rad, landed`。

trace 文件的 `state` 含 17 位有效数字的
`sim_time_us, x, y, z, roll, pitch, yaw, vx, vy, vz, covariance, xy_valid,
xy_structural_valid, flow_valid, z_valid, mode`。评分器解析并保留 `x/y/z/yaw`、四个
validity 标志和 `mode`；`roll/pitch`、速度与协方差不进入本报告的精度指标。同一状态时间可能出现多行 publish
（实测 4,504 行对应 3,476 个时间戳，1,028 行为重复时间戳，627 个时间戳有重复，
单时间戳最多 317 行），这些行按文件内出现次序保留。

## 样本配对

样本键为 `(sim_time_us, 该时间戳内的出现序号)`。两臂必须时间戳集合相同、且每个时间戳
的行数相同，否则不构成同一样本集：行数不等的时间戳整体不计入评分并单独计数；只在单臂
出现的时间戳同样计数。可用 `--window-start-s/--window-end-s` 取闭区间子窗。两臂共用
同一批真值插值结果，避免各自插值引入差异。

窗口过滤按真值可观测时间设置（本任务主评分预声明 `0.021–61.053 s`：起点为真值首行
21 ms，终点为 trace 自然末行 61.053 s）。窗口外的行记入 `window_excluded_stamps/samples`，
不参与评分；窗口内仍要求真值完整覆盖，任何缺真值都会以退出码 4 失败。`summary.json` 的
`publish_row_reconciliation` 给出行数分账：`off/on_publish_rows = excluded_by_window +
paired_samples`，`paired_samples = excluded_uncovered + scored_samples`，并给出
`off_balances`/`on_balances` 布尔核对。

## 插值与时效

真值按 `sim_time_us` 线性插值 `x/y/z`，yaw 用最短弧插值；发布时刻正好等于某个真值样本时
直接取该行，不插值，也不受区间间隙门控。插值只在相邻两个真值样本之间进行，区间跨度上限
0.1 s；超出真值跨度不外推：默认直接失败（退出码 4），加 `--drop-uncovered` 才改为排除并
在 `summary.json` 的 `time_alignment` 中逐项记录时间戳、行数与原因码
（`before_truth_span`/`after_truth_span`/`truth_bracket_gap_exceeded`）。评分同时记录
右侧真值前瞻时间 `truth_lookahead_us_max` 与精确命中率。

## 指标

| 指标 | 定义 |
| --- | --- |
| XY | 每个样本的欧氏距离 `hypot(dx, dy)`；报告 mean、RMSE `sqrt(mean d²)`、P95、max、median |
| yaw | 最短弧有符号差 `wrap(yaw_est - yaw_truth)`；报告 mean_signed、RMSE、P95(abs)、max(abs)、median(abs)，弧度与度各一份 |
| z | 有符号高度差 `z_est - z_truth`；报告口径同 yaw |
| 有效覆盖率 | 已评分样本中 `xy_valid`/`xy_structural_valid`/`z_valid`/`flow_valid` 为 true 的比例 |
| 定位模式 | 已评分样本的 `mode` 计数 |

P95 采用最近秩：升序后取下标 `ceil(0.95·n)-1`（1 基秩 `ceil(0.95·n)`）。误差总体包含
所有已配对的有限估计，包括 `xy_valid=false` 的样本，与 `simulation/localization_metrics.py`
的 “all aligned finite estimates, including invalid” 口径一致。

覆盖率定义：`paired_fraction_of_*_publish` = 已评分样本数 / 该臂 publish 行数；
`truth_match_rate` = 已评分样本数 / 已配对样本数（严格模式恒为 1，排除模式会低于 1）。

## 门与退出码

| 退出码 | 含义 |
| --- | --- |
| 0 | 评分完成，三项门均为 true |
| 2 | 输入文件缺失或路径错误 |
| 3 | schema/解析错误（字段缺失、非有限值、时间戳非单调等） |
| 4 | 真值覆盖不完整（越界或区间间隙超限） |
| 5 | 两臂 publish 行不能逐行对齐 |
| 6 | 两臂本地输入指纹无法核实或不一致（缺 summary、字段缺失/类型错误、checksum 不同） |

三项门：`arm_stamps_identical`（时间戳集合与每戳行数一致）、`truth_coverage_complete`
（无排除样本）、`frozen_local_inputs_identically_consumed`（两臂本地输入指纹相等；缺
`summary.json` 时为 null，表示无法核实）。任一门为 false 时仍写出结果，但不视为完整通过。
退出码 0 只在三项门全为 true 时返回；缺 summary、`local_input_checksum_fnv1a64`
缺失/为空/类型错误或两臂 checksum 不同均返回退出码 6，不把“无法核实”当作通过。

## 隔离证据

评分对两臂逐样本比较其保留的 `state` 字段（`x/y/z/yaw`、四个 validity 标志、`mode`），
并记录整文件 SHA-256。`roll/pitch`、速度与协方差没有进入本评分器；完整 19,278 条
state-trace 记录及 37,106 条字段比较记录的 0 差异由状态比较器 `compare-r2.json` 提供，本报告引用
该证据，不在评分器中重复计算。
两臂的 `control` 行携带 peer 缓存与避碰意图，整文件哈希因此可能不同，所以整文件
哈希只作补充证据；精度指标始终按臂对真值独立计算，不因两臂相同而返回 0。

## 自检

`selftest.py` 覆盖以下断言：

- 解析解：真值为斜坡，估计加固定偏移 `dx=0.010, dy=-0.020, dz=0.005, dyaw=0.003`，
  发布时刻刻意落在真值样本之间。两臂逐字节相同，仍报出 `xy_rmse=0.022360679774997904`
  （= `hypot(0.01,0.02)`）、`yaw_mean=0.003`、`z_mean=0.005`，与闭式解差 <1e-12。
- 精确命中：发布时刻与真值行重合时 `truth_exact_hit_rate=1.0`，误差与插值分支一致。
- 负对照：仅改动 on 臂一帧（`x+=0.02`, `yaw+=0.01`），检出 1 个不同样本，
  `yaw_max_abs_deg` 增量 0.5729577951307856，证明评分器不是恒零比较器。
- 真实行结构：把 run5 车 3 记录到的 estimate 行重排为 trace schema，验证切分、重复时间戳
  分组与真值跨度排除路径（6,443 行 / 5,181 个时间戳 / 6,060 个已评分 / 383 行早于真值起点）。
- 窗口过滤：解析解序列取 `0.5–1.5 s` 子窗，窗口外 50 行计入 `excluded_by_window`，
  窗口内 50 行全部评分、`excluded_uncovered=0`，行数分账平衡且三项门为 true。
- 本地输入指纹负向对照：`checksum-mismatch` 使门为 false 且退出 6；`summary-missing` 与
  `checksum-badtype` 使门为 null 并退出 6；checksum 相同的两臂正常通过。

`selftest-work/` 是 `selftest.py --keep` 生成的临时夹具，随时可重建，不作为结果引用；
本任务产物在 `out/`。

## 运行

包内复现入口为顶层 `reproduce.ps1`；以下命令保留产生原始评分的调用方式，其中的路径与 `<...>` 占位指向测量工作区。

```powershell
$ErrorActionPreference = 'Stop'
$pwsh = 'C:\Users\liu\.cache\codex-runtimes\codex-primary-runtime\dependencies\native\powershell\pwsh.exe'
& $pwsh -NoProfile -File 'work/uwb-free-validation-20261026/return-flow-review/comm-metrics-review/run-score.ps1' `
  -OffDir 'work/uwb-free-validation-20261026/research-scope-audit/comm-pairing/out/off' `
  -OnDir  'work/uwb-free-validation-20261026/research-scope-audit/comm-pairing/out/on' `
  -DropUncovered -OutDir 'out/pair'
$pairCode = $LASTEXITCODE
if ($pairCode -ne 4) { throw "expected exit 4 for the uncovered prefix, got $pairCode" }
```

`run-score.ps1` 记录 `git rev-parse HEAD`、Python 版本与每条命令的真实退出码到
`out/pair/run-receipt.json`。纯 Python 入口：

```powershell
$ErrorActionPreference = 'Stop'
& python score_comm_pair.py score --truth <truth.jsonl> --off <off_dir> --on <on_dir> --drop-uncovered --out out/pair
$scoreCode = $LASTEXITCODE
if ($scoreCode -ne 4) { throw "expected exit 4 for the uncovered prefix, got $scoreCode" }
& python score_comm_pair.py inspect --truth <truth.jsonl> --vehicle 3 --companion <companion_3.jsonl>
if ($LASTEXITCODE -ne 0) { throw "inspect failed rc=$LASTEXITCODE" }
& python tools/profile_pairs.py out/pair/pairs.csv --arm off
if ($LASTEXITCODE -ne 0) { throw "profile failed rc=$LASTEXITCODE" }
& python tools/crosscheck_flight_log.py --companion <companion_3.jsonl> --truth <truth.jsonl> --vehicle 3 --summary out/pair/summary.json --window-end-s 61.053
if ($LASTEXITCODE -ne 0) { throw "crosscheck failed rc=$LASTEXITCODE" }
```

## 适用范围与限制

两臂共用同一份冻结的本地输入流，只改变邻机报文是否经生产序列化/解析进入 `peer_cache` 并被
`makeControlIntention` 消费。评分结果说明：

- 回放窗口内每条臂 publish 估计相对真值的绝对精度；
- 开启邻机报文消费后，同一批样本上的发布估计是否发生变化。

不说明：闭环任务中通信带来的收益、PX4 闭环与传感器时序或图像延时的影响、任何新的飞行
行为、以及回放窗口之外（本窗口止于首个 accepted `static_armor`）的定位表现。评分只覆盖
车 3 与单次运行，不构成对其他车辆或其它运行的推断。
