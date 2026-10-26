# 车 3 邻机通信 off/on 配对：隔离回放精度评分

数据来源：`work/uwb-free-validation-20261026/research-scope-audit/comm-pairing/out/{off,on}`，
对应回放运行 `simulation/runtime/run_20261026_195953`。真值只用于离线评分。

## 输入事实

这两臂的本地输入是 run5 的 Gazebo/PX4 仿真夹具，不是实物传感器测量。下表只列运行记录或
实际加载源码/配置中能核到的字段；没有记录的噪声参数不推断。

| 输入 | 记录来源 | 实际参数 |
| --- | --- | --- |
| 运行记录 | `simulation/runtime/run_20261026_195953/companion_config.json`（`8502fa60351c02570f7b595e82f8f4c5f505d33f849d5d82700c3d9b7fcb33e7`，2,115 B）；`world.sdf`（`d9f096e381c1bd03896d2f0d2a21b40e022af82104d9ca24366ce1f456956d5f`，14,361 B）；`manager.json`（`fd8557bbcccce167224a785207ad45943798be78853daeecdad9fe5af23eb3db`，21,349 B） | 任务 `team_contact`；世界 `rmuc_2027`；`GZ_SIM_RESOURCE_PATH` 的首个模型目录为 `simulation/models/generated_micro_horizontal` |
| IMU | `models/generated_micro_horizontal/micro_3/model.sdf`（`6843970122c7788e0e5e0fa229a147cc0fadf436a9a28689235237f95cedba36`，16,174 B）中的 `imu_sensor`；经由 PX4 `HIGHRES_IMU` 与 `ATTITUDE` 进入 runner | 250 Hz；角速度高斯 `stddev=1.8665e-4 rad/s`、`dynamic_bias_stddev=3.8785e-5`、相关时间 1000 s；线加速度 `stddev=0.00186 m/s²`、`dynamic_bias_stddev=0.006`、相关时间 300 s。运行记录未另列 PX4 IMU 标定参数 |
| 光流 | `world.sdf` 的 `libpeer_height_system.so` 插件；`companion_config.json` 与 `map.json` 的 `optical_flow` 块数值一致 | 50 Hz；`flow_enabled=true`；速度由 Gazebo 世界位姿差分后旋到机体系；`flow_noise_std_mps=0.015`、`flow_scale_error=0.005`、随机质量置 0 概率 `0.01`，`\|roll\|` 或 `\|pitch\|` 超过 `0.65 rad` 时质量也为 0，`variance_m2s2=max(4e-4, 0.015²)`；报文 `source=SIM_FLOW_MODULE` |
| ToF | `models/generated_micro_horizontal/micro_3/model.sdf` 的 `tof_0`–`tof_2`：8×8、15 Hz 深度相机，SDF 未配置单独 `noise`；`manager.json` 中 `sensor_gateway` 命令没有 `--tof-*` 覆盖 | `simulation/research/tof_error_model.hpp` 的默认值：距离高斯 `0.003 m`、无效概率 `0.03`、混合像素概率 `0.05`/阈值 `0.10 m`；`range_sigma_per_m`、`bias_bound_m`、`scale_bound`、`frame_bias_std_m` 均为 0。`replay_config.json` 的 `tof_sigma_m=0.035` 是滤波器配置，不是上述输入噪声 |
| 高度 | `companion_config.json` 的 `height_input`；`world.sdf` 的 `libpeer_height_system.so` 以 50 Hz 发布 | `source=SIM_HEIGHT_ASSIST`；`reference=Gazebo world ENU z in meters`；只允许 `z_world_m`，不允许水平真值；插件直接发送 Gazebo 世界 z，未加观测噪声。`replay_config.json` 的 `height_sigma_m=0.025` 是滤波器配置，不是输入噪声 |

因此，表中的 z 亚毫米误差和 XY 3.65 cm 级误差都只属于这次仿真输入下的回放结果，
不能当作实物传感器或实物定位精度。`tof_sigma_m`、`height_sigma_m` 和过程噪声是估计器
参数，不能替代上表的仿真输入噪声。

## 结论

两臂各 4,504 条 publish 估计；本评分器保留的 `state` 字段（`x/y/z/yaw`、四个 validity
标志、`mode`）逐样本相同，两臂本地输入指纹均为 `859314fed1700b0c`。状态比较器 `compare-r2.json`
对 19,278 条 state-trace 记录报告 0 差异；本评分器不重复比较 `roll/pitch`、速度或协方差。
因此两臂精度指标完全相同，`deltas_on_minus_off` 全部为 0.0。

主评分使用预声明窗口 `0.021–61.053 s`（起点取真值首行 21 ms，终点取 trace 自然末行），
严格覆盖、不使用排除开关，三项门全为 true，退出码 0。4,121 个样本相对真值的绝对精度为：
XY RMSE 0.036528 m、P95 0.052895 m、max 0.113936 m；yaw RMSE 4.146°（0.072364 rad）、
P95 6.501°、max 7.262°；z RMSE 0.000685 m、P95 0.000260 m、max 0.043002 m；
`xy_valid` 4,120/4,121。

完整前缀评分（`0.000–61.053 s`，启用排除开关）保留在 `out/pair`：退出码 4，
`truth_coverage_complete=false`。原因是 3 个时间戳（状态时间 0/1/2 ms，共 383 行）早于真值
首行 21 ms。该记录不计为通过；两次评分评的是同一批 4,121 个样本，差异只在初始化时间
覆盖，未修改数据、未外推。

## 行数分账

| 项 | 主评分（窗口 0.021–61.053 s） | 完整前缀（0–61.053 s） |
| --- | --- | --- |
| 每臂 publish 行数 | 4,504 | 4,504 |
| 窗口外排除 | 383（t=0/1/2 ms，3 个时间戳） | 0 |
| 真值覆盖不足排除 | 0 | 383（同一批 3 个时间戳） |
| 已评分样本 | 4,121 | 4,121 |
| 门 `arm_stamps_identical` | true | true |
| 门 `truth_coverage_complete` | true | false |
| 门 `frozen_local_inputs_identically_consumed` | true | true |
| 进程退出码 | 0 | 4 |

两次评分的 `pairs.csv` 逐字节相同（SHA-256 `488b8748ef36eeddd392bd0e3c7fbe54fd8eab2f7b0aa138943ffbd2332be5c4`），
行数分账在两份 `summary.json` 的 `publish_row_reconciliation` 中均 `off_balances`/`on_balances`
为 true。

## 主要精度指标

off 与 on 数值逐位相同，下表两臂共用。

表中误差来自 run5 仿真输入（height=`SIM_HEIGHT_ASSIST`，flow=`SIM_FLOW_MODULE`，
IMU/ToF 为 Gazebo/PX4 通道）；z 亚毫米和 XY 3.65 cm 级数值不能当作实物精度。

| 指标 | 数值 |
| --- | --- |
| 样本数 | 4,121 |
| XY 平均 | 0.030654 m |
| XY RMSE | 0.036528 m |
| XY P95（最近秩） | 0.052895 m |
| XY max | 0.113936 m |
| XY 中位 | 0.031569 m |
| yaw 平均（有符号） | −0.055146 rad / −3.1596° |
| yaw RMSE | 0.072364 rad / 4.1461° |
| yaw P95(abs) | 0.113456 rad / 6.5006° |
| yaw max(abs) | 0.126738 rad / 7.2615° |
| yaw 中位(abs) | 0.074311 rad / 4.2577° |
| z 平均（有符号） | +1.2040e−05 m |
| z RMSE | 0.000685 m |
| z P95(abs) | 0.000260 m |
| z max(abs) | 0.043002 m |
| z 中位(abs) | 7.1981e−07 m |

## 有效覆盖率

| 项 | 主评分 | 定义 |
| --- | --- | --- |
| `xy_valid` | 4,120/4,121 = 0.999757 | 已评分样本中 `xy_valid=true` 的比例 |
| `xy_structural_valid` | 484/4,121 = 0.117447 | 同上 |
| `z_valid` | 4,120/4,121 = 0.999757 | 同上 |
| `flow_valid` | 4,120/4,121 = 0.999757 | 同上 |
| 定位模式 | FLOW_DRIFT 3,636；STRUCTURAL 484；INITIALIZING 1 | 已评分样本的 `mode` 计数 |

唯一的 `xy_valid=false` 样本是 t=1.881 s 的 INITIALIZING 首采样。

## 时间分段

由 `tools/profile_pairs.py` 按 off 臂生成，两臂相同。

| 区间 (s) | n | XY RMSE | XY max | yaw RMSE | yaw 平均 | yaw max(abs) | z RMSE |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0–5 | 357 | 0.071953 | 0.113936 | 4.224° | −2.164° | 7.262° | 0.002288 |
| 5–10 | 330 | 0.042377 | 0.097037 | 4.272° | −3.139° | 6.873° | 0.000288 |
| 10–20 | 668 | 0.014470 | 0.050486 | 0.757° | +0.609° | 1.516° | 0.000178 |
| 20–30 | 667 | 0.019685 | 0.025226 | 2.448° | −1.723° | 5.115° | 0.000037 |
| 30–40 | 670 | 0.033700 | 0.039140 | 4.981° | −4.921° | 6.629° | 0.000054 |
| 40–50 | 676 | 0.033623 | 0.037603 | 5.400° | −5.340° | 6.847° | 0.000072 |
| 50–60 | 679 | 0.038742 | 0.047758 | 4.981° | −4.908° | 6.684° | 0.000093 |
| 60–61.05 | 74 | 0.039441 | 0.055734 | 3.467° | −3.123° | 4.579° | 0.000285 |

极值样本：XY max 0.113936 m 在 t=0.521 s（STRUCTURAL）；yaw max(abs) 7.262° 在 t=4.341 s、
−7.209° 在 t=4.301 s（FLOW_DRIFT）；z max 0.043002 m 在 t=1.881 s（INITIALIZING，
估计高度 1.66 m、真值 1.616998 m）。

## 样本对齐与时效

| 项 | 数值 |
| --- | --- |
| 每臂 `rec=state` 行数 | 19,278 |
| 每臂 publish 行数 | 4,504 |
| 每臂 `rec=control` 行数 | 4,504 |
| 唯一 publish 时间戳 | 3,476（主评分窗口内 3,473） |
| 重复时间戳行 | 1,028 行 / 627 个时间戳；单时间戳最多 317 行 |
| 只在单臂出现的时间戳 | 0 |
| 每时间戳行数不一致 | 0 |
| 真值区间最大插值跨度 | 0.035 s（上限 0.1 s） |
| 精确命中真值样本率 | 0.7198% |
| 右侧真值前瞻上限 | 34 ms |

## 隔离证据

| 项 | 数值 |
| --- | --- |
| 逐样本 `state` 保留字段比较 | 4,504；位姿不同 0；保留字段不同 0 |
| max\|Δx/Δy/Δz/Δyaw\| | 0 / 0 / 0 / 0 |
| 本地输入指纹 off / on | `859314fed1700b0c` / `859314fed1700b0c` |
| 完整 state-trace 记录 | 19,278 条；状态比较器 `compare-r2.json` 的 `state_mismatches=0`（引用，本评分器只保留上表所列字段） |
| `trace_sha256_equal` | false（`control` 行含 peer 缓存与避碰意图，与估计无关） |
| off `state-trace` SHA-256 | `b84d82c36ddd1abc720518084b6435fda4d220ae9bcd037e3574b831e39b573b`（33,274,002 B） |
| on `state-trace` SHA-256 | `76bb9e0592388a18edf532872f0f99e801a8b21f3a44c6bb16a49e72afba62fc`（33,414,843 B） |
| `deltas_on_minus_off` | 0.0（XY RMSE/P95/max、yaw RMSE/max、z RMSE） |

## 与飞行日志的独立核对

把同一次运行记录的 `companion_3.jsonl` 中 `t ≤ 61.053 s` 的 estimate 行用同一套评分函数
计算（`tools/crosscheck_flight_log.py`），得到 4,121 个样本，与两臂的 XY/yaw/z 指标逐项差
0.0（含 RMSE、P95、max），退出码 0。这说明重新回放得到的 publish 状态与原飞行日志
记录到的 estimate 行逐项一致。

## 复现命令与真实退出码

```powershell
$ErrorActionPreference = 'Stop'
$d = 'work/uwb-free-validation-20261026/return-flow-review/comm-metrics-review'
$base = 'work/uwb-free-validation-20261026/research-scope-audit/comm-pairing/out'
$truth = 'simulation/runtime/run_20261026_195953/truth_evaluation_only.jsonl'
python $d/score_comm_pair.py score --truth $truth --vehicle 3 --off $base/off --on $base/on `
  --window-start-s 0.021 --window-end-s 61.053 --out $d/out/primary
$primaryCode = $LASTEXITCODE
if ($primaryCode -ne 0) { throw "primary score failed rc=$primaryCode" }
python $d/score_comm_pair.py score --truth $truth --vehicle 3 --off $base/off --on $base/on `
  --drop-uncovered --out $d/out/pair
$pairCode = $LASTEXITCODE
if ($pairCode -ne 4) { throw "expected exit 4 for the uncovered prefix, got $pairCode" }
python $d/tools/crosscheck_flight_log.py --companion simulation/runtime/run_20261026_195953/companion_3.jsonl `
  --truth $truth --vehicle 3 --summary $d/out/primary/summary.json --window-end-s 61.053
if ($LASTEXITCODE -ne 0) { throw "crosscheck failed rc=$LASTEXITCODE" }
python $d/selftest.py --companion simulation/runtime/run_20261026_195953/companion_3.jsonl `
  --truth $truth --vehicle 3
if ($LASTEXITCODE -ne 0) { throw "selftest failed rc=$LASTEXITCODE" }
```

## 产物指纹

| 文件 | SHA-256 | 字节 |
| --- | --- | --- |
| `out/primary/summary.json` | `0b70d42b30d7b4665fc5a28e037988de1651d1826bb5b6151252f7a9cdf2980a` | 11,483 |
| `out/primary/pairs.csv` | `488b8748ef36eeddd392bd0e3c7fbe54fd8eab2f7b0aa138943ffbd2332be5c4` | 1,965,973 |
| `out/primary/run-receipt.json` | `e44f044c08c55d271180fe3d156847318227609ffd97e3200422fb39b65e2cb6` | 2,027 |
| `out/pair/summary.json` | `13321f784143a6bd02f26bae8b02a99e07d173f34f58159cb1d8f6107b16e830` | 11,993 |
| `out/pair/pairs.csv` | `488b8748ef36eeddd392bd0e3c7fbe54fd8eab2f7b0aa138943ffbd2332be5c4` | 1,965,973 |
| `out/pair/run-receipt.json` | `1b663b1578cf4aaf2071c11bbd4142aca91ea80c21f2c8b71d34a89456143d1c` | 1,956 |
| `out/flight-log-crosscheck.json` | `364a71fef47f1f488812114b7bfc82285bd873b992e35252eaed60039e6c7002` | 1,053 |
| `out/selftest.json` | `6fe4f44f2810774e9deb15008e747f855d272194531c7809dbfafca9e0efe93c` | 3,442 |
| `out/truth-inspect.json` | `6f86e45442877dc74dc5e00049da4afad1f3ce8bb9d7bf7f2d74156cb564eefb` | 1,356 |
| `out/primary-stdout.json` | `303ec7b6bb324a579b724bacaf7f50ac06978d1afc7012b77d84c1633f237895` | 622 |
| `out/pair-stdout.json` | `7220ffde631dd2ca688040343b289a07e055a70249f6f45ae6135bd2867c7fcc` | 621 |
| `score_comm_pair.py` | `e02d8357015369950bad9ec96db1bd912d59df333652d8982fec98dd773c8e59` | 40,744 |
| `selftest.py` | `13a4da6672db5d34f7ebdda1aa50131fbac244676421f4c7bfb60715140e8d32` | 19,759 |
| `run-score.ps1` | `091153c41f16709deda02e22cfc5b8997e1dba1d9db8f7c3fe9938c7c869cdb5` | 2,991 |
| `tools/profile_pairs.py` | `d6efaa4b3ec7de570e6e811ee98d968c54f1783bfeee712f87dcd4d0744d7219` | 2,913 |
| `tools/crosscheck_flight_log.py` | `83e5b25f2d9d2f8b9ee14fbd09f39d18f6c66a34ce64e6ec17d169c9ca8b503b` | 4,336 |

`run-receipt.json` 含本次运行的 `started_utc`；`out/selftest.json` 的三条负向对照 reason 含
临时目录名，重跑会改变这两个文件的 SHA。主评分/完整前缀的 `summary.json`、`pairs.csv` 与
`flight-log-crosscheck.json` 在上述固定输入下可重复。

输入指纹：真值 `a92e67cae5d81aa196ebb86f973be7d334fcdb8add72d6c7082ac7fe35a28c87`
（2,281,723 B）；`companion_3.jsonl` `13840b346df03ac19502a4249f6fb7806012c39992584a8adf7d62bb22965ccb`
（78,420,005 B）；两臂 `summary.json` 分别为 `fd8b416ee2fad2aa323aea8ee04e8e3b946bc11c7aa1dbf320f0af9f67b9cea9`
（6,520 B）与 `0819d5cd0b300565247bdb4b920e346de18300e0c375dc1bb02af0f22253f414`（6,784 B）。
`compare-r2.json` 为 `6838f6e69a27e9f117af3519873b43ed51eadd4614ca90e4290d5b355bacf69c`（2,221 B）。

## 限制

- 只覆盖车 3、单次运行、`0.021–61.053 s` 隔离回放前缀。回放在首个 accepted
  `static_armor` 的融合行（measurement stamp 60.985 s，line 48218）之前停止，该行不进入
  评分；trace 末次发布为 61.053 s。车 3 自身的物理装甲接触为 69.224 s（CONTACT 阶段自
  68.101 s 起），不在窗内。
- 两臂估计逐样本相同，因此结果说明的是“邻机报文经生产序列化/解析进入 `peer_cache` 并调用
  `makeControlIntention` 后，本地化发布未发生变化”，不构成闭环任务中通信收益的证据。
- 383 行差值是初始化时间覆盖（状态时间 0/1/2 ms 早于真值首行 21 ms），与误差大小无关。
- 不涉及 PX4 闭环、传感器时序、图像延时、多机联合定位或其他车辆。
- 输入是 run5 仿真夹具：height 为 `SIM_HEIGHT_ASSIST`（Gazebo 世界 z），flow 为
  `SIM_FLOW_MODULE` 仿真通道；z 亚毫米和 XY 3.65 cm 级结果不代表实物精度。
