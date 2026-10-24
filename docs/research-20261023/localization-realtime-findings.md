# 板端定位回放的输入可靠性与阶段计时

## 结论

回放工具 `board_localization_replay` 的时间窗/选中车辆校验、随机数抽取顺序与阶段计时已修正，
并加入预生成量测回放、输入指纹，以及板端运行脚本的返回值与哈希校验。

- 只改校验的变体（随机数抽取顺序还原为改动前写法）在有效旧窗口输入下与改动前主机基线逐位一致：
  校验不改变输入，也不改变结果。
- `schema` 2 的显式抽取顺序改变了主机旧基线：同一窗口的水平 RMSE 由 0.030236601527973594 变为
  0.03692680576521179，与板端历史记录 0.036926805765212414 相对差 1.7e-14。

本节性能统计来自 x86-64 主机；板端历史记录用于数值对照。

## 时间窗与选中车辆校验

改动前 `Trajectory::Load` 对所有车辆记录求并集（注释写作交集），`--vehicles 1` 仍要求四机都
有记录；窗口只对并集校验，落在选中车辆记录之外时 `Position`/`Yaw` 按端点静默截断，缺失段被
当成常量段。

现在只解析并校验选中车辆：每架选中车辆必须有记录，且窗口与中心差分覆盖必须落在该车自己的
记录范围内，超出即抛异常。校验上界按实际 tick 数计算，`steps = lround(seconds/0.01)`，
需要覆盖 `[start-0.05, start+steps*0.01+0.05]`；若按 `seconds` 校验，非 10 ms 整倍数的
`seconds` 会放行越过记录范围的最后一拍。

等价性证据：把随机数抽取顺序还原为改动前的写法、只保留新校验，重跑同一有效窗口
（`--start 7 --seconds 10 --vehicles 1`）后与改动前主机基线逐位一致。

| 项 | 改动前主机基线 | 只改校验（还原抽取顺序） |
| --- | ---: | ---: |
| `xy_rmse_m` | 0.030236601527973594 | 0.030236601527973594 |
| `max_xy_error_m` | 0.1371453755617142 | 0.1371453755617142 |
| `xy_valid_fraction` | 1.0 | 1.0 |
| `samples` | 1001 | 1001 |
| `tof.fused_accepted` | 268 | 268 |
| `tof.cells` / `cells_valid` | 28992 / 7907 | 28992 / 7907 |

## 随机数实参求值顺序

同一份源码主机水平 RMSE 0.0302、板端 0.0369。根因是函数实参求值顺序未指定：同一份探针源码
分别用 x86-64 与 riscv64-musl 编译后运行，`TwoArg(unit(rng), unit(rng))` 在 x86-64 取到
`866.109`（第二个抽样 ×1000 + 第一个），在 RISC-V 取到 `995.235`（第一个 ×1000 + 第二个），
即 x86-64 右到左、RISC-V 左到右。因此 `Eigen::Vector3d(unit(rng), unit(rng), 0.0)` 的
x/y 分量、以及加速度白噪声里的两个 `normal(noise)`，在不同目标上取自不同的抽样。

修正为把每次抽样写入具名局部变量，固定为 yaw → accel_x → accel_y → height 的顺序；逐机固定
偏置的方向分量同样命名。显式顺序后主机新基线 `xy_rmse_m` 0.03692680576521179、
`max_xy_error_m` 0.13725545609129491、`tof.fused_accepted` 271，与板端历史记录
0.036926805765212414 / 0.1372554560913054 / 271 相对差 1.7e-14，属跨目标末位差异，未逐层
归因到具体函数。

输出 `schema` 升为 2，并记录 `input_model.noise_draw_order`。改动前的记录保留：它对应未指定
求值顺序下的另一种抽取序列，与 `schema` 2 不是同一条基线。

## 阶段计时与截止期口径

新增 `timing` 段，全部为单 tick 分布（p50/p95/p99/max/mean，单位 ms）：

| 字段 | 含义 |
| --- | --- |
| `estimator_ms` | 单 tick 估计器耗时（`predict` + 高度辅助 + `fuseTof`） |
| `sensor_synthesis_ms` | 单 tick 传感器侧合成（射线求交 + 噪声施加，或文件读取） |
| `tof_fuse_ms` | 单 tick 内 `fuseTof` 累计 |
| `tick_compute_ms` | 单 tick 全部计算耗时，不含定频等待 |
| `over_budget_ticks` | 单 tick 计算超过 10 ms 的 tick 数 |
| `schedule_lag_ms` | 定频下相对排程时刻的迟到量（`--paced 1`） |
| `schedule_deadline_misses` | 迟到超过 10 ms 的 tick 数（`--paced 1`） |
| `cpu_user_plus_sys_s`、`cpu_fraction_of_wall` | 进程 CPU 时间与占墙钟比例 |

单 tick 计算超预算与排程迟到是两个口径，分别报告；平均吞吐不能作为截止期达标的依据。
`loop.deadline_misses` 沿用为排程迟到次数，`loop.compute_over_budget_ticks` 单列。

## 预生成量测回放

`--emit-measurements` 把本机合成的 ToF 帧写成 JSONL；`--measurements` 读同一文件代替合成射线
求交。帧的曝光时间、到达顺序与消费顺序（本 tick 的 `predict` 先于曝光时间不晚于本 tick 的帧）
都不变，文件只承载 ToF。

测量范围：该模式只把传感器侧合成射线求交与噪声施加移出计时，估计器自身对地图的匹配射线仍在，
因此不能用它宣称估计器被加速。

指纹：`tof_fingerprint_fnv1a64` 只覆盖 ToF 帧，可由量测文件独立复算；`input_fingerprint_fnv1a64`
覆盖交付估计器的 IMU、高度辅助与 ToF。IMU 与高度辅助仍在本地合成，所以该指纹用于同一目标上的
前后配对，不代表两台目标输入逐位一致。

主机往返（453 帧）：两种模式的 `xy_rmse_m` 0.03692680576521179、`tof.fused_accepted` 271、
ToF 计数与 `order_violations` 0 全部一致，ToF 指纹 `df613bc18183bcbf`、输入指纹
`de64c59c27a8162a` 一致。

读取校验：头部窗口、车辆数、种子、`tof_hz`、地图面数必须与本轮一致；帧数必须等于窗口预期
（多一帧即拒绝）；`valid` 只接受 0/1；`valid=1` 的深度必须有限并落在对应传感器量程内。

## 板端运行脚本

`scripts/run_board_localization.py` 读取远端退出码，非零直接抛出；上传后逐个核对远端与本地
SHA-256 并独立记录远端哈希，下载结果后再核对两侧哈希；`--measurements` 可把量测文件一并上传
并校验哈希。

## 限制

1. 性能统计来自 x86-64 主机；板端历史记录用于数值对照，不作为本次改动的性能结论。
2. 输入指纹与板端结果只适用于同一目标的配对比较，跨目标末位可能不同。
3. 预生成量测模式不改变估计器负载，只区分脚手架成本与估计器成本。
4. 真值轨迹取自仿真回放记录，不是实机飞行数据；回放无光流与 UWB 量测。

## 复算命令

命令经 pwsh 7 启动 WSL 中的主机构建产物；`$wslArgs` 为 pwsh 局部变量，不涉及任何凭据。

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('-e','bash','-lc','cd "/mnt/d/Robomaster code/drone" && cmake --build simulation/research/build --target board_localization_replay')
& wsl.exe @wslArgs
if ($LASTEXITCODE -ne 0) { throw "build failed: $LASTEXITCODE" }
```

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('-e','bash','-lc','cd "/mnt/d/Robomaster code/drone" && python3 -m pytest simulation/research/test_board_localization_replay.py -q')
& wsl.exe @wslArgs
if ($LASTEXITCODE -ne 0) { throw "pytest failed: $LASTEXITCODE" }
```

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('-e','bash','-lc','cd "/mnt/d/Robomaster code/drone" && mkdir -p build/localization-realtime-host/recompute && ./simulation/research/build/board_localization_replay --map build/board-localization-20261024/terrain_rmuc2027.rmtmap --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl --output build/localization-realtime-host/recompute/emit.json --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --vehicles 1 --emit-measurements build/localization-realtime-host/recompute/frames.jsonl')
& wsl.exe @wslArgs
if ($LASTEXITCODE -ne 0) { throw "emit failed: $LASTEXITCODE" }
```

```powershell
$ErrorActionPreference = 'Stop'
$wslArgs = @('-e','bash','-lc','cd "/mnt/d/Robomaster code/drone" && ./simulation/research/build/board_localization_replay --map build/board-localization-20261024/terrain_rmuc2027.rmtmap --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl --output build/localization-realtime-host/recompute/consume.json --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --vehicles 1 --measurements build/localization-realtime-host/recompute/frames.jsonl')
& wsl.exe @wslArgs
if ($LASTEXITCODE -ne 0) { throw "consume failed: $LASTEXITCODE" }
```

`emit.json` 与 `consume.json` 应给出 `xy_rmse_m` 0.03692680576521179、`max_xy_error_m`
0.13725545609129491、`tof.fused_accepted` 271，以及相同的 `tof_fingerprint_fnv1a64`
`df613bc18183bcbf` 与 `input_fingerprint_fnv1a64` `de64c59c27a8162a`。

指纹用标准 FNV-1a 64（offset basis 14695981039346656037、prime 1099511628211）按帧顺序对
`i`、`vehicle`、`sensor`、`sim_time_us`、每格的 `valid` 与 `distance_m`（均小端 8 字节）
复算，与 `tof_fingerprint_fnv1a64` 比较。
