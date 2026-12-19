# 复现命令

两次 run 均为 220 sim s、`team_contact`、4 机、隔离模型 `run8-horizontal-1000-equal-density`。所有命令经 pwsh 7 调用，WSL 用 `--exec` 参数数组。

## 043700（阶段计时臂）

```powershell
$ErrorActionPreference = 'Stop'
$wslArgv = @(
  '--exec', '/usr/bin/env',
  'DRONE_PROFILE_RUNTIME=1',
  'DRONE_RECORD_IMU_INPUT=1',
  'DRONE_RECORD_FLOW_INPUT=1',
  'DRONE_RECORD_TOF_INPUT=1',
  'DRONE_RECORD_HEIGHT_INPUT=1',
  'DRONE_RECORD_LANDING_INPUT=1',
  'DRONE_RECORD_IMAGE_TIMING=1',
  'DRONE_IMAGE_TIMING_PATH=/home/devcontainers/drone-sim/work/uwb-free-validation-20261026/full-mission-1000-equal-density-next/gateway-image-timing.log',
  '/usr/bin/python3', '/mnt/d/Robomaster code/drone/simulation/tests/bounded_trial.py',
  '--map', '/mnt/d/Robomaster code/drone/simulation/maps/rmuc_2027.json',
  '--sim-seconds', '220',
  '--mission', 'team_contact',
  '--model-dir', '/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/return-flow-review/imu-rate-comparison/v2/models/run8-horizontal-1000-equal-density'
)
& wsl.exe @wslArgv
if ($LASTEXITCODE -ne 0) { throw "bounded_trial rc=$LASTEXITCODE" }
```

该命令在 2026-10-27 的运行中，`DRONE_IMAGE_TIMING_PATH` 的父目录不存在，网关日志记录"无法创建图像时序日志…诊断关闭"，两次 run 都没有图像时序数据；要采集这一路需先创建父目录。

## 验收与计时分析

复现产物写到独立 work 目录，`evidence/` 下的冻结副本不再改写：

```powershell
$ErrorActionPreference = 'Stop'
$runWsl = '/mnt/d/Robomaster code/drone/simulation/runtime/run_20261027_043700'
$workWin = 'D:\Robomaster code\drone\work\uwb-free-validation-20261026\native-failsafe-review\runtime-cadence-replay'
$workWsl = '/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/native-failsafe-review/runtime-cadence-replay'
$toolsWin = 'D:\Robomaster code\drone\docs\research-20261026\results\runtime-cadence-20261027\evidence\tools'
New-Item -ItemType Directory -Force -Path $workWin | Out-Null
Copy-Item -LiteralPath (Join-Path $toolsWin 'profile-summary.py') -Destination $workWin
Copy-Item -LiteralPath (Join-Path $toolsWin 'nav-timing-census.py') -Destination $workWin
& wsl.exe --exec /usr/bin/python3 '/mnt/d/Robomaster code/drone/build/rmuc2027/verify_shutdown.py'
if ($LASTEXITCODE -ne 0) { throw "verify_shutdown rc=$LASTEXITCODE" }
& wsl.exe --exec /usr/bin/python3 '/mnt/d/Robomaster code/drone/simulation/tests/rmuc2027_team_validation.py' $runWsl --output "$workWsl/acceptance.json"
if ($LASTEXITCODE -ne 0) { throw "validator rc=$LASTEXITCODE" }
& wsl.exe --exec /usr/bin/python3 '/mnt/d/Robomaster code/drone/simulation/trial_report.py' $runWsl --output "$workWsl/trial-report.json"
if ($LASTEXITCODE -ne 0) { throw "trial_report rc=$LASTEXITCODE" }
& wsl.exe --exec /usr/bin/python3 "$workWsl/profile-summary.py" $runWsl
if ($LASTEXITCODE -ne 0) { throw "profile-summary rc=$LASTEXITCODE" }
& wsl.exe --exec /usr/bin/python3 "$workWsl/nav-timing-census.py" $runWsl
if ($LASTEXITCODE -ne 0) { throw "nav-timing-census rc=$LASTEXITCODE" }
```

`--output` 必须传 WSL 路径；传 Windows 绝对路径会在仓库根生成名字含反斜杠的文件。

`profile-summary.py` 与 `nav-timing-census.py` 默认指向 `run_20261027_043700`，也接受 run 目录作为第一个参数；两者把 JSON 写在**脚本自身目录旁**，所以复现前先复制到 work 目录再运行，不在 `evidence/tools` 下生成新文件。`nav-timing-census.py` 的直接量取自 `navigation_wall_us` / `setpoint_submit_wall_us`，`control_intention_sim_gaps_over_100ms` 字段复刻 035253 的夹逼口径。

## 035253 的间接口径

```powershell
$ErrorActionPreference = 'Stop'
$workWin = 'D:\Robomaster code\drone\work\uwb-free-validation-20261026\native-failsafe-review\runtime-cadence-replay'
$workWsl = '/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/native-failsafe-review/runtime-cadence-replay'
$toolsWin = 'D:\Robomaster code\drone\docs\research-20261026\results\runtime-cadence-20261027\evidence\tools'
New-Item -ItemType Directory -Force -Path $workWin | Out-Null
Copy-Item -LiteralPath (Join-Path $toolsWin 'nav-gap-census-035253.py') -Destination $workWin
Copy-Item -LiteralPath (Join-Path $toolsWin 'direct-timing-035253.py') -Destination $workWin
& wsl.exe --exec /usr/bin/python3 "$workWsl/nav-gap-census-035253.py"
if ($LASTEXITCODE -ne 0) { throw "nav-gap-census rc=$LASTEXITCODE" }
& wsl.exe --exec /usr/bin/python3 "$workWsl/direct-timing-035253.py" `
  '/mnt/d/Robomaster code/drone/simulation/runtime/run_20261027_035253' --vehicle 3 `
  --out "$workWsl/v3-direct-timing-035253.json"
if ($LASTEXITCODE -ne 0) { throw "direct-timing rc=$LASTEXITCODE" }
```

`nav-gap-census-035253.py` 把 `nav-gap-census.json` 写在自己目录旁，run 目录在脚本里固定为 `simulation/runtime/run_20261027_035253`；`direct-timing-035253.py` 需要显式 `--out`。两个脚本都只读 `companion_*.jsonl`，输出的墙钟量分别是 `receive_wall_us` 括界与 IMU/姿态到达间距，均非 setpoint 发送时刻。
