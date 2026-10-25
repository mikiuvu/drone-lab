<#
 * @file run-trial.ps1
 * @brief 单次默认四机 SITL 验收：运行 bounded_trial、立即 verify_shutdown+pgrep、真值物理判定与 runtime 采集。
 * @note 原生调用经 wsl.exe --exec 参数数组；原始 stdout/stderr 落盘并记录真实退出码，trial 非零即停止。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone'
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\landing-gyro-yaw-20261026'
. (Join-Path $work 'wsl-capture.ps1')

$trial = '/mnt/d/Robomaster code/drone/simulation/tests/bounded_trial.py'
$map = '/mnt/d/Robomaster code/drone/simulation/maps/rmuc_2027.json'
$verify = '/mnt/d/Robomaster code/drone/build/rmuc2027/verify_shutdown.py'
$validate = '/mnt/d/Robomaster code/drone/simulation/tests/rmuc2027_team_validation.py'
$validationOut = '/mnt/d/Robomaster code/drone/work/landing-gyro-yaw-20261026/team-physical-validation.json'
$collect = '/mnt/d/Robomaster code/drone/work/landing-gyro-yaw-20261026/collect_run.py'

New-Item -ItemType Directory -Force -Path (Join-Path $work 'logs') | Out-Null
$exitcodes = Join-Path $work 'logs\exitcodes.txt'

function Record {
    param([string]$Name, [int]$Exit)
    "$Name exit=$Exit" | Add-Content -LiteralPath $exitcodes -Encoding utf8
    Write-Host "$Name exit=$Exit"
}

# 1. 单次 bounded_trial：默认四机、team_contact、220 sim s，同时记录 raw IMU/ATTITUDE 与 gyro yaw 输入。
$trialArgs = @('/usr/bin/env', 'DRONE_RECORD_LANDING_INPUT=1', 'DRONE_RECORD_IMU_INPUT=1',
    '/usr/bin/python3', $trial, '--map', $map, '--sim-seconds', '220', '--mission', 'team_contact')
$trialExit = Invoke-WslCaptured -Arguments $trialArgs -StdOutPath (Join-Path $work 'logs\trial.stdout.log') -StdErrPath (Join-Path $work 'logs\trial.stderr.log')
Record -Name 'bounded_trial' -Exit $trialExit

# 2. 无论 trial 是否正常结束，立即确认原生关闭并检查残留进程，保留日志。
$verifyExit = Invoke-WslCaptured -Arguments @('/usr/bin/python3', $verify) -StdOutPath (Join-Path $work 'logs\verify-shutdown.stdout.log') -StdErrPath (Join-Path $work 'logs\verify-shutdown.stderr.log')
Record -Name 'verify_shutdown' -Exit $verifyExit
$pgrepExit = Invoke-WslCaptured -Arguments @('pgrep', '-a', '-f', 'px4|gz sim|ruby|team_coordinator') -StdOutPath (Join-Path $work 'logs\pgrep.stdout.log') -StdErrPath (Join-Path $work 'logs\pgrep.stderr.log')
Record -Name 'pgrep' -Exit $pgrepExit

$runDir = $null
$runName = $null
$trialTail = Get-Content -LiteralPath (Join-Path $work 'logs\trial.stdout.log') -Encoding UTF8 | Select-Object -Last 1
if ($trialTail) { try { $runDir = ($trialTail | ConvertFrom-Json).run_dir; $runName = Split-Path -Leaf $runDir } catch { } }

# 3. 真值物理判定（XY 0.05 / Z 0.035 / truth age 0.2）；源码约定 0=通过、1=物理不通过，其它码为工具失败。
$validateExit = $null
$collectExit = $null
if ($runDir) {
    $validateExit = Invoke-WslCaptured -Arguments @('/usr/bin/python3', $validate, $runDir, '--output', $validationOut) -StdOutPath (Join-Path $work 'logs\physical-validation.stdout.log') -StdErrPath (Join-Path $work 'logs\physical-validation.stderr.log')
    Record -Name 'physical_validation' -Exit $validateExit
    # 4. 先采集 runtime 与 WSL PX4 ULog 原始字节，再判定工具失败。
    $collectExit = Invoke-WslCaptured -Arguments @('/usr/bin/python3', $collect, $runName) -StdOutPath (Join-Path $work 'logs\collect.stdout.log') -StdErrPath (Join-Path $work 'logs\collect.stderr.log')
    Record -Name 'collect' -Exit $collectExit
}

if ($trialExit -ne 0) {
    throw "bounded_trial exited with code $trialExit (verify_shutdown=$verifyExit pgrep=$pgrepExit run=$runName)"
}
if ($verifyExit -ne 0) { throw "verify_shutdown exited with code $verifyExit" }
if ($pgrepExit -ne 1) { throw "pgrep expected exit 1 (no residual), got $pgrepExit" }
if (-not $runDir) { throw 'trial stdout has no run_dir' }
if ($collectExit -ne 0) { throw "collect_run exited with code $collectExit" }
if ($validateExit -ne 0 -and $validateExit -ne 1) { throw "physical_validation tool failure exit=$validateExit" }

Write-Host "trial sequence done run=$runName validation_exit=$validateExit"
