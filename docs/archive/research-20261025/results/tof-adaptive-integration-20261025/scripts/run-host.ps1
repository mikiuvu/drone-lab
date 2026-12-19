<#
 * @file run-host.ps1
 * @brief 官方 host build：定向重建 3 个 target、运行 2 个测试 target、全量重建并跑完整 ctest。
 * @note 原生调用经 wsl.exe --exec 参数数组；原始 stdout/stderr 落盘并检查真实退出码，任一步非零即停止。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone',
    [string]$Prefix = 'host'
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\tof-adaptive-integration-20261025'
. (Join-Path $work 'wsl-capture.ps1')

$hostBuild = '/home/devcontainers/drone-sim/build-companion'
$exitcodes = Join-Path $work "logs\$Prefix-exitcodes.txt"

function Invoke-Step {
    param([string]$Name, [string[]]$Arguments)
    $stdoutPath = Join-Path $work "logs\$Prefix-$Name.stdout.log"
    $stderrPath = Join-Path $work "logs\$Prefix-$Name.stderr.log"
    $exit = Invoke-WslCaptured -Arguments $Arguments -StdOutPath $stdoutPath -StdErrPath $stderrPath
    "$Name exit=$exit" | Add-Content -LiteralPath $exitcodes -Encoding utf8
    Write-Host "$Name exit=$exit"
    if ($exit -ne 0) {
        $tail = (Get-Content -LiteralPath $stderrPath -Encoding UTF8 | Select-Object -Last 40) -join "`n"
        throw "$Name exited with code $exit`n$tail"
    }
}

Invoke-Step -Name 'build-targets' -Arguments @('cmake', '--build', $hostBuild, '--target', 'test_companion', 'test_tof_bounded_recovery', 'drone_companion_runner', '-j2')
Invoke-Step -Name 'target-test_companion' -Arguments @("$hostBuild/test_companion")
Invoke-Step -Name 'target-test_tof_bounded_recovery' -Arguments @("$hostBuild/test_tof_bounded_recovery")
Invoke-Step -Name 'build-all' -Arguments @('cmake', '--build', $hostBuild, '-j2')
Invoke-Step -Name 'ctest' -Arguments @('ctest', '--test-dir', $hostBuild, '--output-on-failure')

Write-Host 'host sequence ok'
