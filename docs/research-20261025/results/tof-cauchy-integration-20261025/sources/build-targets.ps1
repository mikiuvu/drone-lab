<#
 * @file build-targets.ps1
 * @brief 官方 host build 目录内重建指定 target，原始 stdout/stderr 落盘并检查退出码。
 * @note 原生调用经 wsl.exe --exec 参数数组，不使用 shell 拼接。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone',
    [string]$Label = 'baseline',
    [string]$BuildDir = '/home/devcontainers/drone-sim/build-companion',
    [string[]]$Targets = @('test_companion', 'test_tof_bounded_recovery', 'drone_companion_runner')
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\tof-cauchy-integration-20261025'
. (Join-Path $work 'wsl-capture.ps1')

$arguments = @('cmake', '--build', $BuildDir, '--target') + $Targets + @('-j2')
$stdoutPath = Join-Path $work "probe\build-$Label.stdout.log"
$stderrPath = Join-Path $work "probe\build-$Label.stderr.log"
$exit = Invoke-WslCaptured -Arguments $arguments -StdOutPath $stdoutPath -StdErrPath $stderrPath
Write-Host "build $Label exit=$exit stdout_bytes=$((Get-Item -LiteralPath $stdoutPath).Length) stderr_bytes=$((Get-Item -LiteralPath $stderrPath).Length)"
if ($exit -ne 0) {
    $tail = (Get-Content -LiteralPath $stderrPath -Encoding UTF8 | Select-Object -Last 30) -join "`n"
    throw "cmake --build exited with code $exit`n$tail"
}
