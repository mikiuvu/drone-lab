<#
 * @file run-targets.ps1
 * @brief 直接运行 host build 的两个测试 target，按原始字节保存 stdout/stderr 并记录真实退出码。
 * @note 不做 shell 拼接；非零退出码记录后按参数决定是否中止。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone',
    [string]$Label = 'candidate',
    [string]$BuildDir = '/home/devcontainers/drone-sim/build-companion',
    [switch]$AllowFailure
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\tof-cauchy-integration-20261025'
. (Join-Path $work 'wsl-capture.ps1')

$records = @()
foreach ($target in 'test_companion', 'test_tof_bounded_recovery') {
    $stdoutPath = Join-Path $work "probe\target-$Label-$target.stdout.log"
    $stderrPath = Join-Path $work "probe\target-$Label-$target.stderr.log"
    $exit = Invoke-WslCaptured -Arguments @("$BuildDir/$target") -StdOutPath $stdoutPath -StdErrPath $stderrPath
    $records += "$target exit=$exit stdout_bytes=$((Get-Item -LiteralPath $stdoutPath).Length) stderr_bytes=$((Get-Item -LiteralPath $stderrPath).Length)"
    Write-Host "$Label $target exit=$exit"
    if ($exit -ne 0 -and -not $AllowFailure) { throw "$target exited with code $exit" }
}
$records | Out-File -LiteralPath (Join-Path $work "probe\target-$Label-exitcodes.txt") -Encoding utf8
