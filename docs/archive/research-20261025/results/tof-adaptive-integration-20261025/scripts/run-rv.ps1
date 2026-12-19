<#
 * @file run-rv.ps1
 * @brief 官方 RV build：重建核心库 companion_core 与 drone_companion_runner，原始输出落盘并检查退出码。
 * @note 原生调用经 wsl.exe --exec 参数数组，不使用 shell 拼接。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone',
    [string]$Prefix = 'rv'
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\tof-adaptive-integration-20261025'
. (Join-Path $work 'wsl-capture.ps1')

$rvBuild = '/home/devcontainers/drone-sim/build-companion-rv'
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

Invoke-Step -Name 'build-core-runner' -Arguments @('cmake', '--build', $rvBuild, '--target', 'companion_core', 'drone_companion_runner', '-j2')

Write-Host 'rv sequence ok'
