<#
 * @file run-cases.ps1
 * @brief 用既有 9 用例 fixture 分别链接 base（HEAD + 计数器）与候选，输出逐 case 指标与输入字节。
 * @note 原生调用经 wsl.exe --exec 参数数组；stdout/stderr 原始字节落盘并检查退出码。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone'
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\tof-adaptive-scale-20261025'
. (Join-Path $work 'wsl-capture.ps1')

$linuxWork = ConvertTo-WslPath $work
$linuxInclude = ConvertTo-WslPath (Join-Path $Repo 'simulation\companion\include')
$linuxTerrain = ConvertTo-WslPath (Join-Path $Repo 'simulation\companion\src\terrain.cpp')
$linuxMap = ConvertTo-WslPath (Join-Path $Repo 'simulation\models\terrain\rmuc_2027\terrain.sah.rmtmap')

$variants = @(
    @{ Name = 'base'; Estimator = 'sources/base-instrumented/estimator.cpp' },
    @{ Name = 'candidate'; Estimator = 'sources/candidate/estimator.cpp' }
)

foreach ($variant in $variants) {
    $estimator = "$linuxWork/$($variant.Estimator)"
    $binary = "$linuxWork/adaptive_cases_$($variant.Name)"
    $compileArgs = @('g++', '-std=c++17', '-O1', '-I', $linuxInclude, '-I', '/usr/include/eigen3',
        "$linuxWork/harness/adaptive_harness.cpp", $estimator, $linuxTerrain, '-o', $binary)
    $exit = Invoke-WslCaptured -Arguments $compileArgs -StdOutPath (Join-Path $work "logs\compile-cases-$($variant.Name).stdout.log") -StdErrPath (Join-Path $work "logs\compile-cases-$($variant.Name).stderr.log")
    if ($exit -ne 0) { throw "g++ adaptive_harness ($($variant.Name)) exited with code $exit" }
    $prefix = "$linuxWork/logs/cases-$($variant.Name)"
    $runExit = Invoke-WslCaptured -Arguments @($binary, $prefix, $linuxMap) -StdOutPath (Join-Path $work "logs\cases-$($variant.Name).stdout.log") -StdErrPath (Join-Path $work "logs\cases-$($variant.Name).stderr.log")
    "$($variant.Name) cases_exit=$runExit" | Out-File -LiteralPath (Join-Path $work "logs\cases-$($variant.Name).exit.txt") -Encoding utf8
    Write-Host "$($variant.Name) cases_exit=$runExit"
    if ($runExit -ne 0) { throw "adaptive_harness ($($variant.Name)) exited with code $runExit" }
}
