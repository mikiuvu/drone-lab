<#
 * @file run-first.ps1
 * @brief 第一项检查：角点 0.16 m 场景报告 + 原 test_tof_bounded_recovery 既有断言，base 与候选各一 binary。
 * @note 原生调用经 wsl.exe --exec 参数数组；stdout/stderr 按原始字节落盘并记录退出码。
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
$linuxTest = ConvertTo-WslPath (Join-Path $Repo 'simulation\tests\test_tof_bounded_recovery.cpp')

$variants = @(
    @{ Name = 'base'; Estimator = 'sources/base/estimator.cpp' },
    @{ Name = 'candidate'; Estimator = 'sources/candidate/estimator.cpp' }
)

foreach ($variant in $variants) {
    $estimator = "$linuxWork/$($variant.Estimator)"
    $probeBinary = "$linuxWork/corner_probe_$($variant.Name)"
    $probeArgs = @('g++', '-std=c++17', '-O1', '-I', $linuxInclude, '-I', '/usr/include/eigen3',
        "$linuxWork/harness/corner_probe.cpp", $estimator, $linuxTerrain, '-o', $probeBinary)
    $exit = Invoke-WslCaptured -Arguments $probeArgs -StdOutPath (Join-Path $work "logs\compile-corner-$($variant.Name).stdout.log") -StdErrPath (Join-Path $work "logs\compile-corner-$($variant.Name).stderr.log")
    if ($exit -ne 0) { throw "g++ corner_probe ($($variant.Name)) exited with code $exit" }
    $exit = Invoke-WslCaptured -Arguments @($probeBinary) -StdOutPath (Join-Path $work "logs\corner-$($variant.Name).stdout.txt") -StdErrPath (Join-Path $work "logs\corner-$($variant.Name).stderr.txt")
    if ($exit -ne 0) { throw "corner_probe ($($variant.Name)) exited with code $exit" }

    $recoveryBinary = "$linuxWork/test_tof_bounded_recovery_$($variant.Name)"
    $recoveryArgs = @('g++', '-std=c++17', '-O1', '-I', $linuxInclude, '-I', '/usr/include/eigen3',
        $linuxTest, $estimator, $linuxTerrain, '-o', $recoveryBinary)
    $exit = Invoke-WslCaptured -Arguments $recoveryArgs -StdOutPath (Join-Path $work "logs\compile-recovery-$($variant.Name).stdout.log") -StdErrPath (Join-Path $work "logs\compile-recovery-$($variant.Name).stderr.log")
    if ($exit -ne 0) { throw "g++ test_tof_bounded_recovery ($($variant.Name)) exited with code $exit" }
    $runExit = Invoke-WslCaptured -Arguments @($recoveryBinary) -StdOutPath (Join-Path $work "logs\recovery-$($variant.Name).stdout.txt") -StdErrPath (Join-Path $work "logs\recovery-$($variant.Name).stderr.txt")
    "$($variant.Name) recovery_exit=$runExit" | Out-File -LiteralPath (Join-Path $work "logs\recovery-$($variant.Name).exit.txt") -Encoding utf8
    Write-Host "$($variant.Name) build=ok corner=ok recovery_exit=$runExit"
}
