<#
 * @file run-trace.ps1
 * @brief 用带迭代跟踪的 estimator 副本编译探针，记录每次 linearize 的 step/count/rank。
 * @note 只用于诊断，不修改 production 源码；原生调用经 wsl.exe --exec 参数数组。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone'
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\tof-cauchy-integration-20261025'
. (Join-Path $work 'wsl-capture.ps1')

$linuxWork = ConvertTo-WslPath $work
$linuxInclude = ConvertTo-WslPath (Join-Path $Repo 'simulation\companion\include')
$linuxTerrain = ConvertTo-WslPath (Join-Path $Repo 'simulation\companion\src\terrain.cpp')

foreach ($name in 'instrumented-base', 'instrumented-candidate') {
    $source = ConvertTo-WslPath (Join-Path $work "sources\$name\estimator.cpp")
    $binary = "$linuxWork/probe/trace_$name"
    $compileArguments = @(
        'g++', '-std=c++17', '-O1',
        '-I', $linuxInclude,
        '-I', '/usr/include/eigen3',
        "$linuxWork/probe/trust_region_probe.cpp",
        $source,
        $linuxTerrain,
        '-o', $binary
    )
    $compileExit = Invoke-WslCaptured -Arguments $compileArguments -StdOutPath (Join-Path $work "probe\compile-trace-$name.stdout.log") -StdErrPath (Join-Path $work "probe\compile-trace-$name.stderr.log")
    if ($compileExit -ne 0) { throw "g++ ($name) exited with code $compileExit" }
    $runExit = Invoke-WslCaptured -Arguments @($binary) -StdOutPath (Join-Path $work "probe\trace-$name-report.txt") -StdErrPath (Join-Path $work "probe\trace-$name-stderr.txt")
    if ($runExit -ne 0) { throw "trace probe ($name) exited with code $runExit" }
    Write-Host "trace variant=$name build=ok run=ok"
}
