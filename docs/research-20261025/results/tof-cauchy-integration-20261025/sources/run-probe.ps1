<#
 * @file run-probe.ps1
 * @brief 用同一探针分别链接 HEAD 基线 estimator.cpp 与当前工作树副本，输出两份原始报告。
 * @note 全部原生调用经 wsl.exe --exec 参数数组；退出码非零立即停止。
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

# HEAD 基线副本：直接取 blob 字节，避免管道按行重写。
$baseEstimator = Join-Path $work 'sources\base\estimator.cpp'
$exit = Invoke-NativeCaptured -FileName 'git' -Arguments @('-C', $Repo, 'show', 'HEAD:simulation/companion/src/estimator.cpp') -StdOutPath $baseEstimator -StdErrPath (Join-Path $work 'probe\git-show.stderr.log')
if ($exit -ne 0) { throw "git show exited with code $exit" }

$candidateEstimator = Join-Path $work 'sources\candidate\estimator.cpp'
$probe = Join-Path $work 'probe\trust_region_probe.cpp'

$variants = @(
    @{ Name = 'base'; Source = $baseEstimator },
    @{ Name = 'candidate'; Source = $candidateEstimator }
)

foreach ($variant in $variants) {
    $binary = "$linuxWork/probe/trust_region_probe_$($variant.Name)"
    $source = ConvertTo-WslPath $variant.Source
    $compileArguments = @(
        'g++', '-std=c++17', '-O1',
        '-I', $linuxInclude,
        '-I', '/usr/include/eigen3',
        "$linuxWork/probe/trust_region_probe.cpp",
        $source,
        $linuxTerrain,
        '-o', $binary
    )
    $compileExit = Invoke-WslCaptured -Arguments $compileArguments -StdOutPath (Join-Path $work "probe\compile-$($variant.Name).stdout.log") -StdErrPath (Join-Path $work "probe\compile-$($variant.Name).stderr.log")
    if ($compileExit -ne 0) { throw "g++ ($($variant.Name)) exited with code $compileExit" }
    $runExit = Invoke-WslCaptured -Arguments @($binary) -StdOutPath (Join-Path $work "probe\report-$($variant.Name).txt") -StdErrPath (Join-Path $work "probe\report-$($variant.Name).stderr.log")
    if ($runExit -ne 0) { throw "trust_region_probe ($($variant.Name)) exited with code $runExit" }
    Write-Host "variant=$($variant.Name) build=ok run=ok"
}
