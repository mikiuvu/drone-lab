<#
 * @file run.ps1
 * @brief 构建并运行 ToF 区域偏差可观测性探针，原始 stdout/stderr 按字节写盘。
 * @note 编译与运行都通过 wsl --exec 传递参数数组，不经 shell 拼接；每次原生调用后
 *       显式检查进程退出码。输出的 JSON 与 stderr 均以原始字节保存。
 *       用法：pwsh -File run.ps1 [-OutputName <名称>] [-CompareWith <参考文件>] [-SkipBuild]
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone',
    [string]$OutputName = 'bias-observability.json',
    [string]$CompareWith = '',
    [switch]$SkipBuild
)

$ErrorActionPreference = 'Stop'

function ConvertTo-WslPath {
    param([Parameter(Mandatory = $true)][string]$Path)
    $full = [System.IO.Path]::GetFullPath($Path)
    $root = [System.IO.Path]::GetPathRoot($full)
    if ($root.Length -lt 2 -or $root[1] -ne ':') { throw "unsupported path root: $root" }
    $drive = [char]::ToLowerInvariant($root[0])
    $rest = $full.Substring($root.Length).Replace('\', '/')
    return "/mnt/$drive/$rest"
}

function Invoke-WslCaptured {
    param(
        [Parameter(Mandatory = $true)][string[]]$Arguments,
        [Parameter(Mandatory = $true)][string]$StdOutPath,
        [Parameter(Mandatory = $true)][string]$StdErrPath
    )
    $psi = [System.Diagnostics.ProcessStartInfo]::new()
    $psi.FileName = 'wsl.exe'
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $true
    foreach ($argument in $Arguments) { $psi.ArgumentList.Add($argument) }
    $process = [System.Diagnostics.Process]::new()
    $process.StartInfo = $psi
    $stdout = [System.IO.File]::Create($StdOutPath)
    $stderr = [System.IO.File]::Create($StdErrPath)
    try {
        if (-not $process.Start()) { throw 'failed to start wsl.exe' }
        $stdoutCopy = $process.StandardOutput.BaseStream.CopyToAsync($stdout)
        $stderrCopy = $process.StandardError.BaseStream.CopyToAsync($stderr)
        $process.WaitForExit()
        $null = $stdoutCopy.GetAwaiter().GetResult()
        $null = $stderrCopy.GetAwaiter().GetResult()
        return $process.ExitCode
    }
    finally {
        $stdout.Dispose()
        $stderr.Dispose()
        $process.Dispose()
    }
}

$work = Join-Path $Repo 'work\tof-bias-observability-20261025'
$linuxWork = ConvertTo-WslPath $work

$inputs = @(
    (Join-Path $work 'bias_observability.cpp'),
    (Join-Path $work 'sources\estimator.cpp'),
    (Join-Path $work 'sources\terrain.cpp'),
    (Join-Path $work 'sources\include\companion\estimator.hpp'),
    (Join-Path $work 'sources\include\companion\terrain.hpp'),
    (Join-Path $work 'sources\include\companion\types.hpp')
)
foreach ($input in $inputs) {
    if (-not (Test-Path -LiteralPath $input)) { throw "missing input: $input" }
}

$outputPath = Join-Path $work $OutputName
$stderrPath = "$outputPath.stderr.log"
$recordPath = "$outputPath.run-record.txt"
$compilerVersion = ''
$buildState = 'skipped'

if (-not $SkipBuild) {
    $versionStdout = Join-Path $work 'gxx-version.stdout.txt'
    $versionStderr = Join-Path $work 'gxx-version.stderr.txt'
    $versionExit = Invoke-WslCaptured -Arguments @('--exec', 'g++', '--version') -StdOutPath $versionStdout -StdErrPath $versionStderr
    if ($versionExit -ne 0) { throw "g++ --version exited with code $versionExit" }
    $compilerVersion = (Get-Content -LiteralPath $versionStdout -Encoding UTF8 | Select-Object -First 1)

    $compileArguments = @(
        '--exec', 'g++', '-std=c++17', '-O1',
        '-I', "$linuxWork/sources/include",
        '-I', '/usr/include/eigen3',
        "$linuxWork/bias_observability.cpp",
        "$linuxWork/sources/estimator.cpp",
        "$linuxWork/sources/terrain.cpp",
        '-o', "$linuxWork/bias_observability"
    )
    $buildStdout = Join-Path $work 'build.stdout.log'
    $buildStderr = Join-Path $work 'build.stderr.log'
    $buildExit = Invoke-WslCaptured -Arguments $compileArguments -StdOutPath $buildStdout -StdErrPath $buildStderr
    if ($buildExit -ne 0) {
        $tail = (Get-Content -LiteralPath $buildStderr -Encoding UTF8 | Select-Object -Last 40) -join "`n"
        throw "g++ exited with code $buildExit`n$tail"
    }
    $buildState = 'ok'
}

$runExit = Invoke-WslCaptured -Arguments @('--exec', "$linuxWork/bias_observability") -StdOutPath $outputPath -StdErrPath $stderrPath
if ($runExit -ne 0) { throw "bias_observability exited with code $runExit" }

$bytes = [System.IO.File]::ReadAllBytes($outputPath)
$sha256 = (Get-FileHash -LiteralPath $outputPath -Algorithm SHA256).Hash.ToLowerInvariant()
$stderrBytes = (Get-Item -LiteralPath $stderrPath).Length
$null = [System.Text.Encoding]::UTF8.GetString($bytes) | ConvertFrom-Json

$compareResult = 'not_requested'
if ($CompareWith) {
    $comparePath = Join-Path $work $CompareWith
    if (-not (Test-Path -LiteralPath $comparePath)) { throw "missing compare file: $comparePath" }
    $reference = [System.IO.File]::ReadAllBytes($comparePath)
    $identical = [System.Linq.Enumerable]::SequenceEqual([byte[]]$bytes, [byte[]]$reference)
    $compareResult = if ($identical) { 'identical' } else { 'different' }
    if (-not $identical) { throw "byte mismatch against $CompareWith" }
}

$record = @(
    "compiler=$compilerVersion",
    "build=$buildState",
    "compile_command=wsl.exe --exec g++ -std=c++17 -O1 -I $linuxWork/sources/include -I /usr/include/eigen3 $linuxWork/bias_observability.cpp $linuxWork/sources/estimator.cpp $linuxWork/sources/terrain.cpp -o $linuxWork/bias_observability",
    "run_command=wsl.exe --exec $linuxWork/bias_observability",
    "output=$OutputName",
    "output_bytes=$($bytes.Length)",
    "output_sha256=$sha256",
    "stderr_bytes=$stderrBytes",
    "compare_with=$CompareWith",
    "compare_result=$compareResult"
) -join "`n"
$record | Out-File -LiteralPath $recordPath -Encoding utf8

Write-Host ("output={0} bytes={1}" -f $OutputName, $bytes.Length)
Write-Host ("sha256={0}" -f $sha256)
Write-Host ("stderr_bytes={0}" -f $stderrBytes)
Write-Host ("compare_result={0}" -f $compareResult)
Write-Host ("record={0}" -f $recordPath)
