<#
 * @file build-and-run.ps1
 * @brief 在 WSL 内用 g++ 编译并运行 standalone 测试，原始 stdout/stderr 落盘到 raw。
 * @note 复用 wsl-capture.ps1 的参数数组启动与原始字节捕获，不使用 shell 拼接或管道。
 #>
$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'wsl-capture.ps1')

$taskRoot = $PSScriptRoot
$rawDir = Join-Path $taskRoot 'raw'
New-Item -ItemType Directory -Force -Path $rawDir | Out-Null

$wslTask = ConvertTo-WslPath -Path $taskRoot
$binPath = "$wslTask/gyro_yaw_increment_test"

$compileArgs = @(
    'g++', '-O1', '-UNDEBUG', '-std=c++17', '-Wall', '-Wextra',
    '-I/usr/include/eigen3', "-I$wslTask",
    "$wslTask/gyro_yaw_increment_test.cpp", '-o', $binPath
)
$compileCode = Invoke-WslCaptured -Arguments $compileArgs `
    -StdOutPath (Join-Path $rawDir 'compile.stdout.txt') `
    -StdErrPath (Join-Path $rawDir 'compile.stderr.txt')
Write-Output "compile_exit=$compileCode"
if ($compileCode -ne 0) { throw "compile failed with exit $compileCode" }

$runCode = Invoke-WslCaptured -Arguments @($binPath) `
    -StdOutPath (Join-Path $rawDir 'run.stdout.txt') `
    -StdErrPath (Join-Path $rawDir 'run.stderr.txt')
Write-Output "run_exit=$runCode"

Get-Content -LiteralPath (Join-Path $rawDir 'run.stdout.txt') -Encoding UTF8
$runErr = Get-Content -LiteralPath (Join-Path $rawDir 'run.stderr.txt') -Raw -Encoding UTF8
if ($runErr.Trim().Length -gt 0) { Write-Output "run.stderr:`n$runErr" }

if ($runCode -ne 0) { throw "tests failed with exit $runCode" }
