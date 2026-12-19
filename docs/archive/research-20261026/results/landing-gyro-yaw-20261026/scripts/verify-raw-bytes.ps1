<#
 * @file verify-raw-bytes.ps1
 * @brief 对采集到 work 的 raw 运行目录与 WSL PX4 目录做完整集合与逐字节校验。
 * @note 目标树全量列 bytes+SHA-256 写 raw-file-sha256.txt；源树按 find -L 全量 sha256sum
 *       写 raw-source-sha256.txt；两侧按相对路径配对，缺项/多项/哈希不一致写 raw-verify.txt。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone'
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\landing-gyro-yaw-20261026'
$run = 'run_20261026_005735'
. (Join-Path $work 'wsl-capture.ps1')

# 目标树（本地已采集字节）与源树（WSL/本地原始位置）按同一相对前缀配对。
$trees = @(
    @{ prefix = $run; destination = (Join-Path $work $run)
       source = "/mnt/d/Robomaster code/drone/simulation/runtime/$run" },
    @{ prefix = "wsl-px4/$run"; destination = (Join-Path $work "wsl-px4\$run")
       source = "/home/devcontainers/drone-sim/runtime/$run" }
)

$destinationRows = [System.Collections.Generic.List[object]]::new()
foreach ($tree in $trees) {
    $root = $tree.destination
    if (-not (Test-Path -LiteralPath $root)) { throw "destination missing: $root" }
    foreach ($file in (Get-ChildItem -LiteralPath $root -Recurse -File -Force)) {
        $relative = $file.FullName.Substring($root.Length + 1).Replace('\', '/')
        $destinationRows.Add([pscustomobject]@{
            key = "$($tree.prefix)/$relative"
            bytes = $file.Length
            sha256 = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
        })
    }
}
$destinationRows = $destinationRows | Sort-Object -Property key
$destinationText = $destinationRows | ForEach-Object { "$($_.sha256)  bytes=$($_.bytes)  $($_.key)" }
[System.IO.File]::WriteAllLines((Join-Path $work 'raw-file-sha256.txt'), $destinationText, [System.Text.UTF8Encoding]::new($false))

# 源树逐文件哈希：find -L 跟随符号链接目录，与 copytree 解引用后的实际字节一致。
$sourceRows = [System.Collections.Generic.List[object]]::new()
foreach ($tree in $trees) {
    $stdout = Join-Path $work "raw-source-$($tree.prefix -replace '[\\/]', '-').stdout.txt"
    $stderr = Join-Path $work "raw-source-$($tree.prefix -replace '[\\/]', '-').stderr.txt"
    $exit = Invoke-WslCaptured -Arguments @('bash', '-lc',
        "cd '$($tree.source)' && find -L . -type f -print0 | sort -z | xargs -0 sha256sum | sed 's|\./||'") `
        -StdOutPath $stdout -StdErrPath $stderr
    if ($exit -ne 0) { throw "source hash listing failed for $($tree.source): exit=$exit" }
    foreach ($line in (Get-Content -LiteralPath $stdout -Encoding UTF8)) {
        if (-not $line.Trim()) { continue }
        $match = [regex]::Match($line, '^([0-9a-f]{64})\s+(.+)$')
        if (-not $match.Success) { throw "unexpected sha256sum line: $line" }
        $sourceRows.Add([pscustomobject]@{ key = "$($tree.prefix)/$($match.Groups[2].Value)"; sha256 = $match.Groups[1].Value })
    }
}
$sourceRows = $sourceRows | Sort-Object -Property key
$sourceText = $sourceRows | ForEach-Object { "$($_.sha256)  $($_.key)" }
[System.IO.File]::WriteAllLines((Join-Path $work 'raw-source-sha256.txt'), $sourceText, [System.Text.UTF8Encoding]::new($false))

$destinationMap = @{}
foreach ($row in $destinationRows) { $destinationMap[$row.key] = $row.sha256 }
$sourceMap = @{}
foreach ($row in $sourceRows) { $sourceMap[$row.key] = $row.sha256 }

$missing = @($sourceMap.Keys | Where-Object { -not $destinationMap.ContainsKey($_) } | Sort-Object)
$extra = @($destinationMap.Keys | Where-Object { -not $sourceMap.ContainsKey($_) } | Sort-Object)
$mismatched = @($sourceMap.Keys | Where-Object { $destinationMap.ContainsKey($_) -and $destinationMap[$_] -ne $sourceMap[$_] } | Sort-Object)

$report = [System.Collections.Generic.List[string]]::new()
$report.Add("destination_files=$($destinationRows.Count)")
$report.Add("source_files=$($sourceRows.Count)")
$report.Add("missing_in_destination=$($missing.Count)")
$report.Add("extra_in_destination=$($extra.Count)")
$report.Add("sha256_mismatch=$($mismatched.Count)")
foreach ($key in $missing) { $report.Add("MISSING $key") }
foreach ($key in $extra) { $report.Add("EXTRA $key") }
foreach ($key in $mismatched) { $report.Add("MISMATCH $key destination=$($destinationMap[$key]) source=$($sourceMap[$key])") }
$report.Add("result=$(if ($missing.Count -eq 0 -and $extra.Count -eq 0 -and $mismatched.Count -eq 0) { 'match' } else { 'differs' })")
[System.IO.File]::WriteAllLines((Join-Path $work 'raw-verify.txt'), $report, [System.Text.UTF8Encoding]::new($false))

$report
