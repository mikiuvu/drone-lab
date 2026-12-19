param(
  [int]$Pairs = 8,
  [string]$Root = 'D:\Robomaster code\drone\build\tof-ray-prefilter-20261024',
  [string]$Repo = 'D:\Robomaster code\drone'
)
$ErrorActionPreference = 'Stop'

# 主机无探针 A/B：固定输入与参数，baseline/candidate 交替 AB/BA 顺序，--paced 0。
# 判据为 loop.estimator_s 与 loop.wall_s（地图载入不计入），并按配对差给出均值与 t。
# 输出路径由 -Root 推导成仓库内 WSL 路径，运行前拒绝覆盖已存在的 AB 输出。

function ConvertTo-WslPath([string]$winPath) {
  $full = [System.IO.Path]::GetFullPath($winPath)
  if ($full.Length -lt 3 -or $full[1] -ne ':') { throw "路径无法转换为 WSL 形式: $full" }
  return '/mnt/' + $full.Substring(0, 1).ToLower() + $full.Substring(2).Replace('\', '/')
}

$repoLinux = ConvertTo-WslPath $Repo
$rootLinux = ConvertTo-WslPath $Root
if (-not $rootLinux.StartsWith($repoLinux + '/')) { throw "-Root 必须位于仓库内: $Root" }

$abDir = Join-Path $Root 'ab'
if (Test-Path -LiteralPath $abDir) {
  $existing = @(Get-ChildItem -LiteralPath $abDir -File -ErrorAction SilentlyContinue)
  if ($existing.Count -gt 0) { throw "AB 输出目录已有内容，拒绝覆盖: $abDir" }
}
New-Item -ItemType Directory -Force -Path $abDir | Out-Null

$common = @(
  '--map', 'build/board-localization-20261024/terrain_rmuc2027.rmtmap',
  '--trajectory', 'simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl',
  '--start', '7', '--seconds', '10', '--eval-start', '3', '--tof-hz', '15', '--seed', '2027',
  '--vehicles', '1', '--paced', '0',
  '--measurements', 'build/localization-realtime-host/recompute/frames.jsonl'
)

for ($i = 1; $i -le $Pairs; $i++) {
  $order = if ($i % 2 -eq 1) { @('baseline', 'candidate') } else { @('candidate', 'baseline') }
  foreach ($variant in $order) {
    $out = "$rootLinux/ab/${variant}_p0_$i.json"
    & wsl.exe -d Ubuntu-22.04 --cd $repoLinux --exec "$rootLinux/trace/build/${variant}_replay" @common '--output' $out
    if ($LASTEXITCODE -ne 0) { throw "ab run failed ($variant pair $i): $LASTEXITCODE" }
  }
  Write-Output "pair $i done"
}

$rows = for ($i = 1; $i -le $Pairs; $i++) {
  $b = Get-Content -LiteralPath (Join-Path $abDir "baseline_p0_$i.json") -Encoding UTF8 -Raw | ConvertFrom-Json
  $c = Get-Content -LiteralPath (Join-Path $abDir "candidate_p0_$i.json") -Encoding UTF8 -Raw | ConvertFrom-Json
  [pscustomobject]@{
    pair          = $i
    baseline_s    = $b.loop.estimator_s
    candidate_s   = $c.loop.estimator_s
    diff_s        = $c.loop.estimator_s - $b.loop.estimator_s
    baseline_wall = $b.loop.wall_s
    candidate_wall = $c.loop.wall_s
    baseline_tof_p95 = $b.timing.tof_fuse_ms.p95
    candidate_tof_p95 = $c.timing.tof_fuse_ms.p95
    baseline_tof_max = $b.timing.tof_fuse_ms.max
    candidate_tof_max = $c.timing.tof_fuse_ms.max
    over_budget = $b.loop.compute_over_budget_ticks + $c.loop.compute_over_budget_ticks
  }
}

$diffs = @($rows | Select-Object -ExpandProperty diff_s)
$meanB = ($rows | Measure-Object -Property baseline_s -Average).Average
$meanC = ($rows | Measure-Object -Property candidate_s -Average).Average
$meanD = ($diffs | Measure-Object -Average).Average
$sd = [math]::Sqrt((($diffs | ForEach-Object { ($_ - $meanD) * ($_ - $meanD) } | Measure-Object -Sum).Sum) / ([math]::Max($diffs.Count - 1, 1)))
$t = if ($sd -gt 0) { $meanD / ($sd / [math]::Sqrt($diffs.Count)) } else { 0 }

$rows | Format-Table -AutoSize | Out-String -Width 200
'--- summary ---'
[pscustomobject]@{
  pairs                = $diffs.Count
  mean_baseline_s      = $meanB
  mean_candidate_s     = $meanC
  mean_paired_diff_s   = $meanD
  paired_diff_percent  = 100 * $meanD / $meanB
  paired_diff_sd_s     = $sd
  paired_t             = $t
  total_over_budget    = ($rows | Measure-Object -Property over_budget -Sum).Sum
} | Format-List | Out-String -Width 200
