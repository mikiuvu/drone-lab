param(
  [int]$Pairs = 2,
  [string]$Root = 'D:\Robomaster code\drone\build\tof-ray-prefilter-20261024'
)
$ErrorActionPreference = 'Stop'

# 板端 solo 定位 A/B：固定输入与参数，baseline/candidate 交替 AB/BA，--paced 1，无 --trace。
# 复用 scripts/run_board_localization.py 的上传、哈希校验与结果取回。
$repo = 'D:\Robomaster code\drone'
$py = Join-Path $repo '.venv\Scripts\python.exe'
$script = Join-Path $repo 'scripts\run_board_localization.py'
$common = @(
  '--map', (Join-Path $repo 'build\board-localization-20261024\terrain_rmuc2027.rmtmap'),
  '--trajectory', (Join-Path $repo 'simulation\runtime\run_20261016_215504\truth_evaluation_only.jsonl'),
  '--measurements', (Join-Path $repo 'build\localization-realtime-host\recompute\frames.jsonl'),
  '--start', '7', '--seconds', '10', '--eval-start', '3', '--tof-hz', '15', '--vehicles', '1', '--paced', '1'
)

for ($i = 1; $i -le $Pairs; $i++) {
  $order = if ($i % 2 -eq 1) { @('baseline', 'candidate') } else { @('candidate', 'baseline') }
  foreach ($variant in $order) {
    $out = Join-Path $Root "board\solo-p$i-$variant"
    & $py $script --binary (Join-Path $Root "riscv64\build\${variant}_replay") @common --output $out
    if ($LASTEXITCODE -ne 0) { throw "solo run failed ($variant pair $i): $LASTEXITCODE" }
    Write-Output "pair $i $variant done"
  }
}

$rows = for ($i = 1; $i -le $Pairs; $i++) {
  foreach ($variant in 'baseline', 'candidate') {
    $m = Get-Content -LiteralPath (Join-Path $Root "board\solo-p$i-$variant\manifest.json") -Encoding UTF8 -Raw | ConvertFrom-Json
    $r = $m.result
    [pscustomobject]@{
      pair              = $i
      variant           = $variant
      estimator_s       = $r.loop.estimator_s
      ticks_per_second  = $r.loop.ticks_per_second
      deadline_misses   = $r.loop.deadline_misses
      over_budget_ticks = $r.loop.compute_over_budget_ticks
      tick_p95_ms       = $r.timing.tick_compute_ms.p95
      tick_p99_ms       = $r.timing.tick_compute_ms.p99
      tick_max_ms       = $r.timing.tick_compute_ms.max
      lag_p95_ms        = $r.timing.schedule_lag_ms.p95
      lag_p99_ms        = $r.timing.schedule_lag_ms.p99
      lag_max_ms        = $r.timing.schedule_lag_ms.max
      cpu_s             = $r.timing.cpu_user_plus_sys_s
      cpu_fraction      = $r.timing.cpu_fraction_of_wall
      peak_rss_kib      = $r.memory.peak_rss_kib
      temp_millic       = ($m.device_after -split "`n")[-2]
    }
  }
}
$rows | Format-Table -AutoSize | Out-String -Width 220
