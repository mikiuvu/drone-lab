param(
  [int]$Pairs = 2,
  [string]$Root = 'D:\Robomaster code\drone\build\tof-ray-prefilter-20261024',
  [string]$Repo = 'D:\Robomaster code\drone'
)
$ErrorActionPreference = 'Stop'

# 板端 solo 定位 A/B：固定输入与参数，baseline/candidate 交替 AB/BA，--paced 1，无 --trace。
# 复用 scripts/run_board_localization.py 的上传、哈希校验与结果取回。
# 运行前拒绝覆盖已存在的 solo 输出，并要求 -Root 下已有新的板端构建。
$py = Join-Path $Repo '.venv\Scripts\python.exe'
$script = Join-Path $Repo 'scripts\run_board_localization.py'
if (-not (Test-Path -LiteralPath $py)) { throw "缺少 python: $py" }
if (-not (Test-Path -LiteralPath $script)) { throw "缺少脚本: $script" }

$common = @(
  '--map', (Join-Path $Repo 'build\board-localization-20261024\terrain_rmuc2027.rmtmap'),
  '--trajectory', (Join-Path $Repo 'simulation\runtime\run_20261016_215504\truth_evaluation_only.jsonl'),
  '--measurements', (Join-Path $Repo 'build\localization-realtime-host\recompute\frames.jsonl'),
  '--start', '7', '--seconds', '10', '--eval-start', '3', '--tof-hz', '15', '--vehicles', '1', '--paced', '1'
)

for ($i = 1; $i -le $Pairs; $i++) {
  foreach ($variant in 'baseline', 'candidate') {
    $out = Join-Path $Root "board\solo-p$i-$variant"
    if (Test-Path -LiteralPath $out) { throw "solo 输出已存在，拒绝覆盖: $out" }
    $bin = Join-Path $Root "riscv64\build\${variant}_replay"
    if (-not (Test-Path -LiteralPath $bin)) { throw "缺少板端二进制，请先在 -Root 下构建: $bin" }
  }
}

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
