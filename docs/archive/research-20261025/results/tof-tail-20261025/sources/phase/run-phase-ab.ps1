$ErrorActionPreference = 'Stop'
# 三路采集相位实验：每个种子各生成一份同步量测与一份错相量测，再各自从文件回放。
# 窗口 9.99 s 使同步与错相都得到每路 150 帧、共 450 帧；header 与调度校验按真实窗口计算。
$repo = '/mnt/d/Robomaster code/drone'
$root = "$repo/work/tof-tail-20261025/phase"
$exe = "$root/build/phase_replay"
$map = 'build/tof-bvh-sah-20261024/sah-map/terrain_rmuc2027.sah.rmtmap'
$traj = 'simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl'
$seeds = @(2027, 4099, 6151)
$modes = @(
  [pscustomobject]@{ name = 'sync';  frac = '0' },
  [pscustomobject]@{ name = 'phase'; frac = '0.3333333333333333' }
)

foreach ($seed in $seeds)
{
  foreach ($mode in $modes)
  {
    $base = @('--map', $map, '--trajectory', $traj, '--start', '7', '--seconds', '9.99',
              '--eval-start', '3', '--tof-hz', '15', '--seed', "$seed", '--vehicles', '1',
              '--paced', '0', '--tof-phase-frac', $mode.frac)
    $file = "$root/measurements/$($mode.name)-s$seed.jsonl"
    & wsl.exe -d Ubuntu-22.04 --cd $repo --exec $exe @base --emit-measurements $file --output "$root/raw/$($mode.name)-s$seed-synth.json" | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "emit failed seed=$seed mode=$($mode.name): $LASTEXITCODE" }
    & wsl.exe -d Ubuntu-22.04 --cd $repo --exec $exe @base --measurements $file --output "$root/raw/$($mode.name)-s$seed-file.json" | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "file replay failed seed=$seed mode=$($mode.name): $LASTEXITCODE" }
  }
}

# 汇总：文件模式与合成模式逐项对照，并核对帧数与输入指纹。
$rows = @()
foreach ($seed in $seeds)
{
  foreach ($mode in $modes)
  {
    foreach ($kind in @('synth', 'file'))
    {
      $result = Get-Content -LiteralPath "D:\Robomaster code\drone\work\tof-tail-20261025\phase\raw\$($mode.name)-s$seed-$kind.json" -Raw -Encoding UTF8 | ConvertFrom-Json
      $rows += [pscustomobject]@{
        mode = $mode.name; seed = $seed; kind = $kind
        frames = $result.tof.frames; accepted = $result.tof.fused_accepted
        cells = $result.tof.cells; valid = $result.tof.cells_valid
        rmse = $result.xy_rmse_m; maxerr = $result.max_xy_error_m
        validfrac = $result.xy_valid_fraction
        tof_fp = $result.measurement.tof_fingerprint_fnv1a64
        in_fp = $result.measurement.input_fingerprint_fnv1a64
        order = $result.tof.order_violations
      }
    }
  }
}
$rows | Format-Table -AutoSize | Out-String -Width 220
