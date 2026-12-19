$ErrorActionPreference = 'Stop'
# 归因汇总：读取 tail-calls.json（单次诊断运行）并打印分布与核对项。
# 输出仅作归因，带探针的 duration_ns 不代表无探针性能。
$root = 'D:\Robomaster code\drone'
$rawPath = Join-Path $root 'work\tof-tail-20261025\raw\tail-calls.json'
$resultPath = Join-Path $root 'work\tof-tail-20261025\raw\tail-result.json'
$raw = Get-Content -LiteralPath $rawPath -Raw -Encoding UTF8 | ConvertFrom-Json
$result = Get-Content -LiteralPath $resultPath -Raw -Encoding UTF8 | ConvertFrom-Json
$calls = @($raw.calls)

$work = $calls | ForEach-Object {
  [pscustomobject]@{
    s = [int]$_.sensor; stamp = [long]$_.stamp
    fu = [int]$_.frames_used; lc = [int]$_.linearize_calls
    rc = [int]$_.raycast_calls; tri = [long]$_.tri_tests; nd = [long]$_.nodes
    acc = [int]$_.accepted; gated = [int]$_.gated; reason = $_.reason
    dur = [long]$_.duration_ns; fl = [int]$_.frames_used * [int]$_.linearize_calls
  }
}

'== 控制输出（主机，SAH map，--paced 1，file 量测）=='
'map                      : ' + $result.map.path
'map triangles            : ' + $result.map.triangles
'tof.frames               : ' + $result.tof.frames
'tof.fused_accepted       : ' + $result.tof.fused_accepted
'tof.cells / cells_valid  : ' + $result.tof.cells + ' / ' + $result.tof.cells_valid
'tof_fingerprint          : ' + $result.measurement.tof_fingerprint_fnv1a64
'input_fingerprint (host) : ' + $result.measurement.input_fingerprint_fnv1a64
'xy_rmse_m / max_xy_error : ' + $result.xy_rmse_m + ' / ' + $result.max_xy_error_m
'samples                  : ' + $result.samples
''
'== 核对（对已归档 SAH 工作量）=='
'probe records            : ' + $calls.Count
'distinct stamps          : ' + (@($work | Group-Object stamp).Count)
'global raycast_total     : ' + $raw.raycast_total
'global raycast_hit       : ' + $raw.raycast_hit
'sum per-call raycasts    : ' + ($work | Measure-Object rc -Sum).Sum
'sum per-call tri_tests   : ' + ($work | Measure-Object tri -Sum).Sum
'sum per-call nodes       : ' + ($work | Measure-Object nd -Sum).Sum
'sum linearize_calls      : ' + ($work | Measure-Object lc -Sum).Sum
'sum frames_used          : ' + ($work | Measure-Object fu -Sum).Sum
''
'== 每次 fuseTof 调用 =='
'frames_used 直方图:'
$work | Group-Object fu | Sort-Object Name | ForEach-Object { '  frames_used=' + $_.Name + ' : ' + $_.Count + ' calls, raycasts=' + (($_.Group | Measure-Object rc -Sum).Sum) }
'linearize_calls 直方图:'
$work | Group-Object lc | Sort-Object Name | ForEach-Object { '  linearize_calls=' + $_.Name + ' : ' + $_.Count + ' calls, raycasts=' + (($_.Group | Measure-Object rc -Sum).Sum) }
'frames_used x linearize_calls 交叉表:'
$work | Group-Object { "$($_.fu) x $($_.lc)" } |
  Sort-Object { [int](($_.Name -split ' x ')[0]) * 10 + [int](($_.Name -split ' x ')[1]) } |
  ForEach-Object { '  ' + $_.Name.PadRight(7) + ' -> ' + $_.Count.ToString().PadLeft(3) + ' calls, raycasts=' + ($_.Group | Measure-Object rc -Sum).Sum }
$rc = @($work | Sort-Object rc).rc
'raycasts/call: min={0} p50={1} p90={2} p99={3} max={4}' -f $rc[0],$rc[[int]($rc.Count*0.5)],$rc[[int]($rc.Count*0.9)],$rc[[int]($rc.Count*0.99)],$rc[-1]
$sumFL = ($work | Measure-Object fl -Sum).Sum
'sum(frames_used*linearize_calls) = ' + $sumFL + '; raycasts per (frame x linearize) = ' + [math]::Round(50299.0/$sumFL,3)
''
'== 结果分布 =='
$work | Group-Object reason | Sort-Object Count -Descending | ForEach-Object { '  ' + $_.Name.PadRight(52) + ' ' + $_.Count }
'accepted=' + ($work | Measure-Object acc -Sum).Sum + ' gated=' + ($work | Measure-Object gated -Sum).Sum
''
'== 每 tick（同一 stamp 的三次调用）=='
$ticks = $work | Group-Object stamp | ForEach-Object {
  [pscustomobject]@{
    stamp = [long]$_.Name; n = $_.Count
    rc = [int](($_.Group | Measure-Object rc -Sum).Sum)
    tri = [long](($_.Group | Measure-Object tri -Sum).Sum)
    dur = [long](($_.Group | Measure-Object dur -Sum).Sum)
    seq = (($_.Group | Sort-Object s | ForEach-Object { 's' + $_.s + ':fu' + $_.fu + '/lin' + $_.lc + '/rc' + $_.rc + '/' + $(if ($_.acc) { 'ACC' } elseif ($_.gated) { 'GATE' } else { 'REJ' }) }) -join ' ')
  }
}
'ticks with ToF: ' + $ticks.Count
$trc = @($ticks | Sort-Object rc).rc
'raycasts/tick: min={0} p50={1} p90={2} max={3}' -f $trc[0],$trc[[int]($trc.Count*0.5)],$trc[[int]($trc.Count*0.9)],$trc[-1]
'最重 8 个 tick:'
$ticks | Sort-Object rc -Descending | Select-Object -First 8 | ForEach-Object { '  stamp=' + $_.stamp + ' rc=' + $_.rc + ' tri=' + $_.tri + ' probe_ns=' + $_.dur + '  ' + $_.seq }
''
'== 单条射线的工作量分布 =='
'tri_tests 直方图（桶 b 表示 [2^b,2^(b+1))）:'
for ($i = 0; $i -lt $raw.tri_hist.Count; $i++) { if ($raw.tri_hist[$i] -ne 0) { '  2^{0,-2} : {1}' -f $i, $raw.tri_hist[$i] } }
'nodes 直方图:'
for ($i = 0; $i -lt $raw.nodes_hist.Count; $i++) { if ($raw.nodes_hist[$i] -ne 0) { '  2^{0,-2} : {1}' -f $i, $raw.nodes_hist[$i] } }
''
'== 归因相关（带探针 duration_ns，仅归因）=='
$meanRc = ($ticks | Measure-Object rc -Average).Average
$meanDur = ($ticks | Measure-Object dur -Average).Average
$cov = 0.0; $varRc = 0.0; $varDur = 0.0
foreach ($t in $ticks) { $dr = $t.rc - $meanRc; $dd = $t.dur - $meanDur; $cov += $dr * $dd; $varRc += $dr * $dr; $varDur += $dd * $dd }
'per-tick pearson(raycasts, probe_ns) = ' + [math]::Round($cov / [math]::Sqrt($varRc * $varDur), 4)
'反事实上界：若每次调用只扫 1 帧，raycasts 约 ' + [math]::Round(50299.0 * 453 / ($work | Measure-Object fu -Sum).Sum, 0) + '（实际 50299），即多帧批处理约 ' + [math]::Round(100 * (1 - 453.0 / ($work | Measure-Object fu -Sum).Sum), 1) + '%'
