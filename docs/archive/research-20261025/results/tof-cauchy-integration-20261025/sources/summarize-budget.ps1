<#
 * @file summarize-budget.ps1
 * @brief 汇总各预算副本的逐 case 结果：收敛状态、计数与重复运行的耗时最小/中位/最大。
 * @note 只读已落盘的原始 metrics 文件，不重新构建或运行。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone',
    [int]$Repeat = 5
)

$ErrorActionPreference = 'Stop'

$probe = Join-Path $Repo 'work\tof-cauchy-integration-20261025\probe'
$variants = @('counter-base-b5', 'counter-cand-b5', 'counter-cand-b8', 'counter-cand-b12')
$records = @()

foreach ($variant in $variants) {
    foreach ($run in 1..$Repeat) {
        $metricsPath = Join-Path $probe "budget-$variant-run$run-metrics.txt"
        if (-not (Test-Path -LiteralPath $metricsPath)) { throw "missing metrics: $metricsPath" }
        foreach ($line in (Get-Content -LiteralPath $metricsPath -Encoding UTF8)) {
            if (-not $line.StartsWith('case=')) { continue }
            $fields = @{}
            foreach ($match in [regex]::Matches($line, '([A-Za-z0-9_]+)=([^\s]+)')) {
                $fields[$match.Groups[1].Value] = $match.Groups[2].Value
            }
            $records += [pscustomobject]@{
                Variant    = $variant
                Case       = $fields['case']
                Run        = $run
                Accepted   = $fields['accepted']
                Reason     = $fields['reason']
                PosteriorXy = [double]$fields['posterior_xy_error']
                CandidateXy = [double]$fields['candidate_xy_error']
                FitDyaw    = [double]$fields['candidate_dyaw']
                Linearize  = [int]$fields['probe_linearize']
                CellVisits = [int]$fields['probe_cell_visits']
                Raycasts   = [int]$fields['probe_raycasts']
                LastStep   = [double]$fields['probe_last_step']
                Converged  = [int]$fields['probe_converged']
                ElapsedUs  = [double]$fields['elapsed_us']
            }
        }
    }
}

$records | Export-Csv -LiteralPath (Join-Path $probe 'budget-runs-all.csv') -NoTypeInformation -Encoding utf8

$summary = foreach ($group in ($records | Group-Object Variant, Case)) {
    $elapsed = @($group.Group | ForEach-Object { $_.ElapsedUs } | Sort-Object)
    $first = $group.Group | Select-Object -First 1
    [pscustomobject]@{
        Variant     = $first.Variant
        Case        = $first.Case
        Accepted    = $first.Accepted
        Reason      = $first.Reason
        PosteriorXy = $first.PosteriorXy
        CandidateXy = $first.CandidateXy
        FitDyaw     = $first.FitDyaw
        Linearize   = $first.Linearize
        CellVisits  = $first.CellVisits
        Raycasts    = $first.Raycasts
        LastStep    = $first.LastStep
        Converged   = $first.Converged
        UsMin       = [math]::Round($elapsed[0], 1)
        UsMedian    = [math]::Round($elapsed[[int][math]::Floor($elapsed.Count / 2)], 1)
        UsMax       = [math]::Round($elapsed[-1], 1)
    }
}

$order = @{}
for ($index = 0; $index -lt $variants.Count; ++$index) { $order[$variants[$index]] = $index }
$sorted = $summary | Sort-Object @{ Expression = { $order[$_.Variant] } }, Case
$sorted | Export-Csv -LiteralPath (Join-Path $probe 'budget-summary.csv') -NoTypeInformation -Encoding utf8
$sorted | Format-Table Variant, Case, Accepted, Linearize, Raycasts, LastStep, Converged, UsMedian, UsMin, UsMax -AutoSize | Out-String -Width 200
