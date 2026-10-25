<#
 * @file run-budget.ps1
 * @brief 同一 fixture 分别链接 5/8/12 次迭代预算的估计器副本，逐 case 记录收敛与代价。
 * @note 计时用无跟踪输出的副本，每个 binary 重复运行多次后取每 case 最小值；宿主耗时只用于
 *       相对比较，不代表板端速度。原生调用经 wsl.exe --exec 参数数组，退出码非零立即停止。
 #>
[CmdletBinding()]
param(
    [string]$Repo = 'D:\Robomaster code\drone',
    [int]$Repeat = 5
)

$ErrorActionPreference = 'Stop'

$work = Join-Path $Repo 'work\tof-cauchy-integration-20261025'
. (Join-Path $work 'wsl-capture.ps1')

$linuxWork = ConvertTo-WslPath $work
$linuxInclude = ConvertTo-WslPath (Join-Path $Repo 'simulation\companion\include')
$linuxTerrain = ConvertTo-WslPath (Join-Path $Repo 'simulation\companion\src\terrain.cpp')
$linuxMap = ConvertTo-WslPath (Join-Path $Repo 'simulation\models\terrain\rmuc_2027\terrain.sah.rmtmap')

if (-not (Test-Path -LiteralPath (Join-Path $Repo 'simulation\models\terrain\rmuc_2027\terrain.sah.rmtmap'))) {
    throw 'terrain map missing'
}

$variants = @('counter-base-b5', 'counter-cand-b5', 'counter-cand-b8', 'counter-cand-b12')
$records = @()

foreach ($variant in $variants) {
    $source = ConvertTo-WslPath (Join-Path $work "sources\$variant\estimator.cpp")
    $binary = "$linuxWork/probe/budget_$variant"
    $compileArguments = @(
        'g++', '-std=c++17', '-O1',
        '-I', $linuxInclude,
        '-I', '/usr/include/eigen3',
        "$linuxWork/probe/budget_harness.cpp",
        $source,
        $linuxTerrain,
        '-o', $binary
    )
    $compileExit = Invoke-WslCaptured -Arguments $compileArguments -StdOutPath (Join-Path $work "probe\compile-budget-$variant.stdout.log") -StdErrPath (Join-Path $work "probe\compile-budget-$variant.stderr.log")
    if ($compileExit -ne 0) {
        $tail = (Get-Content -LiteralPath (Join-Path $work "probe\compile-budget-$variant.stderr.log") -Encoding UTF8 | Select-Object -Last 20) -join "`n"
        throw "g++ ($variant) exited with code $compileExit`n$tail"
    }
    for ($run = 1; $run -le $Repeat; ++$run) {
        $prefix = "$linuxWork/probe/budget-$variant-run$run"
        $runExit = Invoke-WslCaptured -Arguments @($binary, $prefix, $linuxMap) -StdOutPath (Join-Path $work "probe\budget-$variant-run$run.stdout.log") -StdErrPath (Join-Path $work "probe\budget-$variant-run$run.stderr.log")
        if ($runExit -ne 0) { throw "budget_harness ($variant run $run) exited with code $runExit" }
        $metricsPath = Join-Path $work "probe\budget-$variant-run$run-metrics.txt"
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
                PosteriorYaw = [double]$fields['posterior_yaw']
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
    Write-Host "variant=$variant compile=ok runs=$Repeat"
}

$summary = foreach ($group in ($records | Group-Object Variant, Case)) {
    $first = $group.Group | Select-Object -First 1
    $minElapsed = ($group.Group | Measure-Object -Property ElapsedUs -Minimum).Minimum
    [pscustomobject]@{
        Variant     = $first.Variant
        Case        = $first.Case
        Accepted    = $first.Accepted
        Reason      = $first.Reason
        PosteriorXy = $first.PosteriorXy
        CandidateXy = $first.CandidateXy
        FitDyaw     = $first.FitDyaw
        PosteriorYaw = $first.PosteriorYaw
        Linearize   = $first.Linearize
        CellVisits  = $first.CellVisits
        Raycasts    = $first.Raycasts
        LastStep    = $first.LastStep
        Converged   = $first.Converged
        MinElapsedUs = $minElapsed
    }
}

$order = @('counter-base-b5', 'counter-cand-b5', 'counter-cand-b8', 'counter-cand-b12')
$summaryPath = Join-Path $work 'probe\budget-summary.tsv'
$summary | Sort-Object @{ Expression = { $order.IndexOf($_.Variant) } }, Case |
    Format-Table -AutoSize | Out-String -Width 240 | Tee-Object -FilePath $summaryPath
$summary | Sort-Object @{ Expression = { $order.IndexOf($_.Variant) } }, Case |
    Export-Csv -LiteralPath (Join-Path $work 'probe\budget-summary.csv') -NoTypeInformation -Encoding utf8
Write-Host "summary=$(Join-Path $work 'probe\budget-summary.csv')"
