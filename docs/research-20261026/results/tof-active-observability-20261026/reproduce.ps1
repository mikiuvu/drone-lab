#requires -Version 7.0
<#
.SYNOPSIS
    Reproduce the horizontal ToF active-observability probe and its derived summary.
.DESCRIPTION
    Compiles sources/tof_observability_probe.cpp against the production TerrainMap, runs it on the
    published point sets, re-derives the JSON lines and the yaw-sweep summary, then compares the
    regenerated values with the published v2 artifacts. All generated files go under -OutputDir and
    the report directory is never modified. Each native command is invoked through
    wsl --exec with an argument array and its exit code is checked separately.
.PARAMETER Distro
    WSL distribution that provides g++, Eigen and python3. Default: Ubuntu-22.04.
.PARAMETER RepoRoot
    Repository root containing simulation/. Default: four directory levels above this script.
.PARAMETER OutputDir
    Directory for generated files. Default:
    <RepoRoot>/work/uwb-free-validation-20261026/observability/reproduce-<timestamp>.
.EXAMPLE
    pwsh -File docs/research-20261026/results/tof-active-observability-20261026/reproduce.ps1
#>
[CmdletBinding()]
param(
    [string]$Distro = 'Ubuntu-22.04',
    [string]$RepoRoot,
    [string]$OutputDir
)

$ErrorActionPreference = 'Stop'

$reportRoot = $PSScriptRoot
if (-not $RepoRoot) {
    $RepoRoot = (Resolve-Path -LiteralPath (Join-Path $reportRoot '..\..\..\..')).Path
}
else {
    $RepoRoot = (Resolve-Path -LiteralPath $RepoRoot).Path
}
if (-not $OutputDir) {
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
    $OutputDir = Join-Path $RepoRoot ('work\uwb-free-validation-20261026\observability\reproduce-' + $stamp)
}
$OutputDir = [System.IO.Path]::GetFullPath($OutputDir)
if ($OutputDir.Length -gt 3) { $OutputDir = $OutputDir.TrimEnd('\') }

# Keep the published evidence read-only: reject any output path inside the report directory, and
# reject a non-empty output directory so earlier results are never overwritten. An existing empty
# directory is accepted. These checks run before the first write or native call.
$reportPrefix = $reportRoot.TrimEnd('\') + '\'
if ($OutputDir -eq $reportRoot.TrimEnd('\') -or
    $OutputDir.StartsWith($reportPrefix, [System.StringComparison]::OrdinalIgnoreCase)) {
    throw "OutputDir must be outside the report directory; the report and its subdirectories are read-only. Report: $reportRoot. Got: $OutputDir"
}
if (Test-Path -LiteralPath $OutputDir) {
    if (-not (Test-Path -LiteralPath $OutputDir -PathType Container)) {
        throw "OutputDir exists and is not a directory: $OutputDir"
    }
    if (@(Get-ChildItem -LiteralPath $OutputDir -Force).Count -gt 0) {
        throw "OutputDir already exists and is not empty; pass a new path or an existing empty directory: $OutputDir"
    }
}
else {
    New-Item -ItemType Directory -Force -Path $OutputDir | Out-Null
}

function ConvertTo-WslPath {
    param([Parameter(Mandatory)][string]$Path)
    $full = [System.IO.Path]::GetFullPath($Path)
    $regexMatches = [regex]::Match($full, '^([A-Za-z]):\\(.*)$')
    if (-not $regexMatches.Success) {
        throw "Only local drive paths can be mapped into WSL: $full"
    }
    $drive = $regexMatches.Groups[1].Value.ToLowerInvariant()
    $rest = $regexMatches.Groups[2].Value.Replace('\', '/')
    return '/mnt/' + $drive + '/' + $rest
}

function Invoke-Native {
    param(
        [Parameter(Mandatory)][string]$Name,
        [Parameter(Mandatory)][string[]]$CommandLine,
        [string]$StdOut,
        [string]$StdErr
    )
    $exe = $CommandLine[0]
    $rest = @()
    if ($CommandLine.Count -gt 1) { $rest = $CommandLine[1..($CommandLine.Count - 1)] }
    if ($StdOut -and $StdErr) { & $exe @rest 1> $StdOut 2> $StdErr }
    elseif ($StdOut) { & $exe @rest 1> $StdOut }
    elseif ($StdErr) { & $exe @rest 2> $StdErr }
    else { & $exe @rest }
    $rc = $LASTEXITCODE
    if ($rc -ne 0) { throw "$Name failed with exit code $rc" }
    Write-Host ("{0} exit={1}" -f $Name, $rc)
}

function Read-NormalizedText {
    param([Parameter(Mandatory)][string]$Path)
    return ((Get-Content -LiteralPath $Path -Raw -Encoding UTF8) -replace "`r`n", "`n")
}

$probeSrc    = Join-Path $reportRoot 'sources\tof_observability_probe.cpp'
$deriveSrc   = Join-Path $reportRoot 'sources\derive-json.py'
$summarySrc  = Join-Path $reportRoot 'sources\summarize-sweep.py'
$points      = Join-Path $reportRoot 'inputs\points.csv'
$pointsTruth = Join-Path $reportRoot 'inputs\points-truthref.csv'
$terrainSrc  = Join-Path $RepoRoot 'simulation\companion\src\terrain.cpp'
$terrainInc  = Join-Path $RepoRoot 'simulation\companion\include'
$bvh         = Join-Path $RepoRoot 'simulation\models\terrain\rmuc_2027\terrain.sah.rmtmap'
$tris        = Join-Path $RepoRoot 'simulation\models\terrain\rmuc_2027\terrain_triangles.f32'

foreach ($required in @($probeSrc, $deriveSrc, $summarySrc, $points, $pointsTruth, $terrainSrc, $terrainInc, $bvh, $tris)) {
    if (-not (Test-Path -LiteralPath $required)) { throw "Missing required input: $required" }
}

$probeBin   = Join-Path $OutputDir 'tof_observability_probe'
$pointsOut  = Join-Path $OutputDir 'probe-output-v2.stdout.txt'
$pointsErr  = Join-Path $OutputDir 'probe-output-v2.stderr.txt'
$pointsJson = Join-Path $OutputDir 'probe-output-v2.jsonl'
$truthOut   = Join-Path $OutputDir 'probe-truthref-v2.stdout.txt'
$truthErr   = Join-Path $OutputDir 'probe-truthref-v2.stderr.txt'
$truthJson  = Join-Path $OutputDir 'probe-truthref-v2.jsonl'
$summaryOut = Join-Path $OutputDir 'sweep-summary-v2.json'

Write-Host "RepoRoot   = $RepoRoot"
Write-Host "ReportRoot = $reportRoot"
Write-Host "OutputDir  = $OutputDir"
Write-Host "Distro     = $Distro"

Invoke-Native -Name 'compile-probe' `
    -StdOut (Join-Path $OutputDir 'compile.stdout.txt') `
    -StdErr (Join-Path $OutputDir 'compile.stderr.txt') `
    -CommandLine @(
        'wsl.exe', '-d', $Distro, '--exec', '/usr/bin/g++', '-O2', '-std=c++17',
        '-I', (ConvertTo-WslPath $terrainInc), '-I', '/usr/include/eigen3',
        (ConvertTo-WslPath $probeSrc), (ConvertTo-WslPath $terrainSrc),
        '-o', (ConvertTo-WslPath $probeBin)
    )

Invoke-Native -Name 'probe-points' -StdOut $pointsOut -StdErr $pointsErr -CommandLine @(
    'wsl.exe', '-d', $Distro, '--exec', (ConvertTo-WslPath $probeBin),
    (ConvertTo-WslPath $bvh), (ConvertTo-WslPath $points), (ConvertTo-WslPath $tris), '--sweep'
)

Invoke-Native -Name 'probe-truthref' -StdOut $truthOut -StdErr $truthErr -CommandLine @(
    'wsl.exe', '-d', $Distro, '--exec', (ConvertTo-WslPath $probeBin),
    (ConvertTo-WslPath $bvh), (ConvertTo-WslPath $pointsTruth), (ConvertTo-WslPath $tris)
)

Invoke-Native -Name 'derive-points' `
    -StdOut (Join-Path $OutputDir 'derive-points.stdout.txt') `
    -StdErr (Join-Path $OutputDir 'derive-points.stderr.txt') `
    -CommandLine @(
        'wsl.exe', '-d', $Distro, '--exec', '/usr/bin/python3',
        (ConvertTo-WslPath $deriveSrc), (ConvertTo-WslPath $pointsOut), (ConvertTo-WslPath $pointsJson)
    )

Invoke-Native -Name 'derive-truthref' `
    -StdOut (Join-Path $OutputDir 'derive-truthref.stdout.txt') `
    -StdErr (Join-Path $OutputDir 'derive-truthref.stderr.txt') `
    -CommandLine @(
        'wsl.exe', '-d', $Distro, '--exec', '/usr/bin/python3',
        (ConvertTo-WslPath $deriveSrc), (ConvertTo-WslPath $truthOut), (ConvertTo-WslPath $truthJson)
    )

Invoke-Native -Name 'summarize-sweep' `
    -StdOut (Join-Path $OutputDir 'summarize.stdout.txt') `
    -StdErr (Join-Path $OutputDir 'summarize.stderr.txt') `
    -CommandLine @(
        'wsl.exe', '-d', $Distro, '--exec', '/usr/bin/python3',
        (ConvertTo-WslPath $summarySrc), (ConvertTo-WslPath $pointsJson), (ConvertTo-WslPath $summaryOut)
    )

# Compare the regenerated artifacts with the published v2 files (line endings ignored).
$publishedJsonl   = Join-Path $reportRoot 'raw\probe-output-v2.jsonl'
$publishedSummary = Join-Path $reportRoot 'raw\sweep-summary-v2.json'
$publishedStdout  = Join-Path $reportRoot 'raw\probe-output-v2.stdout.txt'

if ((Read-NormalizedText $pointsJson) -ne (Read-NormalizedText $publishedJsonl)) {
    throw 'regenerated probe-output jsonl differs from the published v2 artifact'
}
if ((Read-NormalizedText $summaryOut) -ne (Read-NormalizedText $publishedSummary)) {
    throw 'regenerated sweep summary differs from the published v2 artifact'
}
if ((Read-NormalizedText $pointsOut) -ne (Read-NormalizedText $publishedStdout)) {
    throw 'regenerated probe stdout differs from the published v2 artifact'
}

$summary = Get-Content -LiteralPath $summaryOut -Raw | ConvertFrom-Json
$expectedFeasible = [ordered]@{
    v0_t8_takeoff   = 6
    v0_t84_landhold = 5
    v0_t88_landhold = 3
    v3_t3_on_tray   = 12
    v3_t84_landhold = 7
    v3_t88_landhold = 12
    v0_t84_imuyaw   = 5
    v3_t84_imuyaw   = 9
    v3_t88_imuyaw   = 12
    home0_align     = 9
    home3_align     = 9
}
foreach ($label in $expectedFeasible.Keys) {
    $actual = $summary.$label.n_feasible
    if ($actual -ne $expectedFeasible[$label]) {
        throw "$label feasible count $actual != expected $($expectedFeasible[$label])"
    }
}
if ($summary.v0_t88_landhold.best.sweep_yaw_deg -ne 30) {
    throw "v0_t88_landhold best yaw $($summary.v0_t88_landhold.best.sweep_yaw_deg) != 30"
}

$rows = (Get-Content -LiteralPath $pointsJson | Measure-Object).Count
if ($rows -ne 154) { throw "probe-output jsonl has $rows rows, expected 154" }

Write-Host 'verification passed: regenerated jsonl, summary and stdout match the published v2 artifacts'
Write-Host "generated files are in $OutputDir"
