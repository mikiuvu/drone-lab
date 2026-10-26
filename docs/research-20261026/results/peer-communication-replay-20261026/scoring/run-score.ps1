#requires -Version 7.0
[CmdletBinding()]
param(
  [string]$Root = 'D:\Robomaster code\drone',
  [Parameter(Mandatory)][string]$OffDir,
  [Parameter(Mandatory)][string]$OnDir,
  [string]$Truth = 'simulation/runtime/run_20261026_195953/truth_evaluation_only.jsonl',
  [int]$Vehicle = 3,
  [string]$OutDir = 'out',
  [double]$WindowStartS = [double]::NaN,
  [double]$WindowEndS = [double]::NaN,
  [switch]$DropUncovered
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $false

$here = Split-Path -Parent $PSCommandPath
$scorer = Join-Path $here 'score_comm_pair.py'
$outPath = if ([System.IO.Path]::IsPathRooted($OutDir)) { $OutDir } else { Join-Path $here $OutDir }
$truthPath = if ([System.IO.Path]::IsPathRooted($Truth)) { $Truth } else { Join-Path $Root $Truth }
New-Item -ItemType Directory -Force -Path $outPath | Out-Null

$steps = [System.Collections.Generic.List[object]]::new()
function Add-Step {
  param([string]$Label, [string[]]$Argv, [int]$Exit)
  $steps.Add([ordered]@{ step = $Label; argv = $Argv; exit = $Exit })
  Write-Host ("{0}: exit={1}" -f $Label, $Exit)
}

Push-Location $Root
try {
  $headText = & git -C $Root rev-parse HEAD
  $headCode = $LASTEXITCODE
  Add-Step -Label 'git-rev-parse' -Argv @('git', '-C', $Root, 'rev-parse', 'HEAD') -Exit $headCode
  if ($headCode -ne 0) { throw "git rev-parse failed rc=$headCode" }

  $pythonVersion = & python --version 2>&1
  $pythonCode = $LASTEXITCODE
  Add-Step -Label 'python-version' -Argv @('python', '--version') -Exit $pythonCode
  if ($pythonCode -ne 0) { throw "python probe failed rc=$pythonCode" }

  $arguments = @(
    $scorer, 'score',
    '--truth', $truthPath,
    '--vehicle', [string]$Vehicle,
    '--off', $OffDir,
    '--on', $OnDir,
    '--out', $outPath
  )
  if (-not [double]::IsNaN($WindowStartS)) { $arguments += @('--window-start-s', [string]$WindowStartS) }
  if (-not [double]::IsNaN($WindowEndS)) { $arguments += @('--window-end-s', [string]$WindowEndS) }
  if ($DropUncovered.IsPresent) { $arguments += '--drop-uncovered' }

  & python @arguments
  $scoreCode = $LASTEXITCODE
  Add-Step -Label 'score' -Argv (@('python') + $arguments) -Exit $scoreCode

  $receipt = [ordered]@{
    schema        = 'comm-metrics-run-receipt/v1'
    head          = $headText.Trim()
    python        = ($pythonVersion | Select-Object -First 1)
    off           = $OffDir
    on            = $OnDir
    truth         = $truthPath
    vehicle       = $Vehicle
    drop_uncovered = $DropUncovered.IsPresent
    output        = $outPath
    started_utc   = (Get-Date).ToUniversalTime().ToString('o')
    steps         = $steps
    score_exit    = $scoreCode
  }
  $receipt | ConvertTo-Json -Depth 8 |
    Set-Content -LiteralPath (Join-Path $outPath 'run-receipt.json') -Encoding utf8

  if ($scoreCode -ne 0) {
    Write-Host "score exit=$scoreCode; see $(Join-Path $outPath 'summary.json') and stderr above" -ForegroundColor Yellow
  }
  exit $scoreCode
}
finally {
  Pop-Location
}
