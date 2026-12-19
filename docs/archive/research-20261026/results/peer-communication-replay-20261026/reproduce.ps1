#requires -Version 7.0
[CmdletBinding()]
param(
    [string]$RepoRoot = '',
    [string]$OutputDir = ''
)

$ErrorActionPreference = 'Stop'

$packageRoot = $PSScriptRoot
$python = 'python'
$steps = [System.Collections.Generic.List[object]]::new()

function Invoke-PythonStep {
    param(
        [Parameter(Mandatory)][string]$Label,
        [Parameter(Mandatory)][object[]]$Arguments,
        [int[]]$Expected = @(0)
    )
    $argv = @($Arguments | ForEach-Object { [string]$_ })
    & $python @argv
    $code = $LASTEXITCODE
    $steps.Add([ordered]@{ step = $Label; argv = (@('python') + $argv); exit = $code })
    if ($Expected -notcontains $code) {
        throw ("{0}: python {1} exited {2}; expected {3}" -f $Label, ($argv -join ' '), $code, ($Expected -join ','))
    }
    return $code
}

if ([string]::IsNullOrWhiteSpace($RepoRoot)) {
    $gitOut = & git -C $packageRoot rev-parse --show-toplevel 2>$null
    $gitCode = $LASTEXITCODE
    if ($gitCode -eq 0 -and -not [string]::IsNullOrWhiteSpace(($gitOut | Select-Object -First 1))) {
        $RepoRoot = ($gitOut | Select-Object -First 1).Trim()
    } else {
        $probe = Get-Item -LiteralPath $packageRoot
        while ($null -ne $probe -and -not (Test-Path -LiteralPath (Join-Path $probe.FullName '.git'))) {
            $probe = $probe.Parent
        }
        if ($null -eq $probe) {
            throw 'repository root not found; pass -RepoRoot'
        }
        $RepoRoot = $probe.FullName
    }
}
$RepoRoot = [System.IO.Path]::GetFullPath($RepoRoot)
$separator = [System.IO.Path]::DirectorySeparatorChar

if ([string]::IsNullOrWhiteSpace($OutputDir)) {
    $stamp = (Get-Date).ToUniversalTime().ToString('yyyyMMddTHHmmssZ')
    $suffix = [guid]::NewGuid().ToString('N').Substring(0, 8)
    $OutputDir = Join-Path $RepoRoot ('work/peer-comm-repro/' + $stamp + '-' + $suffix)
} elseif (-not [System.IO.Path]::IsPathRooted($OutputDir)) {
    $OutputDir = Join-Path $RepoRoot $OutputDir
}
$OutputDir = [System.IO.Path]::GetFullPath($OutputDir)
$packageFull = [System.IO.Path]::GetFullPath($packageRoot)
$docsRoot = Join-Path $RepoRoot 'docs'
if (Test-Path -LiteralPath $OutputDir) {
    throw ("output directory already exists: {0}" -f $OutputDir)
}
if ($OutputDir.Equals($packageFull, [System.StringComparison]::OrdinalIgnoreCase) -or
    $OutputDir.StartsWith($packageFull + $separator, [System.StringComparison]::OrdinalIgnoreCase)) {
    throw ("output directory must be outside the evidence package: {0}" -f $OutputDir)
}
if ($OutputDir.Equals($docsRoot, [System.StringComparison]::OrdinalIgnoreCase) -or
    $OutputDir.StartsWith($docsRoot + $separator, [System.StringComparison]::OrdinalIgnoreCase)) {
    throw ("output directory must not be under docs: {0}" -f $OutputDir)
}

New-Item -ItemType Directory -Path $OutputDir | Out-Null

$pythonVersion = (& $python --version 2>&1 | Select-Object -First 1)
$pythonCode = $LASTEXITCODE
$steps.Add([ordered]@{ step = 'python-version'; argv = @('python', '--version'); exit = $pythonCode })
if ($pythonCode -ne 0) {
    throw ("python --version exited {0}" -f $pythonCode)
}

$gitHead = & git -C $RepoRoot rev-parse HEAD 2>$null
$gitHeadCode = $LASTEXITCODE
$gitHeadText = if ($gitHeadCode -eq 0 -and $null -ne $gitHead) { ($gitHead | Select-Object -First 1).Trim() } else { '' }
$steps.Add([ordered]@{ step = 'git-rev-parse'; argv = @('git', '-C', $RepoRoot, 'rev-parse', 'HEAD'); exit = $gitHeadCode })

$armsDir = Join-Path $OutputDir 'arms'
New-Item -ItemType Directory -Path $armsDir | Out-Null
Copy-Item -LiteralPath (Join-Path (Join-Path $packageRoot 'arms') 'off') -Destination (Join-Path $armsDir 'off') -Recurse
Copy-Item -LiteralPath (Join-Path (Join-Path $packageRoot 'arms') 'on') -Destination (Join-Path $armsDir 'on') -Recurse

$gunzip = Join-Path (Join-Path $packageRoot 'tools') 'gunzip_deterministic.py'
$offTrace = Join-Path (Join-Path $armsDir 'off') 'state-trace.jsonl'
$onTrace = Join-Path (Join-Path $armsDir 'on') 'state-trace.jsonl'
$truthPath = Join-Path $OutputDir 'truth_evaluation_only.jsonl'
$null = Invoke-PythonStep -Label 'extract-off-trace' -Arguments @(
    $gunzip, (Join-Path (Join-Path (Join-Path $packageRoot 'traces') 'off') 'state-trace.jsonl.gz'), $offTrace,
    'b84d82c36ddd1abc720518084b6435fda4d220ae9bcd037e3574b831e39b573b')
$null = Invoke-PythonStep -Label 'extract-on-trace' -Arguments @(
    $gunzip, (Join-Path (Join-Path (Join-Path $packageRoot 'traces') 'on') 'state-trace.jsonl.gz'), $onTrace,
    '76bb9e0592388a18edf532872f0f99e801a8b21f3a44c6bb16a49e72afba62fc')
$null = Invoke-PythonStep -Label 'extract-truth' -Arguments @(
    $gunzip, (Join-Path (Join-Path $packageRoot 'inputs') 'truth_evaluation_only.jsonl.gz'), $truthPath,
    'a92e67cae5d81aa196ebb86f973be7d334fcdb8add72d6c7082ac7fe35a28c87')

$compareOut = Join-Path $OutputDir 'compare-r2.json'
$null = Invoke-PythonStep -Label 'compare-arms' -Arguments @(
    (Join-Path (Join-Path $packageRoot 'tools') 'compare_arms.py'), (Join-Path $armsDir 'off'), (Join-Path $armsDir 'on'), $compareOut)

$scorer = Join-Path (Join-Path $packageRoot 'scoring') 'score_comm_pair.py'
$primaryOut = Join-Path $OutputDir 'score-primary'
$prefixOut = Join-Path $OutputDir 'score-full-prefix'
$null = Invoke-PythonStep -Label 'score-primary' -Arguments @(
    $scorer, 'score', '--truth', $truthPath, '--vehicle', '3',
    '--off', (Join-Path $armsDir 'off'), '--on', (Join-Path $armsDir 'on'),
    '--window-start-s', '0.021', '--window-end-s', '61.053', '--out', $primaryOut)
$null = Invoke-PythonStep -Label 'score-full-prefix' -Expected @(4) -Arguments @(
    $scorer, 'score', '--truth', $truthPath, '--vehicle', '3',
    '--off', (Join-Path $armsDir 'off'), '--on', (Join-Path $armsDir 'on'),
    '--drop-uncovered', '--out', $prefixOut)

$checkJson = Join-Path $OutputDir 'reproduction-check.json'
$null = Invoke-PythonStep -Label 'check-reproduction' -Arguments @(
    (Join-Path (Join-Path $packageRoot 'tools') 'check_reproduction.py'),
    '--package', $packageRoot, '--run', $OutputDir, '--out', $checkJson)

$receipt = [ordered]@{
    schema          = 'comm-pairing-reproduction/v1'
    generated_utc   = (Get-Date).ToUniversalTime().ToString('o')
    package_root    = $packageFull
    repo_root       = $RepoRoot
    repo_revision   = $gitHeadText
    python          = $pythonVersion
    output_dir      = $OutputDir
    expected_prefix_exit = 4
    steps           = $steps
    check           = $checkJson
}
$receipt | ConvertTo-Json -Depth 6 |
    Set-Content -LiteralPath (Join-Path $OutputDir 'reproduce-receipt.json') -Encoding utf8

Write-Host ("reproduction complete: {0}" -f $OutputDir)
