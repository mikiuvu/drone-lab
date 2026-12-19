$ErrorActionPreference = 'Stop'

$Stage = 'verify'
$Execute = $false
$RepoRootArg = $null
$OutputDirArg = $null
$NpuRunnerArg = $null
for ($index = 0; $index -lt $args.Count; $index++) {
    switch -CaseSensitive ($args[$index]) {
        '-Stage' {
            $index++
            if ($index -ge $args.Count) {
                throw 'missing value after -Stage'
            }
            $Stage = [string]$args[$index]
        }
        '-Execute' {
            $Execute = $true
        }
        '-RepoRoot' {
            $index++
            if ($index -ge $args.Count) {
                throw 'missing value after -RepoRoot'
            }
            $RepoRootArg = [string]$args[$index]
        }
        '-OutputDir' {
            $index++
            if ($index -ge $args.Count) {
                throw 'missing value after -OutputDir'
            }
            $OutputDirArg = [string]$args[$index]
        }
        '-NpuRunner' {
            $index++
            if ($index -ge $args.Count) {
                throw 'missing value after -NpuRunner'
            }
            $NpuRunnerArg = [string]$args[$index]
        }
        default {
            throw "unknown argument: $($args[$index])"
        }
    }
}

$WriteStages = @('algorithm-suite', 'npu-build', 'phase7-map-suite', 'host-map-trace')
if ($Stage -notin (@('verify') + $WriteStages)) {
    throw "unknown stage: $Stage"
}

# Revision under which the measurements in this report were produced.
$MeasuredRevision = 'ec058584f7c29b7df6200a6149641b539e15f2be'
$LocalizationBinarySha256 = 'db3146a0caca4e01e16426bba04f449e58696ea08c40415fe64488c31c13d0f0'
$OldMedianMapSha256 = 'fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb'
$SahMapSha256 = '97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6'
$MeasurementsSha256 = 'ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5'
$TruthSha256 = '245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa'
$ModelSha256 = 'dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88'
$TimingFrameSha256 = '62c47fe710194f8382e7e9252e27ac7c345f48163abe97fe21dec7c7a42e432f'
$AlgorithmBinarySha256 = '7504d47064aba51de2ab46beedca00f96aacb1895815374b7a3ec0cb155f1fbd'
$NpuRunnerSha256 = '849391a17808fbf88f9b72af717fdd69be0028b77bb825053861a6d6def3ead4'
$MedianTraceSha256 = '7d17b90140ec982a1d5d47055118c196150045f080aaea3443bc4927206c2c12'
$EquivalenceReceiptSha256 = 'ed2a87f36ea71bbba07b8b1d834e7dcd7edff943562d64284a7724c43281a875'

$ReportRoot = $PSScriptRoot
if ([string]::IsNullOrEmpty($ReportRoot)) {
    $ReportRoot = (Get-Location).Path
}
if ($RepoRootArg) {
    $RepoRoot = (Resolve-Path -LiteralPath $RepoRootArg).Path
}
else {
    $Derived = Join-Path $ReportRoot '..\..\..\..'
    if (-not (Test-Path -LiteralPath $Derived -PathType Container)) {
        throw "cannot derive the repository root from ${ReportRoot}; pass -RepoRoot"
    }
    $RepoRoot = (Resolve-Path -LiteralPath $Derived).Path
}
if (-not (Test-Path -LiteralPath (Join-Path $RepoRoot 'scripts\run_board_coexistence.py') -PathType Leaf)) {
    throw "repository root does not contain scripts\run_board_coexistence.py: $RepoRoot"
}

$Python = Join-Path $RepoRoot '.venv\Scripts\python.exe'
$WorkRoot = Join-Path $RepoRoot 'work'
$KnownHosts = Join-Path $RepoRoot 'downloads\nano-ram-recovery\known_hosts'
$LocalizationBinary = Join-Path $RepoRoot 'build\board-coexistence-riscv64\loc\board_localization_replay'
$OldMedianMap = Join-Path $RepoRoot 'build\board-localization-20261024\terrain_rmuc2027.rmtmap'
$SahMap = Join-Path $RepoRoot 'simulation\models\terrain\rmuc_2027\terrain.sah.rmtmap'
$Measurements = Join-Path $RepoRoot 'build\localization-realtime-host\recompute\frames.jsonl'
$Trajectory = Join-Path $RepoRoot 'simulation\runtime\run_20261016_215504\truth_evaluation_only.jsonl'
$Model = Join-Path $RepoRoot 'build\npu-handoff\tpumlir-opt-20261024\quantinput\infantry_v8n_cv181x_BF16_quantinput.cvimodel'
$TimingFrame = Join-Path $RepoRoot 'build\npu-handoff\tpumlir\armor_frame_rgb.bin'
$AlgorithmBinary = Join-Path $RepoRoot 'build\nano-algorithms\algorithm_load_test'
$AlgorithmFixtureRun = Join-Path $RepoRoot 'simulation\runtime\run_20261010_201647'
$NpuIncludeDir = Join-Path $RepoRoot 'work\uwb-free-validation-20261026\board\phase6-npu-rebuild\include'
$MapProbe = Join-Path $RepoRoot 'work\uwb-free-validation-20261026\tof-performance-review\map-only-probe'
$AlgorithmArmorFrameSha256 = '9e43dd96682fe51c502447b32440cfcd3bb22620c23e137d3e93516cb7a14072'
$AlgorithmGuideFrameSha256 = '2c435779df3e94ceebf779770c219ca26bb81023b059694336c357aeaef9dcc3'
$AlgorithmTerrainSha256 = '06a8d137e7f78831a339144f720cbb2b97404b2edbb3bb2ba1f9759a22920742'

function Invoke-NativeChecked {
    param(
        [Parameter(Mandatory)]
        [string]$FilePath,
        [string[]]$ArgumentList = @(),
        [Parameter(Mandatory)]
        [string]$LogDirectory
    )

    $base = [System.IO.Path]::GetFileNameWithoutExtension($FilePath) + '-' + (Get-Date -Format 'HHmmss-fff')
    $stdout = Join-Path $LogDirectory ($base + '.stdout.txt')
    $stderr = Join-Path $LogDirectory ($base + '.stderr.txt')
    $previousPreference = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    & $FilePath @ArgumentList 1> $stdout 2> $stderr
    $ErrorActionPreference = $previousPreference
    $ExitCode = $LASTEXITCODE
    $script:LastInvocation = [ordered]@{
        file = $FilePath
        arguments = $ArgumentList
        exit_code = $ExitCode
        stdout = $stdout
        stderr = $stderr
        finished_utc = (Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffZ')
    }
    if ($ExitCode -ne 0) {
        throw "native command failed with exit ${ExitCode}: $FilePath $($ArgumentList -join ' ')"
    }
}

function Get-ComparablePath {
    param(
        [Parameter(Mandatory)]
        [string]$Path
    )

    $full = [System.IO.Path]::GetFullPath($Path)
    return $full.TrimEnd([System.IO.Path]::DirectorySeparatorChar, [System.IO.Path]::AltDirectorySeparatorChar)
}

function Assert-SafeOutputDirectory {
    param(
        [Parameter(Mandatory)]
        [string]$Path,
        [Parameter(Mandatory)]
        [string]$Purpose
    )

    $full = Get-ComparablePath -Path $Path
    $separator = [System.IO.Path]::DirectorySeparatorChar
    $blocked = @(
        (Join-Path $RepoRoot 'docs'),
        $ReportRoot,
        (Join-Path $RepoRoot 'work\uwb-free-validation-20261026\board\phase5-ssh-auth-20261026'),
        (Join-Path $RepoRoot 'work\uwb-free-validation-20261026\board\phase6-npu-rebuild'),
        (Join-Path $RepoRoot 'work\uwb-free-validation-20261026\board\phase7-sah-map'),
        (Join-Path $MapProbe 'runs')
    )
    foreach ($entry in $blocked) {
        $blockedFull = Get-ComparablePath -Path $entry
        if ($full.Equals($blockedFull, [StringComparison]::OrdinalIgnoreCase) -or
            $full.StartsWith($blockedFull + $separator, [StringComparison]::OrdinalIgnoreCase)) {
            throw "refusing ${Purpose} output inside protected path: $full"
        }
    }
    if (-not $full.StartsWith((Get-ComparablePath -Path $WorkRoot) + $separator, [StringComparison]::OrdinalIgnoreCase)) {
        throw "refusing ${Purpose} output outside the work tree: $full"
    }
    if (Test-Path -LiteralPath $full) {
        if (-not (Test-Path -LiteralPath $full -PathType Container)) {
            throw "${Purpose} output path exists and is not a directory: $full"
        }
        $existing = @(Get-ChildItem -LiteralPath $full -Force)
        if ($existing.Count -gt 0) {
            throw "${Purpose} output directory is not empty: $full"
        }
    }
    return $full
}

function Get-StageOutputDirectory {
    param(
        [Parameter(Mandatory)]
        [string]$StageName
    )

    if ($OutputDirArg) {
        $target = $OutputDirArg
    }
    else {
        $suffix = [guid]::NewGuid().ToString('N').Substring(0, 8)
        $target = Join-Path $WorkRoot ('board-repro\' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '-' + $suffix + '\' + $StageName)
    }
    return Assert-SafeOutputDirectory -Path $target -Purpose $StageName
}

function Assert-Hash {
    param(
        [Parameter(Mandatory)]
        [string]$Path,
        [Parameter(Mandatory)]
        [string]$Expected,
        [switch]$Optional
    )

    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        if ($Optional) {
            Write-Output "missing (skipped): $Path"
            return
        }
        throw "missing file: $Path"
    }
    $Actual = (Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($Actual -ne $Expected.ToLowerInvariant()) {
        throw "SHA-256 mismatch for ${Path}: expected $Expected actual $Actual"
    }
    Write-Output "$Actual  $Path"
}

function ConvertTo-WslPath {
    param(
        [Parameter(Mandatory)]
        [string]$Path
    )

    $resolved = [System.IO.Path]::GetFullPath($Path)
    if ($resolved -notmatch '^([A-Za-z]):\\(.*)$') {
        throw "unsupported WSL path: $Path"
    }
    $drive = $Matches[1].ToLowerInvariant()
    $rest = $Matches[2].Replace('\', '/')
    return "/mnt/$drive/$rest"
}

function Get-PointerSteps {
    param(
        [Parameter(Mandatory)]
        [string]$Pointer
    )

    $steps = [System.Collections.Generic.List[object]]::new()
    $position = 0
    $length = $Pointer.Length
    while ($position -lt $length) {
        $char = $Pointer[$position]
        if ($char -eq '.') {
            $position++
            continue
        }
        if ($char -eq '[') {
            $close = $Pointer.IndexOf(']', $position)
            if ($close -lt 0) {
                throw "unterminated bracket in pointer: $Pointer"
            }
            $inner = $Pointer.Substring($position + 1, $close - $position - 1)
            if ($inner.Length -ge 2 -and $inner[0] -eq $inner[-1] -and ($inner[0] -eq '"' -or $inner[0] -eq "'")) {
                $steps.Add([pscustomobject]@{ Kind = 'key'; Value = $inner.Substring(1, $inner.Length - 2) })
            }
            else {
                $steps.Add([pscustomobject]@{ Kind = 'index'; Value = [int]$inner })
            }
            $position = $close + 1
            continue
        }
        $end = $position
        while ($end -lt $length -and $Pointer[$end] -ne '.' -and $Pointer[$end] -ne '[') {
            $end++
        }
        $steps.Add([pscustomobject]@{ Kind = 'key'; Value = $Pointer.Substring($position, $end - $position) })
        $position = $end
    }
    if ($steps.Count -eq 0) {
        throw "empty pointer: $Pointer"
    }
    return ,$steps.ToArray()
}

function Resolve-JsonPointer {
    param(
        $Node,
        [Parameter(Mandatory)]
        [string]$Pointer
    )

    foreach ($step in (Get-PointerSteps -Pointer $Pointer)) {
        if ($step.Kind -eq 'index') {
            $Node = @($Node)[$step.Value]
            continue
        }
        if ($null -eq $Node) {
            throw "pointer $Pointer traverses null at $($step.Value)"
        }
        if ($Node -is [System.Collections.IList] -and $Node -isnot [string]) {
            $Node = $Node[[int]$step.Value]
            continue
        }
        $property = $Node.PSObject.Properties[$step.Value]
        if ($null -eq $property) {
            throw "pointer $Pointer has no key $($step.Value)"
        }
        $Node = $property.Value
    }
    return $Node
}

function Get-CanonicalJson {
    param($Value)

    if ($null -eq $Value) {
        return 'null'
    }
    if ($Value -is [bool]) {
        if ($Value) { return 'true' } else { return 'false' }
    }
    if ($Value -is [datetime]) {
        return '"' + $Value.ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffffffZ', [System.Globalization.CultureInfo]::InvariantCulture) + '"'
    }
    if ($Value -is [string]) {
        return ($Value | ConvertTo-Json -Compress)
    }
    if ($Value -is [System.Collections.IList]) {
        $items = foreach ($item in $Value) { Get-CanonicalJson -Value $item }
        return '[' + ($items -join ',') + ']'
    }
    if ($Value -is [pscustomobject] -or $Value -is [System.Collections.IDictionary]) {
        $names = @($Value.PSObject.Properties.Name | Sort-Object)
        $pairs = foreach ($name in $names) {
            ($name | ConvertTo-Json -Compress) + ':' + (Get-CanonicalJson -Value $Value.PSObject.Properties[$name].Value)
        }
        return '{' + ($pairs -join ',') + '}'
    }
    return ([double]$Value).ToString('R', [System.Globalization.CultureInfo]::InvariantCulture)
}

function Assert-RemoteCredentialEnvironment {
    if ([string]::IsNullOrEmpty($env:NANO_SSH_PASSWORD)) {
        throw 'NANO_SSH_PASSWORD is not present in the existing secured environment'
    }
}

function Write-StageRecord {
    param(
        [Parameter(Mandatory)]
        [string]$Directory,
        [Parameter(Mandatory)]
        [string]$StageName
    )

    $record = [ordered]@{
        schema = 'board-repro-stage/v1'
        stage = $StageName
        recorded_utc = (Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ss.fffZ')
        measured_revision = $MeasuredRevision
        repository_head = $script:HeadRevision
        report_directory = $ReportRoot
        invocations = @($script:InvocationLog)
    }
    $path = Join-Path $Directory ($StageName + '.stage.json')
    ($record | ConvertTo-Json -Depth 8) + "`n" | Set-Content -LiteralPath $path -Encoding UTF8
    Write-Output "stage record: $path"
}

if (-not (Test-Path -LiteralPath $Python -PathType Leaf)) {
    throw "missing Python interpreter: $Python"
}

$script:HeadRevision = (& git -C $RepoRoot rev-parse HEAD).Trim()
if ($LASTEXITCODE -ne 0) {
    throw "git rev-parse failed with exit $LASTEXITCODE"
}
$script:InvocationLog = @()
$script:LastInvocation = $null

Write-Output "report directory: $ReportRoot"
Write-Output "repository root: $RepoRoot"
Write-Output "measured revision: $MeasuredRevision"
Write-Output "current HEAD: $script:HeadRevision"
$measuredKnown = & git -C $RepoRoot cat-file -e ($MeasuredRevision + '^{commit}') 2>$null
if ($LASTEXITCODE -eq 0) {
    Write-Output "measured revision present in this clone: yes"
}
else {
    Write-Output "measured revision present in this clone: no (only informational)"
}

if ($Stage -eq 'verify') {
    $manifestPath = Join-Path $ReportRoot 'manifest.json'
    if (-not (Test-Path -LiteralPath $manifestPath -PathType Leaf)) {
        throw "missing manifest: $manifestPath"
    }
    $manifest = Get-Content -LiteralPath $manifestPath -Encoding UTF8 -Raw | ConvertFrom-Json
    if ($manifest.schema -ne 'board-load-sah-npu-report-manifest/v2') {
        throw "unexpected manifest schema: $($manifest.schema)"
    }

    $listed = @{}
    $totalBytes = [long]0
    foreach ($entry in $manifest.files) {
        $path = Join-Path $ReportRoot $entry.path
        if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
            throw "missing report file: $($entry.path)"
        }
        $actualBytes = (Get-Item -LiteralPath $path).Length
        if ([long]$entry.bytes -ne $actualBytes) {
            throw "byte size mismatch for $($entry.path): manifest $($entry.bytes) actual $actualBytes"
        }
        Assert-Hash -Path $path -Expected $entry.sha256 | Out-Null
        $listed[$entry.path] = $true
        $totalBytes += $actualBytes
        if ($entry.byte_identical_to_original) {
            if (-not $entry.copied_from) {
                throw "file $($entry.path) claims byte identity without a copied_from path"
            }
            Assert-Hash -Path (Join-Path $RepoRoot $entry.copied_from) -Expected $entry.original_sha256 -Optional | Out-Null
        }
    }
    Write-Output "report files verified: $($manifest.files.Count) ($totalBytes bytes)"

    $unlisted = @(
        Get-ChildItem -LiteralPath $ReportRoot -Recurse -File |
            ForEach-Object { $_.FullName.Substring($ReportRoot.Length + 1).Replace('\', '/') } |
            Where-Object { $_ -ne 'manifest.json' -and -not $listed.ContainsKey($_) }
    )
    if ($unlisted.Count -gt 0) {
        throw "files present but not recorded in manifest: $($unlisted -join ', ')"
    }
    Write-Output 'manifest file list is complete'

    $externalChecked = 0
    $externalSkipped = 0
    foreach ($entry in $manifest.external_sources) {
        if ([string]::IsNullOrEmpty($entry.path) -or [string]::IsNullOrEmpty($entry.sha256)) {
            throw "external source entry is missing path or sha256"
        }
        $path = Join-Path $RepoRoot $entry.path
        if (Test-Path -LiteralPath $path -PathType Leaf) {
            $actual = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLowerInvariant()
            if ($actual -ne ([string]$entry.sha256).ToLowerInvariant()) {
                throw "external source SHA-256 mismatch for $($entry.path): expected $($entry.sha256) actual $actual"
            }
            $externalChecked++
        }
        else {
            $externalSkipped++
        }
    }
    Write-Output "external sources: $externalChecked present and verified, $externalSkipped absent (skipped)"

    $traceDocs = @{}
    $traceCount = 0
    foreach ($entry in $manifest.traceability.entries) {
        $relpath = [string]$entry.file
        if (-not $listed.ContainsKey($relpath)) {
            throw "trace entry references a file outside the recorded set: $relpath"
        }
        if (-not $traceDocs.ContainsKey($relpath)) {
            $traceDocs[$relpath] = Get-Content -LiteralPath (Join-Path $ReportRoot $relpath) -Encoding UTF8 -Raw | ConvertFrom-Json
        }
        $actualValue = Resolve-JsonPointer -Node $traceDocs[$relpath] -Pointer ([string]$entry.pointer)
        $expectedJson = Get-CanonicalJson -Value $entry.value
        $actualJson = Get-CanonicalJson -Value $actualValue
        if ($expectedJson -ne $actualJson) {
            throw "trace value mismatch for $($entry.table)/$($entry.row)/$($entry.metric): expected $expectedJson actual $actualJson"
        }
        $traceCount++
    }
    Write-Output "traceability entries verified: $traceCount"

    $summaryPath = Join-Path $ReportRoot 'summary.json'
    $summary = Get-Content -LiteralPath $summaryPath -Encoding UTF8 -Raw | ConvertFrom-Json
    $summaryChecks = [ordered]@{
        'summary schema' = @($summary.schema, 'board-load-sah-npu-research/v1')
        'summary measured revision' = @($summary.source_revision, $MeasuredRevision)
        'localization binary' = @($summary.map_causality.fixed_inputs.localization_binary_sha256, $LocalizationBinarySha256)
        'SAH map (phase7)' = @($summary.map_causality.coexistence_sah_phase7.map_sha256, $SahMapSha256)
        'old median map (phase6)' = @($summary.map_causality.coexistence_old_map_phase6.map_sha256, $OldMedianMapSha256)
        'NPU helper' = @($summary.map_causality.fixed_inputs.npu_helper_sha256, $NpuRunnerSha256)
        'host equivalence receipt' = @($summary.host_map_equivalence.receipt_sha256, $EquivalenceReceiptSha256)
        'median trace' = @($summary.host_map_equivalence.median_trace_sha256, $MedianTraceSha256)
        'SAH trace' = @($summary.host_map_equivalence.sah_trace_sha256, $MedianTraceSha256)
    }
    foreach ($name in $summaryChecks.Keys) {
        $pair = $summaryChecks[$name]
        if ([string]$pair[0] -ne [string]$pair[1]) {
            throw "summary mismatch for ${name}: expected $($pair[1]) actual $($pair[0])"
        }
    }
    Write-Output "summary invariants verified: $($summaryChecks.Count)"

    $inputs = [ordered]@{
        (Join-Path $RepoRoot 'build\board-coexistence-riscv64\loc\board_localization_replay') = $LocalizationBinarySha256
        (Join-Path $RepoRoot 'build\board-localization-20261024\terrain_rmuc2027.rmtmap') = $OldMedianMapSha256
        (Join-Path $RepoRoot 'simulation\models\terrain\rmuc_2027\terrain.sah.rmtmap') = $SahMapSha256
        (Join-Path $RepoRoot 'build\localization-realtime-host\recompute\frames.jsonl') = $MeasurementsSha256
        (Join-Path $RepoRoot 'simulation\runtime\run_20261016_215504\truth_evaluation_only.jsonl') = $TruthSha256
        (Join-Path $RepoRoot 'build\npu-handoff\tpumlir-opt-20261024\quantinput\infantry_v8n_cv181x_BF16_quantinput.cvimodel') = $ModelSha256
        (Join-Path $RepoRoot 'build\npu-handoff\tpumlir\armor_frame_rgb.bin') = $TimingFrameSha256
        (Join-Path $RepoRoot 'build\nano-algorithms\algorithm_load_test') = $AlgorithmBinarySha256
        (Join-Path $RepoRoot 'work\uwb-free-validation-20261026\board\phase6-npu-rebuild\npu_forward_runner') = $NpuRunnerSha256
    }
    foreach ($path in $inputs.Keys) {
        Assert-Hash -Path $path -Expected $inputs[$path] -Optional
    }
    Write-Output 'verify stage completed'
    return
}

if (-not $Execute) {
    $planned = Get-StageOutputDirectory -StageName $Stage
    Write-Output "planned output directory (not created): $planned"
    throw "stage $Stage requires -Execute"
}

$OutputDir = Get-StageOutputDirectory -StageName $Stage
if (-not (Test-Path -LiteralPath $OutputDir)) {
    New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null
}

switch ($Stage) {
    'algorithm-suite' {
        Assert-RemoteCredentialEnvironment
        Assert-Hash -Path $AlgorithmBinary -Expected $AlgorithmBinarySha256
        Assert-Hash -Path (Join-Path $RepoRoot 'simulation\runtime\benchmark-armor.ppm') -Expected $AlgorithmArmorFrameSha256
        Assert-Hash -Path (Join-Path $AlgorithmFixtureRun 'camera\camera_0.ppm') -Expected $AlgorithmGuideFrameSha256
        Assert-Hash -Path (Join-Path $AlgorithmFixtureRun 'original_base\terrain_fixed.f32') -Expected $AlgorithmTerrainSha256
        if (-not (Test-Path -LiteralPath $KnownHosts -PathType Leaf)) {
            throw "missing known_hosts file: $KnownHosts"
        }
        Invoke-NativeChecked -LogDirectory $OutputDir -FilePath $Python -ArgumentList @(
            '-X', 'utf8',
            (Join-Path $RepoRoot 'scripts\run_nano_algorithm_load.py'),
            '--host', '10.132.85.1',
            '--binary', $AlgorithmBinary,
            '--run', $AlgorithmFixtureRun,
            '--known-hosts', $KnownHosts,
            '--output', $OutputDir
        )
        $script:InvocationLog += $script:LastInvocation
    }
    'npu-build' {
        if (-not (Test-Path -LiteralPath $NpuIncludeDir -PathType Container)) {
            throw "missing SDK include directory: $NpuIncludeDir"
        }
        Invoke-NativeChecked -LogDirectory $OutputDir -FilePath $Python -ArgumentList @(
            '-X', 'utf8',
            (Join-Path $RepoRoot 'scripts\build_npu_runner.py'),
            '--output-dir', $OutputDir,
            '--include-dir', $NpuIncludeDir
        )
        $script:InvocationLog += $script:LastInvocation
        $runner = Join-Path $OutputDir 'npu_forward_runner'
        if (-not (Test-Path -LiteralPath $runner -PathType Leaf)) {
            throw "build did not produce a runner: $runner"
        }
        $runnerSha = (Get-FileHash -LiteralPath $runner -Algorithm SHA256).Hash.ToLowerInvariant()
        Write-Output "runner: $runner"
        Write-Output "runner SHA-256: $runnerSha"
        if ($runnerSha -eq $NpuRunnerSha256) {
            Write-Output "runner matches the published helper $NpuRunnerSha256"
        }
        else {
            Write-Output "runner differs from the published helper $NpuRunnerSha256; pass it with -NpuRunner"
        }
    }
    'phase7-map-suite' {
        Assert-RemoteCredentialEnvironment
        if (-not (Test-Path -LiteralPath $KnownHosts -PathType Leaf)) {
            throw "missing known_hosts file: $KnownHosts"
        }
        if (-not $NpuRunnerArg) {
            throw 'stage phase7-map-suite requires -NpuRunner with the runner produced by the npu-build stage'
        }
        $npuRunner = (Resolve-Path -LiteralPath $NpuRunnerArg).Path
        if (-not (Test-Path -LiteralPath $npuRunner -PathType Leaf)) {
            throw "missing NPU runner: $npuRunner"
        }
        Write-Output ('NPU runner SHA-256: ' + (Get-FileHash -LiteralPath $npuRunner -Algorithm SHA256).Hash.ToLowerInvariant())
        Assert-Hash -Path $LocalizationBinary -Expected $LocalizationBinarySha256
        Assert-Hash -Path $SahMap -Expected $SahMapSha256
        Assert-Hash -Path $Measurements -Expected $MeasurementsSha256
        Assert-Hash -Path $Trajectory -Expected $TruthSha256
        Assert-Hash -Path $Model -Expected $ModelSha256
        Assert-Hash -Path $TimingFrame -Expected $TimingFrameSha256
        $coexistenceOutput = Join-Path $OutputDir 'coexistence-sah'
        Assert-SafeOutputDirectory -Path $coexistenceOutput -Purpose 'coexistence' | Out-Null
        Invoke-NativeChecked -LogDirectory $OutputDir -FilePath $Python -ArgumentList @(
            '-X', 'utf8',
            (Join-Path $RepoRoot 'scripts\run_board_coexistence.py'),
            '--host', '10.132.85.1',
            '--known-hosts', $KnownHosts,
            '--localization-binary', $LocalizationBinary,
            '--npu-runner', $npuRunner,
            '--map', $SahMap,
            '--trajectory', $Trajectory,
            '--measurements', $Measurements,
            '--model', $Model,
            '--timing-frame', $TimingFrame,
            '--output', $coexistenceOutput,
            '--image-width', '640',
            '--image-height', '480',
            '--my-color', '2',
            '--input-write', 'direct',
            '--iters', '40',
            '--warmup', '5',
            '--start', '7',
            '--seconds', '10',
            '--eval-start', '3',
            '--tof-hz', '15',
            '--seed', '2027',
            '--vehicles', '1',
            '--paced', '1',
            '--sample-interval', '0.5',
            '--ready-timeout', '90',
            '--co-timeout', '240'
        )
        $script:InvocationLog += $script:LastInvocation
    }
    'host-map-trace' {
        $traceBinary = Join-Path $MapProbe 'build\board_localization_replay_trace'
        if (-not (Test-Path -LiteralPath $traceBinary -PathType Leaf)) {
            throw "missing host trace binary: $traceBinary"
        }
        Assert-Hash -Path $OldMedianMap -Expected $OldMedianMapSha256
        Assert-Hash -Path $SahMap -Expected $SahMapSha256
        Assert-Hash -Path $Measurements -Expected $MeasurementsSha256
        Assert-Hash -Path $Trajectory -Expected $TruthSha256
        $traceExe = ConvertTo-WslPath -Path $traceBinary
        $medianOutput = ConvertTo-WslPath -Path (Join-Path $OutputDir 'median.json')
        $medianTrace = ConvertTo-WslPath -Path (Join-Path $OutputDir 'median.trace.jsonl')
        $sahOutput = ConvertTo-WslPath -Path (Join-Path $OutputDir 'sah.json')
        $sahTrace = ConvertTo-WslPath -Path (Join-Path $OutputDir 'sah.trace.jsonl')
        $trajectoryWsl = ConvertTo-WslPath -Path $Trajectory
        $measurementsWsl = ConvertTo-WslPath -Path $Measurements
        $common = @(
            '--trajectory', $trajectoryWsl,
            '--measurements', $measurementsWsl,
            '--start', '7',
            '--seconds', '10',
            '--eval-start', '3',
            '--tof-hz', '15',
            '--seed', '2027',
            '--vehicles', '1',
            '--paced', '0'
        )
        Invoke-NativeChecked -LogDirectory $OutputDir -FilePath 'wsl.exe' -ArgumentList (
            @('--exec', $traceExe, '--map', (ConvertTo-WslPath -Path $OldMedianMap)) + $common + @(
                '--output', $medianOutput,
                '--trace-samples', $medianTrace
            )
        )
        $script:InvocationLog += $script:LastInvocation
        Invoke-NativeChecked -LogDirectory $OutputDir -FilePath 'wsl.exe' -ArgumentList (
            @('--exec', $traceExe, '--map', (ConvertTo-WslPath -Path $SahMap)) + $common + @(
                '--output', $sahOutput,
                '--trace-samples', $sahTrace
            )
        )
        $script:InvocationLog += $script:LastInvocation
        Invoke-NativeChecked -LogDirectory $OutputDir -FilePath $Python -ArgumentList @(
            '-X', 'utf8',
            (Join-Path $MapProbe 'compare_trace.py'),
            (Join-Path $OutputDir 'median.trace.jsonl'),
            (Join-Path $OutputDir 'sah.trace.jsonl')
        )
        $script:InvocationLog += $script:LastInvocation
        Invoke-NativeChecked -LogDirectory $OutputDir -FilePath 'wsl.exe' -ArgumentList @(
            '--exec', 'cmp', '-s', $medianTrace, $sahTrace
        )
        $script:InvocationLog += $script:LastInvocation
    }
}

Write-StageRecord -Directory $OutputDir -StageName $Stage
Write-Output "output directory: $OutputDir"
