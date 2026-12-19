[CmdletBinding()]
param(
    [ValidateSet('Validate', 'All')]
    [string]$Mode = 'Validate',
    [string]$OutputRoot,
    [string]$VideoPath,
    [string]$OnnxPath,
    [string]$QuantizeTablePath,
    [string]$Distro = 'Ubuntu-22.04',
    [string]$TpumlirVenv = '/home/devcontainers/tpumlir-venv'
)

$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)

if ($PSVersionTable.PSVersion.Major -lt 7) {
    throw 'PowerShell 7 or later is required'
}

$repoRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..\..')).Path
$pythonExe = "$TpumlirVenv/bin/python"
$modelTransformExe = "$TpumlirVenv/bin/model_transform"
$runCalibrationExe = "$TpumlirVenv/bin/run_calibration"
$modelDeployExe = "$TpumlirVenv/bin/model_deploy"
$modelToolExe = "$TpumlirVenv/bin/model_tool"

$video = if ([string]::IsNullOrWhiteSpace($VideoPath)) {
    Join-Path $repoRoot 'build\downloads\npu-models\armor_plates.mp4'
} else {
    $VideoPath
}
$onnx = if ([string]::IsNullOrWhiteSpace($OnnxPath)) {
    Join-Path $repoRoot 'build\downloads\npu-models\Infantry-v8n-fp16-20260726-D1.8w-B16.onnx'
} else {
    $OnnxPath
}
$datasetScript = Join-Path $repoRoot 'scripts\npu_armor_datasets.py'
$datasetTest = Join-Path $repoRoot 'tests\test_npu_armor_datasets.py'
$quantizeTable = if ([string]::IsNullOrWhiteSpace($QuantizeTablePath)) {
    (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot 'config\int8_bf16io_qtable.txt')).Path
} else {
    (Resolve-Path -LiteralPath $QuantizeTablePath).Path
}

function Get-Sha256([string]$Path) {
    return (Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash.ToLowerInvariant()
}

function Assert-Sha256([string]$Path, [string]$Expected) {
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        throw "missing file: $Path"
    }
    $observed = Get-Sha256 $Path
    if ($observed -ne $Expected) {
        throw "SHA-256 mismatch: $Path expected=$Expected observed=$observed"
    }
}

function ConvertTo-WslPath([string]$Path) {
    $full = [IO.Path]::GetFullPath($Path)
    if ($full -notmatch '^([A-Za-z]):\\(.*)$') {
        throw "only Windows drive paths are supported: $full"
    }
    $drive = $Matches[1].ToLowerInvariant()
    $rest = $Matches[2].Replace('\', '/')
    return "/mnt/$drive/$rest"
}

function Test-WslExecutable([string]$Path) {
    & wsl.exe -d $Distro --exec test -x $Path
    $code = $LASTEXITCODE
    if ($code -ne 0) {
        throw "required WSL executable is unavailable: $Path"
    }
}

function Invoke-WslProcess {
    param(
        [Parameter(Mandatory)]
        [string]$WorkingDirectory,
        [Parameter(Mandatory)]
        [string[]]$Command,
        [Parameter(Mandatory)]
        [string]$LogPath
    )

    $wslArguments = @('-d', $Distro, '--cd', $WorkingDirectory, '--exec') + $Command
    $startInfo = [System.Diagnostics.ProcessStartInfo]::new()
    $startInfo.FileName = 'wsl.exe'
    $startInfo.UseShellExecute = $false
    $startInfo.RedirectStandardOutput = $true
    $startInfo.RedirectStandardError = $true
    $startInfo.CreateNoWindow = $true
    foreach ($argument in $wslArguments) {
        [void]$startInfo.ArgumentList.Add($argument)
    }

    $process = [System.Diagnostics.Process]::new()
    $process.StartInfo = $startInfo
    if (-not $process.Start()) {
        throw 'wsl.exe failed to start'
    }
    $stdoutTask = $process.StandardOutput.ReadToEndAsync()
    $stderrTask = $process.StandardError.ReadToEndAsync()
    $process.WaitForExit()
    $stdout = $stdoutTask.GetAwaiter().GetResult()
    $stderr = $stderrTask.GetAwaiter().GetResult()
    $combined = $stdout
    if ($stderr.Length -gt 0) {
        if ($combined.Length -gt 0 -and -not $combined.EndsWith("`n")) {
            $combined += "`n"
        }
        $combined += "===== STDERR =====`n" + $stderr
    }
    [IO.File]::WriteAllText($LogPath, $combined, [Text.UTF8Encoding]::new($false))
    [Console]::Write($stdout)
    if ($process.ExitCode -ne 0) {
        throw "command failed ($($process.ExitCode)): $($Command -join ' '); log=$LogPath"
    }
    return [ordered]@{
        argv = @('wsl.exe') + $wslArguments
        working_directory = $WorkingDirectory
        exit_code = $process.ExitCode
        log = $LogPath
        log_sha256 = Get-Sha256 $LogPath
    }
}

function Get-QuantizationTableCanonicalHash([string]$Path) {
    $text = [IO.File]::ReadAllText($Path, [Text.UTF8Encoding]::new($false))
    $lines = @(
        $text -split "`r?`n" |
            Where-Object { $_ -notmatch '^#\s+genetated time:' }
    )
    $canonical = (($lines -join "`n").TrimEnd("`n") + "`n")
    $bytes = [Text.UTF8Encoding]::new($false).GetBytes($canonical)
    return [Convert]::ToHexString(
        [Security.Cryptography.SHA256]::HashData($bytes)
    ).ToLowerInvariant()
}

foreach ($path in @($video, $onnx, $datasetScript, $datasetTest, $quantizeTable)) {
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
        throw "missing required file: $path"
    }
}

Assert-Sha256 $video 'a1e2f8ba8aeed2843bd5e6b6aa6f75aab7089eb061dc8baf0eee2c904c4e8c1d'
Assert-Sha256 $onnx '8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e'
Assert-Sha256 $datasetScript '2b8f99707dc92b969cf377e727bbb312b7168211c881644133fb9682a4bbbe66'
Assert-Sha256 $datasetTest 'e983d4f3599590716d4b51cab23fbee37ec7092ebacd2fe06734ca7fe648ab73'
Assert-Sha256 $quantizeTable 'ae20dca3cffdfa0dd9855efc12335da596ee24afbe858cabe349fcf64c2b4a3d'

foreach ($executable in @(
    $pythonExe,
    $modelTransformExe,
    $runCalibrationExe,
    $modelDeployExe,
    $modelToolExe
)) {
    Test-WslExecutable $executable
}

$repoWsl = ConvertTo-WslPath $repoRoot
$testArguments = @(
    '-d', $Distro, '--cd', $repoWsl, '--exec',
    $pythonExe, '-B', 'tests/test_npu_armor_datasets.py', '-v'
)
& wsl.exe @testArguments
$testExitCode = $LASTEXITCODE
if ($testExitCode -ne 0) {
    throw "dataset selector tests failed: $testExitCode"
}

Write-Output "source-video-sha256=$(Get-Sha256 $video)"
Write-Output "source-onnx-sha256=$(Get-Sha256 $onnx)"
Write-Output "dataset-script-sha256=$(Get-Sha256 $datasetScript)"
Write-Output "dataset-test-sha256=$(Get-Sha256 $datasetTest)"
Write-Output "quantize-table-sha256=$(Get-Sha256 $quantizeTable)"

if ($Mode -eq 'Validate') {
    Write-Output 'validation-mode=ok'
    return
}

if ([string]::IsNullOrWhiteSpace($OutputRoot)) {
    $OutputRoot = Join-Path $repoRoot 'work\npu-aim-fps-20261101\int8\reproduced-v2'
}
$outputRootFull = [IO.Path]::GetFullPath($OutputRoot)
$workRootFull = [IO.Path]::GetFullPath((Join-Path $repoRoot 'work')).TrimEnd('\') + '\'
if (-not ($outputRootFull + '\').StartsWith($workRootFull, [StringComparison]::OrdinalIgnoreCase)) {
    throw "output directory must be under $workRootFull"
}
if (Test-Path -LiteralPath $outputRootFull) {
    if (-not (Test-Path -LiteralPath $outputRootFull -PathType Container)) {
        throw "output path is not a directory: $outputRootFull"
    }
    if (@(Get-ChildItem -LiteralPath $outputRootFull -Force).Count -ne 0) {
        throw "output directory is not empty: $outputRootFull"
    }
}

$logsDir = Join-Path $outputRootFull 'logs'
$datasetRoot = Join-Path $outputRootFull 'dataset'
$modelRoot = Join-Path $outputRootFull 'model'
foreach ($directory in @($logsDir, $datasetRoot, $modelRoot)) {
    New-Item -ItemType Directory -Force -Path $directory | Out-Null
}

$outputWsl = ConvertTo-WslPath $outputRootFull
$datasetWsl = ConvertTo-WslPath $datasetRoot
$modelWsl = ConvertTo-WslPath $modelRoot
$videoWsl = ConvertTo-WslPath $video
$onnxWsl = ConvertTo-WslPath $onnx
$steps = [System.Collections.Generic.List[object]]::new()

$steps.Add((Invoke-WslProcess `
    -WorkingDirectory $repoWsl `
    -Command @(
        $pythonExe,
        'scripts/npu_armor_datasets.py',
        '--repo-root', $repoWsl,
        '--video', $videoWsl,
        '--onnx', $onnxWsl,
        '--work-dir', $datasetWsl,
        '--calibration-count', '64'
    ) `
    -LogPath (Join-Path $logsDir 'dataset-generation.log')))

$steps.Add((Invoke-WslProcess `
    -WorkingDirectory $modelWsl `
    -Command @(
        $modelTransformExe,
        '--model_name', 'infantry_v8n',
        '--model_def', $onnxWsl,
        '--input_shapes', '[[1,3,480,640]]',
        '--input_types', 'float32',
        '--mlir', 'infantry_v8n.mlir'
    ) `
    -LogPath (Join-Path $logsDir 'model-transform.log')))

$mlirPath = Join-Path $modelRoot 'infantry_v8n.mlir'
$weightsPath = Join-Path $modelRoot 'infantry_v8n_top_f32_all_weight.npz'
Assert-Sha256 $mlirPath '4410f6f4247eab90ba532eaa1b69de359c609db89c1204daaf74a34f8068c28a'
Assert-Sha256 $weightsPath 'bd6884258ac5e6b403588e2174068e8b2198cc30a1f3eb427736cf4d0a697976'

$modelQuantizeTable = Join-Path $modelRoot 'int8_bf16io_qtable.txt'
Copy-Item -LiteralPath $quantizeTable -Destination $modelQuantizeTable
Assert-Sha256 $modelQuantizeTable 'ae20dca3cffdfa0dd9855efc12335da596ee24afbe858cabe349fcf64c2b4a3d'

$steps.Add((Invoke-WslProcess `
    -WorkingDirectory $modelWsl `
    -Command @(
        $runCalibrationExe,
        'infantry_v8n.mlir',
        '--dataset', "$datasetWsl/calibration",
        '--input_num', '64',
        '--chip', 'cv181x',
        '--cali_method', 'kl',
        '-o', 'infantry_v8n_cv181x_cali_table'
    ) `
    -LogPath (Join-Path $logsDir 'run-calibration.log')))

$calibrationTable = Join-Path $modelRoot 'infantry_v8n_cv181x_cali_table'
$canonicalHash = Get-QuantizationTableCanonicalHash $calibrationTable
if ($canonicalHash -ne '749f6965960fe347745cbc445c73c414106799f06376c60f56d60ceead83410d') {
    throw "calibration table canonical hash mismatch: $canonicalHash"
}

$steps.Add((Invoke-WslProcess `
    -WorkingDirectory $modelWsl `
    -Command @(
        $modelDeployExe,
        '--mlir', 'infantry_v8n.mlir',
        '--chip', 'cv181x',
        '--quantize', 'INT8',
        '--calibration_table', 'infantry_v8n_cv181x_cali_table',
        '--quantize_table', 'int8_bf16io_qtable.txt',
        '--quant_input',
        '--model', 'infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel'
    ) `
    -LogPath (Join-Path $logsDir 'model-deploy.log')))

$modelPath = Join-Path $modelRoot 'infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel'
if (-not (Test-Path -LiteralPath $modelPath -PathType Leaf)) {
    throw "model_deploy did not produce: $modelPath"
}

$steps.Add((Invoke-WslProcess `
    -WorkingDirectory $modelWsl `
    -Command @($modelToolExe, '--info', 'infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel') `
    -LogPath (Join-Path $logsDir 'model-tool-info.log')))
$steps.Add((Invoke-WslProcess `
    -WorkingDirectory $modelWsl `
    -Command @($modelToolExe, '--chip', 'infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel') `
    -LogPath (Join-Path $logsDir 'model-tool-chip.log')))

$modelInfo = Get-Content -LiteralPath (Join-Path $logsDir 'model-tool-info.log') -Raw -Encoding utf8
if ($modelInfo -notmatch 'For cv181x chip ONLY') {
    throw 'model_tool --info output is missing the cv181x target declaration'
}
if ($modelInfo -notmatch '(?m)^\s*\d+\s+\d+\s+bf16\s+1\s+3\s+480\s+640\s+1\.000000\s+io_mem\s+images') {
    throw 'model_tool --info output is missing the BF16 input contract'
}
if ($modelInfo -notmatch '(?m)^\s*\d+\s+\d+\s+fp32\s+1\s+21\s+6300\s+1\s+1\.000000\s+io_mem\s+graph_output_cast_0_Concat_f32') {
    throw 'model_tool --info output is missing the FP32 output contract'
}

$manifest = [ordered]@{
    schema = 1
    mode = $Mode
    status = 'experimental'
    output_root = $outputRootFull
    source = [ordered]@{
        video = [ordered]@{ path = $video; bytes = (Get-Item -LiteralPath $video).Length; sha256 = Get-Sha256 $video }
        onnx = [ordered]@{ path = $onnx; bytes = (Get-Item -LiteralPath $onnx).Length; sha256 = Get-Sha256 $onnx }
        dataset_script = [ordered]@{ path = $datasetScript; sha256 = Get-Sha256 $datasetScript }
        dataset_test = [ordered]@{ path = $datasetTest; sha256 = Get-Sha256 $datasetTest }
        quantize_table = [ordered]@{ path = $quantizeTable; sha256 = Get-Sha256 $quantizeTable }
    }
    artifacts = [ordered]@{
        mlir = [ordered]@{ path = $mlirPath; bytes = (Get-Item -LiteralPath $mlirPath).Length; sha256 = Get-Sha256 $mlirPath }
        top_f32_weights = [ordered]@{ path = $weightsPath; bytes = (Get-Item -LiteralPath $weightsPath).Length; sha256 = Get-Sha256 $weightsPath }
        calibration_table = [ordered]@{
            path = $calibrationTable
            bytes = (Get-Item -LiteralPath $calibrationTable).Length
            sha256 = Get-Sha256 $calibrationTable
            canonical_sha256_excluding_generated_time = $canonicalHash
        }
        model = [ordered]@{ path = $modelPath; bytes = (Get-Item -LiteralPath $modelPath).Length; sha256 = Get-Sha256 $modelPath }
    }
    steps = $steps
    test_exit_code = $testExitCode
    note = 'Rebuilt cvimodel bytes can differ in embedded build time; validate target, tensor contract and generated outputs for each rebuild.'
}
$manifestPath = Join-Path $outputRootFull 'reproduced-manifest.json'
$manifest | ConvertTo-Json -Depth 12 | Set-Content -LiteralPath $manifestPath -Encoding utf8NoBOM
Write-Output "manifest=$manifestPath"
Write-Output "manifest-sha256=$(Get-Sha256 $manifestPath)"
