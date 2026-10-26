$ErrorActionPreference = 'Stop'

# Layer A：同一次运行的车 3 全输入回放，邻机报文 off/on 两臂独立运行并比较估计器状态。
$Root = 'D:\Robomaster code\drone'
$Distro = 'Ubuntu-22.04'
$rel = 'work/uwb-free-validation-20261026/research-scope-audit/comm-pairing'
$runRel = 'simulation/runtime/run_20261026_195953'
$wslRoot = '/mnt/' + $Root.Substring(0, 1).ToLower() + $Root.Substring(2).Replace([char]92, [char]47)
if ($wslRoot -ne '/mnt/d/Robomaster code/drone') { throw "unexpected WSL root: $wslRoot" }
$win = Join-Path $Root ($rel -replace '/', '\')
$wslDir = "$wslRoot/$rel"
$wslRun = "$wslRoot/$runRel"
$cacheWin = Join-Path $win 'cache-j2'
$outWin = Join-Path $win 'out'
New-Item -ItemType Directory -Force -Path $cacheWin, $outWin | Out-Null

$steps = [System.Collections.Generic.List[object]]::new()
function Record-Step {
  param([string]$Label, [int]$Code, [string[]]$Argv = @())
  $steps.Add([ordered]@{ step = $Label; argv = $Argv; exit = $Code })
  Write-Host ("{0}: exit={1}" -f $Label, $Code)
  return $Code
}

function Invoke-Wsl {
  param([string]$Label, [string[]]$Arguments, [string]$StdOut, [string]$StdErr)
  & wsl.exe -d $Distro --exec @Arguments 1> $StdOut 2> $StdErr
  $code = $LASTEXITCODE
  return (Record-Step -Label $Label -Code $code -Argv (@('wsl.exe', '-d', $Distro, '--exec') + $Arguments))
}

try {
  # 1. 编译器占用检查：0 表示有其他编译在跑，必须让开。
  $probe = Join-Path $outWin 'compile-probe.txt'
  & wsl.exe -d $Distro --exec /usr/bin/pgrep -c -f 'cc1plus|/usr/bin/c\+\+|/usr/bin/g\+\+' 1> $probe 2>$null
  $probeCode = $LASTEXITCODE
  Record-Step -Label 'compile-probe' -Code $probeCode -Argv @('wsl.exe', '-d', $Distro, '--exec', '/usr/bin/pgrep', '-c', '-f', 'cc1plus|/usr/bin/c\+\+|/usr/bin/g\+\+') | Out-Null
  if ($probeCode -eq 0) {
    throw "another compile is active ($((Get-Content -LiteralPath $probe -Raw).Trim()) cc1plus processes)"
  }
  if ($probeCode -ne 1) { throw "compile probe failed rc=$probeCode" }

  # 2. 源码、数据与输入指纹。
  $hashTargets = @(
    'simulation/companion/src/estimator.cpp',
    'simulation/companion/include/companion/estimator.hpp',
    'simulation/companion/include/companion/types.hpp',
    'simulation/companion/src/protocol.cpp',
    'simulation/companion/include/companion/protocol.hpp',
    'simulation/companion/src/vision.cpp',
    'simulation/companion/include/companion/vision.hpp',
    'simulation/companion/src/terrain.cpp',
    'simulation/companion/include/companion/terrain.hpp',
    'simulation/companion/include/companion/terrain_index.hpp',
    "$rel/src/comm_pairing.cpp",
    "$runRel/companion_0.jsonl",
    "$runRel/companion_1.jsonl",
    "$runRel/companion_2.jsonl",
    "$runRel/companion_3.jsonl",
    "$runRel/map.json",
    "$runRel/companion_config.json",
    'simulation/models/terrain/rmuc_2027/terrain_triangles.f32',
    'simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap',
    'simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap.manifest.json'
  )
  $hashes = [ordered]@{}
  foreach ($target in $hashTargets) {
    $path = Join-Path $Root ($target -replace '/', '\')
    if (-not (Test-Path -LiteralPath $path)) { throw "missing hash target: $path" }
    $info = Get-Item -LiteralPath $path
    $hashes[$target] = [ordered]@{
      sha256 = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLower()
      bytes  = $info.Length
    }
  }

  # 3. 独立 cache-j2 编译：与运行时相同的编译器与选项，仅额外链接 protocol/vision 生产目标文件。
  $common = @('/usr/bin/c++', '-std=c++17', '-O2', '-g', '-DNDEBUG', '-Wall', '-Wextra', '-Wpedantic',
    '-I', "$wslRoot/simulation/companion/include", '-isystem', '/usr/include/eigen3')
  $versionOut = Join-Path $outWin 'compiler-version.txt'
  $versionErr = Join-Path $outWin 'compiler-version.err.txt'
  $versionCode = Invoke-Wsl -Label 'compiler-version' -Arguments @('/usr/bin/c++', '--version') -StdOut $versionOut -StdErr $versionErr
  if ($versionCode -ne 0) { throw 'compiler version probe failed' }

  $objects = @(
    @{ name = 'estimator'; source = "$wslRoot/simulation/companion/src/estimator.cpp" },
    @{ name = 'terrain'; source = "$wslRoot/simulation/companion/src/terrain.cpp" },
    @{ name = 'protocol'; source = "$wslRoot/simulation/companion/src/protocol.cpp" },
    @{ name = 'vision'; source = "$wslRoot/simulation/companion/src/vision.cpp" },
    @{ name = 'comm_pairing'; source = "$wslDir/src/comm_pairing.cpp" }
  )
  foreach ($object in $objects) {
    $arguments = $common + @('-c', $object.source, '-o', "$wslDir/cache-j2/$($object.name).o")
    $stepOut = Join-Path $outWin ("compile-{0}.out.txt" -f $object.name)
    $stepErr = Join-Path $outWin ("compile-{0}.err.txt" -f $object.name)
    $code = Invoke-Wsl -Label "compile-$($object.name)" -Arguments $arguments -StdOut $stepOut -StdErr $stepErr
    if ($code -ne 0) {
      Get-Content -LiteralPath $stepErr -Encoding utf8 | Select-Object -First 60 | ForEach-Object { Write-Host $_ }
      throw "compile failed for $($object.name)"
    }
  }
  $link = $common + @("$wslDir/cache-j2/estimator.o", "$wslDir/cache-j2/terrain.o", "$wslDir/cache-j2/protocol.o",
    "$wslDir/cache-j2/vision.o", "$wslDir/cache-j2/comm_pairing.o", '-o', "$wslDir/cache-j2/comm_pairing")
  $linkOut = Join-Path $outWin 'link.out.txt'
  $linkErr = Join-Path $outWin 'link.err.txt'
  $linkCode = Invoke-Wsl -Label 'link' -Arguments $link -StdOut $linkOut -StdErr $linkErr
  if ($linkCode -ne 0) {
    Get-Content -LiteralPath $linkErr -Encoding utf8 | Select-Object -First 60 | ForEach-Object { Write-Host $_ }
    throw 'link failed'
  }

  $binary = Join-Path $cacheWin 'comm_pairing'
  $binaryHash = (Get-FileHash -LiteralPath $binary -Algorithm SHA256).Hash.ToLower()
  $binaryBytes = (Get-Item -LiteralPath $binary).Length
  Write-Host "binary sha256=$binaryHash bytes=$binaryBytes"

  # 4. 生产避碰判据正控制（estimate-derived 夹具，不使用真值）。
  $pcOut = Join-Path $outWin 'positive-control'
  $pcCode = Invoke-Wsl -Label 'positive-control' -Arguments @("$wslDir/cache-j2/comm_pairing", '--run', $wslRun,
    '--vehicle', '3', '--positive-control', '--out', "$wslDir/out/positive-control") `
    -StdOut (Join-Path $outWin 'positive-control.out.txt') -StdErr (Join-Path $outWin 'positive-control.err.txt')
  if ($pcCode -ne 0) {
    Get-Content -LiteralPath (Join-Path $outWin 'positive-control.err.txt') -Encoding utf8 | Select-Object -First 40 | ForEach-Object { Write-Host $_ }
    throw "positive control failed rc=$pcCode"
  }
  $pcJsonPath = Join-Path $pcOut 'positive-control.json'
  if (-not (Test-Path -LiteralPath $pcJsonPath)) {
    Record-Step -Label 'positive-control-verify' -Code 1 | Out-Null
    throw 'positive-control.json missing'
  }
  $pc = Get-Content -LiteralPath $pcJsonPath -Raw -Encoding utf8 | ConvertFrom-Json
  $pcCases = @($pc.cases)
  $pcCasePass = ($pcCases.Count -eq 4) -and (@($pcCases | Where-Object { -not $_.pass }).Count -eq 0)
  $pcVerifyCode = 1
  if ($pc.pass -and $pcCasePass) { $pcVerifyCode = 0 }
  Record-Step -Label 'positive-control-verify' -Code $pcVerifyCode | Out-Null
  if ($pcVerifyCode -ne 0) { throw 'positive control did not pass all four cases' }

  # 5. 两臂独立运行：off 不投递任何邻机报文，on 按报文仿真时间投递同一次运行的 estimate 数据报。
  $offCode = Invoke-Wsl -Label 'run-off' -Arguments @("$wslDir/cache-j2/comm_pairing", '--run', $wslRun,
    '--vehicle', '3', '--arm', 'off', '--out', "$wslDir/out/off") `
    -StdOut (Join-Path $outWin 'off.out.txt') -StdErr (Join-Path $outWin 'off.err.txt')
  if ($offCode -ne 0) {
    Get-Content -LiteralPath (Join-Path $outWin 'off.err.txt') -Encoding utf8 | Select-Object -First 40 | ForEach-Object { Write-Host $_ }
    throw "off arm failed rc=$offCode"
  }
  $onCode = Invoke-Wsl -Label 'run-on' -Arguments @("$wslDir/cache-j2/comm_pairing", '--run', $wslRun,
    '--vehicle', '3', '--arm', 'on', '--out', "$wslDir/out/on") `
    -StdOut (Join-Path $outWin 'on.out.txt') -StdErr (Join-Path $outWin 'on.err.txt')
  if ($onCode -ne 0) {
    Get-Content -LiteralPath (Join-Path $outWin 'on.err.txt') -Encoding utf8 | Select-Object -First 40 | ForEach-Object { Write-Host $_ }
    throw "on arm failed rc=$onCode"
  }

  # 6. 两臂状态与本地输入校验。
  $compareScript = Join-Path $win 'tools\compare_arms.py'
  $compareOut = Join-Path $outWin 'compare.json'
  $offDir = Join-Path $outWin 'off'
  $onDir = Join-Path $outWin 'on'
  & python $compareScript $offDir $onDir $compareOut
  $compareCode = $LASTEXITCODE
  Record-Step -Label 'compare-arms' -Code $compareCode -Argv @('python', $compareScript, $offDir, $onDir, $compareOut) | Out-Null
  if ($compareCode -ne 0) { throw "arm comparison failed rc=$compareCode" }

  # 7. 收据：完整 argv、真实 exit、源与数据 SHA、二进制 SHA。
  $headText = & git -C $Root rev-parse HEAD
  $headCode = $LASTEXITCODE
  Record-Step -Label 'git-rev-parse' -Code $headCode -Argv @('git', '-C', $Root, 'rev-parse', 'HEAD') | Out-Null
  if ($headCode -ne 0) { throw 'git rev-parse failed' }
  $receipt = [ordered]@{
    schema                = 'comm-pairing-receipt/v1'
    layer                 = 'A_peer_communication_on_off_localizer_invariance'
    run_dir               = $runRel
    vehicle               = 3
    estimate_peer_files   = @('companion_0.jsonl', 'companion_1.jsonl', 'companion_2.jsonl')
    peer_delivery         = 'ideal_replay_zero_latency_no_loss'
    head                  = $headText.Trim()
    compiler              = (Get-Content -LiteralPath $versionOut -Encoding utf8 | Select-Object -First 1)
    binary                = [ordered]@{ path = 'cache-j2/comm_pairing'; sha256 = $binaryHash; bytes = $binaryBytes }
    files                 = $hashes
    steps                 = $steps
  }
  $receipt | ConvertTo-Json -Depth 12 | Set-Content -LiteralPath (Join-Path $outWin 'receipt.json') -Encoding utf8
  Write-Host "receipt written to $(Join-Path $outWin 'receipt.json')"
}
finally {
  $steps | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath (Join-Path $outWin 'steps.json') -Encoding utf8
}
