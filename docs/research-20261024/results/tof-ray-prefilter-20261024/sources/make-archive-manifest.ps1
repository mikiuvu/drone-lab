param(
  [string]$Repo = 'D:\Robomaster code\drone',
  [string]$Arc  = 'D:\Robomaster code\drone\docs\research-20261024\results\tof-ray-prefilter-20261024'
)
$ErrorActionPreference = 'Stop'

# 由原始运行数据汇总 manifest.json：输入、仓库源码、构建配置、二进制、命令、结果与归档文件哈希。
function Get-FileRecord([string]$path) {
  $item = Get-Item -LiteralPath $path
  [pscustomobject]@{
    path   = $path
    bytes  = $item.Length
    sha256 = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLower()
  }
}
function Get-RelativeRecord([string]$root, [string]$path) {
  $item = Get-Item -LiteralPath $path
  [pscustomobject]@{
    file   = $path.Substring($root.Length + 1).Replace('\', '/')
    bytes  = $item.Length
    sha256 = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLower()
  }
}

$exp = Join-Path $Repo 'build\tof-ray-prefilter-20261024'

# 主机 8 对 AB/BA 无探针 A/B
$hostRows = for ($i = 1; $i -le 8; $i++) {
  $b = Get-Content -LiteralPath (Join-Path $exp "ab\baseline_p0_$i.json") -Encoding UTF8 -Raw | ConvertFrom-Json
  $c = Get-Content -LiteralPath (Join-Path $exp "ab\candidate_p0_$i.json") -Encoding UTF8 -Raw | ConvertFrom-Json
  [pscustomobject]@{
    pair                 = $i
    baseline_estimator_s = $b.loop.estimator_s
    candidate_estimator_s = $c.loop.estimator_s
    diff_s               = $c.loop.estimator_s - $b.loop.estimator_s
    baseline_tick_p99_ms = $b.timing.tick_compute_ms.p99
    candidate_tick_p99_ms = $c.timing.tick_compute_ms.p99
    over_budget_ticks    = $b.loop.compute_over_budget_ticks + $c.loop.compute_over_budget_ticks
  }
}
$hostDiffs = @($hostRows | Select-Object -ExpandProperty diff_s)
$hostMeanB = ($hostRows | Measure-Object -Property baseline_estimator_s -Average).Average
$hostMeanC = ($hostRows | Measure-Object -Property candidate_estimator_s -Average).Average
$hostMeanD = ($hostDiffs | Measure-Object -Average).Average
$hostSd = [math]::Sqrt((($hostDiffs | ForEach-Object { ($_ - $hostMeanD) * ($_ - $hostMeanD) } | Measure-Object -Sum).Sum) / ($hostDiffs.Count - 1))

# 板端 2 对 AB/BA solo 定位
$boardRows = foreach ($pair in 1, 2) {
  foreach ($variant in 'baseline', 'candidate') {
    $m = Get-Content -LiteralPath (Join-Path $exp "board\solo-p$pair-$variant\manifest.json") -Encoding UTF8 -Raw | ConvertFrom-Json
    [pscustomobject]@{
      pair                = $pair
      variant             = $variant
      estimator_s         = $m.result.loop.estimator_s
      ticks_per_second    = $m.result.loop.ticks_per_second
      deadline_misses     = $m.result.loop.deadline_misses
      over_budget_ticks   = $m.result.loop.compute_over_budget_ticks
      tick_p95_ms         = $m.result.timing.tick_compute_ms.p95
      tick_p99_ms         = $m.result.timing.tick_compute_ms.p99
      tick_max_ms         = $m.result.timing.tick_compute_ms.max
      lag_p95_ms          = $m.result.timing.schedule_lag_ms.p95
      lag_p99_ms          = $m.result.timing.schedule_lag_ms.p99
      cpu_user_plus_sys_s = $m.result.timing.cpu_user_plus_sys_s
      cpu_fraction_of_wall = $m.result.timing.cpu_fraction_of_wall
      peak_rss_kib        = $m.result.memory.peak_rss_kib
      xy_rmse_m           = $m.result.xy_rmse_m
      tof_fingerprint     = $m.result.measurement.tof_fingerprint_fnv1a64
      input_fingerprint   = $m.result.measurement.input_fingerprint_fnv1a64
      fused_accepted      = $m.result.tof.fused_accepted
      frames              = $m.result.tof.frames
      cells_valid         = $m.result.tof.cells_valid
      order_violations    = $m.result.tof.order_violations
      temp_millicelsius   = @(($m.device_after -split "`n") | Where-Object { $_ -match '^\d+$' })[0]
    }
  }
}
$boardPairs = foreach ($pair in 1, 2) {
  $b = $boardRows | Where-Object { $_.pair -eq $pair -and $_.variant -eq 'baseline' }
  $c = $boardRows | Where-Object { $_.pair -eq $pair -and $_.variant -eq 'candidate' }
  [pscustomobject]@{
    pair                  = $pair
    order                 = if ($pair -eq 1) { 'baseline,candidate' } else { 'candidate,baseline' }
    baseline_estimator_s  = $b.estimator_s
    candidate_estimator_s = $c.estimator_s
    diff_s                = $c.estimator_s - $b.estimator_s
    diff_percent          = 100 * ($c.estimator_s - $b.estimator_s) / $b.estimator_s
  }
}

$manifest = [ordered]@{
  schema  = 1
  stage   = 'tof-ray-prefilter-20261024'
  date    = '2026-10-24'
  repo_head = (git -C $Repo rev-parse HEAD)
  scope   = 'terrain.cpp raycast 叶子三角形的前置 u 拒绝候选：等价验证与主机/板端 A/B，不落 production'
  verdict = '等价成立；主机 +6.14%、板端 +4.76% 变慢，未采纳'
  inputs  = [ordered]@{
    map          = Get-FileRecord (Join-Path $Repo 'build\board-localization-20261024\terrain_rmuc2027.rmtmap')
    truth        = Get-FileRecord (Join-Path $Repo 'simulation\runtime\run_20261016_215504\truth_evaluation_only.jsonl')
    measurements = Get-FileRecord (Join-Path $Repo 'build\localization-realtime-host\recompute\frames.jsonl')
  }
  repo_sources = [ordered]@{
    terrain_cpp                = Get-FileRecord (Join-Path $Repo 'simulation\companion\src\terrain.cpp')
    estimator_cpp              = Get-FileRecord (Join-Path $Repo 'simulation\companion\src\estimator.cpp')
    estimator_hpp              = Get-FileRecord (Join-Path $Repo 'simulation\companion\include\companion\estimator.hpp')
    types_hpp                  = Get-FileRecord (Join-Path $Repo 'simulation\companion\include\companion\types.hpp')
    terrain_hpp                = Get-FileRecord (Join-Path $Repo 'simulation\companion\include\companion\terrain.hpp')
    board_localization_replay  = Get-FileRecord (Join-Path $Repo 'simulation\research\board_localization_replay.cpp')
  }
  variant_sources = [ordered]@{
    baseline_terrain_cpp  = Get-RelativeRecord $Arc (Join-Path $Arc 'sources\baseline\terrain.cpp')
    candidate_terrain_cpp = Get-RelativeRecord $Arc (Join-Path $Arc 'sources\candidate\terrain.cpp')
    diag_terrain_probe_cpp = Get-RelativeRecord $Arc (Join-Path $Arc 'sources\diag\terrain_probe.cpp')
  }
  toolchain = [ordered]@{
    host            = 'WSL Ubuntu-22.04 g++ 11.4.0 (Release: -O3 -DNDEBUG)'
    board           = 'riscv64-unknown-linux-musl-g++ 10.2.0 (Xuantie-900 Toolchain V2.6.1 B-20220906), Release: -O3 -DNDEBUG'
    board_include   = '-I/home/devcontainers/.cache/drone-research-riscv64/include'
    board_only_diff = 'baseline/candidate 仅 terrain.cpp 不同；两侧同一 CMake 配置、同一编译选项'
  }
  commands = [ordered]@{
    host_configure = 'wsl -d Ubuntu-22.04 --exec cmake -S <repo>/build/tof-ray-prefilter-20261024/trace -B <...>/trace/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++'
    host_build     = 'wsl -d Ubuntu-22.04 --exec cmake --build <...>/trace/build -j 8'
    diag_configure = 'wsl -d Ubuntu-22.04 --exec cmake -S <...>/diag -B <...>/diag/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++'
    diag_build     = 'wsl -d Ubuntu-22.04 --exec cmake --build <...>/diag/build -j 8'
    host_trace     = 'wsl -d Ubuntu-22.04 --cd <repo> --exec <...>/trace/build/<variant>_trace --map build/board-localization-20261024/terrain_rmuc2027.rmtmap --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl --output <...>/trace/<variant>.json --trace <...>/trace/<variant>.trace.jsonl --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 1 --measurements build/localization-realtime-host/recompute/frames.jsonl'
    diag_trace     = 'wsl -d Ubuntu-22.04 --cd <repo> --exec env TOF_RAY_DIAG=<...>/diag/ray-prefilter-counts.json <...>/diag/build/diag_trace <同上参数> --output <...>/diag/diag.json --trace <...>/diag/diag.trace.jsonl'
    host_ab        = 'pwsh -NoProfile -File <...>/run-host-ab.ps1  (8 对 AB/BA，--paced 0)'
    board_configure = 'wsl -d Ubuntu-22.04 --exec cmake -S <...>/riscv64 -B <...>/riscv64/build -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=riscv64 -DCMAKE_CXX_COMPILER=<riscv64-unknown-linux-musl-g++> -DCMAKE_CXX_FLAGS=-I/home/devcontainers/.cache/drone-research-riscv64/include -DCMAKE_BUILD_TYPE=Release -G Ninja'
    board_build    = 'wsl -d Ubuntu-22.04 --exec cmake --build <...>/riscv64/build -j 8'
    board_trace    = 'python <...>/board/run-board-trace.py --binary <...>/riscv64/build/<variant>_trace --map ... --trajectory ... --measurements ... --output <...>/board/run-trace-<variant> --label <variant>'
    board_ab       = 'pwsh -NoProfile -File <...>/board/run-board-ab.ps1  (2 对 AB/BA，--paced 1，无 --trace)'
    disassembly    = 'riscv64-unknown-linux-musl-objdump -d --demangle <terrain.cpp.o>（片段见 asm/）'
  }
  binaries = [ordered]@{
    note = '构建产物未归档；哈希对应本次 build/tof-ray-prefilter-20261024 的产物'
    host_baseline_replay  = Get-FileRecord (Join-Path $exp 'trace\build\baseline_replay')
    host_candidate_replay = Get-FileRecord (Join-Path $exp 'trace\build\candidate_replay')
    host_baseline_trace   = Get-FileRecord (Join-Path $exp 'trace\build\baseline_trace')
    host_candidate_trace  = Get-FileRecord (Join-Path $exp 'trace\build\candidate_trace')
    host_diag_trace       = Get-FileRecord (Join-Path $exp 'diag\build\diag_trace')
    board_baseline_replay = Get-FileRecord (Join-Path $exp 'riscv64\build\baseline_replay')
    board_candidate_replay = Get-FileRecord (Join-Path $exp 'riscv64\build\candidate_replay')
    board_baseline_trace  = Get-FileRecord (Join-Path $exp 'riscv64\build\baseline_trace')
    board_candidate_trace = Get-FileRecord (Join-Path $exp 'riscv64\build\candidate_trace')
    board_reference_loc   = Get-FileRecord (Join-Path $Repo 'build\board-coexistence-riscv64\loc\board_localization_replay')
    board_reference_note  = '参照：既有板端定位基线二进制，与本次自建 baseline 仅构建目录/链接布局不同，未参与 A/B'
  }
  diag_counts = (Get-Content -LiteralPath (Join-Path $exp 'diag\ray-prefilter-counts.json') -Encoding UTF8 -Raw | ConvertFrom-Json)
  equivalence = [ordered]@{
    host  = [ordered]@{
      bytes = (Get-Item -LiteralPath (Join-Path $Arc 'trace\host.trace.jsonl')).Length
      sha256 = (Get-FileHash -LiteralPath (Join-Path $Arc 'trace\host.trace.jsonl') -Algorithm SHA256).Hash.ToLower()
      lines = 1454
      baseline_sha256 = '413804d46512d9e093bb5750bd416360944b8c058e8b95529a97743605996ef0'
      candidate_sha256 = '413804d46512d9e093bb5750bd416360944b8c058e8b95529a97743605996ef0'
      diag_sha256 = '413804d46512d9e093bb5750bd416360944b8c058e8b95529a97743605996ef0'
      note = '与上一轮归档 trace 同 SHA'
    }
    board = [ordered]@{
      bytes = (Get-Item -LiteralPath (Join-Path $Arc 'trace\board.trace.jsonl')).Length
      sha256 = (Get-FileHash -LiteralPath (Join-Path $Arc 'trace\board.trace.jsonl') -Algorithm SHA256).Hash.ToLower()
      lines = 1454
      baseline_sha256 = '84f96075db16631869c20bfa0836cc5fa5a60037db75d6fbec458d3fc1a54cb6'
      candidate_sha256 = '84f96075db16631869c20bfa0836cc5fa5a60037db75d6fbec458d3fc1a54cb6'
      note = '同平台逐字节相同；与主机 trace 不逐位一致，不同架构之间的舍入差异未归因'
    }
  }
  board_process_check = [ordered]@{
    tool   = 'scripts/run_npu_forward.py --preflight-only（只读占用检查）'
    board  = 'licheervnano-8455 (10.132.85.1)'
    result = '无其它研究线测试进程，无残留 runner；未运行测量或算法'
    files  = @(
      Get-RelativeRecord $Arc (Join-Path $Arc 'raw\board-process-check\preflight-20261024-220337\device-before.txt')
      Get-RelativeRecord $Arc (Join-Path $Arc 'raw\board-process-check\preflight-20261024-220337\processes-before.txt')
    )
  }
  reproduction = [ordered]@{
    original_root = 'D:\Robomaster code\drone\build\tof-ray-prefilter-20261024'
    scripts = [ordered]@{
      revised    = @('sources/run-host-ab.ps1', 'sources/board/run-board-ab.ps1', 'sources/board/run-board-trace.py')
      historical = @('sources/original/run-host-ab.ps1', 'sources/original/board/run-board-ab.ps1', 'sources/original/board/run-board-trace.py')
    }
    steps = @(
      '复制 sources/ 到新的 build/tof-ray-prefilter-20261024/，保持 trace/、riscv64/、diag/、board/ 相对层级'
      '把三份 CMake 的 REPO 指向本机仓库后 cmake 配置并构建 baseline/candidate'
      'pwsh -File <新目录>/run-host-ab.ps1 -Root <新目录>'
      'pwsh -File <新目录>/board/run-board-ab.ps1 -Root <新目录>'
    )
    note = 'sources/original/ 为实际测量所用脚本的字节副本，仅作记录；sources/ 下同名脚本为可复现修订：由 .git 定位仓库根、由 -Root 推导仓库内 WSL 输出、运行前拒绝覆盖已有输出、检查原生命令退出码。原始结果不变。'
  }
  host_ab   = [ordered]@{
    pairs = $hostRows
    summary = [ordered]@{
      pairs                = $hostDiffs.Count
      mean_baseline_s      = $hostMeanB
      mean_candidate_s     = $hostMeanC
      mean_paired_diff_s   = $hostMeanD
      paired_diff_percent  = 100 * $hostMeanD / $hostMeanB
      paired_diff_sd_s     = $hostSd
      paired_t             = $hostMeanD / ($hostSd / [math]::Sqrt($hostDiffs.Count))
      total_over_budget    = ($hostRows | Measure-Object -Property over_budget_ticks -Sum).Sum
      environment          = '24 核共享主机，另有离线 BVH 诊断任务并行；运行间地图载入 0.14-0.94 s 说明机器噪声存在，AB/BA 交替只抵消线性漂移'
    }
  }
  board_ab  = [ordered]@{
    runs = $boardRows
    pairs = $boardPairs
    summary = [ordered]@{
      mean_baseline_s     = ($boardPairs | Measure-Object -Property baseline_estimator_s -Average).Average
      mean_candidate_s    = ($boardPairs | Measure-Object -Property candidate_estimator_s -Average).Average
      mean_diff_s         = ($boardPairs | Measure-Object -Property diff_s -Average).Average
      mean_diff_percent   = ($boardPairs | Measure-Object -Property diff_percent -Average).Average
      over_budget_ticks   = ($boardRows | Select-Object -ExpandProperty over_budget_ticks | Select-Object -Unique) -join '/'
      order               = 'pair1 baseline->candidate，pair2 candidate->baseline'
      coex_unrun          = '候选已明确变慢，未做 coexistence 与 NPU 并发'
    }
  }
  # 只排除归档自身的 manifest.json（不能自哈希）；raw/ 下各次运行的 manifest.json 照常登记。
  archived_files = @(Get-ChildItem -LiteralPath $Arc -Recurse -File |
    Where-Object { $_.FullName -ne (Join-Path $Arc 'manifest.json') } |
    Sort-Object FullName |
    ForEach-Object { Get-RelativeRecord $Arc $_.FullName })
}

($manifest | ConvertTo-Json -Depth 8) + "`n" |
  Set-Content -LiteralPath (Join-Path $Arc 'manifest.json') -Encoding UTF8 -NoNewline
Write-Output ('archived files: ' + $manifest.archived_files.Count)
