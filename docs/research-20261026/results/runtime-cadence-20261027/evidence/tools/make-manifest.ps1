# 生成本目录的 SHA256SUMS.txt 与 evidence/manifest.json。
$ErrorActionPreference = 'Stop'

$tools = $PSScriptRoot
$ev = Split-Path $tools -Parent
$doc = Split-Path $ev -Parent

function Get-Sha([string]$Path) {
    (Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash.ToLowerInvariant()
}

function Read-Json([string]$Path) {
    Get-Content -LiteralPath $Path -Raw -Encoding UTF8 | ConvertFrom-Json
}

$tracked = @()
$tracked += Get-ChildItem -LiteralPath $doc -File | Where-Object { $_.Extension -eq '.md' }
$tracked += Get-ChildItem -LiteralPath $ev -File
$tracked += Get-ChildItem -LiteralPath $tools -File
$tracked = $tracked |
    Where-Object { $_.Name -ne 'SHA256SUMS.txt' -and $_.Name -ne 'manifest.json' } |
    Sort-Object FullName

$lines = foreach ($file in $tracked) {
    $relative = [System.IO.Path]::GetRelativePath($doc, $file.FullName).Replace('\', '/')
    "$(Get-Sha $file.FullName)  $relative"
}
$sumsPath = Join-Path $doc 'SHA256SUMS.txt'
[System.IO.File]::WriteAllText($sumsPath, (($lines -join "`n") + "`n"), (New-Object System.Text.UTF8Encoding($false)))

$acceptOld = Read-Json (Join-Path $ev 'acceptance-035253-aborted.json')
$acceptNew = Read-Json (Join-Path $ev 'acceptance-043700-complete.json')
$profiles = Read-Json (Join-Path $ev 'profile-summary-043700.json')
$direct = Read-Json (Join-Path $ev 'nav-timing-census-043700.json')
$indirect = Read-Json (Join-Path $ev 'nav-gap-census-035253.json')
$frozen = Read-Json (Join-Path $ev 'frozen-inputs-043700.json')

$pressure = [ordered]@{}
foreach ($property in $acceptNew.qualified_pressure_n.PSObject.Properties) {
    $pressure[$property.Name] = $property.Value
}
$landingsNew = @(foreach ($row in $acceptNew.landings) {
        [ordered]@{ vehicle = [int]$row.vehicle; xy_m = $row.xy_error_m; z_m = $row.z_error_m; truth_age_s = $row.truth_age_s }
    })
$landingsOld = @(foreach ($row in $acceptOld.landings) {
        [ordered]@{ vehicle = [int]$row.vehicle; xy_m = $row.xy_error_m; z_m = $row.z_error_m; truth_age_s = $row.truth_age_s; passed = $row.passed }
    })

$navigationDirect = [ordered]@{}
$stageTable = [ordered]@{}
foreach ($vehicle in '0', '1', '2', '3') {
    $row = $profiles.$vehicle
    $census = $direct.$vehicle
    $navigationDirect[$vehicle] = [ordered]@{
        navigation_timing_rows = $row.navigation_timing_rows
        setpoint_submit_rows = $row.navigation_timing_with_setpoint_submit
        gap_p50_ms = $row.nav_tick_gap_ms.p50
        gap_p99_ms = $row.nav_tick_gap_ms.p99
        gap_max_ms = $row.nav_tick_gap_ms.max
        gap_over_100ms = $row.nav_tick_gap_ms.over_100ms
        gap_over_500ms = $row.nav_tick_gap_ms.over_500ms
        setpoint_submit_gap_max_ms = $row.setpoint_submit_gap_ms.max
        setpoint_submit_gap_over_500ms = $row.setpoint_submit_gap_ms.over_500ms
        setpoint_gap_latched_rows = $census.setpoint_gap_latched_rows
        control_intention_sim_gaps_over_100ms = $census.control_intention_sim_gaps_over_100ms
        worst_nav_gaps_ms = $row.worst_nav_gaps_ms
        unrecoverable_rows = @($census.unrecoverable).Count
    }
    $stageTable[$vehicle] = $row.stages
}

$navigationIndirect = [ordered]@{}
foreach ($vehicle in '0', '1', '2', '3') {
    $row = $indirect.$vehicle
    $navigationIndirect[$vehicle] = [ordered]@{
        nav_ticks = $row.nav_ticks
        sim_gaps_over_100ms = $row.gaps_over_100ms
        wall_gaps_at_or_over_500ms_bracketed = $row.gaps_at_or_over_500ms_wall
        top_gaps = @($row.top_gaps | Select-Object -First 3)
    }
}

$manifest = [ordered]@{
    schema = 'runtime-cadence-manifest/1'
    runs = [ordered]@{
        '035253' = [ordered]@{
            run_dir = 'simulation/runtime/run_20261027_035253'
            head = '784b4f6c5dc38d34798c9a8e2665692dcd3afaf8'
            profile_enabled = $false
            mission_phase = $acceptOld.mission_phase
            passed = $acceptOld.passed
            failures = $acceptOld.failures
            flight_elapsed_s = $acceptOld.flight_elapsed_s
        }
        '043700' = [ordered]@{
            run_dir = 'simulation/runtime/run_20261027_043700'
            head = $frozen.expected_head
            profile_enabled = $true
            mission_phase = $acceptNew.mission_phase
            passed = $acceptNew.passed
            failures = $acceptNew.failures
            flight_elapsed_s = $acceptNew.flight_elapsed_s
            sim_seconds = 118.998
            wall_seconds_approx = 179.3
        }
    }
    source_anchors = [ordered]@{
        runner_cpp_blob = '077b8dfe04fb708bd538e1e2e430da1a9ac12c53'
        runner_cpp_bytes = 138886
        runner_cpp_line_map = [ordered]@{
            profile_switch = 75
            profile_armed = 583
            observation_drain_256_cap = 623
            metric_fields = '69-70'
            metric_update = '91-93'
            metric_report = '100-106'
            navigation_wall_us = 917
            navigation_block = '919-1544'
            control_intention_emit = 1492
            setpoint_send_guard = '1495-1532'
            setpoint_sent_after_send = '1529-1532'
            setpoint_submit_wall_us = 1531
            navigation_timing_emit = '1546-1548'
            log_flush_span = 1630
            runtime_profile_emit = 1636
            setpoint_sent_call_sites = @(1530)
        }
        flight_feedback_hpp_blob = 'b311b73bb714ac6700bfe42b70927ab922a850e1'
        flight_feedback_hpp_line_map = [ordered]@{
            steady_clock = 25
            setpoint_sent = '46-50'
            armed_setpoint_gap_500ms = '124-127'
        }
        protocol_cpp_blob = '2ebbd2bb8277c97bb087cb743d2e0ae255036a83'
        protocol_cpp_line_map = [ordered]@{ control_intention_kind = 226 }
        identical_in_both_runs = 'blob 与行号取自 784b4f6 与 97ea5b8，两提交的 runner.cpp、flight_feedback.hpp 相同'
    }
    frozen_inputs = [ordered]@{
        repo_inputs = $frozen.repo_inputs
        wsl_binaries = $frozen.wsl_binaries
        model_lock_sha256 = $frozen.model_lock_expected
        model_dir = $frozen.model_dir
        record_environment = $frozen.record_environment
        note = '035253 的 frozen-inputs.json 记录同值；两次 run 唯一差异是 DRONE_PROFILE_RUNTIME'
    }
    exits = [ordered]@{
        '043700_preflight_launch' = 0
        '043700_bounded_trial' = 0
        '043700_verify_shutdown' = 0
        '043700_rmuc2027_team_validation' = 0
        '043700_trial_report' = 0
    }
    measurement_conventions = [ordered]@{
        '043700_direct' = 'navigation_wall_us 取导航槽入口 steady_clock，setpoint_submit_wall_us 取 sendMav 成功后 steady_clock（runner.cpp:917/1531）'
        '035253_imu_attitude_spacing' = '563.827 ms：3 号机 72.261→72.681 相邻 IMU/姿态 receive_wall_us 间距（收包侧）'
        '035253_census_bracketed' = '645.4 ms：缺口前后最近两条带 receive_wall_us 记录的差值，上界'
        'not_interchangeable' = '两种间接量取样边界不同，均非 setpoint 发送时刻，不能混用或取其一当精确值'
        'certain_latch' = '500 ms steady_clock 门（flight_feedback.hpp:124-127）在 72.681 s（3 号）与 81.901 s（0/1/2 号）锁存，窗口内无导航槽、无 setpoint 提交，原生 failsafe 与心跳缺口均为 false'
        'sim_vs_wall' = '同一缺口 sim 时基 420 ms 与 500 ms 墙钟门时间基准不同，不能直接比较'
        'control_intention_observability' = 'control_intention 在 runner.cpp:1492 于导航块内、发送之前无条件写出（protocol.cpp:226），setpointSent 只有 1530 一个调用点且位于 sendMav 成功分支；emit 与发送之间线程可被调度切走，缺口内无新 control_intention 只说明该窗口未记录新的控制意图，不能证明窗内无提交；旧 run 无成功提交的直接墙钟打点，可确定的是 500 ms steady watchdog 锁存'
    }
    navigation_direct_043700 = $navigationDirect
    navigation_indirect_035253 = $navigationIndirect
    profile_stages_043700 = $stageTable
    profile_limits = @(
        'Metric 只有 samples/over_100ms/max_wall_us 及最大值所在 sim 窗口与该次线程 CPU'
        '没有累计墙钟，不能给阶段占比，也不能把个别导航槽归到具体函数'
        '计时只在 flight.armed && heartbeat_fresh 期间累计（runner.cpp:583）'
    )
    physical = [ordered]@{
        thresholds = [ordered]@{ home_xy_m = 0.05; home_z_m = 0.035; truth_age_s = 0.2 }
        '043700' = [ordered]@{
            qualified_pressure_n = $pressure
            landings = $landingsNew
            drone_contact_pair_samples = $acceptNew.drone_contact_pair_samples
            unrecoverable_events = $acceptNew.unrecoverable_events
        }
        '035253' = [ordered]@{
            qualified_pressure_n = $acceptOld.qualified_pressure_n
            landings = $landingsOld
            drone_contact_pair_samples = $acceptOld.drone_contact_pair_samples
            unrecoverable_events = $acceptOld.unrecoverable_events
        }
    }
    large_files_not_copied = [ordered]@{
        '043700_run_dir' = [ordered]@{
            root = 'simulation/runtime/run_20261027_043700'
            files = [ordered]@{
                'companion_0.jsonl' = [ordered]@{ bytes = 107564549; sha256 = 'b5d7ed419b8e03648eceed5e20b39aed473bdd4b990ad1bdf72f5476ea9fa7ce' }
                'companion_1.jsonl' = [ordered]@{ bytes = 105135216; sha256 = '896440f83ec023209778cb8d6e1752a8d936410026feda720c08b18738b4b4e9' }
                'companion_2.jsonl' = [ordered]@{ bytes = 105347587; sha256 = '4f514d8adff84590161e32c9a36d57c757ad2bb0bb73a39c11fc8c8b21973b9f' }
                'companion_3.jsonl' = [ordered]@{ bytes = 104517545; sha256 = '4425dd7c038e3602807e1c5577b22a5c78b4b85b391b509911c8cb192de5cab9' }
                'team_mission.jsonl' = [ordered]@{ bytes = 9342285; sha256 = 'b88f34e2156852f0f8bd7f8fd573f133f45e5334e94db8d01c6afd18dfa2328d' }
                'truth_evaluation_only.jsonl' = [ordered]@{ bytes = 3091920; sha256 = '8712554dd23c3ab503ade8fa49b4155d13afc546ec69ff88ecbc7e187c4cf6ba' }
                'truth_evaluation_only_contacts.jsonl' = [ordered]@{ bytes = 649644; sha256 = 'abaccb5442f2a11da567e7ab5d80f9fe6ce4690740c7cac6f26279945b609837' }
                'armor_truth.jsonl' = [ordered]@{ bytes = 386687; sha256 = 'cec422872b7f8fec67bf84939b0ae5bc3123e2aabfd0f0bedf7326a9d7193557' }
                'team_status.json' = [ordered]@{ bytes = 4833; sha256 = '451b0ffc1daa73840054e6f0ebf88d13b382a012f5341521bb8bb03636450ad7' }
                'map.json' = [ordered]@{ bytes = 12555; sha256 = 'ac4ef9f62b964cb102ff8eda32e584ca2c0975cfb3bbc9beb069501817742ca7' }
                'world.sdf' = [ordered]@{ bytes = 14361; sha256 = 'd9f096e381c1bd03896d2f0d2a21b40e022af82104d9ca24366ce1f456956d5f' }
                'sensors.log' = [ordered]@{ bytes = 350; sha256 = 'ce5a38ad02c9db6d43e7bd00b462514aaefb2f80119513960cf836d7162d558d' }
            }
        }
        '043700_ulogs' = @(
            [ordered]@{ path = '/home/devcontainers/drone-sim/runtime/run_20261027_043700/px4_0/log/2026-10-26/20_37_17.ulg'; bytes = 33549960; sha256 = '1f112388c90833c6065225e0a696888d849d925307599f77e01a4a7de51a133b' }
            [ordered]@{ path = '/home/devcontainers/drone-sim/runtime/run_20261027_043700/px4_1/log/2026-10-26/20_37_16.ulg'; bytes = 31406364; sha256 = 'a8ea5072181732b03d9c884b58be01865483d6c9fba7222b85ece0e947d778b8' }
            [ordered]@{ path = '/home/devcontainers/drone-sim/runtime/run_20261027_043700/px4_2/log/2026-10-26/20_37_16.ulg'; bytes = 29668563; sha256 = '2048867a48688d5c37264db4b239234a5bab4a3d49627a7fe16715340001bb06' }
            [ordered]@{ path = '/home/devcontainers/drone-sim/runtime/run_20261027_043700/px4_3/log/2026-10-26/20_37_16.ulg'; bytes = 25052123; sha256 = '3ffcb10216bff08c52d86d402a884276ef72a396a045d8588f003270a07b1298' }
        )
        '035253' = [ordered]@{
            'companion_3.jsonl' = [ordered]@{ bytes = 72684585; sha256 = 'e2eebe792bc3b442cecb66f5cb65b6b24e8daa4b9d8cb0129909250ff2f2404f' }
            'px4_3_ulog' = [ordered]@{ path = '/home/devcontainers/drone-sim/runtime/run_20261027_035253/px4_3/log/2026-10-26/19_53_12.ulg'; bytes = 22008874; sha256 = '53e8039c1517585f5b1a300bbf374c24502de5e81e60fbedce91246d6a38b0a6' }
            note = '035253 的 companion_0/1/2 与 px4_0/1/2 ULog 当时未登记哈希，本目录不补算'
        }
    }
    limitations = @(
        '043700 未复现 035253 的导航槽卡顿：源码未改、单次运行，轨迹与接触时刻不同，不构成已修复'
        '两次 run 都有 profiler 之外的差异（运行长度、接触时刻），不能作同条件 A/B'
        'image timing 在两次 run 中都因父目录不存在而关闭，无该路数据'
        '隔离 1000-equal-density 模型的 SITL，不等同 Nano 或实物板端'
    )
    sums_file = [ordered]@{ name = 'SHA256SUMS.txt'; sha256 = (Get-Sha $sumsPath); lines = @($lines).Count }
}

$manifestPath = Join-Path $ev 'manifest.json'
$manifest | ConvertTo-Json -Depth 12 | Set-Content -LiteralPath $manifestPath -Encoding utf8NoBOM
Write-Output ("SHA256SUMS lines={0} manifest={1} bytes={2}" -f @($lines).Count, $manifestPath, (Get-Item -LiteralPath $manifestPath).Length)
