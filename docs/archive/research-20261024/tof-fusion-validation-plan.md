# ToF 融合优化的最小可复现实验方案

## 目标

在固定输入下，ToF 融合改动不得改变定位结果与逐 tick 融合判定，并量化其在板端单机与 NPU 同板并发下的代价。

## 固定输入

baseline 源码锚点为 `5810faa`。下表输入保持不变，运行前逐一复核 SHA-256，任一项不符即停止。

| 输入 | 路径 | bytes | SHA-256 |
| --- | --- | ---: | --- |
| 地形 map | `build/board-localization-20261024/terrain_rmuc2027.rmtmap` | 40461668 | `fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb` |
| 真值轨迹 truth | `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` | 2722432 | `245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa` |
| 预生成 ToF 量测 file | `build/localization-realtime-host/recompute/frames.jsonl` | 325222 | `ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5` |
| NPU 模型 model | `build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel` | 7664408 | `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| NPU 测试帧 frame | `build/npu-handoff/tpumlir/armor_frame_rgb.bin` | 921600 | `62c47fe710194f8382e7e9252e27ac7c345f48163abe97fe21dec7c7a42e432f` |
| NPU runner（前后同一份） | `build/board-coexistence-riscv64/npu_forward_runner` | 89448 | `55bb42cd5fd2b37a567cbe466e92edc1457e4106a6e8d3d905cd921be7c24666` |

baseline 融合源码：`simulation/companion/src/estimator.cpp` `b0c52039916afcc0ad7fcdbea186bb5b70d34c503016d8babda110e60a35d262`、
`simulation/companion/include/companion/estimator.hpp` `649c7272a22cee52456083449f6e178c710b162137c11b4b1dccda796d796669`、
`simulation/companion/include/companion/types.hpp` `ffc3ea8188a600fb6ff52bdf25d473764176ee7e92f2f339edca3edbf84a8c24`。
baseline 回放源码：`simulation/research/board_localization_replay.cpp` `73f1e1cef54b34c690c341ba54b91c316c4dcf5adc94316082eadcd494ee33ad`。

## 构建

baseline 从干净 `5810faa` 检出构建，候选从候选树构建，两者使用同一配置与参数，唯一差异是融合源码。以下命令取自记录在案的 baseline 构建缓存。`$sourceLinux` 为仓库内 CMake 源目录；`$hostBuildLinux` 与 `$rvBuildLinux` 填实际使用的独立构建目录，baseline 与候选各一个，互不覆盖。

主机（x86-64，来源 `simulation/research/build/CMakeCache.txt`）：

```powershell
$ErrorActionPreference = 'Stop'
$sourceLinux    = '/mnt/d/Robomaster code/drone/simulation/research'
$hostBuildLinux = 'REPLACE_WITH_HOST_BUILD_DIR'
& wsl.exe --exec cmake -S $sourceLinux -B $hostBuildLinux -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
if ($LASTEXITCODE -ne 0) { throw "configure failed: $LASTEXITCODE" }
& wsl.exe --exec cmake --build $hostBuildLinux -j --target board_localization_replay
if ($LASTEXITCODE -ne 0) { throw "build failed: $LASTEXITCODE" }
```

板端（riscv64-musl，来源 `build/research-riscv64/CMakeCache.txt` 与 `build/localization-realtime-riscv64/CMakeCache.txt`；无 cmake toolchain 文件，`CMAKE_EXE_LINKER_FLAGS` 为空）：

```powershell
$ErrorActionPreference = 'Stop'
$sourceLinux  = '/mnt/d/Robomaster code/drone/simulation/research'
$rvBuildLinux = 'REPLACE_WITH_RV_BUILD_DIR'
$rvCompiler   = '/home/devcontainers/.local/share/drone-lab-toolchain/gcc/riscv64-linux-musl-x86_64/bin/riscv64-unknown-linux-musl-g++'
$rvInclude    = '/home/devcontainers/.cache/drone-research-riscv64/include'
& wsl.exe --exec cmake -S $sourceLinux -B $rvBuildLinux -DCMAKE_SYSTEM_NAME=Linux -DCMAKE_SYSTEM_PROCESSOR=riscv64 "-DCMAKE_CXX_COMPILER=$rvCompiler" "-DCMAKE_CXX_FLAGS=-I$rvInclude" -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "configure failed: $LASTEXITCODE" }
& wsl.exe --exec cmake --build $rvBuildLinux -j --target board_localization_replay
if ($LASTEXITCODE -ne 0) { throw "build failed: $LASTEXITCODE" }
```

记录 baseline 与候选的二进制、三个融合源码文件与回放源码的 bytes 与 SHA-256，以及编译器版本与完整命令。

## 主机逐 tick 等价

逐 tick 状态与每条 `FusionReport` 由独立测试 driver 产出：driver 链接同一份估计器源码，不改 production API 只为追踪，driver 与结果路径一并写入证据目录。`FusionReport` 全字段（`simulation/companion/include/companion/types.hpp:236`）为 accepted/stale/gated/degenerate/inliers/innovation_norm/fit_rank/fit_translation_m/fit_yaw_rad/bounded_recovery_requested/recovery_gate/reason；ToF 的 `innovation_norm` 为残差 RMS，单位 m。

输入同固定表（map/truth/file），参数 `--start 7 --seconds 10 --eval-start 3 --tof-hz 15 --vehicles 1 --seed 2027`。baseline 与候选逐条比较，默认要求全字段一致。

同时逐位比较聚合字段：`tof.fused_accepted`、`tof.frames`、`tof.cells`、`tof.cells_valid`、`tof.order_violations`、`tof_fingerprint_fnv1a64`、`input_fingerprint_fnv1a64`、`vehicles`、`xy_rmse_m`、`max_xy_error_m`、`xy_valid_fraction`、`samples`、`input_model.noise_draw_order`。

## 板端最小方案

`scripts/run_board_coexistence.py` 各跑一次，baseline 一次、候选一次，均用固定 map/truth/file 与同一 model/frame/runner，`--paced 1`。每次运行含 solo 定位、solo NPU 与并发三组，两次输出目录不同。

每次运行必须通过 `npu_window_strictly_inside_localization`（NPU 稳态窗口严格包含在定位主循环窗口内）与产物完整性判定。跨两次运行比较 solo-loc 与 co-loc 的精度、指纹与融合计数，以及 co 的逐进程 CPU 与整机 CPU；NPU 侧两次应一致。

仅当候选收益与运行间噪声或温度漂移同量级时，按反序（候选先、baseline 后）再各跑一次。

## 指标口径

各项分别报告，任一单项不达标都不能由其它项的均值或 RMSE 覆盖。

- 尾延迟：`timing.tick_compute_ms` 的 p95/p99/max、`timing.schedule_lag_ms` 的 p95/p99/max、`timing.final_schedule_lag_ms`。
- 截止期：定频迟到 `loop.deadline_misses` / `timing.schedule_deadline_misses`，与单 tick 计算超 10 ms 的 `loop.compute_over_budget_ticks` / `timing.over_budget_ticks` 分列。
- 平均吞吐：`loop.ticks_per_second`；`estimator_ticks_per_second` 是容量指标，不作实时频率。
- CPU：进程自身的 `timing.cpu_user_plus_sys_s` 与 `cpu_fraction_of_wall`；coexistence 的 `derived.concurrent_localization_process_cpu`、`concurrent_npu_process_cpu`（按 `/proc/<pid>/stat`）与 `concurrent_machine_cpu`（整机）分开，不相加。
- 精度：`xy_rmse_m`、`max_xy_error_m`、`xy_valid_fraction`、`samples`。

## 判定

- 等价门槛：主机逐 tick 状态与 `FusionReport`、板端 solo-loc 与 co-loc 的定位结果、指纹与融合计数全字段一致。
- 出现任何差异：报告差异上限（字段、最大偏差、条数与 tick 位置）并暂停等价结论，不自动放行。
- 代价：coexistence 的尾延迟、截止期、吞吐与 CPU 分列报告，相对 baseline 不劣化，或劣化被量化并说明。

## 关键审查发现

1. `scripts/run_board_coexistence.py` 只接受单个 `--localization-binary`，没有 `--baseline/--new`，A/B 需要两次运行。
2. coexistence 脚本每次含 solo 定位、solo NPU 与并发三组，可一次覆盖单机与并发；`--measurements` 必填、`--paced` 默认 `1`、`--seed` 默认 `2027`；输出目录必须为空；`checks["valid"]` 硬性要求 NPU solo 与并发逐项一致、产物完整。
3. `scripts/run_board_localization_ab.py` 是现成的 solo A/B 入口，但采样不到逐进程与整机 CPU，也不跑 NPU 并发，本方案不采用。
4. `board_localization_replay.cpp` 只输出聚合字段与指纹，不输出逐 tick 状态，也不输出逐条 `FusionReport`；逐 tick 证据必须由独立测试 driver 链接同源码产出，不改 production API 只为追踪。
5. 现有 raw 数据可复用为单二进制参考：`docs/research-20261023/results/board-coexistence-20261024/run-20261024-175709/manifest.json` 有 16 个采样点、`checks` 全 true、`derived` 含逐进程与整机 CPU。同目录顶层 `manifest.json` 是更早一次尝试（并发启动阶段 PID 解析失败，只有两个 solo 结果与定位 `begin` 事件），只作记录。
6. baseline 必须从干净 `5810faa` 检出构建，避免未提交改动进入 baseline。

## 资源

板端为独占资源，同一时间只由一个任务独占使用。
