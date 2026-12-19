# ToF 长尾与 phase 证据

`manifest.json` 列出本目录所有证据文件（不含 manifest 自身）的 bytes 与 SHA-256；
上级 `tof-tail-evidence.json` 汇总输入、窗口、控制项、主结果和板端准备状态。
`copy-origins.json` 记录逐字节复制文件的原始仓库路径。

| 目录 | 内容 |
| --- | --- |
| `raw/diag/` | 453 次调用的探针记录、控制输出与分布 |
| `raw/phase/` | 六份完整精度 trace、file/synth JSON、默认同步控制、工作量计数 |
| `raw/reference/` | 旧主机 trace、生产同步量测、既有板端 manifest |
| `raw/input-and-accuracy-s*.txt` | 三种子的输入一致性、全窗口精度与失效段复算 |
| `measurements/` | 三种子 × sync/phase 的六份 450 帧量测 |
| `inputs/` | 精度复算使用的完整真值轨迹 |
| `sources/diag/` | 计数版估计器、地形、探针声明与 CMake |
| `sources/phase/` | scheduler、分析脚本与 host/board CMake、co driver |
| `sources/reference/` | 默认同步对照的 trace driver 源码 |
| `board-prepared/` | RISC-V ELF、构建参数、ISA、co diff、help、本地参数校验 |

## 复核现有数据

在仓库根目录使用 PowerShell 7 执行；以下命令只读取归档数据，不运行模拟或连接板端。
Python 解释器为仓库 `.venv/Scripts/python.exe`。

```powershell
$ErrorActionPreference = 'Stop'
$evidenceRoot = 'docs/research-20261025/results/tof-tail-20261025'
& '.venv/Scripts/python.exe' "$evidenceRoot/sources/phase/compare-trace-core.py" "$evidenceRoot/raw/phase/eq-production.trace.jsonl" "$evidenceRoot/raw/phase/eq-phase0.trace.jsonl"
if ($LASTEXITCODE -ne 0) { throw 'default core comparison failed' }
foreach ($seed in @(2027,4099,6151)) {
    & '.venv/Scripts/python.exe' "$evidenceRoot/sources/phase/analyze-phase.py" "$evidenceRoot/inputs/truth_evaluation_only.jsonl" "$evidenceRoot/raw/phase/trace-sync-s$seed.jsonl" "$evidenceRoot/raw/phase/trace-phase-s$seed.jsonl" 10
    if ($LASTEXITCODE -ne 0) { throw "input/accuracy comparison failed seed=$seed" }
}
```

默认控制须为 1454 条记录：1001 tick、453 ToF、cov 宽度 49、0 差异。三种子各为
1000 tick、输入差异 0。参数 `10` 指二级诊断的绝对起点 10 s，不改变全窗口主结果。
核心比较仅排除新增 IMU/height 输入字段；pose、velocity、49cov 和 FusionReport 全字段均参与。

## 重建环境与原始运行参数

源码副本保留原来的工作路径。重建时将 `sources/diag/`、`sources/phase/` 分别恢复到
`work/tof-tail-20261025/diag/`、`work/tof-tail-20261025/phase/`；已有不同内容文件不覆盖。
co driver 的 `parents[4]` 是针对原 work 路径计算，不能直接从本归档路径启动板端入口。
分析脚本可以直接使用上面的归档路径运行。

生产 companion 与 `tof_error_model.hpp` 使用实验起点 `efbb24d` 的版本，其内容哈希见
上级 evidence；参考 trace driver 使用 `sources/reference/replay_trace.cpp`，对应仓库
`docs/research-20261024/results/tof-ray-prefilter-20261024/sources/trace/replay_trace.cpp`。
共享 CMake 保持原样。

Host 环境为 WSL Ubuntu-22.04、g++ 11.4.0、CMake Release、Eigen3 与 nlohmann_json。
在恢复后的 `phase` CMake 项目配置并构建 `phase_replay`、`production_replay`，诊断用
`phase_tail_replay` 或 `diag` 项目的 `tail_replay`。CMake 中仓库路径为
`/mnt/d/Robomaster code/drone`。主机运行配置留在 `sources/phase/run-phase-ab.ps1`。

主精度实验参数为 `--start 7 --seconds 9.99 --eval-start 3 --tof-hz 15 --vehicles 1 --paced 0`，
seed 为 2027/4099/6151，phase 为 0 或 0.3333333333333333。先以 `--emit-measurements` 生成
相应文件，再用 `--measurements` 回放；`--trace` 输出逐调用与逐 tick 的完整记录。
默认等价与长尾诊断使用 seconds=10、seed=2027，分别为 paced=0/1。
输入 map 的完整路径及 SHA-256 在上级 evidence；40.9 MB map 复用既有文件，未重复归档。

RISC-V 工具链与全部实际 flags 保存在 `board-prepared/build/CMakeCache.txt`、`build.ninja`。
编译器为 `/home/devcontainers/.local/share/drone-lab-toolchain/gcc/riscv64-linux-musl-x86_64/bin/riscv64-unknown-linux-musl-g++`，
include 为 `/home/devcontainers/.cache/drone-research-riscv64/include`，Eigen3 配置目录
`/usr/share/eigen3/cmake`，nlohmann_json 配置目录 `/usr/lib/cmake/nlohmann_json`。
PowerShell 向 CMake 传递编译器时使用完整 token `"-DCMAKE_CXX_COMPILER=$gxx"`。

六份精度 trace、量测、真值与原始结果都在本目录；无需 NAS 即可复算主机精度和有效率。
带探针耗时只作归因，phase 精度存在 tradeoff。板端准备材料不构成 phase co 实测结果。
