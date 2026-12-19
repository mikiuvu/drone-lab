# ToF 地形自适应鲁棒尺度集成：静态通过、动态未通过后撤回

候选改动（commit `caa358e`）在生产 `estimator.cpp` 的地形点到面分支先按既有门限收集观测，
再用残差中位尺度 `c=max(sigma, median(|r|)/Φ⁻¹(0.75))`（`Φ⁻¹(0.75)=0.6744897501960817`，
`sigma=0.035`）自适应加权；点到线分支保持原 Huber 即时累计，信任域、支持保留门限、普通 5 轮 ICP
循环与 bounded recovery 确认流程不变。完整 diff 见 `sources/candidate-change.diff`。

## 构建与测试

| 阶段 | host 2 target | host ctest | RV core/runner |
| --- | --- | --- | --- |
| 候选 `caa358e` | exit 0 | 23/23 通过 | exit 0 |
| 恢复 `caa358e^` | exit 0 | 23/23 通过 | exit 0 |

日志前缀 `host-*` / `rv-*` 为候选，`restored-*` / `restored-rv-*` 为恢复后（不覆盖候选日志）。
host 为 RelWithDebInfo（`/home/devcontainers/drone-sim/build-companion`），
RV 为 riscv64-linux-musl（`/home/devcontainers/drone-sim/build-companion-rv`）。

## 动态验收与撤回

候选在一次默认四机 SITL 中物理判定未通过（`run_20261025_221944`，ABORTED，mission_not_complete，
2 号机归位 XY 7.85 m），见 `docs/research-20261025/results/landing-adaptive-20261025`。据此把
`simulation/companion/src/estimator.cpp` 与 `simulation/tests/test_companion.cpp` 恢复到
`caa358e^`（已验证的 Huber 权重 + 支持保留门限），撤回提交 `b4dd25b`；候选历史 `caa358e` 与
实验文件保留。恢复后 `estimator.cpp` SHA-256 `d11ae9c0…`、`test_companion.cpp` SHA-256 `2f7658c4…`。

## 迭代与容量计数口径

- 普通 ICP 循环每次 `fuseTof` 最多 5 轮 linearize；超信任域的 bounded recovery 在截断位姿额外
  执行 1 次 linearize，故单次 `fuseTof` 可到 6 次。
- 每轮最多访问 192 个 cell（3 缓存 × 64）。观测收集数组 `std::array<LineObservation,192>`
  （sizeof 56，10752 B）与排序数组 `std::array<double,192>`（1536 B）两数组 sizeof 合计 12288 B，
  未计其它局部对象与编译器栈布局。

## 文件

- `sources/candidate-change.diff`：候选对两文件的完整 diff。
- `logs/`：候选与恢复后的定向构建、2 target、全量构建、23 ctest 与 RV 构建的原始输出及退出码。
- `scripts/run-host.ps1`、`scripts/run-rv.ps1`、`scripts/wsl-capture.ps1`：实际构建/测试命令载体与 `wsl.exe --exec` 捕获封装。
- `manifest.sha256`：本目录逐文件 SHA-256 与字节数。
