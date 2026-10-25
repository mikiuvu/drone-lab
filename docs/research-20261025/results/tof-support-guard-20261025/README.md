# ToF 地形支持保留门限

## 缺陷

`run_20261025_133204` 中 0 号一次 ToF 地形 ICP 把融合状态 XY 移动 0.1087 m，真值插值误差
由 0.0246 m 变为 0.0880 m：位移让出了与静态地图一致的初始支持，剩下的少数关联点自身残差
很小，因此残差 RMS 与信任域门限都没有拦下这次更新。离线关联核对见
`docs/research-20261025/results/landing-association-20261025/README.md`：近似口径下形成观测的
cell 由 21 降到 10，生产日志该次更新最终 `inliers=11`。该核对是常值姿态近似，不是逐位 EKF 重放。

## 改动

`simulation/companion/src/estimator.cpp`：地形 ICP 记录每次线性化真正贡献观测的 (sensor,cell)
集合，比较首次与末次线性化；位移仍在信任域内但保留数不足初次支持 80% 时以
`terrain_support_retention_gate` 拒绝，不更新状态、协方差、绝对参考与已融合时间。
地形分支的末次线性化即接受位姿：收敛或到达第五轮都不再施加该步，最多移动 4 次，避免被检查的
支持与残差对应上一轮位姿；点到线匹配保持原有流程与五次移动。`bounded_recovery` 的既有候选
门槛与截断流程未改动。

`simulation/companion/include/companion/types.hpp` 增加 `support_initial`、`support_retained`
与截断前的有符号 `fit_dx_m`、`fit_dy_m`；`simulation/companion/src/runner.cpp` 的 tof 融合日志
同步输出这四个字段，候选位姿可由 `prior + (fit_dx_m, fit_dy_m, fit_yaw_rad)` 重建后逐 cell 复核。

`simulation/tests/test_companion.cpp` 增加两条回归：区域远端回波导致支持流失时拒绝，且拒绝不
改变位姿、协方差与绝对参考，下一帧干净输入仍可融合；有偏初值下的正常纠偏仍被接受并把误差降到
亚厘米级。两条都用同一套生产门限独立重算候选位姿的观测数与残差 RMS。

## 验证

主机为 WSL Ubuntu-22.04，g++ 11.4.0，Eigen 3.4；CMake 配置 `RelWithDebInfo`、
`COMPANION_WITH_OPENCV=ON`、`COMPANION_WITH_CVI_NPU=OFF`、`COMPANION_BUILD_TESTS=ON`、
`COMPANION_BUILD_LOAD_TEST=ON`。

| 命令 | 结果 |
| --- | --- |
| `cmake --build /home/devcontainers/drone-sim/build-companion -j 2` | exit 0，全目标含 runner 与 IO/worker 测试重链 |
| `ctest --test-dir /home/devcontainers/drone-sim/build-companion --output-on-failure` | 23/23 通过，77.6 s |
| `cmake --build /home/devcontainers/drone-sim/build-companion-rv -j 2` | exit 0，riscv64-musl 交叉编译 runner 与 core |

命令原文与输出见 `raw/full-build.log`、`raw/full-ctest.log`、`raw/runner-build.log`、
`raw/rv-crossbuild.log`，新增用例见 `raw/targeted-tests.log`。

## 诊断与已知限制

`sources/support_guard_diagnostic.cpp` 链接生产 `estimator.cpp` 与 `terrain.cpp`，对三类输入
逐 cell 重算报告口径，输出见 `raw/support-guard-diagnostic.log`：

| 输入 | 结果 |
| --- | --- |
| 前三行 24 个 cell 远端回波 | 支持 64→48，`terrain_support_retention_gate` 拒绝；候选位移 0.0362 m；报告 RMS 0.0666 与独立重算完全一致 |
| 初值 x 偏 0.12 m，输入与地图一致 | 接受；候选位姿距真值 3.0e-9 m；后验 XY 误差 0.0029 m |
| 左侧三列 24 个 cell 远端回波 | 支持 64→56（保留 87.5%）仍被接受；候选位移 0.1204 m；后验 XY 误差 0.1157 m |

第三类是本次改动未覆盖的已知反例：80% 保留门限只拦截支持大幅流失的一类错误关联，区域性偏差
造成的错误仍会通过。该反例仅保留在诊断 fixture 与日志中，默认测试不要求错误复现；后续修正后
再补"误差受限或拒绝"的正向回归。

`sources/estimator_instrumented.cpp` 与 `sources/scene_probe.cpp` 是逐轮记录线性化步长与支持数的
诊断副本，输出见 `raw/probe-instrumented.log`：该走廊场景在第五轮线性化后仍有 1.7e-5 的步长，
说明末步口径在实测中会被触发。

## 文件

- `sources/support_guard_diagnostic.cpp`：三类输入诊断 fixture 与逐 cell 重算。
- `sources/scene_probe.cpp`、`sources/estimator_instrumented.cpp`：逐轮线性化记录使用的探针与
  打印副本。
- `raw/`：构建、CTest、交叉编译、诊断与逐轮记录。
- `manifest.json`：本目录文件的 bytes 与 SHA-256。
