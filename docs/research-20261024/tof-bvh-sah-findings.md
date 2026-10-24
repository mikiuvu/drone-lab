# 离线 binned-SAH 重建 BVH 实验

## 结果摘要

- 同一份 50299 条射线语料下，baseline 与 SAH 地图的 raycast 结果逐位一致（found、depth、point、normal），命中数同为 49724。
- 主机整段查询 215.40 ms → 31.05 ms（6.94x）。
- 主机与板端各 1454 条 trace：baseline 与 SAH 逐字节一致。
- 板端定位与 NPU 同板并发（单组）：定位主循环平均吞吐 91.8436 Hz → 99.9994 Hz，10 ms 截止期未满足（P99 20.445 ms、52 个 tick 计算超预算、70 次调度迟到；baseline 为 P99 157.36 ms、151、1001）。
- 新地图比 baseline 大 420224 B。
- 位一致结论仅覆盖固定语料与固定回放窗口，其他地图需另行验收。

## 地图

| | 输入 baseline | 输出 SAH |
|---|---|---|
| 路径 | build/board-localization-20261024/terrain_rmuc2027.rmtmap | build/tof-bvh-sah-20261024/sah-map/terrain_rmuc2027.sah.rmtmap |
| 字节 | 40461668 | 40881892 |
| SHA-256 | fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb | 97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6 |
| 三角形 | 728933 | 728933 |
| 节点 / 叶子 | 262143 / 131072 | 275275 / 137638 |
| 最大内部深度 / 叶深度 | 16 / 17 | 35 / 36 |
| 格式 | RMTMAP1 v1, flags=1, leaf_limit=8 | RMTMAP1 v1, flags=1, leaf_limit=8 |

构建器为 3 轴 16 bin SAH，叶上限 8；质心退化或不可分时回退到稳定中位数切分（以原 id 决序）。三角形 36 B 顶点位模式与每面 8 B 平行判定阈值按记录对搬运，不重算、不重排顶点。

结构校验：44 B 记录（三角形 36 B + 阈值 8 B）逐 original id 字节校验 0 处不一致，多重集相等；置换为双射；无叶子超过 8；children 索引恒大于 parent；无空子树；最大叶深 36 低于射线遍历栈 64 的上限。

## 主机正确性与计时

- 语料 build/tof-bvh-quality-20261024/raw-corrected-20261024-215440/bvh-rays.jsonl，50299 条，o/r/m 以 17 位有效数字读取。
- 逐射线比较 found 标志与命中后的 depth/point/normal double 位模式，并核对有限性与单位法向：found 差异 0、depth 0、point 0、normal 0、非有限 0、法向范数异常 0。
- 4 对无探针交替计时（加载与解析在计时之外，计时内仅 raycast 与命中校验和累加）：baseline 中位 215.40 ms，SAH 中位 31.05 ms；两侧命中校验和一致（201377.5225886896），命中数均 49724。

## 工作量计数

计数副本载入 SAH 地图，对同一语料统计（仅用于工作量，不作为性能结论）：

| | baseline | SAH |
|---|---|---|
| box_calls | 24877893（每射线均值 494.6） | 3757379（均值 74.7） |
| tri_tests | 6655957（均值 132.33） | 957356（均值 19.03） |
| pops_total | 13650280 | 2081324 |
| 资源上限失败 | 0 | 0 |

## 板端

固定输入：trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl，measurements build/localization-realtime-host/recompute/frames.jsonl，start 7 s，seconds 10，eval-start 3，tof-hz 15，seed 2027，vehicles 1，paced 1；并发 NPU iters 40、warmup 5。

trace 回放（riscv64 trace driver，仅切换 --map）：两次均 1454 条记录、1582872 B，SHA-256 同为 84f96075db16631869c20bfa0836cc5fa5a60037db75d6fbec458d3fc1a54cb6，逐字节一致。

并发（生产回放二进制与 UINT8 NPU 前向，单组）：

| | baseline | SAH |
|---|---|---|
| 定位主循环平均吞吐 | 91.8436 Hz | 99.9994 Hz |
| 定位进程 CPU | 81.8143% | 12.2214% |
| 定位主循环 elapsed | 10.8990 s | 10.0101 s |
| tick 计算 P99 / 最大 | 157.36 / 235.09 ms | 20.445 / 38.420 ms |
| 计算超预算 tick / 调度迟到 | 151 / 1001 | 52 / 70 |
| 估计耗时 | 10.8558 s | 1.3990 s |
| 定位 RSS（稳态） | 42236 KiB | 42732 KiB |
| 整机 CPU 占用 | 98.4977% | 31.5306% |
| NPU 端到端 | 7.4634 FPS | 7.6858 FPS |
| NPU 仅 forward 容量 | 8.4558 Hz | 8.5334 Hz |

两次并发均通过：18 个产物板端与本地 SHA-256 一致，NPU 稳态窗口严格包含于定位主循环窗口内，NPU 检测结果一致，定位 RMSE 0.0369268057652116、最大 XY 误差 0.137255456091289 与 baseline 相同。10 ms 预算未满足：P99 20.445 ms、52 个 tick 计算超预算、70 次调度迟到。板端收尾无遗留进程，根分区使用 16%。

## 复现路径

离线构建器（pwsh 7，经 WSL 运行）：

```powershell
$ErrorActionPreference = 'Stop'
$exe = '/mnt/d/Robomaster code/drone/build/tof-bvh-sah-20261024/wsl-build/sah_builder'
$in  = '/mnt/d/Robomaster code/drone/build/board-localization-20261024/terrain_rmuc2027.rmtmap'
$out = '/mnt/d/Robomaster code/drone/work/tof-bvh-sah-20261024/raw/rebuild.rmtmap'
$sum = '/mnt/d/Robomaster code/drone/work/tof-bvh-sah-20261024/raw/rebuild-summary.json'
wsl.exe --exec $exe $in $out $sum
if ($LASTEXITCODE -ne 0) { throw "sah_builder failed: $LASTEXITCODE" }
```

构建器源码与 CMake 位于 docs/research-20261024/results/tof-bvh-sah-20261024/sources/；原始摘要与 manifest 位于 docs/research-20261024/results/tof-bvh-sah-20261024/raw/；活动构建目录保留供集成于 build/tof-bvh-sah-20261024/（新地图在 sah-map/）；新阶段原始输出在 work/tof-bvh-sah-20261024/。仓库内正式离线工具由集成阶段整理。
