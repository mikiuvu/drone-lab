# ToF 地形 BVH 遍历质量诊断

## 结论

在固定窗口（`--start 7 --seconds 10 --eval-start 3`，seed 2027，vehicles 1）下，共 50299 条射线、
命中 49724 条、best 更新 67345 次；遍历计数已在逐射线语料与聚合两份产物上完整复核。地形为
`terrain_rmuc2027.rmtmap` 的中位数二分 BVH：叶子上限 8，深度 root=0、内部最深 16、叶子最深 17。

- 兄弟包围盒 128121/131071（97.75%）非空相交，其中 121983 个（93.07%）为正体积重叠，6138 个接触，2950 个分离（2.25%）。
- 按本树已知最终命中深度衡量：进入深度超过该深度的叶子 157124 个（占 1201918 个叶子出栈的 13.07%），
  这些叶子内的三角形测试 868087 次（占 6655957 次的 13.04%）。该口径只描述本树在该窗口的表现，
  不表示其余部分不可优化。
- 诊断只读：未修改 production，未连接板端。

## 输入与产物

| 项 | 路径 | 字节 | SHA-256 |
| --- | --- | ---: | --- |
| 地形 map | `build/board-localization-20261024/terrain_rmuc2027.rmtmap` | 40461668 | `fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb` |
| 轨迹 | `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` | 2722432 | `245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa` |
| ToF 帧 | `build/localization-realtime-host/recompute/frames.jsonl` | 325222 | `ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5` |
| 逐射线语料 | `build/tof-bvh-quality-20261024/raw-corrected-20261024-215440/bvh-rays.jsonl` | 16296408 | `bcc48a029a854a64fa96a9682fbe01ecf75efe31476118926e57059f124491da` |
| 计数副本源码 | `results/tof-bvh-quality-20261024/sources/terrain_bvhprobe.cpp` | 30286 | `fd775ee1df3a52dfc70d11e59d0a610656e23b12fa9d0722efca7faeae12dde5` |
| 树分析脚本 | `results/tof-bvh-quality-20261024/sources/analyze_tree.py` | 10786 | `cc582deb999e4cd6afce1ef017e2bf0bdae00ce6608ac0316fe86497913b65d9` |
| 复现用二进制 | `build/tof-bvh-quality-20261024/wsl-build/bvh_replay` | 557488 | `f3d36d65ab7597c1c1b178ff8892af8056085985f652df77fcc11a2db68af97f` |

计数副本保留 production `simulation/companion/src/terrain.cpp`（`bd8a04a44c2eb7e3…`）的同一几何、平行阈值、
建树与遍历顺序，仅增加计数。同一固定输入下核聚合结果与 production 回放一致：`xy_rmse_m` 0.0369268057652118、
tof `frames` 453、`fused_accepted` 271、`cells_valid` 7907、`input_fingerprint_fnv1a64` `de64c59c27a8162a`、
`tof_fingerprint_fnv1a64` `df613bc18183bcbf`（对照 `build/localization-realtime-host/new-baseline/result.json`）。
语料 15 MB 与构建产物只留在 `build/`，不入库。

## 计数口径

- `raycast_calls`：`TerrainMap::raycast` 调用次数；`found`：返回命中的次数。
- `box_calls` / `box_true`：包围盒 slab 测试次数 / 返回相交的次数（含根与两个子节点）。
- `pops_total`：栈出栈次数；`internal_pops` 出栈且为分支节点；`leaf_pops` 出栈且为叶子（对该叶子三角形求交）；
  `pruned_pops` 出栈时进入深度已超过当时 best、直接跳过。`pops_total = internal_pops + leaf_pops + pruned_pops`。
- `tri_tests`：叶子内实际进入 Möller–Trumbore 的三角形次数。
- `final_hit_depth_caliber`：命中深度确定后，按“已知最终命中深度”分类——`leaf_entry_le_final_best` 进入深度 ≤ 最终 best，
  `leaf_entry_gt_final_best` 反之；`tri_tests_entry_*` 是对应的三角形测试数；`gt_final_best_before/after_first_hit_*`
  再把超过者按出栈时是否已有命中拆分。仅描述本树，不表示其他加速结构的理论下界。
- 直方图为非累积上界桶 `(lower_exclusive, upper_inclusive]`，最后一桶为溢出桶。

## 关键计数

| 计数 | 值 | 计数 | 值 |
| --- | ---: | --- | ---: |
| `raycast_calls` / `found` | 50299 / 49724 | `tri_hits` = `best_updates` | 67345 |
| `box_calls` / `box_true` | 24877893 / 13650280 | `tri_tests` | 6655957 |
| `pops_total` | 13650280 | `internal_pops` | 12413797 |
| `leaf_pops` | 1201918 | `pruned_pops` | 34565 |
| `pruned_internal` / `pruned_leaf` | 31093 / 3472 | `root_miss`/`node_limit`/`stack_limit` | 0 / 0 / 0 |
| 三角形平行拒绝 | 1 | 重心拒绝 | 6507238 |
| 命中在起点前拒绝 | 29 | 命中在 best 之后拒绝 | 81344 |
| `leaf_entry_le_final_best` | 1044794 | `leaf_entry_gt_final_best` | 157124 |
| `tri_tests_entry_le_final_best` | 5787870 | `tri_tests_entry_gt_final_best` | 868087 |

逐射线（50299 条）：`box_calls` 均值 494.6002、p99 1001、max 1681；`pops_total` 均值 271.3827、max 967；
`internal_pops` 均值 246.8001、max 840；`leaf_pops` 均值 23.8955、max 160；`tri_tests` 均值 132.3278、p99 392、max 891；
`pruned_pops` 均值 0.6872、max 9；`stack_max` 均值 9.1328、max 16。均值取自 `bvh-counts.json` 的 `per_ray` 字段。

## 树与包围盒

内部节点 131071、叶子 131072，全部叶子深度 17（桶 `(16,17]`）、叶内三角形 5 或 6（桶 `(4,6]`），叶子均大小 5.5613。
根包围盒 28.0000 × 16.0031 × 3.7990 m。零体积节点 2590（其中叶子 2189）、零面积节点 0。

叶子盒表面积均值 0.2273 m²、p50 0.0026、p99 2.1746、max 1086.3535；叶子盒表面积/叶内三角形面积和
均值 75.2191、p99 836.2603、max 386491.8089。兄弟盒关系按各轴有符号交集长度判定：
`any(signed < 0)` 为分离，`any(signed == 0)` 为接触，`all(signed > 0)` 为正体积重叠。
非空相交时交集面积/较小孩子面积（128121 个）均值 0.7365、p50 0.8495；正体积重叠时交集体积/较小孩子体积
（121983 个）均值 0.6742、p50 0.7890；两个孩子表面积和/父表面积均值 1.1933、max 2.0。零面积、零体积分母
分别排除 0 与 0 个。

`analyze_tree.py --selftest` 通过：x 分离但 y/z 重叠的兄弟对判为 `disjoint`（signed `[-1,2,2]`），
面接触判为 `touch`（signed `[0,2,2]`），正重叠判为 `positive_overlap`。分离判定先看有符号交集是否 `any < 0`，
不对 clamp 后的面积取正判定。

## 内存

紧凑 map 文件 = 40 B 头 + 728933×36 B 三角形 + 262143×32 B 节点 + 728933×8 B 平行阈值 = 40461668 B，
与文件大小一致。加载后 `order_` 已释放，`storageBytes` = 26241588 + 8388576 + 5831464 = 40461628 B（38.59 MiB）。
节点 32 B = 6×float 包围盒 + 4 B `first` + 4 B `second`。`bvh-replay.json` 记录的 RSS（载入地图后 43228 KiB、
稳态 51032 KiB、峰值 52888 KiB）含进程基线与逐射线诊断记录开销，不是 production 内存指标。

## 复现

以下脚本在 pwsh 7 下执行，产物写入新的 `build/tof-bvh-quality-repro-<时间戳>/`，不覆盖任何归档或旧 `raw/` 结果。

```powershell
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath 'D:\Robomaster code\drone'
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$out = "build/tof-bvh-quality-repro-$stamp"
New-Item -ItemType Directory -Force -Path $out | Out-Null
$src = 'docs/research-20261024/results/tof-bvh-quality-20261024/sources'
$wslRepo = '/mnt/d/Robomaster code/drone'

# 计数副本与回放：WSL Ubuntu-22.04, g++ 11.4.0, Release；-S 直接指向归档 sources，不复制 build
wsl.exe -d Ubuntu-22.04 --cd $wslRepo --exec cmake -S $src -B "$out/wsl-build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
if ($LASTEXITCODE -ne 0) { throw "cmake configure failed: $LASTEXITCODE" }
wsl.exe -d Ubuntu-22.04 --cd $wslRepo --exec cmake --build "$out/wsl-build" -j 8
if ($LASTEXITCODE -ne 0) { throw "cmake build failed: $LASTEXITCODE" }
wsl.exe -d Ubuntu-22.04 --cd $wslRepo --exec env BVH_RAYS_OUT="$out/bvh-rays.jsonl" BVH_COUNTS_OUT="$out/bvh-counts.json" "$out/wsl-build/bvh_replay" --map build/board-localization-20261024/terrain_rmuc2027.rmtmap --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl --measurements build/localization-realtime-host/recompute/frames.jsonl --output "$out/bvh-replay.json" --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 1
if ($LASTEXITCODE -ne 0) { throw "probe replay failed: $LASTEXITCODE" }

# 静态树/包围盒分析：纯标准库
wsl.exe -d Ubuntu-22.04 --cd $wslRepo --exec python3 $src/analyze_tree.py --selftest
if ($LASTEXITCODE -ne 0) { throw "analyze_tree selftest failed: $LASTEXITCODE" }
wsl.exe -d Ubuntu-22.04 --cd $wslRepo --exec python3 $src/analyze_tree.py build/board-localization-20261024/terrain_rmuc2027.rmtmap "$out/bvh-tree-signed.json"
if ($LASTEXITCODE -ne 0) { throw "analyze_tree failed: $LASTEXITCODE" }
```

语料求和与聚合计数的一致性、以及每行 `pops == ip + lp + pp`，见 `raw/validation.json`（50299 行，全部 true，
0 处恒等式违例）；最坏射线（`tri_tests` 前 10、`leaf_pops` 前 5）见 `raw/worst-rays.json`。
`raw/bvh-tree-signed.json` 由上述 `analyze_tree.py` 生成，结构与计数逐项可复算；统计量按该脚本排序后
左到右求和得到，末位随求和算法/平台可能有 1e-15 量级差异，本报告只取 4 位小数。

## 限制与下一步

1. 计数构建用于工作量统计，不用于性能比较。
2. 遍历按进入深度升序处理、较近子树后压先出；命中更新用 `d > best` 拒绝，`d == best` 不拒绝，因此等距时后测试到的
   三角形覆盖先测试到的。重排三角形或改变子树顺序会改变等距命中的最终选中面与法向，不能假设逐位等价。
3. 静态重叠口径基于有符号交集长度；薄面/平面节点的体积比为 0 分母，已单独计数排除。

下一步只推荐一个方向：离线 binned SAH 构建器。保持三角形几何、平行阈值、求交 kernel 与叶子上限 8 不变，
仅替换内部节点的划分选择；先在 baseline 语料上记录每射线的命中三角形编号、命中深度、交点与法向，再与
新 map 的同精度语料逐条对比 `found`/`depth`/`point`/`normal` 与失败计数，并明确重排后等距 tie 语义的影响。
