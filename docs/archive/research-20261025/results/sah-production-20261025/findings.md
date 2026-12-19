# 预建 SAH 地形索引接入定位默认路径

## 结论

- 地图 JSON 新增 `terrain_index_file`。伴随程序在该键存在时只加载预建 RMTMAP1 索引：先按
  `<索引文件名>.manifest.json` 核对源与索引的字节数和 FNV-1a 64，再按紧凑格式加载。索引缺失、
  manifest 缺失或字段不符、指纹不一致、索引结构损坏都直接启动失败并给出离线构建命令，不回退
  原始网格。
- `simulation/build_terrain_index.py` 离线生成索引与 manifest，由 `simulation/build_linux.py`
  在伴随程序构建之后调用；缓存命中即跳过，源或工具依赖变化、索引损坏时重建。工具失败或校验
  失败保留原有完整产物；索引与 manifest 各自原子替换，发布被中断只留下两者不一致的状态，由
  启动校验拒绝。
- `scripts/run_board_localization.py` 省略 `--map` 时取同一份索引并按 manifest 核对，显式
  `--map` 保持原有语义。
- 本次产出的索引与历史验收 SAH 文件逐字节相同（SHA-256 `97c4700f…fedb6`），历史 50299 射线与
  1454 记录回放的等价结论因此适用于同一份字节；本次另按新默认路径重跑了验证。

## 产物

| | 路径 | 字节 | SHA-256 |
|---|---|---|---|
| 源网格 | simulation/models/terrain/rmuc_2027/terrain_triangles.f32 | 27,967,968 | a5184e52c004b2baa0ef4db5141f4b8dc7fe86f63e16de623d05135e4050d4c6 |
| 预建索引 | simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap | 40,881,892 | 97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6 |
| 索引 manifest | simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap.manifest.json | 1,667 | 91e44cbb0b77adaab5e88d0b2dca02c8e3cae20855089a7fc619f4591e21fd34 |
| 对照中位数地图 | build/board-localization-20261024/terrain_rmuc2027.rmtmap | 40,461,668 | fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb |

索引为 RMTMAP1 v1、728,933 三角形、275,275 节点、叶上限 8；源网格 776,888 面，剔除退化面后保留
728,933 面。索引与 manifest 位于 gitignore 的地形模型目录，是运行依赖，不入库。

## 验证

1. 默认地图真实伴随程序启动：`drone_companion_runner --vehicle 0 --map simulation/maps/rmuc_2027.json
   --config simulation/config.json --runtime work/sah-production-20261025/runner-runtime --duration 0.03`
   退出码 0，启动记录见 `host/runner-startup.jsonl`。
2. 射线核对 `terrain_compact_tool verify`（原始网格 vs 新索引，13,328 个轨迹位姿 × 3 传感器 × 64
   单元 = 2,558,976 条射线）：`hit_disagree` 0、`depth_mismatch` 0、`max_abs_depth_diff_m` 0.0、
   `rms_depth_diff_m` 0.0；magic 自动识别路径与显式紧凑加载的三角形数与存储字节一致。
3. 回放量测 `board_localization_replay --emit-measurements`（start 7 s、10 s、eval-start 3 s、
   ToF 15 Hz、seed 2027、1 机、paced 1）：中位数地图与新 SAH 索引输出的量测文件逐字节相同
   （325,222 B，SHA-256 `ee7ca242…`），且与记录参考 `build/localization-realtime-host/recompute/
   frames.jsonl` 同哈希；两者的 `xy_rmse_m` 0.03692680576521179、`max_xy_error_m`
   0.13725545609129491、`samples` 1001、`xy_valid_fraction` 1.0 相同，ToF 计数同为 453 帧 /
   28,992 单元 / 7,907 有效 / 271 次融合接受 / 0 次顺序违例。
4. 缓存判定：再次运行构建脚本返回 `up-to-date`，manifest 记录的源与工具依赖 SHA-256 与当前源码
   一致。
5. 契约测试 `simulation/tests/test_terrain_index.py`：21 项通过、0 跳过，覆盖未声明索引用原始
   网格、声明合法索引走预建、相对与绝对取值、运行目录副本、缺索引、缺 manifest、源变化、索引
   损坏、schema 与 builder 严格性、索引取值指向源、工具失败保留旧产物、缓存命中不重建。工具与
   伴随程序均为本次构建产物。

## 边界

- FNV-1a 64 只做一致性核对，不构成安全承诺。SHA-256 与工具依赖源码哈希由离线构建脚本负责，
  运行期不读工具源码、不在控制循环内做哈希、不重建。
- SAH 改变包围盒内遍历顺序，共面或共边处可能取到不同但深度相同的三角形；等价结论按具体语料与
  回放窗口成立，换图或换轨迹需要重新验收。
- 以上结论为主机测量，不含板端吞吐或飞行复现。

## 运行

```powershell
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath 'D:\Robomaster code\drone'
python simulation/build_terrain_index.py --map simulation/maps/rmuc_2027.json --work-dir work/sah-production-20261025
if ($LASTEXITCODE -ne 0) { throw 'terrain index build failed' }
```
