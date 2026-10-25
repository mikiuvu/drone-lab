# ToF 同 tick 重复几何查询的 exact-key 计数

seed 2027、10 s 固定回放（SAH map、453 帧、151 个 ToF stamp）下的只读计数。探针位于
`work/tof-batch-20261025/diag`（`work/tof-tail-20261025/diag` 副本加几何 key 计数），未修改生产源码。

## 结论

- `fuseTof` 每次调用先把本路帧写入 `tof_cache_`，再对全部新鲜未吸收帧做最多五轮 `linearize`；
  每轮遍历所有缓存帧 × 64 cell（terrain 分支即 raycast）。只有走完 `update()` 的调用才写
  `assimilated_tof_us_`，被 gate 的路径在 `update` 前返回，不改 `state_`。
- 同一 trigger stamp 内，前序调用被 gate 时 `state_.pose` 与 `state_.sim_time_us` 不变，后续调用
  第 0 轮的 `prior`、`current_rotation(prior)`、`age` 与之前调用逐位相同，旧帧观测被精确重算。
  缓存槽只增不减，重复仅限第 0 轮；第 1–4 轮从已移动的 `working` 出发，几何不同。
- 跨 stamp 不存在精确复用：`advanceTo` 推进位姿与速度，`age` 变化，`attitude_delta` 随 IMU 姿态
  历史推进而变，且到达帧会覆盖对应 sensor 槽。
- 全窗口 2948 次帧-线性化中 170 次（5.77%）与更早的几何 query 完全同 key；对应 50299 次 raycast
  中 2725 次（5.42%）可复用。
- 有界每 sensor 最近 5 pose 或 6 pose（trigger stamp 变化即清空）的命中数与全历史去重完全相同
  （170 次 / 2725 次 raycast）。全部精确重复都落在同一 stamp 内且不超过 5 个最近 pose，
  因此有界 memo 即可覆盖全部收益，不需要全历史缓存。
- 最重 stamp 775 次 raycast 可省 80 次（−10.3%）；单 stamp 节省 ≥20 / ≥40 / ≥60 / ≥80 次的
  stamp 数为 48 / 23 / 8 / 1。

## key 口径

- key = sensor、缓存帧 stamp、曝光位姿 `x/y/z`、曝光旋转 9 元素，按位比较
  （`std::array<std::uint64_t,14>`，无哈希碰撞）。
- 该 key 覆盖 `terrainObservation` 的全部实际几何输入：同一帧的 `distance_m`/`valid` 与
  `tof_mounts`/`tof_rays_` 配置固定，观测结果（含 false observation）由 key 唯一决定。
- `record` 的触发 stamp 取当前 `fuseTof` 的 `frame.sim_time_us`，不是缓存帧自身 stamp。
- 有界 memo：每 sensor 保留最近 5 或 6 个 key，trigger stamp 变化时清空。

## 计数结果

| 项 | 值 |
| --- | ---: |
| 帧-线性化（queries） | 2948 |
| 不同 key（全历史去重上界） | 2778 |
| 全历史命中（理论） | 170 |
| 全历史可省 raycast（理论） | 2725 |
| 有界命中（每 sensor 最近 5 / 6 pose） | 170 / 170 |
| 有界可省 raycast | 2725 / 2725 |
| raycast 总数 | 50299 |
| ToF stamp 数 | 151 |
| 存在节省的 stamp 数 | 102 |
| 单 stamp 最大节省 / 最大 raycast | 80 / 775 |
| 节省 ≥20/≥40/≥60/≥80/≥100 的 stamp 数 | 48/23/8/1/0 |

完整输出见 `geom-key-seed2027.json`。

## 输入与参数

| 输入 | 路径 |
| --- | --- |
| SAH map | `build/tof-bvh-sah-20261024/sah-map/terrain_rmuc2027.sah.rmtmap` |
| 真值轨迹 | `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` |
| ToF 量测 | `build/localization-realtime-host/recompute/frames.jsonl` |

参数 `--start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 0`。
ToF 量测来自仿真误差模型，相机与 ToF 未接入。

## 行为未变

同参数 trace 与归档生产参照逐字节相同：1583109 B / 1454 行 / SHA-256 `413804d4…96ef0`；
`compare-trace-core.py` 输出 `records=1454 kinds={tof:453,tick:1001} cov_lengths=[49]
missing_required=0 core_differing=0`。回放结果 `xy_rmse_m` 0.03692680576521179、input fingerprint
`de64c59c27a8162a`、tof fingerprint `df613bc18183bcbf`，均与归档一致。明细见
`trace-compare.txt`、`replay-result.json`。

## 最小优化方案与 write-set

- 方案：在 `Estimator` 内为每路 sensor 维护有界几何 query memo（≤5 个最近 pose，trigger stamp
  变化时清空）。`linearize` 命中时直接复用该帧的观测增量，不再逐 cell 调用
  `terrainObservation`/`lineObservation`。不缓存滤波结果，`update`、`assimilated_tof_us_` 与统计
  语义保持不变。
- memo 载荷需包含该帧按 cell 顺序的观测列表（残差、雅可比、法向），以便 `first_normal`/
  `independent_normals` 的地形独立性判定与 `info`/`gradient`/`count`/`sum_squared` 聚合逐位复现。
- 预期：总 raycast −5.42%，最重 stamp 775→695（−10.3%）。
- write-set：`simulation/companion/src/estimator.cpp`（必要时
  `simulation/companion/include/companion/estimator.hpp` 新增成员）；ToF 相关测试与 replay 小文档。
  不改 `terrain`/`map`/`CMakeLists`/`runner`/`report`。

## 证据文件

| 路径 | 内容 |
| --- | --- |
| `geom-key-seed2027.json` | 探针计数输出 |
| `replay-result.json` | 该次回放的驱动结果 |
| `trace-compare.txt` | trace 逐字节与 core 字段对照 |
| `sources/estimator-geomkey.diff` | 相对 `tof-tail-20261025` diag 副本的探针改动 |
| `sources/CMakeLists.txt` | 探针构建配置（含 trace 驱动目标） |