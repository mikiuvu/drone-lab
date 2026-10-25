# ToF 同 tick 重复几何查询的 exact-key 计数

seed 2027、10 s 固定回放（SAH map、453 帧、151 个 ToF stamp）下的只读计数。探针位于
`work/tof-batch-20261025/diag`（`work/tof-tail-20261025/diag` 副本加几何 key 计数），未修改生产源码。
结论只适用于本窗口与本回放驱动的消费顺序。

## 结论

- `fuseTof` 每次调用先把本路帧写入 `tof_cache_`，再对全部新鲜未吸收帧做最多五轮 `linearize`；
  每轮遍历所有缓存帧 × 64 cell（terrain 分支即 raycast）。只有走完 `update()` 的调用才写
  `assimilated_tof_us_`；在 `update` 前返回的路径不写该时间戳，也不更新 `state_`。
- 同一 trigger stamp 内，前序调用在 `update` 前返回时，后续调用不再推进时间：`advanceTo` 已使
  `state_.sim_time_us` 等于该 stamp，再次调用直接返回。因此后续调用第 0 轮的 `prior`、
  `current_rotation(prior)`、`age` 与之前调用逐位相同，旧帧观测被精确重算。缓存槽只增不减，
  本窗口内重复只出现在第 0 轮；第 1–4 轮从已移动的 `working` 出发，几何不同。
- 本窗口内跨 stamp 未出现精确复用：`advanceTo` 推进位姿与速度，`age` 变化，`attitude_delta`
  随 IMU 姿态历史推进而变，且到达帧会覆盖对应 sensor 槽。该结论限于本窗口，不外推到其他输入。
- 全窗口 2948 次帧-线性化中 170 次（5.77%）与更早的几何 query 完全同 key；对应 50299 次 raycast
  中 2725 次（5.42%）可复用。
- 有界每 sensor 最近 5 pose 或 6 pose（trigger stamp 变化即清空）的命中数与全历史去重完全相同
  （170 次 / 2725 次 raycast）。本窗口内全部精确重复都落在同一 stamp 内且不超过 5 个最近 pose。
- 最重 stamp 775 次 raycast 可省 80 次（−10.3%）；单 stamp 节省 ≥20 / ≥40 / ≥60 / ≥80 次的
  stamp 数为 48 / 23 / 8 / 1。

## 消费顺序

本计数来自 `simulation/research/board_localization_replay.cpp`：它在每个 tick 处理所有到期曝光，
同一 stamp 的三路帧连续三次调用 `fuseTof`，构成上面的重复来源。

真实 `simulation/companion/src/runner.cpp` 的消费顺序不同：`navigation_due` 每 ≥20 ms 成立一次
（`runner.cpp:793`），每个成立周期只 `tof_queue.take()` 一帧（`runner.cpp:1429`；`LatestTof::take`
返回最早待处理帧）。三路同 stamp 帧因此落在相邻导航周期，期间 `estimator.predict`（100 Hz IMU，
`runner.cpp:744`）与 `estimator.advanceTo`（`runner.cpp:798`）已推进 `state_`，`age`、曝光位姿与
姿态差随之变化，key 不再相同。该顺序下精确复用预计不出现，5.42% 不构成实机主控优化收益。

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

## 输入与哈希

| 输入 | bytes | SHA-256 | 路径 |
| --- | ---: | --- | --- |
| SAH map | 40881892 | `97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6` | `build/tof-bvh-sah-20261024/sah-map/terrain_rmuc2027.sah.rmtmap` |
| 真值轨迹 | 2722432 | `245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa` | `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` |
| ToF 量测 | 325222 | `ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5` | `build/localization-realtime-host/recompute/frames.jsonl` |

参数 `--start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 0`。
ToF 量测来自仿真误差模型，相机与 ToF 未接入。

## 来源与版本

| 项 | 值 |
| --- | --- |
| ToF 生产路径起点 | `f2be1313b0733dd5afb4d5a2f7eeffab1434bf70` |
| 调查时仓库 HEAD | `2107232a92170cb67801ca4da7bcbf1310a77689` |
| `f2be1313..2107232` 内对 `estimator.cpp`/`terrain.cpp`/`board_localization_replay.cpp` 的提交 | 无 |
| 探针基线 | `work/tof-tail-20261025/diag/estimator_tail.cpp`，SHA-256 `93c1b80552f4ff2bd946848fd95eea219d4317ce97506dde03e7289aa7010384` |
| 探针副本 | `work/tof-batch-20261025/diag/estimator_tail.cpp`，SHA-256 `797124523d55e744d4de3bc888a4b8ce1df6b573fb5be239e95156bc2352e444` |
| 探针 `tail_probe.hpp` | SHA-256 `f44d676e3b6d30c3fc5f99c2de7b51be692d4c006af8a8f0972df4dfd042b475` |
| 探针 `terrain_tail.cpp` | SHA-256 `229cf514b4306c167f8ec009868958ac1a0a41cfb6bb7e3c2eb07989ca095ad5` |
| 探针 CMake | SHA-256 `b3bdb991b5c8b0448a8b1cf89b718b9baf32a2fb6b363045ed3901b5d8c7705e` |

## 行为未变

同参数 trace 与归档生产参照逐字节相同：1583109 B / 1454 行 / SHA-256
`413804d46512d9e093bb5750bd416360944b8c058e8b95529a97743605996ef0`；
`compare-trace-core.py` 输出 `records=1454 kinds={tof:453,tick:1001} cov_lengths=[49]
missing_required=0 core_differing=0`。回放结果 `xy_rmse_m` 0.03692680576521179、input fingerprint
`de64c59c27a8162a`、tof fingerprint `df613bc18183bcbf`，均与归档一致。

参照 trace 未复制到本目录，按归档路径
`docs/research-20261025/results/tof-tail-20261025/raw/phase/eq-production.trace.jsonl` 与
`tof-tail-20261025/manifest.json` 引用；逐条对照输出见 `trace-compare.txt`。

## 首轮单 block 候选

比 5 pose memo 更小的形态：仅缓存每次 `fuseTof` 第 0 轮、每 sensor 一个 64 cell block（共 3 个
block），trigger stamp 变化即清空；key 仍为 sensor/frame stamp/曝光位姿/曝光旋转，按位比较；
第 1–4 轮不读不写缓存。同 stamp 内每帧只做一次 key 比较，不逐 cell 哈希，不保留多 pose 历史。

| 项 | 值 |
| --- | ---: |
| 第 0 轮帧-线性化 | 689 |
| 命中 | 170 |
| 节省 raycast | 2725 |
| 启用后 raycast 总数 | 50299 → 47574 |
| 启用后单 stamp 峰值 raycast | 775 → 695 |

复用逐位等价：启用与关闭该候选的 trace 都与归档生产参照 SHA-256
`413804d46512d9e093bb5750bd416360944b8c058e8b95529a97743605996ef0` 相同，滤波行为不变。
运行命令与两次计数见 `block-candidate.txt`、`block-key.json`。

`block-key.json` 的 `raycasts_saved_theoretical` 为 0 是计数口径所致：启用候选后，被复用的帧不再
调用 raycast，exact-key 探针的全局计数 `raycasts_total`（47574）已不含这些射线，以该计数为基准的
“理论可省”因此为 0；候选自身节省记在 `block_saved_raycasts` 2725，两者基准不同，不矛盾。

## 主链收益

170 次命中全部发生在同一 trigger stamp 内的连续调用之间：有界同 stamp 清空后的命中数与全历史
去重一致，说明本窗口没有任何跨 stamp 的 key 重复。真实 `runner.cpp` 的 `navigation_due` 每
≥20 ms 只取一帧，同 stamp 三路帧落在相邻导航周期，其间 `estimator.predict`（`runner.cpp:744`）
与 `estimator.advanceTo`（`runner.cpp:798`）已推进 `state_`，`age`、曝光位姿与姿态差随之变化，
key 通常不再相同。按当前调用顺序预期复用机会少，且该顺序未实测：相邻导航周期之间仍可能出现
位姿恰好静止、key 逐位相同的个例，不能断言命中为零。上述 5.42% 与 2725 次 raycast 不构成实机
主控优化收益；收益只在每 tick 三路连续调用的回放驱动下成立。

## write-set

若后续决定实施：`simulation/companion/src/estimator.cpp`（必要时
`simulation/companion/include/companion/estimator.hpp` 新增成员）。不改
`terrain`/`map`/`CMakeLists`/`runner`/`report`。

## 证据文件

| 路径 | 内容 |
| --- | --- |
| `geom-key-seed2027.json` | 探针计数输出 |
| `block-key.json` | 首轮单 block 候选的计数输出 |
| `block-candidate.txt` | 候选运行命令、两次计数与 trace SHA 对照 |
| `replay-result.json` | 该次回放的驱动结果 |
| `trace-compare.txt` | trace 逐字节与 core 字段对照 |
| `sources/estimator-geomkey.diff` | 相对 `tof-tail-20261025` diag 副本的探针改动 |
| `sources/CMakeLists.txt` | 探针构建配置（含 trace 驱动目标） |
