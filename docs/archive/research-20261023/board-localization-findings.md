# 板端完整 RMUC2027 地图定位

## 结论

完整 RMUC2027 地形已在 LicheeRV Nano 上成功载入并运行定位。单机 transit 窗口 10 s（7–17 s）实测水平 RMSE 0.0369 m、最大误差 0.137 m、有效率 1.000，进程峰值 RSS 42,160 KiB。此前 10/23 的 rmuc2027_15 以同一地图运行时被内核 OOM 终止（进程 HWM 70,556 KiB、VMPeak 100,836 KiB）。

定位主循环实测 80.8 tick/s（非定频吞吐）。按 100 Hz 调度运行时墙钟 12.55 s、实测 79.8 tick/s，1001/1001 个 tick 超过 10 ms 截止期。当前单机配置不满足 100 Hz 实时回放目标，这是本次实测的直接结论。

`loop.estimator_ticks_per_second` 是容量指标（tick 数除以累计估计计算时间），不是实时频率；它说明估计计算本身尚有余量，但不代表循环能按 100 Hz 完成一个 tick，因为一个 tick 还要叠加传感器侧合成开销。

## 地图内存

### 失败运行证据

设备 MemTotal 130,868 KiB、CommitLimit 65,432 KiB、无 swap。rmuc2027_15 退出状态 -1，内核记录 Out of memory: Killed process（anon-rss 84,760 KiB），`proc_vmpeak_kib_max` 100,836、`proc_hwm_kib_max` 70,556。同一批次的 6 个历史地图工况峰值 RSS 为 20,772–20,920 KiB。

### 加载峰值来源

`companion::TerrainMap::load` 在构造期间同时持有三份三角形数据：

1. 文件读入的原始 776,888 面，27,967,968 B；
2. 剔除退化面后的 `triangles_`，728,933 面，26,241,588 B；
3. 建树后重排用的 `reordered` 副本，26,241,588 B。

此外还有 `order_` 2,915,732 B、`nodes_` 预留 262,143×40 B = 10,485,720 B、`parallel_thresholds_` 5,831,464 B。

峰值来源由代码证据与修正前后的加载对比给出：构造期确实同时持有上述三份三角形数组；同一主机上该路径峰值 RSS 为 98.4 MiB，改为紧凑单遍加载后降为 42.2 MiB。板端记录的是 `proc_vmpeak_kib_max` 100,836 KiB（虚拟内存峰值）与 `proc_hwm_kib_max` 70,556 KiB（驻留峰值），与主机 RSS 不是同一指标，两者不作直接比较。

### 修正

改为「主机预构建 BVH、板端单遍加载」：

- 节点改为 32 B 布局，`second>0` 为叶子（`first` 起点、`second` 个数），`second<0` 为内部节点（`first` 左孩子、`-second` 右孩子）；内存布局即文件布局。
- `TerrainMap::saveCompact` 导出三角形、节点与平行判定阈值。
- `TerrainMap::loadCompact` 单遍读入最终数组，不重建索引，也不保留第二份三角形。
- 加载时用常量额外内存校验 magic、版本、计数、文件长度、顶点与阈值有限性、包围盒 `low<=high`、叶子 `first/count` 范围、内部子节点索引在界内且严格大于父节点（预序编号保证无环、遍历可终止），并拒绝 `second==INT32_MIN`（`-INT32_MIN` 是有符号溢出）；`raycast` 增加空图保护。
- 文件按主机字节序直接写结构体与数值块，加载前静态校验 `sizeof(Header)==40`、`sizeof(Triangle)==36`、float32/float64 为 IEEE-754，非小端目标直接拒绝。

`TerrainMap::load` 按文件头自动识别：以 `RMTMAP1` 开头时转到 `loadCompact`，其余仍按原始 float32 顶点数组解析。调用方不需要新增配置或改框架，现有 `--terrain` 参数可以直接指向 `.rmtmap`；识别到 magic 后不会退回原始解析。

## 内存预算

| 项 | 数值 |
| --- | ---: |
| MemTotal | 130,868 KiB |
| CommitLimit | 65,432 KiB |
| 原始地形文件 | 27,967,968 B |
| 紧凑文件 | 40,461,668 B |
| 三角形数组 | 26,241,588 B（728,933 × 36） |
| 节点数组 | 8,388,576 B（262,143 × 32） |
| 阈值数组 | 5,831,464 B（728,933 × 8） |
| 加载峰值 RSS（主机） | 修正前 98.4 MiB / 修正后 42.2 MiB |
| 加载峰值 RSS（板端） | 修正前 HWM 70,556 KiB（OOM）/ 修正后 42,160 KiB |
| 地图加载耗时（板端） | 4.21 s |

紧凑加载在地图部分一次性分配后直接读入，加载峰值接近地图数组的最终占用，不再有加载期的第二份三角形数据。运行期 Estimator、图像与工作缓冲仍会另行分配，因此进程总峰值高于地图数组本身。

## 几何一致性

`terrain_compact_tool verify` 覆盖 13,328 个真值位姿 × 3 个传感器 × 64 个单元 = 2,558,976 条射线，逐条与原始网格的 `TerrainMap::raycast` 比较：命中判定不一致 0 条，深度不一致 0 条，最大 |Δdepth| = 0.0 m。两条路径使用同一份 `raycast` 实现与同一棵 BVH，因此是逐位一致而不是统计近似。

## 板端实测

命令（板端，`/root/board-localization/<时间戳>/`）：

```sh
./board_localization_replay --map terrain.rmtmap --trajectory truth.jsonl \
  --output result.json --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --vehicles 1
```

| 项 | 非定频（默认） | 定频（--paced 1） |
| --- | ---: | ---: |
| 地图加载 | 4.21 s | 4.27 s |
| 加载后 RSS | 41,716 KiB | 41,748 KiB |
| 峰值 RSS | 42,160 KiB | 42,092 KiB |
| tick 吞吐 | 80.8 /s | 79.8 /s |
| 估计器累计耗时 | 9.10 s（110 /s） | 9.25 s（108 /s） |
| 传感器生成累计耗时 | 3.28 s（138 帧/s） | 3.28 s（138 帧/s） |
| 截止期错过 | — | 1001 / 1001 |
| ToF 帧 / 接受 | 453 / 271 | 453 / 271 |
| 水平 RMSE | 0.0369 m | 0.0369 m |
| 最大水平误差 | 0.137 m | 0.137 m |
| 有效率 | 1.000 | 1.000 |
| 评分样本 | 1001 | 1001 |

`sensor_generation_s` 为合成 ToF 的射线求交与噪声施加，属传感器侧开销；`estimator_s` 为 `predict` + 高度辅助 + `fuseTof` 之和。两者相加约 12.5 ms/tick，是 79.8 tick/s 的来源。非定频数值是吞吐上限，不是定频实录；定频运行未达标，不作为实时性通过依据。

## 回归

节点布局改造后重跑 216 组合到临时输出：trace 的 SHA-256 与改造前完全一致（`cb1eee0fd1cfd6f3cb46675d62e97b6e347067bebd9057a4269899835883c771`），JSON 仅 `terrain.storage_bytes` 由 42,558,772 变为 40,461,628，其余全部运行指标逐位一致。即节点字段改造没有改变任何定位结果。

## 产物

| 文件 | 字节 | SHA-256 |
| --- | ---: | --- |
| `build/board-localization-20261024/terrain_rmuc2027.rmtmap` | 40461668 | `fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb` |
| `build/research-riscv64/board_localization_replay` | 357792 | `a142d29f496dfa53193f528eb56b5cdc4d22f4f6a433458e840c738b6de9cc62` |
| `build/board-localization-20261024/board-transit-v1/` | — | 非定频运行结果与 manifest |
| `build/board-localization-20261024/board-transit-v1-paced/` | — | 定频运行结果与 manifest |

## 涉及文件

生产：

- `simulation/companion/include/companion/terrain.hpp`
- `simulation/companion/src/terrain.cpp`

研究：

- `simulation/research/terrain_compact_tool.cpp`
- `simulation/research/board_localization_replay.cpp`
- `simulation/research/test_terrain_compact.py`
- `simulation/research/CMakeLists.txt`
- `scripts/run_board_localization.py`

## 限制

1. 定位回放是独立标称剖面、无通信的 ToF + IMU + 高度辅助，没有光流与 UWB 量测；IMU 施加与 localization_study 相同的逐机固定偏置，roll/pitch 恒为 0。
2. 本轮只测单机。每板一机是部署形态；4 机属于额外压力，未在板端实测。
3. 100 Hz 调度目标未达成：估计器约 9.25 ms/tick，定频运行 1001/1001 tick 超过 10 ms 截止期。
4. 真值轨迹取自仿真回放记录，不是实机飞行数据。
5. 紧凑文件由主机写出，板端只读；跨字节序目标会被拒绝。
