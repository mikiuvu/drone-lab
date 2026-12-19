# host map-only 逐样本等价性结果

## 1. 口径

回放起点由 trajectory 真值加固定偏移（x +0.08、y -0.06、yaw +0.02）与 0.02 初始协方差初始化，IMU 与高度也由该 trajectory 合成后进入 Estimator 输入。本项衡量同一模拟输入下 median 与 SAH 索引的计算性能与逐样本输出等价性，不代表冷启动精度或实物传感器验证。真实飞行控制不读取 evaluator 真值的约束不变。

## 2. 构建

源副本由 make_trace_variant.py 生成，生产源 SHA-256 5449f8390b5c43e576f9224343ddee97259abe9460bc7cfee54b4873daca107c；副本仅新增 115 行、替换 2 行（用法字符串、把 fuseTof 返回值绑定到局部 report），调用次数、顺序与输入不变。副本 SHA-256 52a60489862ce0c89f85902b8b739d19796e7fa455c68d935c94e01d8c0c0cdb。

独立缓存目录 map-only-probe/build，未触碰主 build：

```
wsl --exec cmake -S "/mnt/d/Robomaster code/drone/work/uwb-free-validation-20261026/tof-performance-review/map-only-probe" -B "…/map-only-probe/build" -DCMAKE_BUILD_TYPE=Release -DREPO_ROOT="/mnt/d/Robomaster code/drone" -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG"
wsl --exec cmake --build "…/map-only-probe/build" -j 2
```

configure_exit 0，build_exit 0。二进制 SHA-256 e7ebad173161ecb29589b86054cbdf94e6614cdda0b97508b38bad8a2f6fab90。

链接的当前 core：estimator.cpp 6645c7de97e752a4d5a1a5e613cfb23b4f5215afa5b3de0763b06131137f2e0e、terrain.cpp bd8a04a44c2eb7e3bbe49404e62010c37640f5f5289d987a0508419e90fb0d7a、vision.cpp 4718aa5cf5915a6cc332563f2b9006bd21649e244e8ec0657fb8208c8023ceee、types.hpp 9c500d91988670e5a8754b7d4d7180972581d7db274d06cae9597beb5c9cefeb。输入帧 ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5，trajectory 245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa，两者与板端 phase5 一致。

## 3. 运行

两次运行仅 `--map` 不同，其余参数完全相同：

```
wsl --exec <probe>/build/board_localization_replay_trace --map <median|sah> \
  --trajectory /mnt/d/Robomaster code/drone/simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl \
  --measurements /mnt/d/Robomaster code/drone/build/localization-realtime-host/recompute/frames.jsonl \
  --start 7 --seconds 10 --eval-start 3 --tof-hz 15 --seed 2027 --vehicles 1 --paced 0 \
  --output .../runs/<name>.json --trace-samples .../runs/<name>.trace.jsonl
```

median / sah 的 --map 分别为 build/board-localization-20261024/terrain_rmuc2027.rmtmap（fe0c3b9d）与 simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap（97c4700f）。median_exit 0，sah_exit 0。

## 4. 校准（host median vs 板端 phase5 solo）

| 项 | 板端 solo（db3146） | host median | 结果 |
| --- | --- | --- | --- |
| tof.frames | 453 | 453 | 相等 |
| tof.fused_accepted | 269 | 269 | 相等 |
| tof.cells / cells_valid | 28992 / 7907 | 28992 / 7907 | 相等 |
| order_violations | 0 | 0 | 相等 |
| xy_valid_fraction | 1.0 | 1.0 | 相等 |
| xy_rmse_m | 0.0246305711206283 | 0.02463057112062826 | 差 3.8e-17（约 11 ulp） |
| max_xy_error_m | 0.0671267294224596 | 0.06712672942246067 | 差 1.1e-15（约 77 ulp） |

决策、计数与有效性完全一致；两个误差指标存在 host（x86-64）与 RV64 之间的末位浮点差，未做任何数值调整。

## 5. median 与 SAH 的逐样本比较

- 两份 trace 各 1454 行：453 条逐 call 记录（每次 fuseTof 的完整 FusionReport、调用后 pose/速度、49 元协方差、状态标志）与 1001 条逐 tick 记录（predict+高度融合后的同一组状态、IMU 与高度输入）。
- compare_trace.py：`lines 1454 1454 / identical`，exit 0。
- `cmp -s` 两份 trace：exit 0，SHA-256 均为 7d17b90140ec982a1d5d47055118c196150045f080aaea3443bc4927206c2c12。
- 汇总 JSON 除 map.path、map.load_s、loop、timing 外全部相等，包括 xy_rmse_m 0.02463057112062826、max_xy_error_m 0.06712672942246067、fused_accepted 269、cells_valid 7907。

结论：在本语料与调度下，两种索引产生逐样本、逐字节相同的估计器输出，没有出现命中并列或访问上限导致的差异。

## 6. 限制

- 墙钟耗时（runs/*.timing.csv、汇总 timing 段）不参与等价比较；运行期间另一进程在 WSL 内链接，宿主机耗时不作为性能结论。
- 板端 db3146 二进制没有逐样本导出，板端只能以汇总字段交叉核对；逐样本证据来自本 host 探针。
- host 与 RV64 存在末位浮点差，逐样本等价性证明限定在同一次 host 构建的两次运行之间。
- 本结果不涉及函数级耗时占比，也未改动或验证任何测量、滤波与安全门限。
