# RV Nano 帧龄 trace 诊断

## 口径

两次独立进程均为 candidate C、单槽、30 Hz 输入、ToF 15 Hz、7 帧预加载、20 s 窗口，trace 容量 16384。每次进程保留自己的未预热首帧和 lazy PnP 成本。JSONL 先按 `clock_ns` 排序，再按 sequence 关联；本次板端 `origin_unix_ns` 接近 steady 值，不用于日期推导。

分解使用 `base = benchmark_start_steady_ns - origin_steady_ns`、`stamp_wall = base + (stamp_us - 1000000) × 1000`、`submit_delay = accept.clock_ns - stamp_wall`，随后分别计算 queue、service、poll。所有 492/501 条 observed 链均四个阶段各一次，非负且严格满足 `submit_delay + queue + service + poll = wall_age`。重复键 0、dropped 0。

## 运行结果

| 指标 | old | new |
|---|---:|---:|
| completed / observed | 493 / 492 | 502 / 501 |
| 完成视觉结果 FPS | 24.650 | 25.100 |
| pending replaced | 106 | 97 |
| stop 后右删失 | 1（seq 600） | 1（seq 600） |
| poll empty / busy / stale | 1506 / 0 / 1 | 1497 / 2 / 0 |
| skipped / deadline miss | 1 / 1 | 0 / 0 |
| CPU / peak RSS | 23.324% / 54,844 KiB | 20.565% / 56,588 KiB |
| 温度范围 | 55.982–61.576 °C | 58.429–62.625 °C |

CPU 百分比以单核 100% 为基准；peak RSS 是进程峰值，不包含全部 ION 物理内存。每次停止边界后各有 1 条已采样事件被截断，并计入 meta。

## 分解结果

| 分量（ms，mean / p95） | old | new |
|---|---:|---:|
| submit delay | 0.272 / 0.340 | 0.269 / 0.331 |
| queue | 14.973 / 27.704 | 15.219 / 32.245 |
| service | 40.071 / 40.721 | 39.806 / 40.390 |
| poll | 5.240 / 6.423 | 5.962 / 8.923 |
| wall age | 60.557 / 70.283 | 61.256 / 80.246 |
| reported age | 60.346 / 70.000 | 61.038 / 80.000 |
| reported − wall | -0.211 / -0.156 | -0.219 / -0.145 |

这两次诊断中 queue p95 由 27.704 增至 32.245 ms，poll p95 由 6.423 增至 8.923 ms，service p95 由 40.721 变为 40.390 ms；queue 与 poll 两个分量均变化，支持排队等待和结果取回等待均有贡献。不同请求各自的分量 p95 不能当作同一随机变量的 p95 直接相加减，seq 247/205 两点的拆分也不足以归因总体差异“主要由 queue”。trace 含额外时钟、锁和 append 开销，不能作为无 trace 性能 A/B；因此没有证明原六 run 帧龄差异的因果。

new 在 tick 0 的 seq 1 出现 132.776 ms service、140.405 ms wall；old 没有 tick 0 observed 样本。new 最大 submit delay 为 3.311 ms（seq 452、tick 1504），old 为 1.322 ms（seq 422、tick 1404）。reported age 基于 10 ms 档控制 tick，与 steady wall age 存在约 0.13–0.44 ms 的常规偏差，tick 0 样本最大偏差 3.338 ms。

两进程均 exit 0，临时目录已清理，未发现遗留测试进程；逐请求数据与 SHA 见 [summary](results/frame-age-summary.json)。
