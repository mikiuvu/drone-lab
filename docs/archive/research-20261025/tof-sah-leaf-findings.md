# SAH 小叶子候选：主机更慢，板端结果未知

cap4、cap2 与当前 SAH8 的 50,299 条射线输出逐位一致，主机中位耗时分别增加 **1.37% / 4.16%**，主机不采纳。板端 A/B 未完成、性能未知，正式 SAH8 保持不变。测量来自固定文件的仿真回放；相机和 ToF 均未连接。

正式 builder 的副本只改实际叶子上限；3 轴、16 bins、深度 48 转 median 和切分顺序不变。头部 `leaf_limit=8` 是 loader 容量，实际最大叶子为 4/2。728,933 个三角形与阈值按 36 B + 8 B 原字节成对置换，几何完整；cap8 控制副本 SHA 与正式 SAH8 相同。

| 地图 | 文件字节 | 节点数 | 叶子数 | 整树最大深度 | 节点内存字节 |
|---|---:|---:|---:|---:|---:|
| SAH8 | 40,881,892 | 275,275 | 137,638 | 36 | 8,808,800 |
| cap4 | 48,277,412 | 506,385 | 253,193 | 37 | 16,204,320 |
| cap2 | 60,382,628 | 884,673 | 442,337 | 38 | 28,309,536 |

结构检查覆盖长度/计数、leaf/child 范围、连通、覆盖、parent bounds 与记录对置换，深度均小于 64（[cap4 自检](results/tof-sah-leaf-20261025/host/sah4-build-summary.json)、[cap2 自检](results/tof-sah-leaf-20261025/host/sah2-build-summary.json)）。严格解析全语料，`found=49,724`，found/depth/point/normal 位差、解析错误和非有限结果均为 0（[cap4](results/tof-sah-leaf-20261025/host/corpus-compare-sah4.json)、[cap2](results/tof-sah-leaf-20261025/host/corpus-compare-sah2.json)）。

| 全语料计数 | SAH8 | cap4 | cap2 |
|---|---:|---:|---:|
| triangle tests | 957,356 | 660,693（−31.0%） | 492,839（−48.5%） |
| box calls | 3,757,379 | 4,025,847（+7.1%） | 4,392,985（+16.9%） |
| node pops | 2,081,324 | 2,258,377（+8.5%） | 2,525,797（+21.4%） |

计数版用于解释工作量。计时复用同一个无探针生产 raycast binary，单 WSL 进程检查稳定、绑定 CPU 23，加载/解析在计时外。每候选 4 对 AB/BA 全部保留；每次 found 与 checksum `201377.5225886896` 一致。

| 对照 | SAH8 mean / median（ms） | 候选 mean / median（ms） | median 耗时变化 | speedup（SAH8/候选） |
|---|---:|---:|---:|---:|
| SAH8 → cap4 | 31.21638 / 31.08761 | 31.71585 / 31.51333 | +1.37% | 0.98649 |
| SAH8 → cap2 | 31.39730 / 31.15787 | 32.51005 / 32.45421 | +4.16% | 0.96006 |

原始 [cap4 耗时](results/tof-sah-leaf-20261025/host/timing-sah4.json)、[cap2 耗时](results/tof-sah-leaf-20261025/host/timing-sah2.json)、[preflight](results/tof-sah-leaf-20261025/host/host-window-preflight.json) 随附。三角形测试减少，节点内存和盒测试增加；主机结果不能推定 RISC-V 性能。

板端现有 binary 为 416,848 B（`d51d6133…`），固定量测 `ee7ca242…`、truth `245328ff…`；参数 `start=7 seconds=10 eval-start=3 tof-hz=15 seed=2027 vehicles=1 paced=1`，计划每候选 ABBA 四次、只改地图。上传及 SHA 核对后，首 A 的 after probe 抛出 `RuntimeError: device probe failed:`，driver 退出 1，loc 实际退出码未知。旧 driver 在 probe 后才记录 run、finally 后才写 manifest，loc stdout/exit 未落盘。真实 `remote_dir=unknown`，模式 `/root/board-map-ab/sah4-<stamp>`。

只读恢复：USB NCM Up、相关 USB 设备 OK，`10.132.85.100/24` ping 成功，邻居 MAC `48-DA-35-6E-84-55`，无旧 MAC 对照。两次相隔 15 秒，TCP 22 均连接、约 15/16 ms 收到 EOF，banner **0 bytes**。主机身份、boot ID、内存、`/root` 挂载/空间、远端进程均未核实，result/events/stdout 未取回；不支持 OOM 或重启结论。板端 P99/CPU/RSS/温度/超预算/deadline 均未知，未补跑。

[恢复状态](results/tof-sah-leaf-20261025/board/recovery-status.json)、[两次原始检查](results/tof-sah-leaf-20261025/board/bounded-readonly.json)、[原异常](results/tof-sah-leaf-20261025/board/original-driver-output.txt)、[输入与证据 SHA](results/tof-sah-leaf-20261025/manifest.json) 随附。修订 driver 在 finally 落盘、先记 loc 返回值、核 events 双侧 SHA 和精确 `/proc/*/exe`；修订后未跑板端回放。
