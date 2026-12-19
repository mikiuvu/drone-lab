# 同板定位与 NPU 前向并发可用性

## 结论

在同一块 LicheeRV Nano（boot_id `5af58a43-5084-457e-8468-82482594278f`）、同一套最终二进制与同一份
输入下，定位回放与 NPU 前向可以重叠运行，且两者结果与各自单独运行逐项一致：定位的 ToF 指纹
`df613bc18183bcbf`、输入指纹、RMSE 0.03692680576521158、接受帧 271/453 在 solo 与并发下相同；
NPU 输出张量两侧 SHA-256 相同（`5389ec02e763e824…`），3 个检测的类别、颜色、分数与四个角点逐项一致。
并发窗口由两个报告里的 CLOCK_MONOTONIC 绝对纳秒判定，NPU 稳态窗口 5.7370 s 严格落在定位主循环
窗口 11.2553 s 之内（起点余量 1.897 s、终点余量 3.621 s）。

该轮重叠运行时吞吐降低、延迟增大，输出与单独运行一致。该轮 CPU 竞争主要出现在 NPU 预处理与定位的
尾延迟：NPU 预处理均值由 12.9569 ms 升到 27.7272 ms，整链由 126.9022 ms 升到 143.4255 ms
（7.8801 → 6.9723 Hz），而这一轮 TPU 前向只由 111.8906 ms 变到 113.6477 ms；定位主循环由
98.3176 tick/s 降到 88.9359 tick/s，单 tick 计算 P99 由 109.7511 ms 升到 156.4073 ms，定频
迟到由 848/1001 变为 1001/1001。定位进程单独运行占用 0.849 个核、并发时 0.803 个核，NPU 进程占
单核 11.866%、并发时 10.569%；并发期间整机 CPU 采样窗口 `busy_ticks/total_ticks` 为 1080/1092
（98.90%），是全部采样点覆盖窗口的独立统计，与两个进程的 CPU 不相加。

这是每种配置各一次的单轮观察：它说明该轮重叠运行下未观察到输出变化、代价落在上述阶段，不构成
「竞争必然集中在预处理」的普遍结论，也不能据此认为定位达到 100 Hz 实时目标——定位单独运行时
已有 151 个 tick 超过 10 ms 预算，并发下 1001/1001 个 tick 迟到。

| 项 | 定位 solo | 定位并发 | NPU solo | NPU 并发 |
| --- | ---: | ---: | ---: | ---: |
| tick / 稳态频率 | 98.3176 /s | 88.9359 /s | 7.8801 Hz | 6.9723 Hz |
| 墙钟窗口 s | 10.1813 | 11.2553 | 5.0761 | 5.7370 |
| 单 tick 计算 均值 / P99 ms | 8.868 / 109.7511 | 11.231 / 156.4073 | — | — |
| 预处理 均值 ms | — | — | 12.9569 | 27.7272 |
| TPU 前向 均值 ms | — | — | 111.8906 | 113.6477 |
| 解码 / 输出拷贝 均值 ms | — | — | 1.4959 / 0.5450 | 1.5048 / 0.5332 |
| 整链 平均帧 ms | — | — | 126.9022 | 143.4255 |
| 超预算 tick | 151 | 151 | — | — |
| 定频迟到 tick | 848 / 1001 | 1001 / 1001 | — | — |
| 进程 CPU | 8.6463 s（占窗口 0.849） | 9.0330 s（占窗口 0.803） | 0.6023 s（11.866%） | 0.6064 s（10.569%） |
| 峰值 RSS KiB | 42188 | 42344 | 4660 | 4748 |
| 水平 RMSE m / 接受帧 | 0.03692680576521158 / 271 | 0.03692680576521158 / 271 | — | — |

## 输入与参数

两个工具使用同一份新构建二进制，solo 与并发各跑一次。定位用预生成 ToF 量测文件回放（`--paced 1`，
7–17 s 窗口，seed 2027，15 Hz ToF，单机）；NPU 用固定测试帧、量化输入模型、`--input-write direct`，
40 次循环、5 次预热。

| 输入 | bytes | SHA-256 |
| --- | ---: | --- |
| `build/board-coexistence-riscv64/loc/board_localization_replay` | 416848 | `d51d6133b498d66eaeb41100e9e249e82fadc32abb45c9fab92e5d121fff0696` |
| `build/board-coexistence-riscv64/npu_forward_runner` | 89448 | `55bb42cd5fd2b37a567cbe466e92edc1457e4106a6e8d3d905cd921be7c24666` |
| `build/board-localization-20261024/terrain_rmuc2027.rmtmap` | 40461668 | `fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb` |
| `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl` | 2722432 | `245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa` |
| `build/localization-realtime-host/recompute/frames.jsonl` | 325222 | `ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5` |
| `build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel` | 7664408 | `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| `build/npu-handoff/tpumlir/armor_frame_rgb.bin` | 921600 | `62c47fe710194f8382e7e9252e27ac7c345f48163abe97fe21dec7c7a42e432f` |

编排脚本 `scripts/run_board_coexistence.py` 先分别跑定位、NPU 单独基线，再并发：定位进程先起，
轮询它的事件文件，读到主循环起点的 `begin` 事件后才启动 NPU。两个工具在测量循环起点与终点各写一条
事件记录（`CLOCK_MONOTONIC` 绝对纳秒）并立即 flush，报告里同时带 `clockid/begin_ns/end_ns/elapsed_s`，
事件值与报告值一致才认为窗口可信；结束判据是包装 shell 写出的返回码文件，不用进程寿命或固定 sleep。

并发期间采样两个进程的 `/proc/<pid>/stat` 与 `VmRSS`、整机 `/proc/stat`、`MemAvailable`、热区
温度与 `/proc/uptime`。脚本的睡眠请求是 0.5 s，但每次采样含多次远端往返，实际相邻采样间隔按板端
`/proc/uptime` 差为 15 个间隔中 min 0.67 s / median 0.73 s / max 0.77 s，16 个采样点跨度 10.91 s。
资源窗口按这个实际间隔界定，只反映采样点之间的平均负载，不覆盖间隔内的峰值。

本板没有 `getconf`，也没有 `/proc/self/smaps`，因此 CLK_TCK 与页大小读不到：进程 CPU 记原始 tick
差（定位 821 ticks = 816 user + 5 sys，NPU 74 ticks = 67 user + 7 sys），派生秒数记 null，不按
默认频率换算；RSS 直接取 `/proc/<pid>/status` 的 `VmRSS`，不依赖页大小。

## 时间窗口

| 项 | 定位主循环 | NPU 稳态窗口 |
| --- | ---: | ---: |
| begin_ns | 212604181341920 | 212606078258880 |
| end_ns | 212615436643000 | 212611815275680 |
| 窗口 s | 11.2553 | 5.7370 |
| clockid | CLOCK_MONOTONIC | CLOCK_MONOTONIC |

NPU 稳态窗口起点比定位循环起点晚 1.897 s，终点比定位循环终点早 3.621 s，两个边界都不相等，
按严格包含判定通过。

## 进程与清理

并发时两个进程的身份由 PID、`starttime` 与完整命令行记录：定位 pid 669（wrapper 668，starttime
21259848），NPU pid 722（wrapper 720，starttime 21260442）。两者都自行退出，返回码文件均为 0，
无需清理，`cleanup_verified` 为 true；采样期间 MemAvailable 42,860→83,600 KiB，热区温度
64,023→65,072 毫度。

## 限制

1. 这是离线固定帧回放与预生成 ToF 文件，不是相机实时采集；回放无光流、无 UWB 量测。
2. 每种配置只跑一次（solo 1 + 并发 1），是短研究观察，不是分布统计，也不足以把阶段代价归因推广到
   其它帧内容或负载组合；历史单独基线只作数值对照。
3. 资源采样是 0.5 s 睡眠请求下的点采样，实际相邻间隔约 0.67–0.77 s（median 0.73 s），只给采样点
   之间的平均负载，不覆盖间隔内的峰值，也不构成对并发稳定性的持续监控。
4. 进程 CPU 以原始 tick 差与两个工具报告自身的 rusage 记录；板端缺 CLK_TCK，未做 tick 到秒的换算。
5. 整机 CPU 与进程 CPU 分开统计，不相加；整机值覆盖全部采样点窗口，NPU 值取自其报告字段。
6. 并发窗口判定只用两个报告里的 CLOCK_MONOTONIC 纳秒，不用进程寿命、固定 sleep 或均值推导。

## 证据

有效运行的原始证据在 `docs/research-20261023/results/board-coexistence-20261024/run-20261024-175709/`
（板端目录 `/root/board-coexistence/20261024-175710`），含四组运行的完整源产物共 18 个：报告、
事件文件、stdout、返回码文件，以及两个 NPU 原始输出张量（各 529,200 B）；每个都逐字节取回并与
板端 SHA-256 比对一致，逐项哈希见 `board-coexistence-evidence.json`。
同目录顶层的文件是一次更早尝试的原始记录：并发启动阶段进程 PID 解析失败（该内核没有
`/proc/<pid>/task/<pid>/children`），只有两个 solo 结果与定位 `begin` 事件，未作修改。

板端测量的二进制与当前源码分别标注：

| 角色 | 文件 | bytes | SHA-256 |
| --- | --- | ---: | --- |
| 测量二进制 | `build/board-coexistence-riscv64/loc/board_localization_replay` | 416848 | `d51d6133b498d66eaeb41100e9e249e82fadc32abb45c9fab92e5d121fff0696` |
| 源码 | `simulation/research/board_localization_replay.cpp` | 46321 | `73f1e1cef54b34c690c341ba54b91c316c4dcf5adc94316082eadcd494ee33ad` |
| 测量二进制 | `build/board-coexistence-riscv64/npu_forward_runner` | 89448 | `55bb42cd5fd2b37a567cbe466e92edc1457e4106a6e8d3d905cd921be7c24666` |
| 源码 | `simulation/research/npu_forward_runner.cpp` | 34554 | `958cb51187e8a098de8319832ffb7f9234e6c820a65130c5bf9ae3d10a4b111f` |
| 编排 | `scripts/run_board_coexistence.py` | 43866 | `8fb1d597ef96373ad214e770ac4f530d75ba6ddbc92d7cc89774084f137bdba6` |
