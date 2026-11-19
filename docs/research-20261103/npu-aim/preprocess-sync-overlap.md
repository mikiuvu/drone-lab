# CV181X 下一帧预处理与同步 Forward 串接开销

## 结论

三个 work-only 串接探针都没有降低完整微循环耗时。当前候选未带来额外收益，
保留可选 27.33 FPS 版本。

在单在线 CPU 上，让后台线程执行同步 `CVI_NN_Forward`，同时在主线程将下一帧
预处理到私有 BF16 缓冲，最近一次 1 ms 阻塞交接版本实现了 `318/318` 帧的 API
时间区间交集，准备区间完整落在 Forward 区间内；但 160 帧完整 cycle 的 wall
时间仍由 `15864.60575 ms` 增至 `15975.07060 ms`，增加 `110.46485 ms`
（`0.696297%`）；进程 CPU 由 `10556.49210 ms` 增至 `10932.23125 ms`，
增加 `375.73915 ms`（`3.559318%`）。

这里的交集是统一 monotonic 时钟记录的 API 调用区间交集，不能证明 TPU 与
CPU 已经同时执行。淘汰依据是包含预处理、线程启动、交接、复制、Forward、
join、校验和哈希遍历的完整 cycle 实际耗时，负载本就不占优。

## 测试边界

探针使用 Candidate C 模型
`60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a`、
板端 `/usr/bin/lib/libcviruntime.so`
`805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f`
以及生产 writer `writeArmorInputRgbBf16To`。输入为 7 张固定 PPM 和 RGB
异色全 256 合成图，共 8 case；每 case 20 帧，每个 cycle 160 帧，顺序
`A,B,B,A`。

模型输入为 `1x3x480x640` BF16，共 `921600` 元素、`1843200 B`；输出为
`1x21x6300x1` FP32，共 `132300` 元素、`529200 B`。板端只报告在线 CPU
`0`，因此实验是单 CPU、逐帧创建并 join 一个 Forward 线程。

模式 A 将生产 writer 的输出直接写入 SDK 输入 tensor，随后在调用线程同步
Forward，不增加私有输入复制。模式 B 在私有 BF16 缓冲准备下一帧，经后台线程
执行同一个同步 Forward；join 后才读取当前输出，并将 1,843,200 B 的下一帧
复制到 SDK 输入 tensor。两种模式的输入/输出校验、FNV 链遍历都在 cycle 计时内。
RGB fixture 加载和 golden 生成在计时外。完整 cycle 不是纯推理时间，不能由
cycle 倒数声称为 FPS。

## 串接变体

| 变体 | API 时间区间交集 | wall 均值变化 A → B | 进程 CPU 变化 | 私有输入复制 |
| --- | ---: | ---: | ---: | ---: |
| 逐帧起线程，无交接 | 未做时间戳交集判定 | `15881.08065 → 16148.99185 ms`，`+1.686983%` | `+2.621258%` | `318` 次，均值 `1.246550 ms` |
| worker-ready 握手，无等待 | `0/318` | `15868.87840 → 16128.92620 ms`，`+1.638728%` | `+2.507819%` | `318` 次，均值 `1.204135 ms` |
| worker-ready 握手，固定阻塞 1 ms | `318/318` | `15864.60575 → 15975.07060 ms`，`+0.696297%` | `+3.559318%` | `318` 次，均值 `1.207183 ms` |

无等待握手记录中，worker 信号到 Forward 开始的中位数为 `2.39820 ms`；
下一帧准备结束到 Forward 开始的中位数为 `0.04286 ms`。主线程收到 ready
后先继续运行，worker 在尚未进入 SDK 时被再次抢占，因此 `318/318` 帧的准备
都在 Forward 开始前完成。

1 ms 版本将 ready 后阻塞交接的中位数延长到 `1.12202 ms`，worker 信号到
Forward 开始的中位数降为 `0.06660 ms`，准备开始和结束均落入 Forward 区间。
该等待位于 API Forward 区间内，不能脱离总 cycle 再额外相加并当作串行成本；
完整 cycle 已包含这笔等待。

## Forward 与复制成本

最新 `cycles.csv` 重算得到同步 Forward 的 wall 均值：A 为
`33.134940 ms`，B 为 `34.474277 ms`。B 的下一帧预处理均值为
`2.905121 ms`。B 的 Forward 与预处理变慢属于同一机器并发条件下的观察值；
现有记录未区分 CPU 调度与内存带宽影响，不能把差异全部归因于 CPU 竞争。

B 每处理一个下一帧还要复制 `1843200 B` 到 SDK 输入，最新均值为
`1.207183 ms`，thread CPU 均值为 `1.204186 ms`。A 没有这笔复制。该复制、
每帧线程创建/join 和 1 ms 交接均保留在 B 的完整 cycle 中。

最新 640 个 frame 记录满足：
`input_mismatch_bytes=0`、`output_mismatch_bytes=0`、`output_nonfinite=0`、
`forward_rc_failures=0`、`worker_exception_failures=0`。这表示固定 8 输入下
逐字节一致，不构成绝对检测精度结论。

## 异步接口记录

同 SHA runtime 上，`ForwardAsync` 调用耗时中位数为 `0.2835 ms`，随后
`ForwardWait` 为 `32.9010 ms`。公开头文件/SDK 示例以
`CVI_RC_SUCCESS=0` 表示成功，但板端 Wait 返回 `1`，当前实际库与公开源码版本的
成功码契约未核实。

早期探针在首次编译前已按同 SHA 库的旧反汇编记录接受 `rc=1`，并非观察到返回值后
修改门限。由于缺少可核对的公开成功码依据，原 verification 已标为 superseded，
并新增 corrected 记录将 `strict_pass` 设为 `false`。Async 路径没有进入生产或
本报告的性能结论。

## 与完整管线的关系

双槽延迟 decode 的可选完整管线配置达到 polled
`27.333191 FPS`，其模型、输入与默认单槽选择不变。本页探针隔离的是
“下一帧预处理与同步 Forward 的私有缓冲串接”，没有增加完整管线 FPS，也没有
证明其他线程模型、常驻 worker 或 SDK 绑定方案不可能重叠。

现有 27.33 FPS 结果及适用范围见
[`slot-scheduling-defer.md`](slot-scheduling-defer.md) 和
[`final-summary.json`](results/slot-scheduling-defer/final-summary.json)。

## 证据与复现

三个变体的完整记录为
[`naive-analysis.json`](results/sync-overlap-probe/naive-analysis.json)、
[`handshake-analysis.json`](results/sync-overlap-probe/handshake-analysis.json)
和
[`delay-analysis.json`](results/sync-overlap-probe/delay-analysis.json)。
逐 cycle 数据见
[`naive-cycles.csv`](results/sync-overlap-probe/naive-cycles.csv)、
[`handshake-cycles.csv`](results/sync-overlap-probe/handshake-cycles.csv)、
[`delay-cycles.csv`](results/sync-overlap-probe/delay-cycles.csv)。
1 ms 交接的逐帧时间戳和目标 SHA 见
[`delay-frames.csv`](results/sync-overlap-probe/delay-frames.csv)、
[`delay-probe-meta.txt`](results/sync-overlap-probe/delay-probe-meta.txt) 和
[`delay-receipt.json`](results/sync-overlap-probe/delay-receipt.json)。

实际探针源和驱动为
[`sync_overlap_probe.cpp`](results/sync-overlap-probe/sync_overlap_probe.cpp)、
[`sync_overlap_probe_handshake.cpp`](results/sync-overlap-probe/sync_overlap_probe_handshake.cpp)、
[`sync_overlap_probe_handshake_delay.cpp`](results/sync-overlap-probe/sync_overlap_probe_handshake_delay.cpp)、
[`run_probe.py`](results/sync-overlap-probe/run_probe.py)、
[`run_handshake_probe.py`](results/sync-overlap-probe/run_handshake_probe.py) 和
[`run_handshake_delay_probe.py`](results/sync-overlap-probe/run_handshake_delay_probe.py)。
host mock 为
[`mock_cviruntime.cpp`](results/sync-overlap-probe/mock_cviruntime.cpp)。

异步接口原始记录、更正记录和返回语义审计为
[`async-verification.json`](results/sync-overlap-probe/async-verification.json)、
[`async-verification-corrected.json`](results/sync-overlap-probe/async-verification-corrected.json)
和
[`async-return-semantics-audit.json`](results/sync-overlap-probe/async-return-semantics-audit.json)。
原始计时 CSV、meta 和部署回执为
[`async-results.csv`](results/sync-overlap-probe/async-results.csv)、
[`async-probe-meta.txt`](results/sync-overlap-probe/async-probe-meta.txt) 和
[`async-receipt.json`](results/sync-overlap-probe/async-receipt.json)。

独立文件校验见
[`SHA256SUMS`](results/sync-overlap-probe/SHA256SUMS)。

## 适用范围

结果来自固定 PPM 的有节奏回放，没有接入真实相机或 ToF；输入已预载，
模型和 runtime 固定，测试期间未修改频率、nice、网络或生产调度。
这些数据说明当前单 CPU、逐帧线程、同步 Forward 加私有缓冲的串接没有收益，
不外推到其他执行器、线程或传输设计。
