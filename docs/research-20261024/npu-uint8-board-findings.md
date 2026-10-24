# CV181x uint8 原始输入前向：板端等价与资源实测

## 结论

- 新模型 `infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel`（SHA-256 `cc601073…68adda`）在
  LicheeRV Nano 上可加载运行：SDK 报告的输入张量为 `images_raw` uint8 1,3,480,640、count 921600、
  mem_size 921600 B、qscale 1、zero_point 0、pixel_format `rgb-planar`，与 runner 的已知契约逐项一致。
- 6 个固定帧与 timing frame 的输出张量，在 BF16 对照模型（`dab544c5…6e531d88`）与 uint8 候选之间
  逐字节相同，解码出的检测结果相同；反序轮次只复测 timing frame 与 frame_000006，这两例与首轮
  跨运行重跑同样逐字节相同。
- 单进程 200/10：预处理 12.7218 → 6.8784 ms，forward 111.8173 → 116.4564 ms，端到端
  126.5714 → 125.3625 ms（7.9007 → 7.9769 Hz），进程 CPU 11.8420% → 7.2556%，峰值 RSS 4792 → 4856 KB。
- 与定位并发（40 iters / 5 warmup，各 1 组）：NPU 7.0044 → 7.4424 Hz、NPU CPU 10.6156% → 6.8402%；
  定位 89.7164 → 91.7964 Hz、估计器 P99 149.5292 → 143.0334 ms；两组 NPU 稳态窗口都严格落在定位
  loop 内，`valid` 与 `cleanup_verified` 均为 true，定位 RMSE 0.0369268 m 与 ToF 指纹 `df613bc1…` 不变。
- 适用范围：测量对象是离线固定帧回放，链路可用且释放 CPU；端到端收益约 1%（约 1.2 ms），与
  forward 变慢约 4.6 ms 大部分抵消。每组顺序只有 1 组数据，不作为统计显著性结论。

## 变更与本地验证

- 源码提交 `3c03bb9`，4 个文件：`simulation/research/npu_forward_runner.cpp`（SHA-256 `bf889b7e…`）、
  `npu_armor_decode.hpp`（`7408637f…`）、`npu_armor_decode.cpp`（`671b9857…`）、
  `simulation/tests/test_npu_armor_decode.cpp`（`2368c7f8…`）；完整哈希见 evidence。
- 契约：`checkArmorUint8InputContract` 逐项核对张量名 `images_raw`、qscale 1、zero_point 0、
  pixel_format `rgb-planar`（数值 2），runner 侧 `static_assert` 把该数值绑定到 `cviruntime.h` 的真实枚举；
  uint8 输入直接写原始 0..255 NCHW 像素（`writeArmorInputRgbU8To`，带容量检查），不除 255、不套 bf16 表；
  uint8 张量配 `--input-f32` 明确拒绝；fp32/bf16 路径行为不变。
- 主机测试（WSL Ubuntu-22.04，g++ 11.4.0）：编译 exit 0，运行 exit 0，输出 `npu armor decode: OK`；
  新增覆盖 256 取值直通、NCHW 顺序、identity/resize/奇数 pad、容量与空指针边界、契约拒绝
  （非恒等量化、RGB/BGR packed、BGR planar、纯张量布局、名称不符）。
- 板端二进制交叉编译 exit 0：`build/npu-uint8-board-20261024/npu_forward_runner`，98224 B，
  SHA-256 `59b04f97…242d02`。
- 本机 MinGW 8.1.0 的 `cc1plus.exe` 缺运行期依赖（0xC0000135），与源码无关，主机检查改用 WSL 工具链。

## 板端 solo 200/10（同一 runner 与 timing frame，每行 1 组；反序轮次只复测 frame_000006 与 timing frame）

| 轮次顺序 | 模型 | 预处理 ms | forward ms | decode ms | copy ms | 端到端 ms | Hz | 进程 CPU % | 峰值 RSS KB |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| bf16 → uint8 | bf16 | 12.7218 | 111.8173 | 1.4907 | 0.5321 | 126.5714 | 7.9007 | 11.8420 | 4792 |
| bf16 → uint8 | uint8 | 6.8784 | 116.4564 | 1.4921 | 0.5260 | 125.3625 | 7.9769 | 7.2556 | 4856 |
| uint8 → bf16 | bf16 | 12.7110 | 111.8147 | 1.4885 | 0.5395 | 126.5632 | 7.9012 | 11.8375 | 4740 |
| uint8 → bf16 | uint8 | 6.8951 | 116.4592 | 1.4930 | 0.5358 | 125.3930 | 7.9749 | 7.2523 | 4844 |

## 板端共存（同定位二进制、同 file 量测，40/5，各 1 组）

| 模型 | NPU Hz | NPU 进程 CPU % | 整机 busy %（采样窗口） | 定位 Hz | 估计器 P99 ms | 窗口严格包含 | valid |
| --- | --- | --- | --- | --- | --- | --- | --- |
| bf16 | 7.0044 | 10.6156 | 97.9034 | 89.7164 | 149.5292 | 是 | true |
| uint8 | 7.4424 | 6.8402 | 95.9670 | 91.7964 | 143.0334 | 是 | true |

整机 busy % = Δbusy_ticks / Δtotal_ticks（板端 `/proc/stat`），/proc/uptime 只记录相邻采样窗口
跨度（bf16 10.8900 s、uint8 10.9000 s）；它是采样窗口内的平均整机负载，不是 NPU 硬件利用率，
NPU 进程 CPU % 只是该进程自身占用。

## 已测与未测

- 已测：离线固定帧回放（6 帧 + timing frame）两模型输出等价；solo 200/10 两轮顺序；与定位 replay
  并发各 1 组；CLOCK_MONOTONIC 窗口包含、产物完整性、进程清理与远端哈希校验。
- 未测：真实相机采集与 ISP 通路、PnP/位姿解算、飞控与闭环控制、长时温漂与多组重复统计、
  INT8 量化输入路径。定位 100 Hz 目标未达到（89.7–91.8 Hz）；候选不修改定位算法及 10 ms 预算，
  未消除定位耗时长尾。

## 复现与归档

- 命令与退出状态：`results/npu-uint8-board-20261024/logs/commands-and-results.txt`；原始日志
  `native-test-build.log`、`native-test-run.log`、`build-cross.log`（按原始字节归档）。
- 板端入口：`scripts/run_npu_forward.py`（solo A/B 与占用核对）、`scripts/run_board_coexistence.py`
  （定位 + NPU 并发），参数见上面的日志文件。
- 归档目录 `results/npu-uint8-board-20261024/`：原始 JSON/日志/事件文件与全部 22 个输出张量
  （每个 529200 B）保留，逐文件字节数与 SHA-256 见 `archive_manifest.json`；等价与耗时汇总见
  `compare-report.json`。
