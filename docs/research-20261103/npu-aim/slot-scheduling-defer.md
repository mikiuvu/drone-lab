# CV181X 双槽 NPU 调度与延迟 decode 门控

## 结论

在 CV181X 的 `pipeline_slots=2` 配置下，将上一帧 decode/PnP 的放行延后到下一帧
预处理结束、实际 SDK forward 之前，可以在不修改模型、输入、阈值和 PnP 数学的
前提下提高固定图回放的检测吞吐。正式 normal 二进制的最终 6 窗中，单槽基线 S
的 polled FPS 为 `26.149873 / 26.399884 / 26.399854`，双槽延迟 decode D 为
`27.299846 / 27.299849 / 27.399878`；两组范围分离。均值由
`26.316537` 提升到 `27.333191 FPS`，增加 `1.016654 FPS`（`3.863%`）。

该收益伴随帧龄和 CPU 上升：帧龄均值从 `59.644 ms` 增至 `62.848 ms`，p95 从
`70 ms` 增至 `80 ms`；进程 CPU 从 `18.538%` 增至 `21.538%`。因此双槽延迟
decode 作为显式可选配置保留，默认仍为单槽、`defer_decode_until_next_forward=false`。

## 调度机制

配置新增
[`defer_decode_until_next_forward`](../../../simulation/companion/include/companion/npu_vision.hpp#L76)，
仅在 `pipeline_slots=2` 时允许启用。下一帧已入队且图像已在内存时，上一帧的
decode 放行延迟到下一帧预处理结束；`beginInfer` 在实际 SDK forward 前调用
pre-forward 回调，由该回调释放上一帧 decode。

在已有 `companion.vision.npu` 节点中加入或覆盖以下两项：

```json
"pipeline_slots": 2,
"defer_decode_until_next_forward": true
```

以下路径立即释放或安全结束，不会为等待下一帧而阻塞：最后一帧、空队列、
file-backed 下一帧、下一帧 validation reject、没有空闲槽、prepare/forward
异常、decode 异常、stop 和 fatal。decode 许可的状态变更与 condition-variable
wait 使用同一 `pipeline_mutex` 协议；测试构建保留精确 arm/release 关系及
lost-wakeup 负向对照，正式构建不包含这些 hook、trace 或大数组。

实现位于
[`npu_vision.cpp`](../../../simulation/companion/src/npu_vision.cpp#L242)、
[`vision_worker.cpp`](../../../simulation/companion/src/vision_worker.cpp#L467)
和 [`npu_vision.hpp`](../../../simulation/companion/include/companion/npu_vision.hpp#L49)。
源码提交为 `ac67371b4d8f8f2c81bae5982f8a9c56ebd8127d`，共 9 个文件。

## 验证

Host 回归使用真实 `VisionWorker` 和 mock CVI runtime，覆盖 12 个 defer
生命周期 case、`test_npu_vision` 和 `test_vision_worker`。14 项相关回归全部
通过；证据由 12 项首次通过记录和 2 项竞态修复后通过记录组成。lost-wakeup
受控竞态保留旧无锁 release 的负向证明和同锁修复路径。证据见
[`host-regression-2.receipt.json`](results/slot-scheduling-defer/host-regression-2.receipt.json)、
[`host-race-fix.receipt.json`](results/slot-scheduling-defer/host-race-fix.receipt.json)
和 [`host-final.receipt.json`](results/slot-scheduling-defer/host-final.receipt.json)。

正式 normal 二进制使用 Release `-O3 -DNDEBUG`、`COMPANION_DEFER_TEST_HOOKS=OFF`
构建。`NPU_ARMOR_DECODE_C906_RVV07=1` 和 `-mcpu=c906fdv` 仅作用于
`npu_armor_decode.cpp`，其余 translation unit 沿用原 flags。二进制 SHA-256 为
`660cd380ca7a1fb4f15928878530a0ca37e959e83d33124f6d952cfa563943ae`，大小
`738832 B`，`.bss=0x4a0`。normal 二进制中 hook/trace 标记均不存在。构建记录见
[`normal-rvv-build.receipt.json`](results/slot-scheduling-defer/normal-rvv-build.receipt.json)。

板端并发 gate 使用当前 Candidate C 模型
`60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a` 和 7 张
固定 PPM。真实双槽并发路径 `max_inflight=2`，7 帧逐帧比较
`frame`、`frame_valid`、`npu`、`npu_detections`、selected class/color/size/score、
`pnp`、`pnp_body_m`、`world_valid`、`world` 和 `error` 共 13 个字段，和 stock
serial golden 的差异为 0。gate 二进制 SHA-256 为
`9fc39d8a78922140aa420ad3abef83ce046a935bee8906b1b852eebbf542f9ac`，投影结果
SHA-256 为 `93453ccf46bad7006c343e5d2e725ffaab76c1d453b652d77b153e15b6a3d1c8`。
证据见 [`final-gate.json`](results/slot-scheduling-defer/final-gate.json)、
[`stock-gate-golden.json`](results/slot-scheduling-defer/stock-gate-golden.json) 和
[`slot_defer_gate_clean.cpp`](results/slot-scheduling-defer/slot_defer_gate_clean.cpp)。

## 正式 6 窗

使用 normal 二进制、同一 Candidate C 模型、原 7 PPM、paced 回放、
`camera_hz=30`、每路 `tof_hz=15`、`frames_preload=1`，每窗 20 s，关闭 trace。
顺序为 `S,D,D,S,S,D`。六次远端进程退出均为 0，板端二进制和 gate 均为 `0700`。

| 配置 | worker-completed FPS | polled FPS | 均值 polled FPS |
| --- | --- | --- | ---: |
| S：单槽，defer=false | 26.249872 / 26.399884 / 26.399854 | 26.149873 / 26.399884 / 26.399854 | 26.316537 |
| D：双槽，defer=true | 27.349846 / 27.399848 / 27.399878 | 27.299846 / 27.299849 / 27.399878 | 27.333191 |

worker-completed 均值由 `26.349870` 增至 `27.383191 FPS`，增加
`1.033321 FPS`（`3.922%`）。completed 与 polled 分别按 worker 完成结果和
实际取走结果统计，不混用。

| 指标 | S 三次 | D 三次 |
| --- | --- | --- |
| frame age 均值 | 59.216 / 59.792 / 59.924 ms | 62.473 / 63.352 / 62.719 ms |
| frame age p95 | 70 / 70 / 70 ms | 80 / 80 / 80 ms |
| process CPU | 18.445 / 18.534 / 18.635% | 21.190 / 21.711 / 21.712% |
| peak RSS | 53948 / 55140 / 55084 KiB | 55704 / 55508 / 55240 KiB |
| result replaced | 0 / 0 / 0 | 1 / 1 / 0 |
| failed / fatal / errors | 0 / 0 / 0 | 0 / 0 / 0 |

进程 CPU 为采样窗口内进程 CPU 时间 / elapsed，单核满载记为 100%。frame age
由 10 ms 分辨率的采样统计，p95 的 70/80 ms 是实际采样桶值。S 首窗保留冷启动
`stale=1`、`deadline_misses=1`；其余 S/D 窗 stale、failed、fatal、errors 均为 0。
world 计数不变式在六窗均成立。

最终结果见 [`final-summary.json`](results/slot-scheduling-defer/final-summary.json)、
[`final-receipt.json`](results/slot-scheduling-defer/final-receipt.json) 和
[`final-protection.json`](results/slot-scheduling-defer/final-protection.json)。
原始测量驱动为 [`run_final_six.py`](results/slot-scheduling-defer/run_final_six.py)，
配置为 [`config-S.json`](results/slot-scheduling-defer/config-S.json) 和
[`config-D.json`](results/slot-scheduling-defer/config-D.json)。

`run_final_six.py` 固定校验测量时的 HEAD
`13265433224f1e7d9b5a2feaf4ff7f83088c2ca3`、normal/gate 二进制 SHA、模型 SHA、
golden SHA 和 7 个 fixture SHA；在代码提交 `ac67371` 后，它会因 HEAD 校验在
上传前停止。重放时应使用 `final-receipt.json` 中每个 `runs[].execution.command`
的真实远端 argv，并保持以下输入定位不变：

| 输入 | 当前仓库路径 / 文件 SHA-256 |
| --- | --- |
| normal 二进制 | `work/npu-aim-fps-20261103/slot-scheduling-audit/defer-prototype/production-integration/normal-build-rvv/algorithm_load_test`，`660cd380ca7a1fb4f15928878530a0ca37e959e83d33124f6d952cfa563943ae` |
| gate 二进制 | `work/npu-aim-fps-20261103/slot-scheduling-audit/defer-prototype/production-integration/gate-clean/slot_defer_gate_clean`，`9fc39d8a78922140aa420ad3abef83ce046a935bee8906b1b852eebbf542f9ac` |
| 模型 | `work/npu-aim-fps-20261102/npu-forward-strategy1/build/infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel`，`60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a` |
| 7 PPM | `work/npu-aim-fps-20261101/fixture/` 下 `frame_000006.ppm`、`frame_000300.ppm`、`frame_000700.ppm`、`frame_000842.ppm`、`frame_001100.ppm`、`frame_001400.ppm`、`frame_001600.ppm`，逐文件 SHA 见 `final-receipt.json` 的 `preflight.inputs` |
| poses / terrain | `work/npu-aim-fps-20261101/fixture/poses.json` / `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap`，SHA 见 `final-receipt.json` |

## 三配置支持对照

更早的 9 窗 `S,U,D,U,D,S,D,S,U` 使用 prototype 二进制
`fb844253197ccc6223fbea9be8df585700e72474b3ee6bc01ceb15ed2ef08f36`，只作为
调度关系的支持证据，不与上面的 normal 二进制 6 窗混合。三配置分别表示单槽、
双槽不延迟 decode、双槽延迟 decode。prototype 和 normal 两组均使用相同
Candidate C 模型、固定输入和调度数学，仅二进制构建与调度配置不同。

| 配置 | completed 均值 | polled 均值 | CPU 均值 | frame age 均值 |
| --- | ---: | ---: | ---: | ---: |
| S | 26.333208 | 26.283209 | 18.368% | 59.329 ms |
| U：slots2, defer=false | 26.999866 | 26.933200 | 20.403% | 62.667 ms |
| D：slots2, defer=true | 27.366533 | 27.299867 | 21.552% | 62.155 ms |

该对照同时显示双槽本身的吞吐增量、延迟 decode 的进一步增量，以及帧龄和 CPU
代价。原始记录见
[`formal9-receipt.json`](results/slot-scheduling-defer/formal9-receipt.json) 和
[`run_formal_balanced.py`](results/slot-scheduling-defer/run_formal_balanced.py)。

## 失败证据保留

首次正式 9 窗驱动在上传后以 exit `126` 退出，stderr 为
`algorithm_load_test: Permission denied`。该失败没有执行算法，原始远端目录在
失败后保留并取回证据。后续在独立 session 重新上传已具备执行权限的同一 SHA
二进制和 gate，远端 mode 记为 `0700`，再开始 9 窗。原始回执见
[`first-attempt-exit126.receipt.json`](results/slot-scheduling-defer/first-attempt-exit126.receipt.json)
和 [`first-attempt-exit126.stderr.txt`](results/slot-scheduling-defer/first-attempt-exit126.stderr.txt)。

远端三棵失败上传目录和嵌入 mock 已按显式文件清单删除，最终只读核验确认路径
全部不存在：
[`remote-residue-verification.json`](results/slot-scheduling-defer/remote-residue-verification.json)。

## 适用范围

结果来自固定 7 张 PPM 的有节奏回放，没有接入真实相机或 ToF 硬件；camera/ToF
频率用于驱动回放节奏。吞吐和帧龄是完整程序在当前缓存、模型和板端温度条件下的
20 秒观测值，不包含对真实曝光、传输和场地输入波动的推断。Candidate C 采用相对
保真评估，没有人工真值或绝对检测精度结论。

本改动的数学、模型字节、输入归一化、PnP 求解、阈值、优先级和调频均未变化。
