# Candidate C PnP 固定存储优化

## 结论

`solveIppeMinimumRms` 的四点模型、像素和重投影数据改用固定 `std::array` 存储，
通过 `cv::Mat` 外部数据视图继续调用原有 OpenCV IPPE 双解、正深度筛选和最小 RMS
选择。生产提交为 `8a7f90e14935c45a7994e1453ee3c352025b8698`，仅修改
`simulation/companion/src/rm_auto_aim.cpp`。

生产选择器微基准由 `1.431600 ms` 降至 `1.407915 ms`，减少 `0.023684 ms`
（`-1.6544%`）。同一批完整管线运行中，PnP 阶段均值由 `1.701825 ms` 降至
`1.650261 ms`；完成帧 FPS 由 `26.383214` 增至 `26.449848`。取走结果 FPS
由 `26.366548` 变为 `26.416515`，两组范围有轻微重叠，不据此宣称稳定的
消费吞吐提升。

## 实现合同

算法、双解数量、有限值检查、正深度检查、重投影误差顺序、`3 px` 门限、稳定分数
排序和首个有效候选返回语义均保持不变。固定数组只消除四点容器和逐解投影容器分配，
不改变求解器或输出字段。生产 diff 为
[production-fixed-storage.diff](results/pnp-fixed-storage/production-fixed-storage.diff)。

host 侧使用真实 `selectNpuArmorPose` 对 1684 帧保存的 detections 重放，并补充 12
个小、大、畸变、无解、回退、分数并列和类别过滤 case；全部输出字段逐位一致。
[host-selector-comparison.json](results/pnp-fixed-storage/host-selector-comparison.json)
记录 `43346` 个字段比较、`0` mismatch。

板端使用同一组 1684 帧和 12 个针对性 case，A/B 输出 checksum 相同。同步
VisionWorker 门按输入 PPM 文件名和 SHA-256 对齐 7 帧，每帧比较 24 个字段，
共 `168/168` 无差异，覆盖 selected 类/颜色/尺寸/分数、PnP 有效性、相机系位置、
重投影 RMS、四个角点、机体系位置和错误字段。同步探针的 `pose_valid=false`，
未生成 world 坐标；完整管线的 world 仅按 polled 结果核验 count 不变式。

板端完整结果和计数见
[board-selector-run.json](results/pnp-fixed-storage/board-selector-run.json)、
[board-selector-gate-summary.json](results/pnp-fixed-storage/board-selector-gate-summary.json)。

该结果证明未改模型和门限路径上的重放等价，不构成绝对精度通过声明。

## 性能

选择器微基准按 `A B B A A B` 运行，每跑预热 2 遍、测量 20 遍，每遍 1684 帧
（`33680` 次测量调用）。三次 A 与三次 B 的总耗时范围分离，完整 1684 帧与每个
pass checksum 相同。原始结果见
[microbench-comparison.json](results/pnp-fixed-storage/microbench-comparison.json)。

完整管线使用 Candidate C strategy1 模型
`60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a`、
7 个固定 PPM、camera `30 Hz`、ToF 每路 `15 Hz`、`frames_preload=1`、
`pipeline_slots=1`。
六次运行分别启动进程，按 `A B B A A B` 各运行 3 次，每次采样 `20 s`。

| 指标 | control | candidate |
| --- | ---: | ---: |
| `completed_frame_fps` | `26.383214` | `26.449848` |
| `polled_fps` | `26.366548` | `26.416515` |
| PnP stage | `1.701825 ms` | `1.650261 ms` |
| process CPU | `18.571143%` | `18.458961%` |
| peak RSS mean | `55437.333 KiB` | `55334.667 KiB` |
| frame age mean of run means | `59.684151 ms` | `59.501513 ms` |
| frame age p95 range | `70–80 ms` | `70 ms` |
| frame age worst max | `140 ms` | `130 ms` |

三次 `completed_frame_fps` 分别为 control
`26.349885 / 26.399880 / 26.399877`、candidate
`26.449882 / 26.449855 / 26.449807`。三次 `polled_fps` 分别为 control
`26.299886 / 26.399880 / 26.399877`、candidate
`26.449882 / 26.399855 / 26.399808`。

`completed_frame_fps` 定义为 `worker_completed / elapsed`；`polled_fps` 定义为
`polled_results / elapsed`。六次运行中有三次存在 1 个已由 worker 完成但未在采样
窗口内取走的结果，stage samples 按 polled 结果统计。
process CPU 是同一单核进程基准下的百分比，不是整机利用率。
其定义为进程 CPU 时间除以采样 elapsed，单核满载记为 `100%`。

## 校验回执

原始完整管线回执保持 `status=failed` 和原始测量不变：
[full-chain-original-failed-receipt.json](results/pnp-fixed-storage/full-chain-original-failed-receipt.json)。
原 semantic SHA 要求不同吞吐运行间的
`decoded_candidates`、`detected`、`pnp_selector_calls`、`pnp_valid`、分类计数和
world 计数完全相等；这些总数依赖实际完成/取走帧数，该跨运行相等假设不成立。

独立更正回执按每个 polled 结果检查 errors/fatal/reject/invariant 关系，并使用同
PPM、同 SHA 的同步 A/B 字段门替代吞吐相关总数比较：

- [corrected-validation-receipt.json](results/pnp-fixed-storage/corrected-validation-receipt.json)
- [validation-summary.json](results/pnp-fixed-storage/validation-summary.json)
- [synchronous-run-receipt.json](results/pnp-fixed-storage/synchronous-run-receipt.json)
- [synchronous-build-receipt.json](results/pnp-fixed-storage/synchronous-build-receipt.json)
- [synchronous-control.json](results/pnp-fixed-storage/synchronous-control.json)
- [synchronous-candidate.json](results/pnp-fixed-storage/synchronous-candidate.json)

定向 CTest `rm_auto_aim`、`armor_corner_pnp`、`npu_vision` 为 `3/3` 通过，
真实退出码为 `0`：
[ctest-output.log](results/pnp-fixed-storage/ctest-output.log)、
[ctest.exit](results/pnp-fixed-storage/ctest.exit)。

## 构建与复现

通用脚本默认的 `build/nano-algorithms/algorithm_load_test` 是
`COMPANION_WITH_CVI_NPU=OFF` 的构建，不作为 NPU 入口。NPU 管线使用
`work/npu-aim-fps-20261102/two-slot-board/build-rvv`：Release、
`COMPANION_WITH_CVI_NPU=ON`、RISC-V musl GCC。直接链接
`companion_rm_auto_aim` 的消费者为 `algorithm_load_test`、
`drone_companion_runner`、`companion_benchmark`、`companion_npu_vision`、
`test_rm_auto_aim` 和 `test_armor_corner_pnp`。

`build-rvv` 只增量更新 `algorithm_load_test` 及其
`rm_auto_aim.cpp.o`/`libcompanion_rm_auto_aim.a`，其余依赖库未重建。
新标准 NPU binary SHA-256 为
`5196e4dcd7d8d02242aa86f486796cc760ac52b42014ce61d9de5361f8e3ffff`，
与受测 candidate work binary 相同。构建命令、前后哈希及配置见
[build-consumers.json](results/pnp-fixed-storage/build-consumers.json)、
[standard-npu-build-manifest.json](results/pnp-fixed-storage/standard-npu-build-manifest.json)
和 [standard-npu-build.log](results/pnp-fixed-storage/standard-npu-build.log)。

复现脚本与原始参数回执：

- [run_fixed_storage_fullchain_ab.py](results/pnp-fixed-storage/run_fixed_storage_fullchain_ab.py)
- [run_semantic_sync.py](results/pnp-fixed-storage/run_semantic_sync.py)
- [validate_results.py](results/pnp-fixed-storage/validate_results.py)
- [worker_frame_probe_body.cpp](results/pnp-fixed-storage/worker_frame_probe_body.cpp)
- [production-flags-audit.json](results/pnp-fixed-storage/production-flags-audit.json)
- [SHA256SUMS](results/pnp-fixed-storage/SHA256SUMS)
