# 板端 NPU 完整视觉链路与算法内核文件回放负载

测量对象为 LicheeRV Nano（CV181x，RISC-V64，`10.132.85.1`）上的单进程 `algorithm_load_test`。该进程对真实 cvimodel 执行 NPU 前向，输入为真实 640×480 PPM 帧，完整视觉链路覆盖 letterbox 预处理、NPU 前向、输出拷贝、v8-21 解码、PnP 与世界投影；同一进程内并发运行估计器预测、三路 ToF 融合、光流与高度辅助、导航、装甲跟踪、周期学习与四车任务调度内核。

主机 UTC 测量窗口 2026-10-26T20:01:54.684768+00:00 至 2026-10-26T20:03:19.909377+00:00；板端 uptime 50070.05 s 至 50154.84 s，boot_id `ba9d0ef2-8154-4b4e-bfaa-fa662bb9c73b` 未变。

输入为 7 张离线视频帧循环回放，画面与地形、位姿之间没有同步关系。测量不含相机采集与 ISP、USB/MIPI 驱动、ToF 硬件 I/O、MAVLink 传输、执行器与飞控闭环。

关键结果：

- 三次 20 s 回放的退出码均为 0，每次 poll 取回的帧都产生有效 PnP 与世界投影（24hz-a 132、24hz-b 133、15hz-a 132）。完整链路实际完成速率 6.60–6.65 Hz，NPU 前向均值 112.17–112.23 ms。
- 24 fps（41.7 ms）与 15 fps（66.7 ms）相机截止均未达到：poll 样本的单帧服务时间与端到端帧龄全部超过这两个阈值。
- 进程内部 `getrusage` 覆盖 20 s 回放，CPU 30.3–30.6%，`ru_maxrss` 21,320–21,664 KiB；外侧 0.5 s `/proc` 采样覆盖启动与退出，进程 CPU 34.6–34.9%，VmHWM 21,320–21,664 KiB，`statm` RSS 峰 16,704–21,400 KiB。两组窗口不同，分列给出。
- 地形为 2026-10-10 运行的原始三角面夹具 `terrain_fixed.f32`（123,903 面，SHA-256 `06a8d137e7f78831a339144f720cbb2b97404b2edbb3bb2ba1f9759a22920742`），不是当前 RMUC2027 的 SAH 地形 `terrain.sah.rmtmap`（SHA-256 `97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6`）；`tof_frame` 的 raycast 成本只对应这份夹具。
- 24 Hz 两次重复的同口径差异：`frame_compute` p50 +1.01%、mean -0.65%，NPU forward p50 -0.00%、mean +0.05%，PnP p50 +3.65%，poll 帧数 132 与 133。

## 1. 测量范围与口径

- 覆盖：letterbox 预处理、NPU 前向、输出拷贝、v8-21 解码、PnP、世界投影、worker 最新帧调度，以及并发运行的估计器预测、三路 ToF 融合、光流与高度辅助、导航、装甲跟踪、周期学习与四车任务调度内核。
- 不覆盖：相机采集与 ISP、USB/MIPI 驱动、ToF 硬件 I/O、MAVLink 传输、执行器与飞控闭环。
- 输入：7 张 640×480 P6 PPM（视频帧 6、300、700、842、1100、1400、1600）循环回放，共 6,451,418 B。运行期由 worker 逐帧 `readPpm`（`simulation/companion/src/vision_worker.cpp:139-143`），读文件与 PPM 解码计入 `frame_compute_ms`，不计入 `npu_preprocess_ms`；启动只探测首帧几何，耗时 0.0162 s，未做整组预加载。
- 相机速率 24 Hz（24hz-a、24hz-b）与 15 Hz（15hz-a）；ToF 每路 15 Hz；循环周期 10 ms；每次运行 20 s。
- 单帧服务时间取 `frame_compute_ms`，从 worker 取到请求到结果完成，含运行期读 PPM，不含排队等待与帧龄；端到端帧龄取曝光到 poll 取回的 `vision_pipeline.frame_age`。
- `calls/s` 为观测样本数除以运行墙钟，是本组样本的实际调用率；`能力参考 Hz` 为 1000/mean，只描述单次调用的反比开销，不是链路吞吐。
- 阶段分位数只覆盖 poll 取回的样本（`stage_ms_scope=polled_results`）。worker 实际完成量取 `worker_completed`；`completed` 与 `polled` 的差额包含被替换、过期以及结束时尚未取回的帧，不作精确守恒推断。
- 内参与外参取 reference calibration（`measured=false`），未实机标定；PnP 与世界投影只提供计算成本与链路执行证据，不构成实物定位精度结论。

## 2. 平台、运行身份与视觉配置

| 项 | 值 |
| --- | --- |
| 板端地址 / 目录 | `10.132.85.1` / `/root/codex-bench/full-chain-20261026T200150Z` |
| boot_id | `ba9d0ef2-8154-4b4e-bfaa-fa662bb9c73b` |
| 板端 uptime | 50070.05 s 至 50154.84 s |
| RV64 ELF | `algorithm_load_test`，690,424 B，SHA-256 `02b9057c0ec6aacb029dc5e9291efda016c1826ca657435e96e41c3630ce38f8` |
| NPU 运行时 | `/usr/bin/lib/libcviruntime.so`，SHA-256 `805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f` |
| 模型 | `model.cvimodel`，7,664,408 B，SHA-256 `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| 输入 | 7 张 640×480 P6 PPM，运行期解码 |
| CLK_TCK | 100 |
| NPU 利用率计数 | unavailable: /proc/tpu/usage_profiling disabled |

运行期 `/proc/<pid>/maps` 中 `libcviruntime.so` 的三段映射记录在 `data/runs/*.maps.txt`；三次运行都映射 `/usr/bin/lib/libcviruntime.so`，装载基址随进程不同。

| 视觉配置项 | 值 |
| --- | --- |
| 输入尺寸 | 640×480 |
| 内参 fx / fy / cx / cy | 520.0 / 515.0 / 319.5 / 239.5 px |
| 畸变 | [-0.275, 0.115, 0.0013, -0.0008, -0.021] |
| 对象点 | small_object_points_m：灯条中心距 116 mm、灯条高度 55 mm，顺序左下、左上、右上、右下（与 `armorPlateCornersInProjectOrder` 一致） |
| 相机到机体 | 旋转 [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]，平移 (0.052, 0, 0) m |
| 检测阈值 | score 0.5，NMS 0.2 |
| 曝光快照 | 最近 80 ms 内匹配，三用例 valid 480/480/300，invalid 0/0/0 |

配置数值来源见 `stage/npu-vision-reference-source.json`：内参、畸变、外参与测量方差是示例值，未针对本组视频帧标定；对象点取自赛规模板装甲几何。

## 3. 回放用例

| 用例 | exit | 墙钟 s | camera Hz | ToF 每路 Hz | completed_ticks | skipped_ticks | deadline_misses |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 24hz-a | 0 | 20.000 | 24 | 15 | 2000 | 0 | 4 |
| 24hz-b | 0 | 20.000 | 24 | 15 | 2000 | 0 | 7 |
| 15hz-a | 0 | 20.000 | 15 | 15 | 2000 | 0 | 7 |

每次运行设 60 s 主机 deadline；内侧回放窗口三次均为 20.000 s，由用例按请求时长自然结束，`host_deadline_hit=false`。外侧实际进程启动到退出为 21.71–21.76 s，含启动探测与退出收尾。

板端命令（24 Hz；15 Hz 仅把 `--camera-hz` 改为 15）：

```
cd /root/codex-bench/full-chain-20261026T200150Z && LD_LIBRARY_PATH=/usr/lib:/usr/bin/lib ./algorithm_load_test --vision-backend npu --npu-config ./npu-vision.json --frames-dir ./frames --terrain ./terrain_fixed.f32 --poses ./poses.json --mode paced --seconds 20 --camera-hz 24 --tof-hz 15 --output ./out-npu-24hz-a.json
```

## 4. 视觉链路吞吐

| 用例 | submitted | completed | polled | pending replaced | result replaced | stale | future | failed | 实际完成 Hz |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 24hz-a | 480 | 132 | 132 | 346 | 0 | 0 | 0 | 0 | 6.60 |
| 24hz-b | 480 | 133 | 133 | 345 | 0 | 0 | 0 | 0 | 6.65 |
| 15hz-a | 300 | 133 | 132 | 166 | 0 | 1 | 0 | 0 | 6.65 |

`worker` 只保留最新待处理帧，`pending replaced` 是被新帧覆盖、未进入推理的提交；`completed` 是实际完成推理的帧数，`polled` 是主循环取回的结果数。24 Hz 组提交 480 帧、完成 132/133 帧，完成速率与 `frame_compute_ms` 均值 150.6/149.6 ms 对应，链路受单帧总服务时间限制，其中 NPU 前向均值约 112 ms 为主项；最新帧调度按设计丢弃中间帧。

## 5. NPU 阶段耗时

| 用例 | 阶段 | 样本 | 累计 ms | mean | p50 | p95 | p99 | max | calls/s | 能力参考 Hz |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 24hz-a | npu_preprocess_ms | 132 | 2771.5 | 20.996 | 14.557 | 50.923 | 59.706 | 63.419 | 6.60 | 47.63 |
| 24hz-a | npu_forward_ms | 132 | 14806.1 | 112.168 | 112.051 | 112.600 | 112.645 | 112.672 | 6.60 | 8.92 |
| 24hz-a | npu_output_copy_ms | 132 | 73.1 | 0.554 | 0.522 | 0.569 | 0.627 | 2.275 | 6.60 | 1806.08 |
| 24hz-a | npu_decode_ms | 132 | 217.5 | 1.647 | 1.322 | 3.998 | 5.050 | 5.393 | 6.60 | 607.02 |
| 24hz-a | npu_pnp_ms | 132 | 370.1 | 2.804 | 1.381 | 7.015 | 8.033 | 101.063 | 6.60 | 356.69 |
| 24hz-a | npu_world_ms | 132 | 1.7 | 0.013 | 0.013 | 0.013 | 0.014 | 0.024 | 6.60 | 77532.13 |
| 24hz-a | frame_compute_ms | 132 | 19874.6 | 150.565 | 141.546 | 186.993 | 194.260 | 244.466 | 6.60 | 6.64 |
| 24hz-b | npu_preprocess_ms | 133 | 2626.4 | 19.748 | 18.274 | 39.131 | 49.200 | 59.052 | 6.65 | 50.64 |
| 24hz-b | npu_forward_ms | 133 | 14926.0 | 112.226 | 112.046 | 112.720 | 112.808 | 118.659 | 6.65 | 8.91 |
| 24hz-b | npu_output_copy_ms | 133 | 70.8 | 0.533 | 0.520 | 0.591 | 0.669 | 0.828 | 6.65 | 1877.75 |
| 24hz-b | npu_decode_ms | 133 | 232.7 | 1.750 | 1.319 | 5.326 | 6.719 | 9.130 | 6.65 | 571.47 |
| 24hz-b | npu_pnp_ms | 133 | 286.5 | 2.154 | 1.432 | 6.760 | 9.341 | 9.641 | 6.65 | 464.16 |
| 24hz-b | npu_world_ms | 133 | 1.7 | 0.013 | 0.013 | 0.013 | 0.013 | 0.014 | 6.65 | 77854.27 |
| 24hz-b | frame_compute_ms | 133 | 19895.2 | 149.588 | 142.971 | 182.814 | 186.098 | 191.404 | 6.65 | 6.69 |
| 15hz-a | npu_preprocess_ms | 132 | 2732.4 | 20.700 | 14.496 | 44.006 | 52.610 | 56.211 | 6.60 | 48.31 |
| 15hz-a | npu_forward_ms | 132 | 14807.9 | 112.181 | 112.056 | 112.588 | 112.936 | 114.016 | 6.60 | 8.91 |
| 15hz-a | npu_output_copy_ms | 132 | 73.3 | 0.556 | 0.520 | 0.598 | 0.664 | 2.410 | 6.60 | 1799.96 |
| 15hz-a | npu_decode_ms | 132 | 219.2 | 1.660 | 1.318 | 4.139 | 5.364 | 8.533 | 6.60 | 602.30 |
| 15hz-a | npu_pnp_ms | 132 | 375.5 | 2.845 | 1.446 | 9.575 | 12.496 | 13.543 | 6.60 | 351.49 |
| 15hz-a | npu_world_ms | 132 | 1.7 | 0.013 | 0.013 | 0.014 | 0.014 | 0.014 | 6.60 | 75879.51 |
| 15hz-a | frame_compute_ms | 132 | 19788.5 | 149.913 | 140.035 | 182.548 | 194.018 | 204.963 | 6.60 | 6.67 |

`累计 ms` 由 mean × 样本数推导，运行 JSON 未单独记录阶段总时间；`calls/s` 是 poll 样本数除以运行墙钟。`frame_compute_ms` 是整帧服务时间，包含运行期读 PPM 与全部视觉阶段，不是各 NPU 阶段之和。
三用例 NPU 前向均值 112.17–112.23 ms，是链路吞吐的主要开销；对应能力参考 8.91–8.92 Hz，该值只描述单帧前向开销的反比，不等于可用帧率。

## 6. 相机截止

| 用例 | 单帧服务 > 41.7 ms | 单帧服务 > 66.7 ms | 帧龄 > 41.7 ms | 帧龄 > 66.7 ms | 样本 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 24hz-a | 132 | 132 | 132 | 132 | 132 |
| 24hz-b | 133 | 133 | 133 | 133 | 133 |
| 15hz-a | 132 | 132 | 132 | 132 | 132 |

24 fps 的截止为 41.7 ms，15 fps 的截止为 66.7 ms。单帧服务时间不含排队等待与帧龄，端到端帧龄从曝光计到 poll 取回；两项都只覆盖取回的帧。帧龄均值 177.2–199.5 ms，p50 170–190 ms。

## 7. 算法内核各环节

循环周期 10 ms。`imu_predict` 每 tick 调用一次，ToF 融合由 `tof_frame` 单独计量，两者不能合并。只有 `flow_height`、`tof_frame`、`vision_submit`、`target_tracking`、`periodic_learning`、`intercept_guidance` 在源码中记录 accepted/rejected；其余阶段的这两个字段没有分类语义，以 `-` 表示。

| 用例 | 阶段 | 样本 | accepted | rejected | 累计 ms | mean | p50 | p95 | p99 | max | calls/s | 能力参考 Hz |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 24hz-a | imu_predict | 2000 | - | - | 50.3 | 0.025 | 0.024 | 0.034 | 0.051 | 0.214 | 100.00 | 39782.47 |
| 24hz-a | tof_frame | 901 | 901 | 0 | 2345.5 | 2.603 | 1.144 | 5.622 | 8.985 | 12.334 | 45.05 | 384.13 |
| 24hz-a | flow_height | 1000 | 1000 | 0 | 114.4 | 0.114 | 0.101 | 0.125 | 0.235 | 9.526 | 50.00 | 8739.87 |
| 24hz-a | vision_submit | 480 | 480 | 0 | 24.9 | 0.052 | 0.050 | 0.065 | 0.094 | 0.636 | 24.00 | 19249.19 |
| 24hz-a | vision_poll | 2000 | - | - | 22.4 | 0.011 | 0.004 | 0.027 | 0.038 | 7.806 | 100.00 | 89437.12 |
| 24hz-a | navigation | 1000 | - | - | 16.8 | 0.017 | 0.015 | 0.025 | 0.070 | 0.084 | 50.00 | 59437.91 |
| 24hz-a | target_tracking | 1000 | 643 | 357 | 51.8 | 0.052 | 0.006 | 0.245 | 0.308 | 0.519 | 50.00 | 19302.28 |
| 24hz-a | intercept_guidance | 1000 | 643 | 357 | 23.3 | 0.023 | 0.023 | 0.028 | 0.034 | 0.038 | 50.00 | 42830.07 |
| 24hz-a | periodic_service | 1000 | - | - | 9.8 | 0.010 | 0.005 | 0.018 | 0.135 | 0.215 | 50.00 | 102002.10 |
| 24hz-a | periodic_learning | 1000 | 284 | 716 | 10.2 | 0.010 | 0.010 | 0.016 | 0.022 | 0.082 | 50.00 | 98301.35 |
| 24hz-a | team_impact_schedule | 200 | - | - | 7.0 | 0.035 | 0.033 | 0.045 | 0.072 | 0.107 | 10.00 | 28677.12 |
| 24hz-a | vision_pixel | 0 | - | - | - | - | - | - | - | - | - | - |
| 24hz-a | vision_detect_pnp | 0 | - | - | - | - | - | - | - | - | - | - |
| 24hz-a | green_guide | 0 | - | - | - | - | - | - | - | - | - | - |
| 24hz-b | imu_predict | 2000 | - | - | 57.1 | 0.029 | 0.026 | 0.036 | 0.051 | 3.542 | 100.00 | 35037.61 |
| 24hz-b | tof_frame | 901 | 901 | 0 | 2368.6 | 2.629 | 1.144 | 5.592 | 9.114 | 13.153 | 45.05 | 380.39 |
| 24hz-b | flow_height | 1000 | 1000 | 0 | 126.9 | 0.127 | 0.098 | 0.209 | 0.264 | 6.286 | 50.00 | 7878.36 |
| 24hz-b | vision_submit | 480 | 480 | 0 | 25.2 | 0.053 | 0.051 | 0.069 | 0.082 | 0.244 | 24.00 | 19042.33 |
| 24hz-b | vision_poll | 2000 | - | - | 14.4 | 0.007 | 0.005 | 0.029 | 0.038 | 0.289 | 100.00 | 138649.72 |
| 24hz-b | navigation | 1000 | - | - | 15.9 | 0.016 | 0.014 | 0.022 | 0.075 | 0.088 | 50.00 | 63057.43 |
| 24hz-b | target_tracking | 1000 | 643 | 357 | 54.3 | 0.054 | 0.006 | 0.242 | 0.299 | 3.544 | 50.00 | 18419.22 |
| 24hz-b | intercept_guidance | 1000 | 643 | 357 | 23.4 | 0.023 | 0.023 | 0.027 | 0.036 | 0.044 | 50.00 | 42717.52 |
| 24hz-b | periodic_service | 1000 | - | - | 9.8 | 0.010 | 0.005 | 0.019 | 0.130 | 0.228 | 50.00 | 102380.13 |
| 24hz-b | periodic_learning | 1000 | 284 | 716 | 10.1 | 0.010 | 0.010 | 0.015 | 0.022 | 0.077 | 50.00 | 98699.15 |
| 24hz-b | team_impact_schedule | 200 | - | - | 7.1 | 0.035 | 0.033 | 0.049 | 0.081 | 0.088 | 10.00 | 28240.61 |
| 24hz-b | vision_pixel | 0 | - | - | - | - | - | - | - | - | - | - |
| 24hz-b | vision_detect_pnp | 0 | - | - | - | - | - | - | - | - | - | - |
| 24hz-b | green_guide | 0 | - | - | - | - | - | - | - | - | - | - |
| 15hz-a | imu_predict | 2000 | - | - | 52.8 | 0.026 | 0.024 | 0.035 | 0.049 | 3.049 | 100.00 | 37853.78 |
| 15hz-a | tof_frame | 901 | 901 | 0 | 2358.3 | 2.617 | 1.132 | 5.666 | 9.062 | 13.053 | 45.05 | 382.05 |
| 15hz-a | flow_height | 1000 | 1000 | 0 | 114.5 | 0.114 | 0.095 | 0.194 | 0.272 | 3.191 | 50.00 | 8734.49 |
| 15hz-a | vision_submit | 300 | 300 | 0 | 15.0 | 0.050 | 0.048 | 0.066 | 0.084 | 0.089 | 15.00 | 19997.65 |
| 15hz-a | vision_poll | 2000 | - | - | 29.9 | 0.015 | 0.005 | 0.028 | 0.038 | 5.774 | 100.00 | 66844.74 |
| 15hz-a | navigation | 1000 | - | - | 16.1 | 0.016 | 0.014 | 0.023 | 0.075 | 0.086 | 50.00 | 62138.51 |
| 15hz-a | target_tracking | 1000 | 643 | 357 | 53.9 | 0.054 | 0.006 | 0.242 | 0.305 | 3.079 | 50.00 | 18562.33 |
| 15hz-a | intercept_guidance | 1000 | 643 | 357 | 23.4 | 0.023 | 0.023 | 0.028 | 0.035 | 0.040 | 50.00 | 42788.07 |
| 15hz-a | periodic_service | 1000 | - | - | 10.0 | 0.010 | 0.005 | 0.018 | 0.150 | 0.227 | 50.00 | 99832.28 |
| 15hz-a | periodic_learning | 1000 | 283 | 717 | 10.1 | 0.010 | 0.009 | 0.016 | 0.021 | 0.081 | 50.00 | 99058.16 |
| 15hz-a | team_impact_schedule | 200 | - | - | 7.1 | 0.036 | 0.034 | 0.046 | 0.076 | 0.108 | 10.00 | 28137.79 |
| 15hz-a | vision_pixel | 0 | - | - | - | - | - | - | - | - | - | - |
| 15hz-a | vision_detect_pnp | 0 | - | - | - | - | - | - | - | - | - | - |
| 15hz-a | green_guide | 0 | - | - | - | - | - | - | - | - | - | - |

阶段样本范围：

- `imu_predict`：每 10 ms 循环一次；只调用 Estimator::predict，不含 ToF 融合。
- `tof_frame`：每次 fuseTof 一帧；有界队列 take 后融合，三路合计。
- `flow_height`：50 Hz；每次含 fuseHeightAssist 与 fuseOpticalFlow，accepted/rejected 只统计光流返回。
- `vision_submit`：每 camera_hz 提交一帧。
- `vision_poll`：每 10 ms 循环轮询一次。
- `navigation`：50 Hz 控制意图计算。
- `target_tracking`：50 Hz 记录位姿回放与装甲跟踪更新。
- `intercept_guidance`：50 Hz 拦截规划与视觉目标更新。
- `periodic_service`：50 Hz 周期模型服务。
- `periodic_learning`：50 Hz 观测学习与预测。
- `team_impact_schedule`：10 Hz；每次更新四台车状态并执行 mission.step。
- `vision_pixel`：CPU 视觉分支阶段，NPU 后端不运行该分支。
- `vision_detect_pnp`：CPU 视觉分支阶段，NPU 后端不运行该分支。
- `green_guide`：绿色引导阶段，本次输入未启用引导。

`vision_pixel`、`vision_detect_pnp` 属于 CPU 视觉分支，NPU 后端不执行，样本为 0；`green_guide` 需要绿色引导输入，本组帧未启用，样本为 0。

## 8. 循环、调度与 ToF 队列

| 用例 | 指标 | 样本 | mean ms | p50 | p95 | p99 | max | >10 ms | >20 ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 24hz-a | tick_work | 2000 | 1.377 | 0.207 | 5.731 | 8.222 | 12.624 | 4 | 0 |
| 24hz-a | tick_completion_lag | 2000 | 1.521 | 0.316 | 5.848 | 8.471 | 12.727 | 4 | 0 |
| 24hz-a | navigation_intervals | 999 | 20.000 | 19.998 | 20.315 | 23.672 | 29.221 | 999 | 493 |
| 24hz-a | frame_age | 132 | 177.197 | 170.000 | 220.000 | 230.000 | 250.000 | 132 | 132 |
| 24hz-b | tick_work | 2000 | 1.400 | 0.210 | 5.737 | 9.325 | 19.613 | 6 | 0 |
| 24hz-b | tick_completion_lag | 2000 | 1.543 | 0.339 | 5.830 | 9.423 | 19.808 | 7 | 0 |
| 24hz-b | navigation_intervals | 999 | 20.000 | 19.994 | 20.335 | 23.613 | 26.282 | 999 | 479 |
| 24hz-b | frame_age | 133 | 177.368 | 170.000 | 210.000 | 220.000 | 230.000 | 133 | 133 |
| 15hz-a | tick_work | 2000 | 1.384 | 0.199 | 5.801 | 8.050 | 13.383 | 6 | 0 |
| 15hz-a | tick_completion_lag | 2000 | 1.532 | 0.313 | 5.901 | 8.188 | 13.481 | 7 | 0 |
| 15hz-a | navigation_intervals | 999 | 20.003 | 19.998 | 20.342 | 23.153 | 23.443 | 999 | 495 |
| 15hz-a | frame_age | 132 | 199.545 | 190.000 | 250.000 | 250.000 | 250.000 | 132 | 132 |

`navigation_intervals` 是相邻两次 50 Hz 导航调用的墙钟间隔，标称 20 ms，因此该行 `>10 ms` 列恒等于样本数，只用于对照间隔抖动。`deadline_misses` 统计 10 ms 循环 tick 完成滞后超过 10 ms 的次数。

| 用例 | ToF submitted | replaced | taken | 入槽到融合 ms (mean/p95/max) | 融合到当次 tick 结束 ms (mean/p95/max) | 帧龄 ms (mean/p95/max) |
| --- | ---: | ---: | ---: | --- | --- | --- |
| 24hz-a | 902 | 1 | 901 | 0.045/0.081/0.191 | 2.641/5.660/12.362 | 3.352/10.000/20.000 |
| 24hz-b | 902 | 1 | 901 | 0.045/0.078/0.225 | 2.667/5.638/13.181 | 3.352/10.000/20.000 |
| 15hz-a | 902 | 1 | 901 | 0.045/0.081/0.446 | 2.656/5.718/13.081 | 3.352/10.000/20.000 |

ToF 有界队列每路只保留最新一帧，`replaced` 记录被覆盖、未融合的帧；`submitted` 与 `taken` 的差额为被覆盖帧。三路有效格数：24hz-a 32/12/12，24hz-b 32/12/12，15hz-a 32/12/12。

## 9. PnP 类别

| 用例 | PnP valid | class 3 | class 4 | world valid |
| --- | ---: | ---: | ---: | ---: |
| 24hz-a | 132 | 117 | 15 | 132 |
| 24hz-b | 133 | 118 | 15 | 133 |
| 15hz-a | 132 | 116 | 16 | 132 |

运行 JSON 只记录 `pnp_valid_by_class_id`，不记录逐帧尺寸。解码阶段在 `simulation/research/npu_armor_decode.cpp:446` 由类别推导尺寸标记：`detection.size = (class_id == 1 || class_id == 7) ? 1 : 0`。PnP 在 `simulation/companion/src/npu_vision.cpp:299` 依据该标记选择对象点集合；本次有效样本只包含 class_id 3（3 号步兵）与 4（4 号步兵），两者都得到 `size=0`，因此使用 `small_object_points_m`：板心原点，四点顺序左下、左上、右上、右下，灯条中心距 116 mm、灯条高度 55 mm。物体的真实物理尺寸未知，报告只按 class_id 计数，不做尺寸占比推断。

## 10. 资源

进程内部计数由 `getrusage(RUSAGE_SELF)` 在结果写出前取得，`resources[]` 是进程内约 1 s 间隔的采样序列；外侧采样由独立进程每 0.5 s 读取 `/proc`，覆盖启动到退出。两组窗口不同，数值不能互相校验。

| 用例 | CPU s | CPU % | ru_maxrss KiB | 序列采样 | 序列窗 s | 序列 RSS 峰 KiB |
| --- | ---: | ---: | ---: | ---: | --- | ---: |
| 24hz-a | 6.063 | 30.3 | 21,616 | 20 | 0.00..19.11 | 17,056 |
| 24hz-b | 6.119 | 30.6 | 21,664 | 20 | 0.00..19.10 | 16,904 |
| 15hz-a | 6.071 | 30.4 | 21,320 | 20 | 0.00..19.09 | 16,708 |

| 用例 | 进程 CPU s | 进程 CPU % | 整机 CPU % | statm RSS 峰 KiB | VmHWM 峰 KiB | MemAvailable 低 KiB | thermal 峰 °C | 采样窗 s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 24hz-a | 7.52 | 34.6 | 43.8 | 17,044 | 21,616 | 73,200 | 67.17 | 21.71 |
| 24hz-b | 7.59 | 34.9 | 44.3 | 21,400 | 21,664 | 73,168 | 68.92 | 21.74 |
| 15hz-a | 7.53 | 34.6 | 44.0 | 16,704 | 21,320 | 73,028 | 69.62 | 21.76 |

内侧 `ru_maxrss` 是内核记录的峰值常驻集，外侧 VmHWM 是同一定义在 `/proc/<pid>/status` 中的快照，两者量级一致；`statm` RSS 峰是采样时刻的当前值，低于历史峰值。整机 CPU 由 `/proc/stat` 计数器差计算，包含同一窗口内的其它进程。

## 11. 地形与位姿夹具

| 项 | 值 |
| --- | --- |
| 地形文件 | `stage/terrain_fixed.f32`，4,460,508 B，SHA-256 `06a8d137e7f78831a339144f720cbb2b97404b2edbb3bb2ba1f9759a22920742` |
| 仓库来源 | `simulation/runtime/run_20261010_201647/original_base/terrain_fixed.f32`（SHA-256 相同） |
| 格式 | 无头小端 float32 N×3×3 三角面，36 B/面，123,903 面 |
| 几何范围 | x [-14.5814, 14.5686] m，y [-8.0438, 8.0062] m，z [0.0000, 3.6981] m |
| 地图配置 | `simulation/runtime/run_20261010_201647/map.json`，name=`rmuc_2026_sentry26`，official_field=false，label=`Sentry26 2026 全场地形 · 开放边界派生版` |
| 地图来源 | Boombroke/Sentry26 commit 9f3ae17627cef5ca1f102a27668f8b5e78a2cdb1, rmuc_2026.stl. Preserved complete interior terrain; 30 enclosing triangles extending to 18.27 m excluded. World z offset -0.2275390625 m. See models/terrain/rmuc_2026_sentry26/provenance.json. |
| 位姿夹具 | `stage/poses.json`，2,093 条，SHA-256 `434676823c2793466884e1330b233e8a4c25a4d0d7e551d8a5795ac870e0e95f`；取自 run_20261010_201647 的 companion_0..3.jsonl |
| 运行时地形存储 | 6,500,276 B（三角面、排序索引、AABB 节点与并行阈值容量） |

该夹具是 2026-10-10 运行留下的 `rmuc_2026_sentry26` 开放边界派生地形；`tof_frame` 在其原始三角面上执行 terrain raycast 的点到面匹配。结果只代表这份旧地图原始三角面的计算成本，不能当作当前 RMUC2027 SAH 地形的定位、ToF 融合或现场运行成本。相机帧来自 `build/npu-handoff/tpumlir` 的真实视频帧，与地形和位姿独立。

## 12. 当前 RMUC2027 地形对照计划（未执行）

同一 ELF 可直接读取紧凑地形：`Workload` 构造调用 `TerrainMap::load(o.terrain)`（`simulation/companion/src/algorithm_load_test.cpp:187`），`load` 识别 `RMTMAP1` 后转入紧凑路径（`simulation/companion/src/terrain.cpp:91-113`、`:152-186`）。

| 项 | 当前 RMUC2027 紧凑地形 |
| --- | --- |
| 文件 | `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap` |
| 字节 / SHA-256 | 40,881,892 B / `97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6` |
| 头部 | magic=RMTMAP1，version=1，triangles=728,933，nodes=275,275，leaf_limit=8，flags=1 |
| 几何范围 | x [-14.0000, 14.0000] m，y [-8.0016, 8.0016] m，z [-0.3000, 3.4990] m |
| 地图配置 | `simulation/maps/rmuc_2027.json`，name=`rmuc_2027`，bounds x [-14.0, 14.0]，y [-8.002, 8.002] |

现有 Workload 夹具与该地图不配套，只换地形文件不会改变采样点与任务参数：

| 夹具项 | 当前硬编码值 | 源码位置 |
| --- | --- | --- |
| 初始位姿 | (10.6, 0.0, 1.44) | `algorithm_load_test.cpp:580` |
| ToF 射线原点 | (10.6, 0.0, 1.44) | `algorithm_load_test.cpp:207` |
| ToF 合成 | 3 路，yaw 0/120/240°，水平与垂直 FOV 0.7854 rad，每路 8x8 共 64 格，安装平移 [0.0, 0.0, 0.0]，pitch_down 0.0，测距 0.05–4.0 m | `algorithm_load_test.cpp:202-210`、`types.hpp:62-71` |
| 高度辅助 | 固定 1.44 m | `algorithm_load_test.cpp:230` |
| 任务夹具 | home x=0, y=0.5*id, z=0.55；assembly x=8.8, y=0.5*id, z=1.5355；approach (10.6, 0.0, 1.5355)；target (11.58, 0.0, 1.5355)；cruise 1.5355 m | `algorithm_load_test.cpp:590-592` |
| 视觉位姿 | 旧 run 记录的 2,093 条位姿回放 | `poses.json` |

RMUC2027 配置的实际值：出生点 (-1.192, -1.032, 1.66) m，roll/pitch/yaw 均为 0；assembly x=8.6、y=-2.2 至 -1.0；approach (10.522, -0.262, 0.601)；target (11.172, -0.262, 0.341)；cruise 2.3 m。射线原点与任务高度来自旧夹具，换图后仍在该点采样。

最小同二进制对照计划（未执行）：

1. 板端新建唯一目录 `/root/codex-bench/full-chain-<tag>-rmuc2027/`，上传 `terrain.sah.rmtmap` 与清单，板端逐文件核对 SHA-256。
2. 其余输入不变：同一 ELF、同一 `npu-vision.json`、同一 7 张 PPM、同一 `poses.json`；仅把 `--terrain` 指向 `./terrain.sah.rmtmap`，20 s、同一 camera/ToF 速率。
3. 记录：地图加载墙钟与峰值 RSS 增量、`terrain_storage_bytes`、三路 `valid_tof_cells`、`tof_frame` 分位数与 `tof_queue`、`navigation_intervals`，以及外侧 0.5 s CPU/RSS/VmHWM 采样。
4. 判定范围：只对照同一 ELF 在 728,933 面紧凑地形上的加载与射线匹配成本。射线原点、任务高度与位姿仍为旧夹具，因此该结果不是 RMUC2027 场景的定位、航线或现场等价验收；完整场景对照需要与 RMUC2027 出生点、航线与 ToF 安装匹配的夹具。

## 13. UINT8 输入模型候选与同输入 A/B 计划（未执行）

| 项 | 值 |
| --- | --- |
| UINT8 候选模型 | `build/npu-normalization-isolation-20261024/infantry_v8n_cv181x_BF16_dwconv_fusedid.cvimodel`，7,730,328 B，SHA-256 `cc6010734f6c9d636671f75d9585f1ea9d4100d42e4fa405cf898af8af68adda` |
| 本组基线模型 | `build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel`，7,664,408 B，SHA-256 `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| 既有等价证据 | `docs/research-20261024/results/npu-uint8-board-20261024/compare-report.json`，逐文件清单 `archive_manifest.json` |
| 证据 runner | `npu_forward_runner`，98,224 B，SHA-256 `59b04f9755c3d3c3553b15bba9eef402c40e5935db67f4c6533b921d40242d02` |
| 板端输入张量 | name=`images_raw`，shape=1,3,480,640，fmt=uint8，count=921600，qscale=1，zero_point=0，pixel_format=`rgb-planar` |

既有等价结论（2026-10-24，离线固定帧）：6 个固定帧与 timing frame 在两个模型之间的输出张量逐字节相同，解码出的检测相同；反序轮次复测 timing frame 与 frame_000006，结果同样逐字节相同。该证据覆盖 `npu_forward_runner` 的前向与解码，不包含本报告的 PnP、世界投影与算法内核并发负载。

同一检测器已具备 UINT8 输入路径：`simulation/research/npu_runtime.cpp:112-135` 按张量格式接受 uint8，并逐项核对名称、qscale/zero_point 与像素格式；`simulation/research/npu_armor_detector.cpp:112-122` 按输入类型直接写原始 uint8 NCHW 像素。`algorithm_load_test` 通过 `npu_armor_detector` 使用同一路径，同一 ELF 可通过配置的 `model_path` 切换到候选模型。

最小同输入 A/B（未执行）：保持同一 ELF、同一 7 张 PPM、同一 `poses.json`、同一地形与相机速率，只把 NPU 配置的 `model_path` 指向候选模型，各跑 20 s；比较预处理、前向、解码、PnP 的分位数，detected 与 pnp_valid 计数，帧龄与进程 CPU。结论只覆盖本文件回放负载。

未验证：真实相机采集与 ISP、长时温漂、多组重复统计、INT8（非 UINT8）量化路径。

## 14. 目录内容

| 文件 | 字节 | 内容 |
| --- | ---: | --- |
| `data/summary.json` | 62,071 | 三用例汇总：环境、阶段统计、调度、资源与重复性 |
| `data/receipt.json` | 28,308 | 板端执行 receipt：部署、命令、退出码、运行时与监视核对 |
| `data/terrain-fixture-provenance.json` | 5,839 | 地形与位姿夹具的来源、格式、几何范围 |
| `data/evidence-manifest.json` | 9,877 | 原始证据目录逐文件清单（含未复制大文件哈希） |
| `data/baseline.tsv` | 845 | 板端 5 s 只读基线，0.5 s 采样 |
| `data/postcheck.json` | 2,803 | 运行结束后的只读占用核对与 boot_id / 温度 / 磁盘 |
| `data/driver.stdout.log` | 293 | 部署驱动输出：三用例退出码与 PnP 计数 |
| `data/runs/24hz-a.json` | 25,084 | 24hz-a 运行结果 JSON |
| `data/runs/24hz-a.monitor.tsv` | 3,334 | 24hz-a 外侧 0.5 s 资源采样 |
| `data/runs/24hz-a.exit.txt` | 2 | 24hz-a 进程退出码 |
| `data/runs/24hz-a.maps.txt` | 492 | 24hz-a 运行期 libcviruntime 映射 |
| `data/runs/24hz-a.command.txt` | 322 | 24hz-a 板端命令 |
| `data/runs/24hz-a.stdout.txt` | 25,226 | 24hz-a 原始 stdout |
| `data/runs/24hz-a.stderr.txt` | 0 | 24hz-a 原始 stderr |
| `data/runs/24hz-b.json` | 25,090 | 24hz-b 运行结果 JSON |
| `data/runs/24hz-b.monitor.tsv` | 3,335 | 24hz-b 外侧 0.5 s 资源采样 |
| `data/runs/24hz-b.exit.txt` | 2 | 24hz-b 进程退出码 |
| `data/runs/24hz-b.maps.txt` | 492 | 24hz-b 运行期 libcviruntime 映射 |
| `data/runs/24hz-b.command.txt` | 322 | 24hz-b 板端命令 |
| `data/runs/24hz-b.stdout.txt` | 25,232 | 24hz-b 原始 stdout |
| `data/runs/24hz-b.stderr.txt` | 0 | 24hz-b 原始 stderr |
| `data/runs/15hz-a.json` | 25,074 | 15hz-a 运行结果 JSON |
| `data/runs/15hz-a.monitor.tsv` | 3,344 | 15hz-a 外侧 0.5 s 资源采样 |
| `data/runs/15hz-a.exit.txt` | 2 | 15hz-a 进程退出码 |
| `data/runs/15hz-a.maps.txt` | 492 | 15hz-a 运行期 libcviruntime 映射 |
| `data/runs/15hz-a.command.txt` | 322 | 15hz-a 板端命令 |
| `data/runs/15hz-a.stdout.txt` | 25,216 | 15hz-a 原始 stdout |
| `data/runs/15hz-a.stderr.txt` | 0 | 15hz-a 原始 stderr |
| `stage/upload-manifest.json` | 3,860 | 板端部署逐文件清单 |
| `stage/frames-manifest.json` | 2,931 | 7 张 PPM 的来源与像素哈希 |
| `stage/npu-vision.json` | 2,833 | 板端实际 NPU 视觉配置 |
| `stage/npu-vision-reference-source.json` | 2,202 | reference calibration 原始配置与数值来源 |
| `stage/baseline.sh` | 552 | 板端 5 s 只读基线脚本 |
| `stage/monitor.sh` | 1,268 | 板端 0.5 s 资源采样脚本 |
| `attempts/20261026T200018Z/receipt.json` | 7,778 | 失败部署原始 receipt（baseline 脚本语法错误） |
| `attempts/20261026T200018Z/driver.stdout.log` | 295 | 失败部署原始驱动输出 |
| `attempts/20261026T200018Z/baseline.sh` | 566 | 失败部署使用的 baseline 脚本（14 行 CRLF） |
| `attempts/20261026T200051Z/receipt.json` | 8,152 | 失败部署原始 receipt（未取得用例退出码） |
| `attempts/20261026T200051Z/driver.stdout.log` | 228 | 失败部署原始驱动输出 |
| `attempts/20261026T200051Z/24hz-a.command.txt` | 322 | 失败部署已下发的板端命令 |
| `attempts/20261026T200051Z/24hz-a.json` | 0 | 失败部署的结果文件（0 字节） |
| `sources/summarize.py` | 40,374 | 由原始 JSON 生成 summary.json 的脚本 |
| `sources/terrain_provenance.py` | 6,288 | 生成地形夹具来源记录的脚本 |
| `sources/verify_report_numbers.py` | 6,340 | 报告数值与原始 JSON 的逐项核对脚本 |
| `sources/refresh_manifest.py` | 2,099 | 原始证据目录清单生成脚本 |
| `sources/check_tables.py` | 628 | Markdown 表格列数检查脚本 |
| `README.md` | - | 本报告 |
| `.gitattributes` | - | 按原始字节保存副本（`* -text whitespace=cr-at-eol`） |
| `manifest.json` | - | 副本来源路径、源 SHA-256/字节与本目录 SHA-256 |
| `SHA256SUMS` | - | 本目录除自身外全部文件的 SHA-256 |

共收录 46 个原始副本，与本报告、`.gitattributes`、`manifest.json`、`SHA256SUMS` 合计 50 个文件。

## 15. 校验与来源

- `manifest.json` 为每个副本记录源路径、源字节、源 SHA-256 与本目录 SHA-256，写入前逐文件比对源与副本一致。
- `SHA256SUMS` 覆盖本目录除自身外的全部文件，可在本目录执行 `wsl.exe -d Ubuntu-22.04 --exec sha256sum -c SHA256SUMS`。
- 非空 JSON 均可解析；失败尝试的 0 字节结果文件按原样保留；`data/runs/*.monitor.tsv` 每行列数一致；`README.md` 表格列数一致。
- 副本只含文本文件（JSON、TSV、日志与 shell 脚本），合计小于 1 MB；未包含 ELF、模型、PPM 帧或地形数据。
- `.gitattributes` 设 `* -text whitespace=cr-at-eol`，副本按原始换行字节保存。
- 原始证据目录：`work/uwb-free-validation-20261026/board/full-chain-next/new-real-runs/20261026T200150Z`，含上述未复制的大文件与完整日志；逐文件哈希见 `data/evidence-manifest.json`。

未复制的大文件（哈希取自原始证据清单）：

| 文件 | 字节 | SHA-256 |
| --- | ---: | --- |
| `stage/algorithm_load_test` | 690,424 | `02b9057c0ec6aacb029dc5e9291efda016c1826ca657435e96e41c3630ce38f8` |
| `stage/model.cvimodel` | 7,664,408 | `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| `stage/terrain_fixed.f32` | 4,460,508 | `06a8d137e7f78831a339144f720cbb2b97404b2edbb3bb2ba1f9759a22920742` |
| `stage/poses.json` | 356,942 | `434676823c2793466884e1330b233e8a4c25a4d0d7e551d8a5795ac870e0e95f` |
| `stage/frame_000006.ppm` | 921,629 | `dba75dfee0e06cac017e0815849728d8c66f73b160462e5c002a4da19aab2ef1` |
| `stage/frame_000300.ppm` | 921,631 | `3ab82383bef85eb90c7f69b63597d209540fefddb79ff5fc058db7e47e97b463` |
| `stage/frame_000700.ppm` | 921,631 | `74209a6e17ad73f2727fa7df014331b664d0063f548413603cb322b2556d9150` |
| `stage/frame_000842.ppm` | 921,631 | `142d622fed74d5a9861100c23de42baf4b35735d39dec5667c071d9ee3946f9d` |
| `stage/frame_001100.ppm` | 921,632 | `51a731a287d7d4dd6728b24915c829ce178cc9a2918c78ccc113b405073e2721` |
| `stage/frame_001400.ppm` | 921,632 | `9743932d8b73c4f9b6439d16ac93b16bec3b212dfcae670430a9d9558690c860` |
| `stage/frame_001600.ppm` | 921,632 | `684d92f8206cc6b8d9368ff2804f1451fe283c3221557dbe21bc6ef6860b44bb` |

## 16. 部署尝试记录

- `20261026T200018Z`：`stage/baseline.sh` 为 566 B、14 行 CRLF 换行；板端 ash 报 `syntax error: unexpected end of file (expecting "do")`，脚本返回 rc=2。文件上传与哈希核对完成后，部署在 baseline 采样步骤终止，未启动算法用例。原始 receipt、驱动输出与该脚本见 `attempts/20261026T200018Z/`。
- `20261026T200051Z`：7 张 PPM 上传到板端目录根，而命令使用 `--frames-dir ./frames`；24 Hz 命令文件已写入记录，驱动随后在取回结果时报 `FileNotFoundError: [Errno 2] No such file`，receipt 未记录用例退出码与运行结果，`24hz-a.json` 为 0 字节，未产生 PnP 数据。原始 receipt、驱动输出、命令与结果文件见 `attempts/20261026T200051Z/`。

## 17. 结束状态

- 三次运行退出码为 0、0、0；stdout、stderr、exit、maps、monitor 与结果 JSON 均按原始字节收录在 `data/runs/`。
- 运行结束后的只读核对（`data/postcheck.json`，命令 exit 0）未发现 `algorithm_load_test` 或 `monitor.sh` 残留进程；boot_id 保持 `ba9d0ef2-8154-4b4e-bfaa-fa662bb9c73b`；thermal_zone0 64.37 °C；根文件系统剩余 11,929,364 KiB。
