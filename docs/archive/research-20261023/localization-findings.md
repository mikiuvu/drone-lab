# 四机定位与通信消融结果

实验程序：`simulation/research/localization_study.cpp`（目标 `localization_study`）。
结果数据：入库副本 `docs/research-20261023/results/localization-study.json`（原始产物 `build/research-20261023/localization-transit.json`，SHA-256 `b179ab36fa37609f0126bedd1cdb6c6fcf6d5dd426b0d8d3980f8e8eddbb8fc0`）。
共享场景与噪声配置：`simulation/research/scenarios.json`；共享 ToF 误差模型：`simulation/research/tof_error_model.hpp`。

本文件对应当前版本（含 2026-10-24 的 ToF 曝光几何与窗口内相对时间修正），修正前产物保留在 `build/research-20261023/pre-fix-20261023/`，本文不再引用其数值。

## 结论

在本次配置下，协同 UWB 更新对定位结果的影响取决于本地地图解是否已经成立，而不是稳定带来提升。

当 ToF+IMU+高度辅助组的地图解未收敛时，开启通信会把估计拉回绝对参考：transit 窗 `noise` 场景 RMSE 由 0.7366 m 降到 0.0556 m，`combined` 由 1.0540 m 降到 0.1157 m，`blackout` 由 1.0977 m 降到 0.8543 m，有效比例由 0.934 附近升到 1.000。这类收益的实质是补上缺失的绝对参考，而不是在已经收敛时提高精度。

当本地解已经成立时，估计器以 `independent_map_preferred` 为由拒绝绝大多数队友更新，`on` 条件接受率为 0.07%–5.91%；在光流组里，少数被接受的更新还会带来轻微劣化：transit 窗各场景的 RMSE 配对差值（on − off）为 -0.0001 至 +0.0579 m，`false_valid_fraction` 与 `common_drift_rmse_m` 同步上升。

`adverse` transit 是本次最差工况：ToF+IMU+高度辅助组 off 为 4.0085 m、on 为 0.3965 m；全批最差单次运行为 adverse / ToF+IMU+高度辅助 / off / 种子 2027，RMSE 6.3948 m、单点最大误差 25.0431 m、总有效率 0.763。大测距噪声下少量被接受的 UWB 更新会与地图解互相牵引，因此不能把“开启通信”当作单调改善。

遮挡方面，真实地面机器人在巡航段遮住 4.07% 的 ToF 射线，在降落段只有 0.52%：20° 下俯、4 m 量程的射线扇面在 2.2 m 巡航高度上多数越过 0.4–1.1 m 高的地面占位，只有近距离通过和下降段才会产生遮挡。托盘平台上的非比赛站位（`pressure_robots`）本次未纳入六个场景。

本批两个窗口共 216 条运行，其中水平 RMSE 超过 1.0 m 的有 18 条；发散样本与分位数同时报告，中位数不能代表它们。

## 方法与输入

轨迹为一次真实 RMUC2027 运行 `simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl`：4 车，跨度 103.98 s，插值到 10 ms。速度与加速度由插值位置做跨度 0.1 s 的中心差分得到，避免日志间隔抖动造成伪加速度。

地形为 `simulation/models/terrain/rmuc_2027/terrain_triangles.f32`（加载后 728933 面）。传感器与估计器先验使用同一份网格与外参。

| 项 | 取值 |
| --- | --- |
| 主循环 | 100 Hz |
| IMU | 100 Hz，加速度固定偏差 0.008 m/s² + 白噪声 0.02 m/s²，yaw 固定偏差 0.01 rad + 白噪声 0.002 rad，roll/pitch 恒为 0 |
| 高度辅助 | 50 Hz，带噪真值高度，白噪声 0.01 m，来源 `SIM_HEIGHT_ASSIST` |
| 光流 | 50 Hz，机体系速度，比例 1.005，白噪声 0.015 m/s |
| ToF | 15 Hz × 3 传感器，8×8，FOV 45°，安装 yaw 0/±120°，半径 0.055 m，pitch_down 0.349 rad，量程 0.02–4.0 m，未归一化射线保持轴向深度 |
| UWB | 20 Hz，距离噪声 0.15 m，方位噪声 0.08 rad，无固定基站 |
| 初值 | 位置偏移 (0.08, -0.06) m，yaw 偏移 0.02 rad，协方差对角 0.02，运行中不重置真值 |
| 评分窗 | `evaluation_start_s=3.0` 为绝对世界秒；两个窗口起点（7 s / 90 s）均晚于它，未裁剪任何样本，评分覆盖整个窗口 |
| 窗口 | `transit` 起 7 s 长 24 s（评分 [7, 31] s）；`landing` 起 90 s 长 10 s（评分 [90, 100] s） |

ToF 逐像素误差直接调用共享模型 `MakeTofNoiseDevice` / `MakeTofFrameError` / `ApplyTofPixel`：设备固定偏差与比例按 (种子, 车辆, 传感器) 整段恒定，帧公共误差同帧 64 像素共享，逐像素白噪声标准差为 `noise_std_m + range_sigma_per_m · d`（`range_sigma_per_m` 单位为 m/m、无量纲），越界与丢弃一律标记无效且不限幅。随机量由键派生，回调顺序不影响同帧结果。

ToF 曝光几何在帧时间戳对应的轨迹位置与 yaw 处取样；窗口内 `tof_geometry_time_offset_max_s` 为 3.33e-07 s，由微秒级时间戳取整产生（修正前为 6.67e-3 s）。黑障与定时断链按窗口内相对秒施加：transit 有效区间 [8, 16] s、landing 有效区间 [8, 10] s。

六个场景与三档剖面：

| 场景 | 剖面 | 机器人 | 说明 |
| --- | --- | --- | --- |
| ideal | ideal | 0 | 无噪声、无占位 |
| noise | nominal | 0 | 仅测距误差 |
| occluders | ideal | 9 | 理想测距 + 地面占位 |
| combined | nominal | 9 | 测距误差 + 地面占位 |
| adverse | adverse | 9 | 恶劣测距 + 地面占位 |
| blackout | nominal | 9 | 叠加 0 号机 ToF 窗口内相对 8–16 s 黑障 |

通信条件：`on` 在本地传感器更新后发布估计器快照、再融合全部队友链路；`off` 不调用 `fuseUwb`；`intermittent` 额外 30% 丢包并在窗口内相对 8–16 s 断开 0 号机链路（超出窗口长度时截断）。队友位姿、协方差与参考来源字段全部来自各估计器快照，不含真值。三个通信条件共用同一组量测：同 (窗口, 场景, 种子) 的输入指纹 FNV-1a 完全一致（契约测试逐组校验）。

剖面取值来自 `scenarios.json`：nominal 为 `bias_bound_m=0.015`, `drop_probability=0.03`, `frame_bias_std_m=0.005`, `noise_std_m=0.01`, `range_sigma_per_m=0.005`, `scale_bound=0.005`；adverse 为 `0.03`, `0.1`, `0.015`, `0.025`, `0.015`, `0.01`；ideal 六项全为 0。

## 传感器模型

每个 (窗口, 场景) 聚合 3 个种子。`rays` 为 3 个种子的射线总数，其余为占该窗口的比例。

| 窗口 | 场景 | rays | 机器人遮挡 % | 无回波 % | 丢弃 % | 越界 % | 黑障像素 | 有效返回 % |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| transit | ideal | 831744 | 0.00 | 71.5 | 0.00 | 0.18 | 0 | 28.4 |
| transit | noise | 831744 | 0.00 | 71.5 | 0.85 | 0.62 | 0 | 27.1 |
| transit | occluders | 831744 | 4.07 | 70.6 | 0.00 | 2.61 | 0 | 26.8 |
| transit | combined | 831744 | 4.07 | 70.6 | 0.88 | 2.81 | 0 | 25.7 |
| transit | adverse | 831744 | 4.07 | 70.6 | 2.95 | 2.65 | 0 | 23.8 |
| transit | blackout | 831744 | 4.07 | 70.6 | 0.75 | 1.53 | 37764 | 22.6 |
| landing | ideal | 347904 | 0.00 | 16.7 | 0.00 | 2.00 | 0 | 81.3 |
| landing | noise | 347904 | 0.00 | 16.7 | 2.51 | 13.31 | 0 | 67.5 |
| landing | occluders | 347904 | 0.52 | 16.5 | 0.00 | 2.00 | 0 | 81.5 |
| landing | combined | 347904 | 0.52 | 16.5 | 2.51 | 13.31 | 0 | 67.7 |
| landing | adverse | 347904 | 0.52 | 16.5 | 8.33 | 19.79 | 0 | 55.4 |
| landing | blackout | 347904 | 0.52 | 16.5 | 2.37 | 11.85 | 15621 | 64.8 |

巡航段无回波比例高，因为 20° 下俯、4 m 量程的扇面在巡航高度上大部分方向既触不到地面也触不到墙。降落段高度降低后无回波下降、有效返回上升，但越界比例同步升高：机体贴近地面时下俯射线在极近距离触地，低于 0.02 m 下限被判无效。黑障像素仅在 `blackout` 场景非零，两个窗口均非零，说明窗口内相对时间已实际执行。

对“有效且未被机器人遮挡”的返回，实测深度减真实几何深度的分布（3 个种子均值）：

| 窗口 | 场景 | 均值 m | 标准差 m | P50 m | P95 m | 绝对最大 m |
| --- | --- | --- | --- | --- | --- | --- |
| transit | ideal | +0.00000 | 0.0000 | +0.00000 | +0.00000 | 0.0000 |
| transit | noise | -0.00091 | 0.0282 | -0.00105 | +0.04590 | 0.1426 |
| transit | occluders | +0.00000 | 0.0000 | +0.00000 | +0.00000 | 0.0000 |
| transit | combined | -0.00077 | 0.0289 | -0.00082 | +0.04695 | 0.1426 |
| transit | adverse | -0.00415 | 0.0767 | -0.00381 | +0.12232 | 0.3608 |
| transit | blackout | -0.00031 | 0.0293 | -0.00027 | +0.04801 | 0.1426 |
| landing | ideal | +0.00000 | 0.0000 | +0.00000 | +0.00000 | 0.0000 |
| landing | noise | +0.00208 | 0.0153 | +0.00220 | +0.02587 | 0.1144 |
| landing | occluders | +0.00000 | 0.0000 | +0.00000 | +0.00000 | 0.0000 |
| landing | combined | +0.00212 | 0.0152 | +0.00221 | +0.02581 | 0.1141 |
| landing | adverse | +0.01031 | 0.0370 | +0.01054 | +0.06559 | 0.3103 |
| landing | blackout | +0.00220 | 0.0152 | +0.00224 | +0.02593 | 0.1124 |

ideal 与 occluders 误差恒为 0，说明零噪声下测量等于几何深度；nominal 与 adverse 的标准差与剖面一致。均值接近 0 而单边最大可达 0.3 m 量级，说明误差以对称白噪声为主，极端值来自帧公共项与设备固定项。

## 通信结果

每个 (窗口, 场景, 通信条件) 为 3 个种子 × 2 个融合模式的均值。`uwb 调用` 为单次运行的调用次数，`主要拒绝原因` 为 6 次运行的求和。

| 窗口 | 场景 | 通信 | 调用/次 | 接受/次 | 接受率 % | 主要拒绝原因 |
| --- | --- | --- | --- | --- | --- | --- |
| transit | ideal | on | 5772 | 7.2 | 0.12 | independent_map_preferred=34398, reference_stale=120, reference_already_seen=59 |
| transit | ideal | intermittent | 3370 | 5.8 | 0.17 | independent_map_preferred=19934, reference_stale=142, uwb_innovation_gated=38 |
| transit | noise | on | 5772 | 3.8 | 0.07 | independent_map_preferred=34534, reference_stale=51, reference_already_seen=16 |
| transit | noise | intermittent | 3370 | 1.2 | 0.03 | independent_map_preferred=19293, reference_stale=489, uwb_innovation_gated=427 |
| transit | occluders | on | 5772 | 113.2 | 1.96 | independent_map_preferred=33148, reference_path_loop=293, reference_already_seen=292 |
| transit | occluders | intermittent | 3370 | 49.3 | 1.46 | independent_map_preferred=19572, reference_stale=120, reference_already_seen=113 |
| transit | combined | on | 5772 | 90.8 | 1.57 | independent_map_preferred=33250, reference_already_seen=296, reference_path_loop=260 |
| transit | combined | intermittent | 3370 | 36.3 | 1.08 | independent_map_preferred=19553, reference_stale=196, uwb_innovation_gated=89 |
| transit | adverse | on | 5772 | 92.7 | 1.61 | independent_map_preferred=32419, reference_already_seen=729, reference_stale=492 |
| transit | adverse | intermittent | 3370 | 48.5 | 1.44 | independent_map_preferred=18741, reference_stale=526, uwb_innovation_gated=261 |
| transit | blackout | on | 5772 | 341.0 | 5.91 | independent_map_preferred=29467, reference_already_seen=1114, reference_path_loop=1053 |
| transit | blackout | intermittent | 3370 | 40.8 | 1.21 | independent_map_preferred=19069, reference_stale=414, uwb_innovation_gated=290 |
| landing | ideal | on | 2412 | 34.5 | 1.43 | independent_map_preferred=13627, reference_stale=318, reference_already_seen=196 |
| landing | ideal | intermittent | 1517 | 33.2 | 2.19 | independent_map_preferred=8470, reference_stale=223, reference_already_seen=112 |
| landing | noise | on | 2412 | 21.5 | 0.89 | independent_map_preferred=13909, reference_stale=177, reference_already_seen=132 |
| landing | noise | intermittent | 1517 | 14.2 | 0.93 | independent_map_preferred=8735, reference_stale=161, reference_already_seen=58 |
| landing | occluders | on | 2412 | 32.7 | 1.35 | independent_map_preferred=13638, reference_stale=324, reference_already_seen=181 |
| landing | occluders | intermittent | 1517 | 25.0 | 1.65 | independent_map_preferred=8584, reference_stale=175, reference_already_seen=115 |
| landing | combined | on | 2412 | 17.0 | 0.70 | independent_map_preferred=14075, reference_stale=138, reference_already_seen=95 |
| landing | combined | intermittent | 1517 | 15.5 | 1.02 | independent_map_preferred=8811, reference_stale=82, reference_already_seen=59 |
| landing | adverse | on | 2412 | 21.0 | 0.87 | independent_map_preferred=13780, reference_stale=201, reference_already_seen=168 |
| landing | adverse | intermittent | 1517 | 9.8 | 0.65 | independent_map_preferred=8173, reference_stale=521, uwb_innovation_gated=185 |
| landing | blackout | on | 2412 | 65.0 | 2.69 | independent_map_preferred=13269, reference_already_seen=330, reference_path_loop=228 |
| landing | blackout | intermittent | 1517 | 15.5 | 1.02 | independent_map_preferred=8811, reference_stale=82, reference_already_seen=59 |

`off` 条件不调用 `fuseUwb`，接受计数恒为 0。`intermittent` 的调用数低于 `on`，因为 30% 丢包作用于全部 12 条有向链路，0 号机链路断链只覆盖窗口内相对 8–16 s。两种条件下的量测本身完全相同，只有丢包判定不同。拒绝原因中 `independent_map_preferred` 占绝对多数，即本地地图解完整时估计器优先保留独立定位；只有 `blackout` transit 的接受率明显升高，因为 0 号机黑障期间链路对端失去结构解，门控不再拦下更新。

## 精度结果

按种子配对的 RMSE（on − off，负值表示开启通信更好）与有效性；括号内为逐种子差值。

| 窗口 | 场景 | 融合 | RMSE off m | RMSE on m | RMSE int m | Δ(on−off) m | Δ(int−off) m | 有效 off | 有效 on | 最长失效 off s | 最长失效 on s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| transit | ideal | ToF+IMU+高度辅助 | 0.3811 | 0.0357 | 0.0463 | -0.3454 (-1.0035, +0.0003, -0.0330) | -0.3348 | 0.944 | 1.000 | 4.61 | 0.02 |
| transit | ideal | ToF+IMU+高度辅助+光流 | 0.0163 | 0.0169 | 0.0177 | 0.0006 (-0.0001, +0.0000, +0.0019) | 0.0014 | 1.000 | 1.000 | 0.00 | 0.00 |
| transit | noise | ToF+IMU+高度辅助 | 0.7366 | 0.0556 | 0.4135 | -0.6810 (+0.0000, -1.0730, -0.9701) | -0.3231 | 0.934 | 1.000 | 4.38 | 0.02 |
| transit | noise | ToF+IMU+高度辅助+光流 | 0.0224 | 0.0226 | 0.0226 | 0.0002 (+0.0000, +0.0006, +0.0000) | 0.0001 | 1.000 | 1.000 | 0.00 | 0.00 |
| transit | occluders | ToF+IMU+高度辅助 | 0.3392 | 0.0905 | 0.0891 | -0.2486 (+0.0048, -0.7568, +0.0061) | -0.2501 | 0.950 | 0.999 | 2.86 | 0.08 |
| transit | occluders | ToF+IMU+高度辅助+光流 | 0.0174 | 0.0298 | 0.0240 | 0.0124 (+0.0108, +0.0127, +0.0137) | 0.0067 | 1.000 | 1.000 | 0.00 | 0.00 |
| transit | combined | ToF+IMU+高度辅助 | 1.0540 | 0.1157 | 0.3133 | -0.9383 (-0.8162, -1.0086, -0.9902) | -0.7407 | 0.916 | 0.998 | 3.97 | 0.08 |
| transit | combined | ToF+IMU+高度辅助+光流 | 0.0229 | 0.0324 | 0.0279 | 0.0095 (+0.0079, +0.0097, +0.0109) | 0.0050 | 1.000 | 1.000 | 0.00 | 0.00 |
| transit | adverse | ToF+IMU+高度辅助 | 4.0085 | 0.3965 | 0.5775 | -3.6120 (-6.1223, -2.3580, -2.3556) | -3.4309 | 0.796 | 0.997 | 8.48 | 0.04 |
| transit | adverse | ToF+IMU+高度辅助+光流 | 0.0422 | 0.0507 | 0.0443 | 0.0085 (+0.0070, +0.0056, +0.0129) | 0.0022 | 1.000 | 1.000 | 0.00 | 0.00 |
| transit | blackout | ToF+IMU+高度辅助 | 1.0977 | 0.8543 | 0.4968 | -0.2434 (-0.7536, -1.1201, +1.1436) | -0.6009 | 0.830 | 0.980 | 7.61 | 1.32 |
| transit | blackout | ToF+IMU+高度辅助+光流 | 0.0260 | 0.0617 | 0.0296 | 0.0356 (+0.0231, +0.0259, +0.0579) | 0.0036 | 1.000 | 1.000 | 0.00 | 0.00 |
| landing | ideal | ToF+IMU+高度辅助 | 0.6222 | 0.1128 | 0.1245 | -0.5095 (+0.0231, -0.9400, -0.6115) | -0.4978 | 0.853 | 0.998 | 4.91 | 0.05 |
| landing | ideal | ToF+IMU+高度辅助+光流 | 0.0179 | 0.0362 | 0.0389 | 0.0183 (+0.0108, +0.0169, +0.0273) | 0.0210 | 1.000 | 1.000 | 0.00 | 0.00 |
| landing | noise | ToF+IMU+高度辅助 | 1.2488 | 0.1042 | 0.1282 | -1.1446 (-0.9155, -2.2616, -0.2567) | -1.1206 | 0.691 | 0.997 | 5.97 | 0.04 |
| landing | noise | ToF+IMU+高度辅助+光流 | 0.0291 | 0.0395 | 0.0341 | 0.0104 (+0.0121, +0.0115, +0.0075) | 0.0050 | 1.000 | 1.000 | 0.00 | 0.00 |
| landing | occluders | ToF+IMU+高度辅助 | 0.7546 | 0.1224 | 0.1253 | -0.6322 (-0.3745, -0.9070, -0.6152) | -0.6294 | 0.821 | 0.996 | 6.18 | 0.08 |
| landing | occluders | ToF+IMU+高度辅助+光流 | 0.0180 | 0.0322 | 0.0326 | 0.0142 (+0.0103, +0.0133, +0.0190) | 0.0146 | 1.000 | 1.000 | 0.00 | 0.00 |
| landing | combined | ToF+IMU+高度辅助 | 0.9349 | 0.1001 | 0.1078 | -0.8348 (-0.9147, -1.4197, -0.1699) | -0.8271 | 0.751 | 0.998 | 5.77 | 0.04 |
| landing | combined | ToF+IMU+高度辅助+光流 | 0.0244 | 0.0344 | 0.0289 | 0.0101 (+0.0067, +0.0111, +0.0124) | 0.0045 | 1.000 | 1.000 | 0.00 | 0.00 |
| landing | adverse | ToF+IMU+高度辅助 | 0.8269 | 0.1526 | 0.4023 | -0.6744 (-1.0621, -0.6195, -0.3415) | -0.4246 | 0.729 | 0.995 | 5.57 | 0.09 |
| landing | adverse | ToF+IMU+高度辅助+光流 | 0.0413 | 0.0501 | 0.0444 | 0.0088 (+0.0000, +0.0265, +0.0000) | 0.0031 | 1.000 | 1.000 | 0.00 | 0.00 |
| landing | blackout | ToF+IMU+高度辅助 | 0.9352 | 0.1077 | 0.1083 | -0.8275 (-0.9056, -1.4172, -0.1596) | -0.8268 | 0.712 | 0.998 | 5.77 | 0.04 |
| landing | blackout | ToF+IMU+高度辅助+光流 | 0.0247 | 0.0406 | 0.0291 | 0.0159 (+0.0144, +0.0155, +0.0178) | 0.0044 | 1.000 | 1.000 | 0.00 | 0.00 |

两组的差别来自光流是否参与。ToF+IMU+高度辅助组在多个工况下无法从固定初值偏移收敛：`fuseTof` 的单帧 XY 修正受 `terrain_max_translation_update_m = 0.15` 信任域约束，0.1 m 的固定初值偏移叠加姿态/速度误差后时常越界，被 `terrain_update_trust_region` 拒绝；`bounded_recovery` 取默认 `false`，因此没有多帧一致的分步恢复。ToF+IMU+高度辅助+光流组在全部单元格上有效比例为 1.000，因为光流持续提供 XY 约束；代价是 `xy_valid` 不再反映地图解是否成立。

其余质量指标（3 种子均值；仅列出平均单点最大误差不低于 0.5 m 的单元格）：

| 窗口 | 场景 | 融合 | 通信 | P95 m | 最大 m | 大误差仍有效比例 | 共同漂移 RMSE m | 机间相对 RMSE m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| transit | ideal | ToF+IMU+高度辅助 | off | 1.0801 | 1.3351 | 0.0294 | 0.1911 | 0.4061 |
| transit | noise | ToF+IMU+高度辅助 | off | 2.2213 | 3.1209 | 0.0957 | 0.3703 | 0.8636 |
| transit | occluders | ToF+IMU+高度辅助 | off | 0.9426 | 1.8112 | 0.0427 | 0.1694 | 0.2627 |
| transit | occluders | ToF+IMU+高度辅助 | on | 0.1506 | 0.7041 | 0.0617 | 0.0453 | 0.0661 |
| transit | combined | ToF+IMU+高度辅助 | off | 2.5518 | 3.9668 | 0.2391 | 0.3641 | 1.0980 |
| transit | combined | ToF+IMU+高度辅助 | on | 0.2629 | 0.7678 | 0.1498 | 0.0613 | 0.1077 |
| transit | adverse | ToF+IMU+高度辅助 | off | 11.5960 | 17.2982 | 0.4167 | 1.8967 | 5.2540 |
| transit | adverse | ToF+IMU+高度辅助 | on | 0.9774 | 1.5874 | 0.5087 | 0.3166 | 0.2176 |
| transit | blackout | ToF+IMU+高度辅助 | off | 2.5658 | 3.9668 | 0.2351 | 0.4135 | 1.1170 |
| transit | blackout | ToF+IMU+高度辅助 | on | 2.1818 | 4.6830 | 0.2330 | 0.4874 | 0.5956 |
| landing | ideal | ToF+IMU+高度辅助 | off | 1.7314 | 2.2863 | 0.1723 | 0.3203 | 0.8290 |
| landing | noise | ToF+IMU+高度辅助 | off | 2.9390 | 3.9229 | 0.1051 | 0.6459 | 1.6315 |
| landing | noise | ToF+IMU+高度辅助 | on | 0.2053 | 0.5851 | 0.1344 | 0.0498 | 0.1185 |
| landing | occluders | ToF+IMU+高度辅助 | off | 2.1278 | 2.9256 | 0.1759 | 0.3843 | 1.0132 |
| landing | combined | ToF+IMU+高度辅助 | off | 2.3234 | 2.9813 | 0.0900 | 0.4084 | 1.3176 |
| landing | combined | ToF+IMU+高度辅助 | on | 0.2010 | 0.5938 | 0.1202 | 0.0457 | 0.1161 |
| landing | adverse | ToF+IMU+高度辅助 | off | 2.1758 | 2.8793 | 0.2001 | 0.4757 | 1.0101 |
| landing | adverse | ToF+IMU+高度辅助 | on | 0.3181 | 0.7893 | 0.2619 | 0.0807 | 0.1369 |
| landing | blackout | ToF+IMU+高度辅助 | off | 2.3234 | 2.9813 | 0.0900 | 0.4074 | 1.3178 |
| landing | blackout | ToF+IMU+高度辅助 | on | 0.2275 | 0.5938 | 0.1482 | 0.0528 | 0.1229 |

开启通信在收敛失败的工况上同时压低 P95、最大值、共同漂移和机间相对误差；在光流组则整体抬高这几项。发散样本与分位数同时报告，中位数不能代表它们。

## 局限

1. 真值日志只提供位置与 yaw，roll/pitch 固定为 0，属于仅 yaw 姿态重建。
2. 传感器与估计器先验共用同一静态地形网格，结构定位精度不代表真实建图误差。
3. 高度辅助使用带噪真值高度，不是真实高度传感器；两种融合模式均为 ToF+IMU+高度辅助。
4. 机器人以 AABB 射线交点只进入传感器模型，不进入估计器先验；高空飞行时地面机器人遮挡比例可能为 0。
5. 共享 schema 中的 tray_pressure 组是托盘平台上的非比赛站位，未纳入六个场景；其遮挡压力不代表正式比赛。
6. UWB 距离与方位由真值相对几何加噪生成，仅用于合成量测；队友位姿来自各估计器快照。
7. 初始位置与航向偏移固定，若门控不收敛即为该配置下的实际结果。
8. `fuseTof` 以 `bounded_recovery = false` 调用；生产 runner 只在 `LAND_ALL`/`RETURN_ALL`、近地、低速且开启 `bounded_landing_relocalization` 时传入 `true`。ToF+IMU+高度辅助组的门控不收敛是该配置下的实际结果，不代表启用分步恢复后的表现。
9. 重复单位是独立种子（3 个），不是帧；同一运行内的帧高度相关，配对差值按种子配对给出。
10. 轨迹来自单次真实运行，窗口为 [7, 31] s 与 [90, 100] s；结论限于该轨迹与这四个出生位置。
11. `intermittent` 的 8–16 s 断链是窗口内相对秒；对 10 s 的降落窗只覆盖 8–10 s。
12. 未纳入 `scenarios.json` 中托盘平台的 `pressure_robots`；它们位于非比赛站位，与正式比赛工况不符。
13. `evaluation_start_s=3.0` 为绝对世界秒，两个窗口起点均晚于它，未裁剪样本；评分覆盖整个窗口。

## 数据 manifest

| 文件 | 大小 | 内容 |
| --- | --- | --- |
| `docs/research-20261023/results/localization-study.json` | 700704 B | 全部结构化结果（入库副本，报告与图表优先引用） |
| `build/research-20261023/localization-transit.json` | 700704 B | 同内容的原始产物（未入库） |
| `build/research-20261023/localization-transit.trace.jsonl` | 31387692 B | 每个运行每 0.1 s 的估计、真值、误差与标志（本地保留，不入库） |
| `docs/research-20261023/localization-manifest.json` | 见文件 | 机器可读清单（含结果文件 SHA256） |
| `simulation/research/scenarios.json` | 6470 B | 共享场景、剖面与机器人定义（A 提供，只读） |
| `simulation/research/tof_error_model.hpp` | 13636 B | 共享 ToF 误差模型（A 提供，只读） |

`localization-transit.json` 顶层字段：

| 字段 | 说明 |
| --- | --- |
| `schema` | 固定为 1 |
| `terrain` / `trajectory` / `windows` | 地图、轨迹与两个窗口的起止、评分起点、是否被记录末尾裁剪 |
| `rates_hz` / `sensor_noise` / `tof_geometry` / `tof_error_model` | 采样率、噪声参数、ToF 外参与共享模型来源 |
| `profiles` / `scenarios` / `scenarios_source` | 三档剖面、六个场景与配置来源，含 `used_builtin_defaults` |
| `communication_modes` / `fusion_modes` | 三个通信条件与两个融合模式的定义 |
| `initialization` | 固定初值偏移、协方差与通信延迟 |
| `limitations` | 本文“局限”一节的机器可读副本 |
| `input_diagnostics` / `tof_timing` / `vehicle0_tof_blackout_s` | 各窗口的 ToF 帧数、黑障帧数、断链链路数与几何时间偏差，以及黑障的窗口内相对区间 |
| `sensor_model` | 每个 (窗口, 场景, 种子) 的射线统计与误差分布 |
| `runs` | 每个 (窗口, 场景, 种子, 通信, 融合) 的精度与计数指标 |
| `paired_by_seed` | 按种子配对的通信对比 |

`runs[]` 的关键字段：`xy_rmse_m`、`xy_p50_m`、`xy_p95_m`、`max_xy_error_m`、`xy_valid_fraction`、`xy_structural_fraction`、`xy_peer_fraction`、`false_valid_fraction`、`common_drift_rmse_m`、`pair_relative_rmse_m`、`tof_calls`、`tof_accepted`、`uwb_calls`、`uwb_accepted`、`uwb_rejections`（按原因计数）、`collaboration_evidence`、`input_checksum`、`vehicles[]`。`false_valid_fraction` 为误差大于 0.1 m 且 `xy_valid` 的样本占全部样本的比例，分母是全部样本而非有效样本。

`sensor_model[]` 的关键字段：`rays`、`robot_occluded_rays`、`robot_occluded_fraction`、`no_return`、`dropped`、`out_of_range`、`vehicle0_blackout`、`valid_returns`、`blackout_frames`、`tof_frames`、`uwb_outage_links`、`tof_geometry_time_offset_max_s`、`terrain_error_mean_m`、`terrain_error_std_m`、`terrain_error_p50_m`、`terrain_error_p95_m`、`terrain_error_absmax_m`。

trace 每行一个 (运行, 车辆) 样本：`w` 窗口、`s` 场景、`k` 种子、`c` 通信、`f` 融合、`t` 秒、`v` 车辆、`ex/ey/ez` 估计、`tx/ty` 真值、`e` XY 误差、`xyv/stv/pvv` 有效性标志、`m` 定位模式。仅评分窗内每 0.1 s 输出。

复现命令（在仓库根目录，WSL 内 g++ 11.4 / cmake / ninja）：

```sh
cmake -S simulation/research -B simulation/research/build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
cmake --build simulation/research/build -j
./simulation/research/build/localization_study \
  --terrain simulation/models/terrain/rmuc_2027/terrain_triangles.f32 \
  --trajectory simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl \
  --scenarios simulation/research/scenarios.json \
  --output build/research-20261023/localization-transit.json \
  --trace build/research-20261023/localization-transit.trace.jsonl \
  --start 7 --seconds 24 --eval-start 3 \
  --landing-start 90 --landing-seconds 10 \
  --seeds 2027,4099,6151 --jobs 8
```

契约测试：`python -m pytest simulation/research/test_localization_study.py`，覆盖组合完整性、指纹跨模式一致、`off` 条件零 UWB 调用、协同结论需有接受更新、传感器统计字段、曝光时刻几何一致性与 trace 时间戳单调性。
