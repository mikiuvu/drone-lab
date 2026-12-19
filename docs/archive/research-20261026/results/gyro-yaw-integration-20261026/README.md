# 陀螺仪 yaw 增量隔离 PX4 航向参考变化

## 改动

航向来源改为只累积机体 FLU 角速度增量，不再把 PX4 绝对航向的重置或渐进校正当作转动。
提交 `a1a7645`。

`simulation/companion/include/companion/gyro_yaw_increment.hpp`（新增）：`GyroYawIncrement`
按 ZYX 逆欧拉角速度关系 `psi_dot = (w_y·sinφ + w_z·cosφ)/cosθ` 求单点 yaw 速率，相邻有效点
梯形积分。零时间戳、重复时间戳、乱序时间戳只被丢弃，不推进已见时间也不动锚点。无效输入——
缺角速度或姿态、非有限值、`|cosθ|` 近奇异，以及速率或增量运算溢出——使锚点失效，其后第一个
有效点重新建锚；两个有效点间隔超过 100 ms 时就地重锚，该条不产生增量、下一条从它起积分。
两者都不跨失效区间或缺口积分。`GyroYawSource` 只累积相对增量并把源值收在 [−π, π]，没有可靠
增量时保持原值。

`simulation/companion/src/runner.cpp`：IMU 分支用 `GyroYawSource` 取代原先由 PX4 绝对航向加
起点偏移得到的 `aligned_yaw`，启动屏蔽期、时钟不可映射、缺同曝光姿态三条跳过路径改为打断锚点；
加速度计比力旋到世界系改用该增量航向，静止偏置统计与 `acceleration_valid` 增加
`attitude_valid` 前置条件。新增 `gyro_yaw_input` 记录（`DRONE_RECORD_IMU_INPUT=1` 或落地记录
开启），含 `delta_rad`、`source_yaw_rad`、`anchor_valid`、`rate_valid`、`gyro_flu_radps` 与
融合前后 map yaw。

`simulation/tests/test_imu_yaw.cpp` 新增子集覆盖锚点与首个增量、重复/乱序/零时间戳被丢弃且不
推进已见时间、静止零角速度返回 0、超过 100 ms 缺口重锚、缺失角速度使锚点失效后再重锚、速率运算
溢出与 ±π 跨包角，以及估计器层的航向跟随、缺口不补偿、地图修正后继续累加、角速度缺失时保持
航向。近 90° pitch 等组件用例见独立数值证据
`docs/research-20261025/results/gyro-yaw-increment-20261025`（449 次检查的独立组件程序，不属于
本次 CTest）。`simulation/tests/test_flight_feedback_io.py`：同曝光 IMU/ATTITUDE 的世界航向
连续、加速度方向与 `imu_input` 字段断言。

## 验证

host 为 WSL Ubuntu-22.04，g++ 11.4.0，Eigen 3.4，`build-companion`（RelWithDebInfo、
`COMPANION_BUILD_TESTS=ON`）；RV 为 riscv64-musl 交叉的 `build-companion-rv`。

| 命令 | 结果 |
| --- | --- |
| `wsl.exe -d Ubuntu-22.04 --exec /usr/bin/ctest --test-dir /home/devcontainers/drone-sim/build-companion --output-on-failure` | exit 0，23/23 通过，77.99 s |
| `python3 simulation/tests/test_flight_feedback_io.py FlightFeedbackIOTest.test_attitude_and_acceleration_share_imu_epoch` | exit 0 两次，9.950 s / 9.982 s，OK |
| `wsl.exe -d Ubuntu-22.04 --exec cmake --build /home/devcontainers/drone-sim/build-companion-rv -j 2` | exit 0 |

命令原文与原始 stdout/stderr 见 `raw/`，退出码汇总见 `raw/exitcodes.txt`。

## 已知限制

`raw/ctest-full-before-fixture.*` 是修复测试 fixture 之前的一次全量 CTest：22/23，
`flight_feedback_io` 在 `expect_yaw(-0.02, source + 20_000)` 失败，当时首条显式样本只建立陀螺仪
锚点、不产生增量。修复只动测试 fixture，未改生产源码；该失败记录原样保留。

`raw/focused-io-single.stdout.log` 为 0 字节：unittest 结果写 stderr。

## 文件

- `sources/`：提交内容副本，与 commit `a1a7645` 的四个 blob 逐字节一致。
- `raw/`：修复前/后全量 CTest、唯一单测、RV 交叉构建的原始 stdout/stderr，`as-run.txt` 复现命令，`exitcodes.txt` 退出码。
- `manifest.json`：本目录逐文件 bytes 与 SHA-256，附四个源文件的 git blob SHA。

本提交随后的一次默认四机 SITL 物理判定未通过（`run_20261026_005735`，
`mission_not_complete` 与 `vehicle_0_truth_home_not_confirmed`），结果与限制见
[`../landing-gyro-yaw-20261026/README.md`](../landing-gyro-yaw-20261026/README.md)。
