# GyroYawIncrement 独立数值证据 20261025

由连续机体 FLU 角速度与同曝光 roll/pitch 推 yaw 增量的最小实现及其 standalone 测试。
组件只消费相对角速度，不接收绝对 yaw，因此不跟随外部航向参考的重置或渐进校正。
本目录为数值证据，未接入 production，也未做 SITL 或板端验证。

## 组件

`sources/gyro_yaw_increment.hpp`：单点 yaw 速率取 ZYX 逆欧拉角速度关系
`psi_dot = (w_y * sin roll + w_z * cos roll) / cos pitch`，相邻两个有效点用梯形积分。
`add()` 返回 `std::optional<double>`：首点、重锚、被丢弃或不可用样本返回 `nullopt`，
真实静止（角速度为零）返回带值的 0。

时间戳必须严格递增。零、重复和乱序时间戳只被丢弃，既不改变锚点也不推进 `last_seen_us`；
不可用样本（缺失角速度或姿态、非有限值、`|cos pitch| < 1e-3`）或速率/增量运算溢出会打断锚点，
其后的下一个有效点重新建锚，不跨失效区间积分；相邻间隔超过 100 ms 的样本就地重锚，
其后的下一个有效点从该样本起积分，不跨缺口积分。

## 测试参照

`sources/gyro_yaw_increment_test.cpp` 的参照不依赖被测的逆欧拉公式：

- 平飞 yaw 转动：`roll = pitch = 0`，机体角速度沿 z。
- 固定 tilt 恒 yaw：由正向 ZYX 欧拉角速度关系生成机体角速度。
- 全 3D 轨迹：四元数指数映射积分姿态，由旋转矩阵反解 ZYX 欧拉 yaw 作对照。
- ±pi 跨越：积分窗口 4.000 rad 跨越 pi，增量保持同号。
- invalid / duplicate / out-of-order / gap / 近 90° pitch / 速率与增量运算溢出。

## 结果

`raw/run.stdout.txt`（`g++ 11.4.0 -O1 -UNDEBUG -std=c++17 -Wall -Wextra`，无告警）：

| 用例 | 数值 | 参照 | 误差 rad |
| --- | --- | --- | --- |
| level_yaw（2 s，dt 5 ms） | 1.600000000000 | 1.600000000000 | 1.332e-15 |
| fixed_tilt（1.2 s，dt 4 ms） | 0.600000000000 | 0.600000000000 | 4.441e-16 |
| 3d_quat 2 kHz（2 s，dt 0.5 ms） | 1.804551817 | 1.804551837 | 2.000e-08 |
| 3d_quat 100 Hz（2 s，dt 10 ms） | 1.804546719 | 1.804554718 | 7.998e-06 |
| 3d_quat 50 Hz（2 s，dt 20 ms） | 1.804531389 | 1.804563382 | 3.199e-05 |
| wrap（2 s，dt 5 ms，跨 pi） | 4.000000000 | 4.000000000 | < 1e-12 |

合计 449 次检查全部通过（`checks=449 failures=0`），`RESULT: PASS`，进程退出码 0；失败时 `main` 返回 1。

## 复现

`sources/build-and-run.ps1` 在 WSL `Ubuntu-22.04` 内编译并运行测试，复用 `sources/wsl-capture.ps1`
的参数数组启动与原始字节捕获。脚本以自身目录为根（`$PSScriptRoot` 即 `sources/`）：
可执行文件写到 `sources/gyro_yaw_increment_test`，本次运行的 stdout/stderr 写到 `sources/raw/`，
不会写入本证据根的 `raw/`。依赖 `g++` 与 `/usr/include/eigen3`。

本证据根的 `raw/` 保存同一源码在相同环境下那次运行的已存证结果，重跑脚本不会覆盖。
`raw/*.stderr.txt` 与 `sources/raw/*.stderr.txt` 都是 wsl.exe 输出的原始 UTF-16LE 字节，
内容为宿主 WSL NAT 提示，与测试无关。
