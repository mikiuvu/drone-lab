# 终端制导与失效恢复

日期：2026-10-15。场景：`rmuc_2026_sentry26`，四机 `team_contact`，Gazebo/PX4 micro 动力学。

## 默认配置

到达时间继续按三维剩余距离除以有界实测水平速度计算。跟踪器保留过程噪声密度和初始速度方差各 1.0，PnP 位置方差为 0.0009 m²。

`team_mission.dive_attack` 的可选参数：

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `arrival_acceleration_enabled` | false | 启用沿目标方向、先加速后限速的到达时间模型 |
| `arrival_acceleration_mps2` | 1.5 | 加速度，m/s² |
| `aim_correction_rate_mps` | 0.0 | 提交后横向瞄准点的最大修正速度，m/s；0 表示保持原落点 |
| `aim_lateral_limit_m` | 0.32，地图配置 | 瞄准 Y 相对结构中心的最大偏移，m |

横向修正只接收新的独立曝光，拒绝未来、重复及超过 150 ms 的观测。X/Z 保持结构中心。横向范围读取上述嵌套配置。

## 闭环对照

| 策略 | 原始运行目录 | 有效接触成员 |
|---|---|---|
| 原默认配置 | `run_20261015_035824` | 0、1、3 |
| 降低跟踪器噪声与初始速度方差 | `run_20261015_041341` | 1、3 |
| 加速到达模型，横向修正 1 m/s | `run_20261015_042707` | 0 |
| 加速到达模型，横向修正关闭 | `run_20261015_043012` | 3 |
| 原默认制导，增加失效降落流程 | `run_20261015_043557` | 3 |

每项各一次运行，启动与视觉时序有变化，结果不足以估计成功率。两项新制导策略没有通过闭环验收，因此默认保持关闭。

在开启横向修正的运行中，1 号首次提交后的到达时间估计为 0.435 s，实际穿面时间为 0.337 s；穿面时瞄准 Y 相对板面的误差约 15.8 mm，机体中心的 Y 偏差却约 −284.0 mm。后续修正瞄准点不能及时消除机体已有的横向运动。

穿面指标取机体中心到达装甲中心前方 50 mm 的平面，并对位置和滑轨真值按时间插值。机体姿态与接触几何仍影响压力事件，穿面误差与压力记录需要一起判断。评估真值只用于离线汇总。

入口高度约 2.075 m 是板面上方 0.55 m 的配置高度，接近阶段爬升属于入口轨迹。

## 失效成员恢复

成员被判定无法继续任务后，停止发送任务速度参考和 Offboard 切换请求，禁止重新解锁。在允许飞行控制的运行中请求飞控自动降落；心跳确认 AUTO/LAND 后停止重复请求，飞控确认着地后请求停机。

正常闭环运行中，1 号在 51.421 s 被判为卡住，随后进入自动降落并停机。0 号在 21.501 s 失效，之后离开有限场地网格并持续下落，停止时仍解锁。两名失效成员均未再请求 ARM 或 OFFBOARD。

故障注入运行 `run_20261015_044405` 使用 `stranded_s=0.25`、`pinned_range_m=0.1`、`pinned_speed_mps=100`，在 TRANSIT 阶段触发四机失效：

| 成员 | LAND 请求数 | AUTO/LAND 心跳 | DISARM 请求数 | 停止时解锁 |
|---:|---:|---|---:|---|
| 0 | 1 | 已确认 | 0 | 是 |
| 1 | 1 | 已确认 | 1 | 否 |
| 2 | 1 | 已确认 | 1 | 否 |
| 3 | 1 | 已确认 | 1 | 否 |

0 号在独立物理评估中已贴地，但飞控没有提供着地确认，日志同时出现 IMU/气压传感器 STALE 与姿态失败。它没有被强制停机；着地反馈中断和出界恢复仍是闭环中的未解决问题。故障注入参数保存在独立测试地图中。

后续 Ulog 检查、外部里程计失效处理与全队降落验证见 [外部里程计失效与全队恢复](nano-recovery-20261015.md)。

## 验证与记录

- 完整 CTest 14/14、无 OpenCV CTest 13/13 通过。
- Nano 实板 `test_intercept` 和 `test_armor_tracker` 均返回 0；程序为 riscv64 musl 静态二进制，测试完成后移除板端临时文件。
- 板端记录：`build/nano-guidance/board-tests/result.json`。
- 三组闭环汇总、配置与源码哈希：`build/nano-guidance/arrival-correction`、`arrival-only`、`recovery`。
- 恢复模式与停机检查：`build/nano-guidance/recovery-fault/result.json`。

离线汇总命令：

```powershell
$ErrorActionPreference = 'Stop'
& ./.venv/Scripts/python.exe -X utf8 scripts/summarize_contact_guidance.py simulation/runtime/run_20261015_043557 --output build/nano-guidance/recovery/guidance.json
if ($LASTEXITCODE -ne 0) { throw 'Guidance summary failed' }
```

汇总包含每次提交的估计到达时间、实际穿面时间、Y/Z 偏差、曝光修正次数、压力事件与停止状态。
