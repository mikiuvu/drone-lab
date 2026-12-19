# 外部里程计失效与全队恢复

日期：2026-10-15。环境：Gazebo/PX4 micro 四机仿真，Nano riscv64 算法测试。

## 输入约束

水平定位失效时，外部里程计沿用最后可靠的世界系 XY，并将水平位置方差设为 10000 m²。高度继续按当前有效观测发布。

有效水平定位或新鲜光流可以提供速度；两者都无效时，ODOMETRY 的三轴速度发送 NaN，停止该组速度融合。当前 PX4 接收端要求位置三轴全部有限，给 X/Y 发送 NaN 会同时丢失高度，因此失效水平位置使用保留值与大方差。

原始故障记录 `run_20261015_044405` 中，0 号机贴地后，发布的外部 XY 范数最大达到 4381.06 m，飞控持续判定存在运动。Ulog 的 `sensor_combined` 仍连续更新，IMU 速率为 250 Hz；STALE 日志不能单独证明采集已经停止。该记录没有飞控着地和停机确认。

## 接收与融合验证

`run_20261015_051947` 使用 C++ 回归测试实际发出的 ODOMETRY 帧，将源时间戳同步到仿真时钟，持续发送 10 s。输入为有限位置 `(3, 2, −0.25) m`、三轴未知速度、质量值 80。

- 发送 501 帧，Ulog 记录 321 条外部里程计样本。
- 记录中的三轴速度均未知，位置高度保持 −0.25 m。
- 预热 1 s 后的 8 条融合状态记录均为高度融合启用、速度融合关闭；最终本地 Z 为 −0.25032 m。
- 飞控在测试期间保持未解锁。

记录：`build/nano-recovery-debug/wire/result.json`。Ulog 会按配置抽样记录，样本数不等于完整接收帧数。

## 全队失效处理

全队成员都上报无法继续任务时，协调器进入 LAND_ALL，等待各成员独立降落。所有成员的新鲜状态同时满足着地、未解锁，并持续达到稳定时长后，进入 ABORTED。

该路径允许成员在不同位置和地形高度停机，停止等待空的航路屏障。陈旧状态、仍解锁或未确认着地均不能触发终态。

故障注入参数：`stranded_s=0.25`、`pinned_range_m=0.1`、`pinned_speed_mps=100`。它们保存在独立测试地图中。

| 运行 | 飞控着地并停机 | 任务停止状态 |
|---|---|---|
| `run_20261015_044405` | 1、2、3 | ABORT_RETURN，0 号仍解锁 |
| `run_20261015_050156`，限制失效里程计输入 | 0、1、2、3 | ABORT_RETURN，仍等待空屏障 |
| `run_20261015_050749`，增加全队恢复屏障 | 0、1、2、3 | 19.761 s 进入 ABORTED |

最终故障注入的飞控反馈：

| 成员 | 失效时刻 s | 着地时刻 s | 停机时刻 s |
|---:|---:|---:|---:|
| 0 | 12.961 | 17.284 | 17.344 |
| 1 | 12.961 | 19.052 | 19.148 |
| 2 | 12.961 | 17.872 | 17.934 |
| 3 | 12.961 | 17.036 | 17.145 |

四机均确认 AUTO/LAND，失效后没有 ARM 或 OFFBOARD 请求。上述故障注入没有耗尽光流观测，其外部速度仍有效；未知速度分支由独立接收测试验证。独立运行的启动和物理轨迹存在差异，不能仅凭停机结果判断里程计修改的因果收益。

## 正常接触任务

`run_20261015_051034` 使用正常地图及默认制导。3 号机取得一次达标压力接触，峰值 229.59 N；0、1、2 号未取得达标接触。四机随后返航，飞控分别在 77.402、77.192、77.182、77.289 s 确认停机。任务为有跳过成员的 ABORTED。

恢复流程没有解决接触命中偏差。终端段的提前量、横向速度与可达性仍需结合穿面轨迹优化。汇总：`build/nano-recovery-debug/closed-loop/guidance.json` 和 `trial-report.json`。

## 验证与复查

完整 CTest 14/14、无 OpenCV CTest 13/13 通过。里程计测试覆盖高度保留、任意水平漂移、未知速度、新鲜光流速度及定位恢复；队伍任务测试覆盖全队失效、未停机、未着地、状态超时与恢复终态。

Nano 实板 `test_team_mission` 返回 0，记录在 `build/nano-recovery-debug/board-tests/result.json`。

ULog 汇总需要 `pyulog`，验证版本为 1.2.4。以下命令从项目根目录执行：

```powershell
$ErrorActionPreference = 'Stop'
& ./.venv/Scripts/python.exe -m pip install pyulog==1.2.4
if ($LASTEXITCODE -ne 0) { throw 'ULog reader install failed' }
& ./.venv/Scripts/python.exe -X utf8 scripts/summarize_recovery_ulog.py simulation/runtime/run_20261015_050749 --output build/nano-recovery-debug/final-fault/recovery.json --require-stopped
if ($LASTEXITCODE -ne 0) { throw 'Recovery verification failed' }
```

汇总包含 Ulog 哈希、飞控着地与停机时间、降落命令、失效后的重新解锁请求、IMU 更新间隔及外部里程计范围。缺少终态、着地或停机证据时，`--require-stopped` 返回非零状态。
