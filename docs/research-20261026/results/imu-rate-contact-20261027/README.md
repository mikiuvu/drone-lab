# IMU 发布率与接触冲量对照：250 Hz、1000 Hz 与 1000 Hz 等噪声密度

本报告比较同一 1 ms 物理步长、同一控制器和同一伴飞链路下，三组 IMU 模型在单车接触冲量附近的采样与积分行为。三组分别是 250 Hz、1000 Hz 原噪声和 1000 Hz 等噪声密度。结果来自三次独立的 Gazebo/PX4/companion 运行，事件锚点取自每次运行的离线接触记录。报告只讨论接触前后的侧信道传感器与 PX4 原生记录，不改变 EKF 参数、落点门限或安全门限，也不把局部窗口结果外推为全任务验收。

## 输入与隔离

三组模型均在 `work/uwb-free-validation-20261026/return-flow-review/imu-rate-comparison/v2/models/` 下，以启动器的 `--model-dir` 显式选择。三组目录均使用 1 ms 物理步长和同一套四机动力学、出生点、地图、ToF 外参、碰撞与控制参数。除列出的 IMU 发布率和噪声参数外，模型目录中的物理、几何、姿态和控制器字段保持相同；生产默认模型没有被改写。

| 臂 | 运行 | 模型目录 | IMU 发布周期 | 加速度白噪声 σ | 角速度白噪声 σ | PX4 `IMU_INTEG_RATE` |
|---|---|---|---:|---:|---:|---:|
| `250-original` | `run_20261027_031851` | `run8-horizontal-250-original` | 4000 us | 0.00186 m/s² | 0.00018665 rad/s | 250（contract 无 rate 字段，见下） |
| `1000-original` | `run_20261027_032723` | `run8-horizontal-1000-original` | 1000 us | 0.00186 m/s² | 0.00018665 rad/s | 1000 |
| `1000-equal-density` | `run_20261027_033428` | `run8-horizontal-1000-equal-density` | 1000 us | 0.00372 m/s² | 0.0003733 rad/s | 1000 |

等噪声密度臂把逐样本白噪声 σ 提高为原来的 2 倍，对应 4 倍采样率下的相同噪声密度；动态 bias 的标准差和相关时间保持不变，压力白噪声 σ 在三臂均为 0.01 Pa。三组模型目录在运行前后的聚合锁分别保持为 `d0a49214…`、`e97b5118…`、`3f2d0f28…`，逐文件记录见 `evidence/arms/<arm>/logs/model-before.json`、`model-after.json` 和 `evidence/model-inputs.json`。

`250-original` 的 sensor contract 没有 `native_imu_rate_hz` 字段；该臂的 250 Hz 由 ULog 初始 `IMU_INTEG_RATE=250` 和 4000 us topic 间隔核定，不从空字段推断。两臂 1000 Hz 的 contract 和 ULog 初始值均为 1000。

每组只执行一次。三次运行的接触相位不同，未使用共享固定 seed 的回放，也没有足以估计统计显著性的样本量。跨臂差值只能描述这三次运行，不能当作速率收益或回归的显著性结论。

## 接触锚点与前置门

事件时刻取每次运行 `truth_evaluation_only_contacts.jsonl` 中 0 号机首次 enemy 接触的 `sim_time_us`。真值仅用于离线接触时刻对齐与比较，没有进入控制或在线积分。对应的原始行、行号和文件 SHA 保存在 `evidence/contact-anchors.json`。

| 臂 | 接触时刻 (us) | 接触时刻 mod 4 ms | 对齐窗起点 (us) | 12 ms 窗端点 (us) | 100 ms 窗端点 (us) |
|---|---:|---:|---:|---:|---:|
| `250-original` | 20722000 | 2000 | 20716000 | 20728000 | 20816000 |
| `1000-original` | 20984000 | 0 | 20980000 | 20992000 | 21080000 |
| `1000-equal-density` | 21766000 | 2000 | 21760000 | 21772000 | 21860000 |

对齐窗按 `floor((impact-4000)/4000)*4000` 取公共 4 ms 网格，不移动原信号、不插值、不事后拟合时间偏移。三臂的接触相位因此不同：`250-original` 和 `1000-equal-density` 的接触落在 4 ms 网格中间，`1000-original` 落在网格上。`250-original` 的 requested 窗因 4 ms 原生积分边界不能精确覆盖而记为 `inconclusive`；本报告的比较表只使用状态为 `ok` 的 aligned 窗。

三臂的探针门均通过：物理行严格为 1 ms、窗口首末端点存在、无内部缺样、`window_closed=true`、四类 link 加速度分量有限。`250-original` 有 6250 个 4 ms 计分区间，边界排除 4 段；两臂 1000 Hz 各有 25000 个 1 ms 计分区间，边界排除 20 段。探针不记录传感器内部源计数器，`contact_rows=0` 只表示探针侧没有接触组件数据，不替代离线接触锚点。完整探针门原始文件为 5.6–22.6 MB，未复制；字段摘要和原始 SHA/bytes 见 `evidence/probe-gate-summary.json`、`evidence/manifest.json`。

## 三个量分开报告

**原生体坐标记录**是 ULog 的 `sensor_combined.accelerometer_m_s2` 与其 `accelerometer_integral_dt`。本报告窗口内该 topic 的积分区间是 4 ms 或 1 ms，和 PX4 的积分口径一致。ULog 的 `vehicle_imu` 在三次运行中约 0.5 s 才有一条，两个事件窗内均为 0 行，因此本报告没有用 `vehicle_imu.delta_velocity` 对事件窗作独立原生交叉验证。

**离线 world 比较**中的 `dv_native_world` 用 probe 每个区间末端姿态把体坐标比力旋转到 world，再加 `g=(0,0,-9.80665)`，是依赖姿态的离线近似；`dv_physics_world` 是同一端点的物理速度差，不是由姿态重建。两者在相同端点比较，也都不是 EKF 实际融合的 world 残差。

**EKF 行为**没有在本报告中作为测量量。窗口内没有评估 NIS、协方差、位置/速度估计误差或落点门限，也没有把窗口残差解释成 EKF 的验收结果。三臂是闭环运行，但这里的结论只针对 IMU topic 的冲量传递。

## 原生记录的连续性

探针门通过只说明 probe 文件在 10–35 s 窗口内完整；这不等同于 ULog 原生 topic 连续。`window.json` 的 `continuity` 按原生积分区间分段，结果如下。分段的 `run_lengths` 以区间条数计。

| 臂 | 原生分段数 | 各段区间数 | 原生 `integral_dt` 直方图 | 连续断点数 | 100 ms 滚动窗数 | 滚动窗排除 |
|---|---:|---|---|---:|---:|---|
| `250-original` | 1 | `[6250]` | 4000 us: 6250 | 0 | 6226 | 无 |
| `1000-original` | 8 | `[1130, 1790, 5140, 1, 4343, 3292, 434, 8859]` | 1000 us: 24988；4000 us: 1 | 7 | 24295 | 1 个仅含单条 4000 us 区间的段，长度为 18.062–18.066 s，短于 100 ms |
| `1000-equal-density` | 1 | `[25000]` | 1000 us: 25000 | 0 | 24901 | 无 |

`1000-original` 的 7 个断点包含 1 ms 与 4 ms 积分步长切换，不能把 `gaps=7` 计为 7 个缺失采样。现有 `window.json` 没有逐断点的时间和原因表，因此这里不区分采样缺失与步长切换，也不声称得到精确的缺帧数。该臂的 12 ms 和 100 ms 对齐窗均记录了零内部缺段、零重复和同端点覆盖，各落在一个连续段内；滚动统计只使用 7 个至少包含 100 条 1 ms 区间的段，4000 us 段不产生 100 ms 滚动窗。

## 接触冲量与对齐残差

下表的主残差是 aligned 12 ms 和 100 ms 窗内，原生 `sensor_combined` 累计与 1 ms probe 物理速度在相同端点上的差；窗口覆盖连续、无缺口和重复，全部区间有限。单步列给出同一冲量步的 topic 采样覆盖情况。`right rect` 是“末样本乘整段 dt”的观测网格诊断，不是 PX4 的梯形积分。

| 臂 | 物理 Δv 模 (m/s) | 单步原生残差模 (m/s) | topic 采样相对冲量步末 | 采样加速度模 (m/s²) | 采到冲量峰 | aligned 12 ms 残差 (m/s) | aligned 100 ms 残差 (m/s) |
|---|---:|---:|---:|---:|---|---:|---:|
| `250-original` | 1.666078 | 1.667474 | +2000 us | 6.982017 | 否 | 1.667309 | 1.668695 |
| `1000-original` | 1.669586 | 0.835578 | 0 us | 1673.774567 | 是 | 0.004929 | 0.006797 |
| `1000-equal-density` | 1.659854 | 0.830731 | 0 us | 1663.998326 | 是 | 0.004048 | 0.008031 |

250 Hz 臂的 1 ms 冲量步为 20.721–20.722 s。该臂的 topic 采样在 20.724 s，比步末晚 2000 us，加速度模只有 6.982 m/s²，未包含 1 ms 峰值。4 ms topic 右矩形和端点梯形分别与物理相差 1.667623 与 1.667701 m/s，和 aligned 窗的约 1.667–1.669 m/s 残差一致。这是整段冲量没有被 4 ms 采样记录的表现，不是 EKF 的 NIS 或位置误差。

两臂 1000 Hz 的冲量发生在单个 1 ms 物理步内，topic 采样与步末同戳并采到峰值。单步残差约 0.83 m/s，约为全冲量的一半；峰值落在两个相邻 1 ms PX4 积分区间的公共端点，两个固定 1 ms 区间的梯形积分各计入一半。把 12 ms 或 100 ms 的相邻段同端点累计后，两臂分别降到 0.004–0.008 m/s。两个 1000 Hz 臂的单步右矩形差分别只有 2.45×10⁻⁵ 和 4.62×10⁻⁵ m/s，说明单步半峰来自积分口径，而不是该 topic 的单个样本缺失。

等噪声密度臂的单段残差 p50 为 4.81×10⁻⁵ m/s，原噪声臂为 2.76×10⁻⁵ m/s；这些值包含模型与姿态误差，不只是白噪声。12 ms 残差为 0.004048 m/s（原噪声 0.004929），100 ms 残差为 0.008031 m/s（原噪声 0.006797）。两臂的差异在同一量级，且方向不一致；这组单次运行不证明等噪声密度更优或更差。两臂都保留了约半峰的单段形态，不能用它宣称提高采样率已经消除了所有积分误差。

## 100 ms 滚动残差与半峰边界

滚动统计使用固定 100 ms 窗长，步长为一个原生积分区间；250 Hz 每窗 25 段，1000 Hz 每窗 100 段。下表是整段 10–35 s probe 窗口的分布，`max` 是滚动窗的边界样本，不是整段漏记的比例。

| 臂 | 滚动窗数 | p50 (m/s) | p95 (m/s) | max (m/s) | max 窗 (us) | max 窗特征 |
|---|---:|---:|---:|---:|---|---|
| `250-original` | 6226 | 0.004566 | 0.006767 | 1.669027 | 20720000–20820000 | 包含整个 1 ms 冲量，4 ms 采样完全没采到 |
| `1000-original` | 24295 | 0.002750 | 0.003628 | 0.837559 | 20884000–20984000 | 窗末恰好落在冲量峰，只含一半 |
| `1000-equal-density` | 24901 | 0.004773 | 0.005579 | 0.833652 | 21666000–21766000 | 窗末恰好落在冲量峰，只含一半 |

两个 1000 Hz 臂的最大窗分别为 0.837559 和 0.833652 m/s，等于单步半峰边界，而非 12/100 ms 同端点累计失败。这只是固定 100 ms 滚动窗在事件边界上的分配；本报告的 12 ms 和 100 ms 对齐窗覆盖两个相邻半峰段，并在相同端点累计，残差落到 0.004–0.008 m/s。不能把两个滚动窗的标量结果相加。250 Hz 臂没有这个半峰形态，因为它的 4 ms 积分边界之间根本没有峰值样本；因此它的最大滚动窗仍接近一个完整冲量。逐积分段的 p50/p95 也给出相同分层：250 Hz 为 0.000184/0.000289（4 ms 段），两个 1000 Hz 臂为 0.0000276/0.0000372 和 0.0000481/0.0000583（1 ms 段）。

## 1000 Hz 首次门失败与后续运行

1000 Hz 原噪声臂第一次尝试位于 `work/uwb-free-validation-20261026/native-failsafe-review/imu-rate-trials/arms/1000-original`。运行脚本预期 HEAD 仍为旧值 `96ee7cb4…`，实际仓库为 `784b4f6c…`；门在启动前失败，因此这次尝试没有生成 receipt。`logs/exitcodes.txt` 的首个输出为 `FAIL HEAD 784b4f6c… != 96ee7cb4…`，bounded trial、probe gate 和 native 分析均未启动。该失败记录保留在原路径。

随后建立的 `imu-rate-trials-after-npu-commit/` 只复制并改写了运行脚本的三个簿记默认值：WSL 诊断根目录、Windows `TrialDir` 和 `RepoHead`。`copy-provenance.json` 记录其余 harness 文件逐字节相同，模型锁、冻结仓库输入、WSL 二进制和物理/采样参数不变；`harness-copy.diff` 保留了这三处差异。新的 1000 Hz 两臂在同一实际 HEAD `784b4f6c…` 上运行并通过前置门，没有修改生产启动器、bounded trial、地图、world、探针或已构建二进制。

另有独立 220 s 预算的全任务回归 `run_20261027_035253`。其 `acceptance.json` 记录 `mission_phase=ABORTED`、`passed=false`：四机压力事件均合格，机间接触对样本为 0，四机 home 均未确认，整体任务未完成并记录 unrecoverable。该运行在约 85.96 s 提前中止。它只说明这次全任务验收未通过，不能用于评价本报告 40 s 接触窗口的速率对照，也不能把两者合并为同一试验结论。原文件及复制件的 SHA 见 `evidence/manifest.json`。

## 证据与复核

`evidence/arms/<arm>/` 保存运行 receipt、真实退出码、模型前后锁、探针门 stdout、`window.json`、`step.json`、两个 native JSON、native provenance 和派生 manifest 的原样副本。`evidence/summary.json` 是从这些文件提取的机器可读主表，`evidence/probe-gate-summary.json` 只提取完整 gate 的字段并记录原文件 SHA/bytes；没有把 5.6–22.6 MB 的完整 gate 或 32–36 MB 的原始 probe 复制进报告目录。

`evidence/manifest.json` 逐项记录来源路径、副本路径、SHA-256 和字节数；`SHA256SUMS.txt` 覆盖报告目录内除清单自身外的其余文件。原始 ULog 位于 WSL 的 `/home/devcontainers/drone-sim/runtime/run_*/px4_0/log/...`（实际路径见 `summary.json`），原始 probe 位于各臂的 `logs/wsl-local/impulse-probe.jsonl`；二者均未搬入报告目录。`evidence/contact-anchors.json` 记录离线接触原始行和 SHA，`evidence/ulog-sha256.txt` 记录三份 ULog 的 WSL `sha256sum` 输出。

`evidence/manifest.json` 记录的是采集时路径；三份原始 probe 和三份完整 probe gate 已在 SHA/bytes 校验后归档并 Prune。复核原件前，先按 `commands.md` 的本机恢复入口恢复归档，再核对 manifest 的 SHA/bytes。

分析脚本依赖以下现有 work 路径：`imu-rate-validation-tools/tools/analyze_probe_compat.py`（SHA `c854cccd…`）、`step_impulse_analysis.py`（`926a7931…`）、`ulog_native_window.py`（`d4102730…`）、本目录所用 `window_residual_analysis.py`（`2fca6669…`）以及 `prepare-probe-world.py`（`cd7820ff…`）。命令重建见 `commands.md`。这些脚本、pyulog 虚拟环境、WSL ULog 和原始 probe 都不在报告目录中，因此本报告是可核对现有文件的证据包，不是独立 clean clone 的完整复现；没有重新构建、重新运行或重新采样。

## 限制

- 每次运行只观察到一次接触，接触相位、姿态和事件时刻不同，不能把三臂差异称为统计显著或速率收益。
- 250 Hz 的 4 ms 采样在这里表现为整段漏掉 1 ms 冲量；1000 Hz 表现为相邻两段各半。该结论只覆盖本组仿真物理与 topic 模型。
- 这组 40 s 对照不包含全任务验收，也不把上述独立 220 s 回归结果纳入本对照的速率或模型结论。
- 没有 Nano 实物板端、物理相机或物理 ToF 验证；Gz 图像与仿真传感器不能替代实物精度。
- `vehicle_imu` 事件窗无原生记录，无法用该 topic 对窗口累计做独立复核。
- world 比较中的 `dv_native_world` 是依赖 probe 末端姿态的离线近似，`dv_physics_world` 是同端点物理速度差；二者都不是 EKF 融合结果。本报告没有评估 NIS、协方差、估计误差或落点门限。
