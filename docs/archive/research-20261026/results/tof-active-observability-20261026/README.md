# 水平 ToF 主动观测的离线几何可行性评估（RMUC2027，无 UWB）

针对无 UWB 的 RMUC2027 四机 `team_contact` 任务，评估降落悬停阶段车载水平三向 ToF 能否通过
主动 yaw 在 home 附近恢复可定位结构，从而为 5 cm 落点目标提供水平绝对约束。评估只到
**离线几何候选通过生产式几何判据**，不主张生产收敛或 5 cm 归位可行。

## 结论

- **离线几何候选通过判据**：理想 home 对准姿态在地图模型下 4 m 内即有生产式满秩几何
  （home0 38 回波 / `min_eig` 9.96；home3 53 / 0.571）；在观测到的悬停位，主动 yaw 可找到
  若干满足完整判据的角度（v0_t88 的 30°/150°/270°，`min_eig` 0.15–0.37）。
- **生产收敛与 5 cm 未验证**：模型是 8×8 中心射线近似，真值位姿对照显示渲染/模型存在未量化偏差；
  生产拟合用地形残差与自身门限，本评估只是几何代理，不能用来说明定位收敛或落点精度。
- **明显无结构范围不成立**：悬停位 4 m 内回波少（4–5）而 8 m 内明显更多（28），属接受量程/视线
  限制，不是没有几何。

## 方法

- 复用生产 `TerrainMap`（`simulation/companion/src/terrain.cpp`，SAH/BVH 加速 raycast）；probe 独立编译，
  未复制核心逻辑。
- 射线映射与生产一致（`simulation/companion/src/estimator.cpp` 的 `tofRayBody`）：
  `u=(col-3.5)/4*tan(hfov/2)`、`v=(row-3.5)/4*tan(vfov/2)`，方向 `(1,-u,-v)`；射线不归一化，
  `depth_m` 是轴向深度。
- 安装位姿取自本次运行 `companion_config.json` 的 `tof_mounts`：yaw 0 / +120° / −120°，
  `hfov=vfov=0.7854`，pitch 0，量程 `[0.02, 4.0] m`。roll/pitch/yaw 全量施加。
- 判据对齐生产：≥8 回波、≥2 法向 `|cross|>0.20`、`min_eig > max(0.1, largest*1e-3)`。
  这是几何代理，不是生产的地形残差拟合。
- 位姿来源 `inputs/matched-poses-v2.jsonl`：每条配对带 `delta_t_us`，上限 50 ms，缺失记 null。
  候选评估只用估计位姿；真值位姿仅作离线光学重建对照，不进控制。
- 主动 yaw 采用 12 角网格（30° 步长）的有界预算；8 m 只作反事实诊断，配置接受范围就是 `[0.02, 4.0] m`。
- `kNodeVisitLimit` 排查：对全部采样点另做独立三角求交，计数与 `raycast` 一致，未见该上限造成的假阴性。

## 输入与来源

| 项 | 路径 | SHA-256 |
| --- | --- | --- |
| 地图 | `simulation/maps/rmuc_2027.json` | `44815ebabf26b28ff94ffe8bd6cb7c94844c99db0a26af85e69aabe33c27bf29` |
| 运行传感器配置 | `simulation/runtime/run_20261026_135852/companion_config.json` | `8502fa60351c02570f7b595e82f8f4c5f505d33f849d5d82700c3d9b7fcb33e7` |
| 地形 BVH | `simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap` | `97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6` |
| 地形三角面 | `simulation/models/terrain/rmuc_2027/terrain_triangles.f32` | `a5184e52c004b2baa0ef4db5141f4b8dc7fe86f63e16de623d05135e4050d4c6` |
| 地形 raycast | `simulation/companion/src/terrain.cpp` | `bd8a04a44c2eb7e3bbe49404e62010c37640f5f5289d987a0508419e90fb0d7a` |
| 生产门限 | `simulation/companion/src/estimator.cpp` | `66c21203324e7d5e595fff8b78f89987e2733a9f526f729ecfdfc5bba3a141c7` |
| 传感器桥接 | `simulation/gazebo/src/sensor_gateway.cc` | `9e45254b0d3bad6429310d6712aeb663ff9588c477f355515768d47bb63bb679` |
| ToF 误差模型 | `simulation/research/tof_error_model.hpp` | `149f752c9c386c0f3eccdf6616584087aa32742e66b7d3407b6751c17b7cffca` |
| 启动器 | `simulation/launch_linux.py` | `8ddd068a66e4c4490638e59385d435a53dc4118432334457c8decb060990fc44` |
| ToF 传感器模型 | `simulation/models/generated_micro_horizontal/micro_0/model.sdf` | `63e4590e99156a98ae5fdb1b646d7ae7570474eb082013359355d0f58591abf1` |
| 运行 | `simulation/runtime/run_20261026_135852`（4 机，mission `team_contact`） | — |

估计位姿、processed 姿态与真值对照来自该运行的 `companion_N.jsonl`、`truth_evaluation_only.jsonl`。

## 结果

### 1. 降落悬停低 valid cells 的构造链定位（run_20261026_135852）

`rmuc_2027.json` 没有 `research.tof_noise` 块，`launch_linux.py` 因此不传 ToF 噪声参数、也不传
`--tof-research-schema`，`sensor_gateway` 取默认剖面：`noise_std_m=0.003`、`range_sigma_per_m=0`、
`bias_bound_m=0`、`scale_bound=0`、`frame_bias_std_m=0`、`drop_probability=0.03`，量程 `[0.02, 4.0] m`，
边缘策略 `{enabled=true, mixed_pixel_probability=0.05, mixed_pixel_threshold_m=0.10}`，量程策略 `kClamp`。

`OnDepth` 里逐像素失效来自两段。`ReadDepth` 在任一情况下返回 false 并把该像素置为源无效：
像素坐标越界（`_x >= width || _y >= height`）、像素格式不是 `R_FLOAT32`/`L_INT16`、字节偏移越过
`_msg.data()` 缓冲（stride/offset 越界）、深度非有限或落在 `[0.02, 4.0] m` 之外。随后
`ApplyTofFrame`/`ApplyTofPixel` 再做两类随机失效：边缘丢包（与邻像素源深度差超过 `0.10 m` 的
边缘像素按 `0.05` 概率失效）与随机丢包（`0.03`，`TofUniform(pixel_key)`，逐 cell、逐帧独立）。
默认 `kClamp` 下噪声越界不产生无效，越出量程的像素被限幅到 `[0.02, 4.0]` 且 `valid=true`
（`kMarkInvalid` 只在研究模式启用）。

- 降落悬停段（84–124 s）实测每帧有效像元 0–11 / 64；各机均值 v0 1.2、v1 0.0、v2 0.9、v3 0.3。
- 逐 cell 丢包（0.03）与边缘丢包（0.05，仅边缘像素）每帧期望合计约 2–5 个无效；要把它解释成
  观测到的 ≥53/64 无效需要几乎整帧被丢，概率可忽略。
- 因此**统计模型支持"量程/视线为主"的解释**：主导项是 `ReadDepth` 源无效，即 Gazebo 深度渲染在该
  方向没有落在 `[0.02, 4.0] m` 的有限深度。
- **不能完全排除 bridge 过滤**：`tof_input` 只记录加噪后的 `distance_m`/`valid`，没有记录上游
  格式/缓冲失败，也没有逐阶段计数；源无效也无法进一步拆成"无回波/非有限"与"有限但超出 4 m"。
- 早段（8 s / 3 s）没有 `tof_input`：该行只在 LAND_ALL/COMPLETE 记录，早期只有 fusion 统计可比。

### 2. 地图模型在匹配姿态的预测

下表为估计位姿（`_truthref` 行为真值位姿对照）。

| 点 | hits_4m | min_eig | 生产式满秩 | hits_8m（反事实） |
| --- | --- | --- | --- | --- |
| home0_align（水平、home yaw 0） | 38 | 9.96 | 是 | 61 |
| home3_align | 53 | 0.571 | 是 | 61 |
| v3_t3 在托盘（STRUCTURAL） | 146 | 0.638 | 是 | 146 |
| v0_t8 起飞（STRUCTURAL） | 12 | 3.7e-4 | 否 | 30 |
| v0_t84 悬停 | 5 | 4.2e-4 | 否 | 28 |
| v0_t88 悬停 | 4 | 1.3e-4 | 否 | 28 |
| v3_t84 悬停 | 16 | 1.6e-3 | 否 | 47 |
| v3_t88 悬停 | 46 | 0.311 | 是 | 59 |
| v0_t84_truthref | 5 | 2.5e-3 | 否 | 30 |
| v0_t88_truthref | 3 | 4.1e-3 | 否 | 28 |
| v3_t84_truthref | 16 | 4.9e-3 | 否 | 45 |
| v3_t88_truthref | 10 | 4.5e-3 | 否 | 40 |

理想 home 对准姿态在 4 m 内即有生产式满秩几何；悬停实位 4 m 内回波只有 3–16，而 8 m 内有 28–47。

### 3. 主动 yaw 的 12 角评估（估计位姿，完整生产式判据）

判据同上（≥8 回波、`max_cross>0.20`、`min_eig > max(0.1, largest*1e-3)`）。每行给出满足完整判据的
角数，以及可行角中弱方向信息最强（`min_eig` 最大、回波数次之）的角度。

| 点 | 可行/总角 | 最佳 yaw | hits | min_eig | max_eig | 阈值 | max_cross |
| --- | --- | --- | --- | --- | --- | --- | --- |
| v0_t8_takeoff | 6/12 | 89° | 38 | 5.554 | 136.4 | 0.1364 | 1.000 |
| v0_t84_landhold | 5/12 | 61° | 17 | 0.376 | 40.50 | 0.100 | 1.000 |
| v0_t88_landhold | 3/12 | 30° | 14 | 0.368 | 48.51 | 0.100 | 1.000 |
| v3_t3_on_tray | 12/12 | 244° | 146 | 0.639 | 62.83 | 0.100 | 1.000 |
| v3_t84_landhold | 7/12 | 269° | 39 | 0.831 | 22.07 | 0.100 | 1.000 |
| v3_t88_landhold | 12/12 | 180° | 90 | 8.008 | 57.47 | 0.100 | 1.000 |
| v0_t84_imuyaw | 5/12 | 21° | 9 | 2.551 | 18.89 | 0.100 | 1.000 |
| v3_t84_imuyaw | 9/12 | 131° | 21 | 1.574 | 16.15 | 0.100 | 1.000 |
| v3_t88_imuyaw | 12/12 | 162° | 63 | 7.959 | 28.77 | 0.100 | 1.000 |
| home0_align | 9/12 | 0° | 38 | 9.96 | 28.70 | 0.100 | 1.000 |
| home3_align | 9/12 | 30° | 53 | 6.938 | 19.89 | 0.100 | 1.000 |

- v0 悬停位（估计误差 0.09–0.13 m）当前 home yaw 只有 4–5 回波、`min_eig≈1e-4`，不满足判据；
  改变 yaw 后可找到 3–5 个可行角，弱方向 `min_eig` 0.15–0.37。
- v0_t88 的可行角是 30°、150°、270°；180° 回波最多（21）但 `min_eig=0.0984 < 0.1`，不满足判据。
  回波数最大的角不一定是可行角，按回波数排序会选错。
- v0_t8 的阈值 0.1364 高于 0.1（`max_eig=136.4`），`largest*1e-3` 约束在强结构位生效。

### 4. 模型 vs Gazebo 渲染

- 与运行日志的实际有效像元对照（各机三向合计）：v0_t84 模型 5 / 实测 7；v0_t88 模型 4 / 实测 4；
  v3_t84 模型 16 / 实测 11 —— 同量级。
- v3_t88 分三段看，不合并成一个偏差：
  1. **位姿误差**：估计位姿模型 46 → 真值位姿模型 10。估计 y≈-1.04 而真值 y≈-2.50，约 1.5 m 偏差，
     估计位姿把模型贴到近处网格（最小深度 0.10 m）而多出假回波。
  2. **渲染/模型偏差**：真值位姿模型 10 → 实测 1。真值位姿预测的 10 条深度都在 3.588–3.977 m，
     紧贴 4 m 上限，渲染在该掠射/近上限区域只有 1 条给出有效回波。
  3. truthref 行的姿态不是完整真值姿态：位置与 yaw 用真值，roll/pitch 用 processed 陀螺链
     （`gyro_yaw_input` 的 `roll_flu_rad`/`pitch_flu_rad`），每条配对还带 `delta_t_us`（≤50 ms）。
     因此第 2 段的差值里同时含姿态误差、时差与采样差异，不能只归因于渲染。
- 模型是 8×8 中心射线近似，地图网格与渲染可视几何也不完全相同，只能作候选筛，不能当可见性证明。

## 限制

- 生产拟合用地形残差与自身门限，本评估的判据只是几何代理；未在真实深度帧上跑生产拟合口径。
- 位姿来源是运行记录（估计位姿与 processed 姿态），配对上限 50 ms；真值仅作离线对照。
- 8 m 回波数只作反事实诊断，不代表配置可用。
- 12 角 yaw 网格是有界采样，未做更细的连续搜索。

## 复现

报告目录内 `reproduce.ps1` 是一键入口：脚本以自身位置定位仓库根（上四级）与报告根，用
`wsl --exec` 的参数数组分别调用 `g++`、probe 与 `python3`，逐条检查退出码，生成物全部写入
work 阶段目录，不改本报告目录。跑完会把重生成的 jsonl、summary 与 stdout 同本目录 `raw/` 下的
已发布件逐行比对，并断言各点可行角数与 v0_t88 最佳 yaw。

```powershell
pwsh -File docs/research-20261026/results/tof-active-observability-20261026/reproduce.ps1
```

可选参数：`-RepoRoot <仓库根>`、`-Distro <WSL 发行版>`（默认 `Ubuntu-22.04`）、
`-OutputDir <输出目录>`（默认 `<仓库根>/work/uwb-free-validation-20261026/observability/reproduce-<时间戳>`；
必须是报告目录之外的路径，且目标不存在或为空目录，脚本在任何写入前校验并给出路径条件）。

等价手工步骤（`<repo>` 为仓库根，`<report>` 为本报告目录，`<out>` 为输出目录）：

- 编译（include 取仓库根，源码分别取仓库根与本报告目录）：`wsl -d Ubuntu-22.04 --exec /usr/bin/g++
  -O2 -std=c++17 -I <repo>/simulation/companion/include -I /usr/include/eigen3
  <report>/sources/tof_observability_probe.cpp <repo>/simulation/companion/src/terrain.cpp
  -o <out>/tof_observability_probe`
- 运行（地形取仓库根，点位取本报告目录）：`wsl -d Ubuntu-22.04 --exec <out>/tof_observability_probe
  <repo>/simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap <report>/inputs/points.csv
  <repo>/simulation/models/terrain/rmuc_2027/terrain_triangles.f32 --sweep`
- 派生（脚本取本报告目录）：`wsl -d Ubuntu-22.04 --exec /usr/bin/python3
  <report>/sources/derive-json.py <out>/probe-output-v2.stdout.txt <out>/probe-output-v2.jsonl`；
  `wsl -d Ubuntu-22.04 --exec /usr/bin/python3 <report>/sources/summarize-sweep.py
  <out>/probe-output-v2.jsonl <out>/sweep-summary-v2.json`

命令与退出码见 `raw/execution-receipt.json`；逐文件 bytes 与 SHA-256 见 `manifest.json`。

## 文件

- `README.md`：本报告。
- `reproduce.ps1`：一键复现入口（见上）。
- `sources/`：`tof_observability_probe.cpp`（probe）、`derive-json.py`、`summarize-sweep.py`、
  `extract-poses-v2.py`（位姿配对生成）。
- `inputs/`：`points.csv`、`points-truthref.csv`、`matched-poses-v2.jsonl`。
- `raw/`：`probe-output-v2.stdout.txt`（native stdout，LF）、`probe-output-v2.stderr.txt`（WSL 提示，UTF-16LE）、
  `probe-output-v2.jsonl`、`probe-truthref-v2.*`、`sweep-summary-v2.json`、`execution-receipt.json`。
- `manifest.json`：本目录逐文件 bytes 与 SHA-256，以及输入来源 SHA。
