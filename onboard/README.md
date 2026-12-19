# 机载主控 `onboard`

`drone-onboard` 在 LicheeRV Nano 的 Linux 上与 PX4 飞控通信，估计场地中的位置、速度和偏航。测距与定位模块支持 `0..N` 颗 ToF。开启视觉后，NPU 处理彩图，AprilTag 检测场地标签并提供航向观测。遥测以 JSONL 输出。

## 从步兵工程找到对应代码

| 步兵 STM32 工程里熟悉的地方 | 在 `onboard` 里先看这里 |
|---|---|
| `main.c`：看启动顺序、初始化和关闭 | `main.cpp`：选运行模式，读取配置，启动任务并在退出时释放设备。`Ctrl+C` 和系统停止信号像急停 EXTI 一样通知主循环收尾。 |
| `freertos.c`：看每个任务做什么、多久执行一次 | `app/onboard_app.cpp`：`OnboardInit` 接设备，`RunRtos` 启动任务，`OnboardDeInit` 停任务、关设备。`app/rtos_task.*` 把 Linux 线程包装成周期任务。 |
| `BSP` 和 HAL：查 UART、延时、DMA 缓冲 | `bsp/`：串口、相机和运行期 I/O。`platform.*` 提供单调时钟和毫秒休眠。 |
| `Module` 或 `Algorithm`：查传感器处理和位姿算法 | `modules/`：MAVLink、时钟同步、ToF 阵列、装甲板观测、AprilTag；`modules/localization/` 做地图查询和定位融合。 |
| 独立采集板：把图像交给主控，不在主控里直接驱动传感器 | `camera/`：单独的 `drone-camera` 进程，驱动相机和图像处理通道，发布共享内存或写出 P6 PPM 文件。 |
| Keil 魔术棒、工程组和参数头文件 | `CMakeLists.txt` 决定编哪些源、开哪些宏、链接哪些库；`config/` 的 JSON 决定运行时端口、外参和开关，改 JSON 不用重新编译。 |
| 驱动库与测试工程 | `third_party/` 保存 AprilTag，仓库的 `vendor/` 提供 MAVLink。`tests/` 用伪串口、假设备和模拟 NPU 验证主控。 |

### 六类任务怎么分工

任务分成 5 类采集、识别与融合工作，加 1 个遥测任务，由 Linux 调度。`SCHED_FIFO` 实时优先级数字越大越先跑，申请不到则回退到普通调度；普通线程的 `nice` 方向相反，数字越大越让出 CPU。实时优先级和 `nice` 是两套数值，不能直接比较。

| 任务 | 调度与节拍 | 做什么 |
|---|---|---|
| `FcLocTask` | FIFO 60；20 ms 一次（50 Hz） | 收飞控数据、同步时间，读取最新 ToF 和标签校准观测，更新定位及向飞控发送观测。 |
| `TofTask` | FIFO 45，按 `max(10, 各 ToF 配置帧率)` Hz 查询 | 配置了 ToF 才启动。读取 8×8 测距帧并逐颗发布。 |
| `CamCapTask` | 普通线程，`nice=0`；实机任务周期限制在 2～50 ms | 只有开了至少一路视觉才启动。共享内存源下仅按需搬灰度给标签，彩图由装甲板任务直读；离线 PPM 文件源则同时发布彩图。 |
| `ArmorNpuTask` | 普通线程，`nice` 和最大 Hz 可调 | 等待推理空位或新帧，按需从共享内存直读最新彩色帧提交 NPU 推理并即时唤醒回收结果；后台无空位时不拷贝旧图。 |
| `AprilTagTask` | 普通线程，`nice` 和最大 Hz 可调 | 有上限时按周期查最新图，不限频时等新图；优先用相机的灰度图。 |
| `TelemetryTask` | 普通线程，`nice=15`；200 ms 一次（5 Hz） | 把各任务的最新状态写成日志，让输出 I/O 与实时定位分开。 |

`LatestTopic` 是同一进程里的「最新值邮箱」，类似长度为 1 的覆盖式队列，不是给每个任务堆一串历史消息。发布新值会覆盖旧值并更新主题版本，读者用各自上次看到的版本来判定有没有更新。相机任务和两路检测器共用同一份只读帧；检测慢了会跳过中间帧，不拖住相机。

`/dev/shm` 则是给**两个进程**共用的内存。`drone-camera` 在四个槽里轮流放新图，像 STM32 DMA 双缓冲，但多了两个槽。VPSS `CHN0` 在共享内存模式下默认输出连续三平面 `RGB_888_PLANAR`（标志位 `HAS_RGB_PLANAR`，驱动不支持时自动回退交错 RGB888，也可用 `--packed-rgb` 强制交错）。相机写前把槽标记成奇数，写完换成偶数；`ArmorNpuTask` 在 NPU 有空位时直接读取最新槽位完成预处理，并在预处理前后复核槽位版本，若途中被新帧覆盖则直接丢弃该次竞争帧，省去整帧 900 KiB 的中间拷贝。会话号让相机重启后可以从帧号 1 重新数。640×480 图像的 RGB888 占 900 KiB，NV21 亮度面仅占 300 KiB；只跑标签时只搬灰度，只跑装甲板时不搬灰度。

```text
drone-camera → /dev/shm ─┬─（按需零额外拷贝直读 RGB）──→ ArmorNpuTask
                         └─→ CamCapTask（灰度 / PPM）→ 最新图像主题 → AprilTagTask
ToF 设备 → TofTask → 各传感器的观测主题 → FcLocTask ←→ PX4 串口
AprilTagTask → 航向观测主题 ────────────→ FcLocTask
FcLocTask → 定位和传感器状态 ───────────→ TelemetryTask → JSONL
```

## JSON 配置词典

从 [基础示例](config/onboard_example.json) 或 [视觉示例](config/onboard_vision_example.json) 复制一份自己的配置。JSON 中不要写 `//` 或尾逗号。视觉示例的两路模块默认关闭，内参、外参和物体尺寸是示例值；启用前换成实际标定数据，确认宽高与相机输出一致，并填写板端模型和运行库路径。

### 坐标与单位

- 地图 **ENU**：`[东, 北, 上]`，位置用米；偏航零点朝东，从上往下看，正偏航把东转向北。
- 机体 **FLU**：`[前, 左, 上]`。用卷尺量出从机体参考点到传感器参考点的位移，再按这三个方向填正负号。不要直接照抄飞控的 NED（北、东、下）或 FRD（前、右、下）数值。
- 相机光学轴：`[右, 下, 前]`；像素坐标从图像左上角起，横轴向右、纵轴向下。`p_body = R_camera_to_body × p_camera + t_camera_to_body`，旋转矩阵无单位，平移为米。相机水平朝正前时，示例矩阵把光轴的前方、右方、下方分别转到机体的前方、右方、下方。
- 字段后缀 `_m`、`_rad`、`_deg`、`_px`、`_hz`、`_us` 分别表示米、弧度、度、像素、赫兹、微秒；`90° ≈ 1.570796 rad`，`5000 us = 5 ms`。

### 飞控 `fc`、场地和日志

| 字段 | 查什么、怎么填 |
|---|---|
| `fc.device` | PX4 所接的 Nano 串口设备，如 `/dev/ttyS1`。 |
| `fc.baud` | 波特率，必须与飞控端一致；支持 57600、115200、230400、460800、921600。 |
| `fc.system_id` | MAVLink 飞控系统 ID，0 表示按有效 PX4 心跳自动识别；非零值固定匹配。 |
| `fc.component_id` | MAVLink 飞控组件 ID，示例为 1，即主飞控组件；0 表示自动识别。两个 ID 都在 0～255。 |
| `fc.lock_path`（可选） | 串口独占锁的路径。多个进程要访问同一个串口时，应共用锁的约定。 |
| `initial_position_m` | 启动时定位器采用的机体 ENU 位置 `[x, y, z]`，量实际起点。 |
| `initial_yaw_rad` | 启动时机头在 ENU 中的偏航，单位 rad，填写约 `−π`～`π` 内的值。 |
| `floor_z_m` | 场地地面的 ENU 高度，单位 m。省略时用地图 `room.floor_z`，再无则用 0。 |
| `walls` | 墙段数组；用于测距和地图匹配。 |
| `walls[].x1`、`walls[].y1` | 墙段的一个端点 `[东, 北]`，单位 m。 |
| `walls[].x2`、`walls[].y2` | 另一个端点，单位 m；两端不可重合。 |
| `walls[].z_min`、`walls[].z_max` | 墙段底部、顶部的 ENU 高度，单位 m；下界必须小于上界，未填写的一侧不限制高度。 |
| `map`、`terrain`（可选） | `map` 指向单独的地图 JSON；启用后从地图读取 `walls`。`terrain` 指向地形三角网格，可用 `.rmtmap` 紧凑索引或原始顶点数组；不填时可用地图的 `terrain_triangles_file`。配置中的相对路径以配置文件所在地为起点，地图中的网格路径以地图文件所在地为起点。 |
| `log` | JSONL 输出路径。`"-"` 输出到标准输出，空字符串关闭日志；通常先用 `"-"` 看启动和传感器状态。 |

### ToF 传感器 `sensors`

实机入口默认使用 `"sensors": []`，也可以省略该字段。集成硬件时，实现 `TofDevice` 接口，并将驱动列表传给 `OnboardInstance`。设备、配置和安装外参按相同顺序排列。

| 字段（相对 `sensors[]`） | 查什么、怎么填 |
|---|---|
| `device`（可选） | 由驱动解释的设备标识，可为空。省略时兼容读取 `bus`。 |
| `frequency_hz`（可选） | 测距帧率，填写大于等于 1 的整数，默认 10 Hz。 |
| `valid_status`（可选） | 接受的回波状态码，默认 `[1]`。填写非空数组，元素为 0～255 的整数。 |
| `mount` | 传感器安装外参；默认原点重合、光轴朝机体正前。 |
| `mount.translation_m` | 机体原点到 ToF 原点的 `[前, 左, 上]` 位移，m。 |
| `mount.roll_rad` | 围绕前轴的安装滚转，rad，用于对齐 8×8 测距方格的方向。 |
| `mount.pitch_down_rad` | 安装俯仰，rad；正值使前向光轴朝下，例如直向下为约 `+1.571`。 |
| `mount.yaw_rad` | 绕上轴的安装偏航，rad；正值把前方转向左方。旋转组合为 `Rz(yaw) Ry(pitch_down) Rx(roll)`。 |
| `mount.horizontal_fov_rad`、`mount.vertical_fov_rad`（可选） | 横向和纵向的全视场角，rad，不是半角。 |
| `mount.min_range_m`、`mount.max_range_m`（可选） | 参与地图匹配的轴向深度范围，m。 |

### NPU 检测和公共相机参数 `vision`

| 字段（相对 `vision`） | 查什么、怎么填 |
|---|---|
| `enabled` | `true` 初始化 NPU 检测；关掉后，下面的相机帧源和标定仍可供 AprilTag 复用。 |
| `frame_path` | 相机帧源。`shm:///drone_camera_ring` 读板端 `/dev/shm/drone_camera_ring`；普通路径读 P6 PPM 图。启用 NPU 检测时必须填写。 |
| `poll_interval_us` | 查新帧的最小间隔，us；示例 5000 即 5 ms。缩短间隔只会更常查图，不会让相机更快出帧。 |
| `timeout_us` | 结果从送帧时间算起最多能有多旧，us，需大于 0；超过就丢弃。示例 250000 即 250 ms，按实测推理和输出延迟调整。 |
| `model_path` | Nano 板端的 `.cvimodel` 文件。选与当前检测器输入、输出格式匹配的模型。 |
| `library_path` | 板端 CVI 运行库 `.so` 路径，如 `/usr/bin/lib/libcviruntime.so`。 |
| `width`、`height` | 输入图像与标定的宽、高，px；示例 640×480。改尺寸或裁切后要同步校准内参。 |
| `fx_px`、`fy_px` | 横向、纵向焦距，用像素表示，必须为正。 |
| `cx_px`、`cy_px` | 主点在原图上的横纵坐标，px。填标定结果，不要默认等于画幅中心。 |
| `distortion` | 五个 OpenCV 畸变系数 `[k1, k2, p1, p2, k3]`，无单位；三个 `k` 是径向畸变，两个 `p` 是切向畸变。 |
| `small_object_points_m` | 小装甲四角的实物三维坐标，单位 m，须按左下、左上、右上、右下（LB、LT、RT、RB）排列。四点共面，不可把像素值填进来。 |
| `large_object_points_m` | 大装甲的四角坐标，顺序相同。分别测量两种尺寸；示例的点以板中心为原点。 |
| `object_points_definition` | 用文字注明上面实物点的原点和角点定义。换了被测物或参考点时，说明和坐标一起更新。 |
| `camera_to_body_rotation` | 3×3 相机光学轴到机体 FLU 的旋转矩阵，三行数组；正交且行列式为 +1。外参方向不要填反。 |
| `camera_to_body_translation_m` | 相机光心相对机体原点的位置，按 `[前, 左, 上]`，单位 m。 |
| `allowed_class_ids` | 允许进入装甲 PnP 的类别 ID；`[]` 不按类别限制。按模型的类别表填整数。 |
| `my_color` | 己方颜色：`0` 己方红，`1` 己方蓝，`2` 不按阵营滤除，适合离线回放。 |
| `score_threshold` | 检测置信度下限，0～1。提高可滤去低分候选，也可能漏掉模糊目标。 |
| `nms_threshold` | 重叠候选的去重阈值，0～1。降得太低可能把靠得较近的独立候选也过滤掉。 |
| `pipeline_slots` | NPU 流水线缓冲槽数，`1` 或 `2`。默认 `1`（端到端帧龄更低）；仅在明确需要双槽重叠且能接受额外延迟和内存时设为 `2`。 |
| `defer_decode_until_next_forward` | 可将解码推迟到下一次 NPU 前向，以重叠工作；设 `true` 要求 `pipeline_slots=2`，切换后同时检查结果延迟。 |
| `roi_tracker`（可选） | 双模型锁定态动态 ROI 配置：默认 `enabled=false`；开启时须保持 `pipeline_slots=1` 并提供小分辨率 `model_path`（如 256×256），按 `expand_scale`、`min_size_px`、`max_misses`、`full_refresh_frames`、`max_reproj_error_px` 与速度外推在锁定态自动切换零拷贝 ROI 模型并定期回全图复核。 |
| `config_file`（可选） | 指向独立的 NanoArmorVision JSON。填写后从该文件读取 NPU 模型和标定；`frame_path`、轮询和超时仍由主配置的 `vision` 指定。 |

### 标签检测和航向校准 `apriltag`

先用 `observe_only` 检查标签位置、坐标方向和重投影误差：把估计的标签四角重新投到原图，应该贴近实际检测的四角。确认后再启用航向校准。安装好标签就记录它的 ID、边长、ENU 中心和朝向，避免解算出来的航向带固定偏差。

| 字段（相对 `apriltag`） | 查什么、怎么填 |
|---|---|
| `enabled` | 是否启动标签检测；可与 `vision.enabled` 独立开启。 |
| `family` | 标签码族，支持 `tag36h11` 和 `tag25h9`。要与打印的码族一致。 |
| `quad_decimate` | 找四边形前的缩图比例；例如 `3.0` 表示约按三倍缩小找框。提高可减小算量，但远处小标签更容易漏掉。 |
| `nthreads` | 检测器内部线程数，1～4；在 Nano 上从 1 开始，比对并行是否真的降低耗时。 |
| `refine_edges` | 是否进一步贴合四边形边缘；有利于角点准确，还会增加少量工作。 |
| `min_white_black_diff` | 黑白亮度的最小差，按 8 位灰度值计，配置范围 5～200。光照稳定时先保留示例值。 |
| `min_cluster_pixels` | 候选四边形的最小像素簇大小，5～2000 个像素；调大可过滤小碎块，也会影响远距离小标签。 |
| `roi_tracking` | 找到标签后，优先在上一帧标签附近的小窗口再找，减少整图扫描。 |
| `roi_expand_scale` | 小窗口相对上次检测框的外扩倍数，1.1～6.0；运动较快可适当放宽。 |
| `roi_min_size_px` | 小窗口最小边长，48～1920 px，实际还会受图像大小约束。 |
| `roi_max_misses` | 小窗口连续找不到标签多少次后放弃旧窗口，1～100 帧。 |
| `roi_full_refresh_frames` | 局部跟踪期间隔多少帧用全图巡检；0 关闭定期巡检，上限 1000 帧。 |
| `min_decision_margin` | 标签解码所需的最小黑白判别分数，不是百分比；分数太低的标签不参与 PnP。 |
| `max_reprojection_error_px` | 四角重新投到图像上允许的最大误差，px；误差过大说明位置或姿态解不可靠。 |
| `max_imu_rp_error_deg` | 标签与有效飞控 IMU 所测倾斜方向允许的最大偏差，度；用于拒绝不合理的姿态解。 |
| `default_tag_size_m` | 标签黑色边框的默认边长，m，不含纸面外侧白边；供未另填 `size_m` 的标签、以及未知标签的单目估距使用。 |
| `pre_takeoff_hz`、`in_flight_hz` | 上锁与解锁状态下的参考检测频率，配置须大于 0 且不超过 60 Hz；自动策略会对实际频率进一步限幅，手动分配可另设频率。 |
| `calibration_mode` | `observe_only` 只观察；`pre_takeoff_only` 只做起飞前航向对齐；`in_flight_only` 只融合飞行中的航向；`both` 两者都开。 |
| `init_frames` | 起飞前航向对齐攒够的观测数，至少 1；多一些更稳，但开始对齐更慢。 |
| `init_spread_gate_rad` | 起飞前这批航向相对均值允许的最大偏差，rad；过于分散就不拿来对齐。 |
| `yaw_sigma_rad` | 标签航向观测的标准差，rad；填大表示对这路观测权重更低。 |
| `yaw_gate_rad` | 飞行中标签航向与预测航向允许的最大差值，rad；超出则拒收。 |
| `yaw_max_step_rad` | 单次标签融合允许修正的最大偏航量，rad；用来避免一次观测突然改动过大。 |
| `tags` | 已知位置的标签列表。只测到未知 ID 时，仍可有检测或估距，但不能把它当作场地航向基准。 |
| `tags[].id` | 标签上印的 ID，非负，同码族中不能重复登记。 |
| `tags[].size_m` | 该标签的黑框实测边长，m，应大于 0。省略则用 `default_tag_size_m`。 |
| `tags[].position_m` | 标签黑框中心的世界 ENU 坐标，m。 |
| `tags[].rpy_rad` | 标签坐标到 ENU 的 `[roll, pitch, yaw]`，rad；按 `Rz(yaw) Ry(pitch) Rx(roll)` 组合。面对码面时标签 +X 向右、+Y 向上、+Z 从码面朝外。 |
| `frame_path`、`poll_interval_us`（可选） | 没指定 `vision.frame_path` 时可在这里提供帧源。两处都给轮询间隔时，取较小值。 |
| 相机标定字段（可选） | `width`、`height`、`fx_px`、`fy_px`、`cx_px`、`cy_px`、`distortion`、`camera_to_body_rotation`、`camera_to_body_translation_m` 默认继承相机标定；填在 `apriltag` 内可逐项覆盖。 |

### 视觉调度 `vision_resource`

| 字段（相对 `vision_resource`） | 查什么、怎么填 |
|---|---|
| `preset` | 启动调度档：`balanced` 双路均衡，`armor_priority` 装甲优先，`apriltag_priority` 标签优先，`armor_only` 或 `apriltag_only` 单路运行，`custom` 自定参数。档位只能暂停或恢复已初始化的检测模块。 |
| `auto_flight_policy` | `true` 允许实机根据飞控解锁／上锁自动换档；`false` 保留手动设置。离线和视觉联调不接飞控。 |
| `armor_max_hz`、`apriltag_max_hz`（可选） | 手动覆盖两路的最大处理频率，Hz；0 表示不额外限频，由新帧和处理速度决定。 |
| `armor_enabled`、`apriltag_enabled`（可选） | 在已启用的模块中指定当前是否跑这一路。 |
| `armor_nice`、`apriltag_nice`（可选） | Linux 普通线程的 `nice`，−20～19；数值越小越不让 CPU，调到负值可能需要权限。 |
| `armor_share_pct`（可选） | 调度滑杆 0～100；不指定档位时用它推导开关和频率，不代表 Linux 保证分配对应比例的 CPU。 |

## WSL 构建和测试

在仓库根目录用 PowerShell 7 运行下列命令。构建脚本调用 `Ubuntu-22.04` WSL；主机编译需要 CMake、GCC/G++、Eigen3 和 nlohmann/json。视觉版还用到兄弟目录 `nano-armor-vision`、CVI SDK 头文件和 OpenCV。板端交叉编译读取仓库根目录的 `config/toolchain.json` 来定位 RISC-V musl 工具链。

```powershell
.venv\Scripts\python.exe scripts\build_onboard.py test --no-vision
.venv\Scripts\python.exe scripts\build_onboard.py test
.venv\Scripts\python.exe scripts\build_onboard.py cross
```

- `test --no-vision`：先跑串口、测距、定位和示例配置测试，产物在 `build/onboard-host-novision/`。
- `test`：在 `-Wall -Wextra -Werror` 和 UBSan 下验证带视觉的主机版。脚本构建、安装 `NanoArmorVision`，用 `libmock_cviruntime.so` 代替板端 NPU 运行库；产物在 `build/onboard-host/`。
- `cross`：生成 RISC-V `build/onboard-riscv64/drone-onboard`，视觉版使用玄铁 C906 与配套 RISC-V OpenCV。加 `--no-vision` 则生成 `build/onboard-riscv64-novision/drone-onboard`，静态链接。
- 已构建后可单独重跑：`wsl -d Ubuntu-22.04 --exec ctest --test-dir build/onboard-host --output-on-failure`。

## 上板顺序

以下板端命令假定 `drone-onboard`、`drone-camera` 已放到 `PATH` 中，或者把命令中的程序名替换成板端实际路径。使用项目工具部署时，它们位于 `/tmp/drone-lab/`；手工运行如遇动态库找不到，检查运行库路径和 `LD_LIBRARY_PATH`。

1. **体检配置**：在板端运行 `drone-onboard --config /path/to/onboard.json --check-config`，检查 JSON、地图和视觉参数。
2. **检查单帧**：运行 `drone-onboard --config /path/to/onboard.json --vision-self-test /path/to/frame.ppm`。NPU 需要板端模型和运行库；启用 `apriltag.enabled` 时，同一张图也经标签检测。可重复 `--vision-self-test` 指定多张图。P6 PPM 是不压缩的 RGB 图，文本头之后就是像素字节。
3. **仅联调视觉**：采集端运行 `drone-camera --shm-name /drone_camera_ring`（默认输出平面 RGB888，必要时加 `--packed-rgb` 切回交错格式）；另一个板端终端运行 `drone-onboard --config /path/to/onboard.json --vision-live`。此模式不打开飞控串口；NPU 线程按需直读共享内存彩图，相机线程按需向标签线程供灰度图。热指令须由上位机通过标准输入管道发送，一行一条 JSON；直接在终端键入不会读取。用 `{"cmd":"get_vision_resource"}` 查询，或 `{"cmd":"set_vision_resource","preset":"balanced"}` 切换档位。
4. **运行实机任务**：确认串口和地图配置后，使用 `drone-onboard --config /path/to/onboard.json --stdout-log`。启用视觉时需运行相机采集端。

也可以从 Windows 通过项目工具上传配置和二进制，再查看输出或停止：

```powershell
.venv\Scripts\python.exe scripts\nano_cli.py run --program onboard --deploy --config onboard\config\onboard_example.json
.venv\Scripts\python.exe scripts\nano_cli.py stop --program onboard
```
