# 相机与 PnP 接入条件

日期：2026-10-25。

当前 Nano 未连接相机或 ToF 模组；现有测量是固定图像与仿真量测回放。下面的板端只读观察是这一硬件状态下的现状，与硬件配置分开记录。

## 结论

1. 板端没有 V4L2 视频节点（`/dev/video*` 不存在，`/sys/class/video4linux` 为空），但 CVITEK 厂商视觉栈已加载。两者是不同接口：没有 `/dev/video*` 不能推断 MIPI 相机不存在，也不能推断已有可曝光帧。
2. 上游模型（commit `ccb5dfe09696edeea445ffb8f99adaa7c383ec3a`）定义了 2D 四关键点顺序与尺寸标志；所检查的文件没有给出四点的物理含义、装甲板米制尺寸或 PnP 对象点。
3. 本项目 `RmArmorDetection` 的对象点是灯条中心线端点，需要显式几何参数；上游四点是否与它等价尚未确认。
4. 所检查的配置与路径中没有实机相机内参与畸变标定；现有内参来自仿真配置和上游示例相机文件。
5. `VisionWorker` 主路径仍走 CPU 检测器；NPU 目前只有独立 runner，未接入该路径。

## 板端只读盘点

| 项目 | 实测 |
| --- | --- |
| SSH | 在线，`licheervnano-8455`，`Linux 5.10.4-tag- #14 PREEMPT riscv64` |
| boot_id | `5af58a43-5084-457e-8468-82482594278f`，uptime 2 天 17 小时 |
| 墙钟 | `date` 输出 `Sat Jan 3 17:25:37 UTC 1970`，时区 `Etc/UTC`；板端未同步到当前时间 |
| CPU | 单核 hart 0，`rv64imafdvcsu`；`online`/`possible` 均为 `0` |
| cpufreq | `/sys/devices/system/cpu/cpufreq/policy*` 不存在；governor、current、min、max 全部不可用，无法设置或断言频率状态 |
| thermal | `thermal_zone0` 类型 `soc_thermal_0`，温度 62974（62.97 °C），policy `step_wise`；`cooling_device0` cur 0 / max 2 |
| 内存 | `MemTotal 130868 kB`，`MemAvailable 84116 kB`，`CmaTotal 0 kB` |
| I2C | 适配器 `i2c-0/1/3/4`（无 i2c-2）；`sensor_i2c` 绑定在 `0-003d`、`1-003d`、`3-003d`、`4-003d`；i2c-4 另有触摸 `gt9xx@14`、`hyn_ts@5a` |
| 视频节点 | `/dev/video*`、`/dev/media*`、`/dev/v4l-subdev*` 均不存在；`/sys/class/video4linux` 为空；无 `v4l2-ctl`、`media-ctl` |
| CVI 栈 | 模块 `soph_vi`、`soph_vpss`、`soph_snsr_i2c`、`soph_mipi_rx`、`soph_rgn`、`soph_vo`、`soph_dwa` 已加载；内核线程 `cvitask_isp_pre/bla/err`、`cvitask_vpss_0/1`；`/proc/cvitek/{vi,vi_dbg,isp,vpss}` 存在 |
| 用户态相机进程 | 无；只有上述内核线程 |
| SDK 相机资源 | `/mnt/system/usr/bin` 有 `sample_vio`、`sensor_test`、`test_mmf`（不在 PATH）；`/mnt/system/usr/lib` 有 `libisp.so`、`libisp_algo.so`、`libcvi_ispd2.so`、`libsns_gc4653/sc035gs/os04a10/lt6911/full.so`、`libov_ov2685.so`；配置 `/mnt/data/sensor_cfg.ini` |

`sensor_i2c` 客户端与 MIPI/VI/ISP 模块是板端通用驱动侧的现状，不代表物理传感器已接入，也不代表存在可曝光帧。板端未见 VI/VPSS 头文件，`CVI_VI`、`VPSS_GetChnFrame` 一类厂商接口的确切函数名与签名需以 SDK 头文件核对；它与 V4L2 的 read/mmap 流式取帧不是同一套接口。

## 上游固定 commit 合同

来源：本地浅克隆 `build/downloads/26_NNDeployment_Lib_and_Detection_Models`，`origin` 为 `SZURPVision/26_NNDeployment_Lib_and_Detection_Models`，`HEAD` = `ccb5dfe09696edeea445ffb8f99adaa7c383ec3a`（2026-08-31，`origin/main`）。摘录文件的 Git blob 与 SHA256 见 `results/camera-pnp-20261025/upstream-ccb5dfe/provenance.json`，同 commit 的 `LICENSE` 原文归档在 `results/camera-pnp-20261025/upstream-ccb5dfe/LICENSE`。

当前模型 `Infantry-v8n-20260726` 输出 `1×21×6300`，每候选 21 个通道：

| 项目 | 定义 |
| --- | --- |
| 通道布局 | `0～3` 蓝/红/白/紫颜色得分，`4～12` 9 类装甲板得分，`13～20` 四关键点 |
| 四关键点顺序 | `0 左上、1 左下、2 右下、3 右上`；结构化结果 `points` 同序 |
| 关键点取法 | 第 i 点取 `13+2i`、`13+2i+1` 两个数值作 `(x,y)`；逆变换 `(x-pad_x)/scale`、`(y-pad_y)/scale` |
| 尺寸字段 | `size`：`0` 小装甲板、`1` 大装甲板；由类别决定，`class_id` 1（英雄）与 7（基地）为大 |
| 上游示例相机 | `detector/config/camera.json`：8 mm 镜头，`fx 2319.9`、`fy 2322.7`、`cx 721.4435`、`cy 606.3215`，畸变 `[-0.0859,1.065,-0.0011,-0.0016,0]`；26 赛季图像 1440×1080 |

分支区分：本模型的解码在 `V8_21InfantryPostProcessor::postProcessArmorMat`（`src/core/algorithm/NNdeployment/src/postprocess/network_postprocess.cpp` 288 行起），关键点取 `candidate[13 + point_index*2]`（359～360 行）。同文件 434 行起的 `V8InfantryPostProcessor::postProcessArmorMat` 是另一分支，关键点取 `candidate[13 + point_index*3]`（501～502 行），stride 3，不适用于本 21 通道模型。本项目 `simulation/research/npu_armor_decode.cpp` 在 449～450 行同样按 `13 + point*2` 解码，与 V8_21 分支一致。

所检查的文件没有给出：四点的物理含义（灯条中心线端点、灯条外角还是装甲外框角点）、小/大装甲板的米制尺寸、PnP 对象点及其顺序。README 的 PnP 一致性指标只说明用四关键点加内参与畸变参数解算 yaw、pitch、距离。`detector/config/camera.json` 是上游示例相机，不是本项目相机。

## 本项目现有合同

`simulation/companion/src/rm_auto_aim.cpp` 的 `solvePair` 使用对象点 `{-lower,h,0}, {-w,-h,0}, {w,-h,0}, {lower,h,0}`，其中 `w = strip_center_separation_m/2`、`h = strip_height_m/2`、`lower = bottom_separation_m/2`（`bottom_separation_m > 0` 时，否则等于 `w`）；局部板坐标 x 向右、y 向下。对应像素为 `left.bottom, left.top, right.top, right.bottom`，即 `minAreaRect` 短边中点给出的灯条中心线端点。判定要求 `z > 0` 且四角重投影 RMS 不超过 3.0 px。

`rm_auto_aim.hpp` 给出的参数语义：`strip_center_separation_m` 是两条灯条的真实中心间距，`strip_height_m` 是灯条中心线的真实端点间距。它们与上游四点只有在显式确认物理点等价后才能互换。

| 参数 | 默认值 | 取值来源 |
| --- | --- | --- |
| `strip_center_separation_m` | 0.135 | `CameraConfig` 默认；`runner.cpp` 从 `companion.camera.strip_center_separation_m` 读取（默认 0.135） |
| `strip_height_m` | 0.055 | `VisionRequest` 默认；`runner.cpp` 从 `team_settings.visual_strip_height_m` 读取 |
| `bottom_separation_m` | 0.0 | `runner.cpp` 从 `team_settings.visual_bottom_separation_m` 读取 |
| 仿真注入 | 0.116 / 0.055 / 0.0 | `simulation/maps/rmuc_2027.json` 的 `visual_*` 字段，经 `launch_linux.py` 写入 |

这些是仿真与默认值，不是实测几何。上游顺序到本项目顺序的换算常量 `kArmorToProjectCornerOrder{1,0,3,2}` 存在于 `simulation/research/npu_armor_decode.hpp:268`，并有配套的 `armorPlateCornersInProjectOrder`。

相机到机体系换算出现在两处，形式相同且都未参数化为外参：`simulation/companion/src/vision.cpp:188` 的 `cameraPointProjection`（由 `vision_worker.cpp:59` 调用）和 `simulation/companion/src/runner.cpp:843`。两者都用 `body = {cam_z + camera_forward, -cam_x, -cam_y}`，`camera_forward` 默认 0.052，即相机 x 右、y 下、z 前 映射到机体 x 前、y 左、z 上。

现有回环验证都基于仿真输入：`simulation/tests/test_rm_auto_aim.cpp` 用合成灯条渲染加已知几何检查距离与倾角（距离容差 15%），`simulation/tests/rmuc2027_armor_smoke.cpp` 用仿真帧与地图参数比对期望位置（误差上限 0.05 m）。它们验证本项目对象点，不验证上游四点。

## 最小缺项与显式字段

接入上游四点前需要补齐并按显式配置提供：

| 类别 | 字段 | 说明 |
| --- | --- | --- |
| 物理点合同 | `point_definition` | 取值为灯条中心线端点、灯条外角或装甲外框角点之一，需给出判定依据 |
| 物理点合同 | `point_order_model_to_object` | 模型输出四点顺序到对象点的映射 |
| 物理点合同 | `strip_center_separation_m`、`strip_height_m`、`bottom_separation_m` | 分小/大装甲各一组米制值，需实测或来源明确 |
| 物理点合同 | `size_class_map` | 尺寸标志到对象点组的映射（上游为大 = class_id 1、7） |
| 相机标定 | `fx_px`、`fy_px`、`cx_px`、`cy_px`、图像宽高 | 实机标定值 |
| 相机标定 | 畸变模型与系数 | 需说明图像是否已去畸变，去畸变由哪一级完成 |
| 外参 | 相机到机体的旋转与平移 | 替换现有硬编码换算，含 `camera_forward` 的定义 |
| 时序 | 曝光时间、帧序号、图像时间戳及各自时钟域 | 板端墙钟停在 1970，不能假定与比赛时间或 IMU 同步；需声明时钟域及与 IMU/估计器时间戳的对齐方式，并与现有 `VisionRequest.stamp/sequence` 对齐 |

必须拒绝的条件：四点物理定义未确认；尺寸或间距使用未标定的默认值或仿真值；图像与内参、去畸变状态不匹配；重投影误差超过 3.0 px 或解不在相机前方。任一条不满足时不得把上游四点直接送入现有 PnP。
