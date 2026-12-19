# NPU 装甲视觉接入

把板端 NPU 装甲检测接入 `VisionWorker` 与主 runner，使视觉定位走实际检测链路，而不是独立的压力 runner。

## 构建开关

| 开关 | 默认 | 含义 |
| --- | --- | --- |
| `COMPANION_WITH_CVI_NPU` | `OFF` | 编入 CVI NPU 视觉后端 |
| `NPU_RUNTIME_SDK_INCLUDE_DIR` | `build/npu-handoff/tpumlir/include` | 含 `cviruntime.h` 的目录 |
| `NPU_RUNTIME_BUILD_TESTS` | 跟随 `COMPANION_BUILD_TESTS` | 构建 `mock_cviruntime` 与 NPU 运行时测试 |
| `NPU_ARMOR_DECODE_BUILD_TESTS` | 跟随 `COMPANION_BUILD_TESTS` | 构建解码模块测试 |

`COMPANION_WITH_CVI_NPU=ON` 要求 `CMAKE_SYSTEM_NAME` 为 `Linux` 且 `COMPANION_WITH_OPENCV` 为 `ON`，否则配置失败。开启后引用 `simulation/research/npu_runtime.cmake`，由它提供 `npu_runtime`、`npu_armor_decode` 与 `npu_armor_detector`；链接 `npu_armor_detector` 得到 `companion_npu_vision`，并由 `companion_vision_worker`、`drone_companion_runner` 与 NPU 测试使用。

默认构建（`COMPANION_WITH_CVI_NPU=OFF`）不引用任何 NPU 目标，纯 CPU 定位不需要板端 SDK。`COMPANION_BUILD_TESTS=ON` 而 `NPU_RUNTIME_BUILD_TESTS=OFF` 时，`test_npu_vision` 需要的伪运行库不存在，配置阶段直接报错说明该组合不可用。

## 配置

视觉后端在 `companion.vision` 下选择：

```json
{
  "companion": {
    "vision": {
      "backend": "cvi_npu",
      "npu": {
        "model_path": "/root/models/armor.cvimodel",
        "library_path": "libcviruntime.so",
        "width": 640,
        "height": 480,
        "fx_px": 520.0, "fy_px": 515.0, "cx_px": 319.5, "cy_px": 239.5,
        "distortion": [-0.275, 0.115, 0.0013, -0.0008, -0.021],
        "small_object_points_m": [[-0.075, 0.055, 0.0], [-0.090, -0.055, 0.0],
                                  [0.090, -0.055, 0.0], [0.075, 0.055, 0.0]],
        "large_object_points_m": [[-0.1125, 0.055, 0.0], [-0.135, -0.055, 0.0],
                                  [0.135, -0.055, 0.0], [0.1125, 0.055, 0.0]],
        "object_points_definition": "对象点原点=装甲板中心（四条灯条中心线端点四边形中心）",
        "camera_to_body_rotation": [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
        "camera_to_body_translation_m": [0.052, 0.0, 0.0],
        "position_variance_m2": 0.0025,
        "my_color": 1,
        "score_threshold": 0.5,
        "nms_threshold": 0.2,
        "allowed_class_ids": [1, 3],
        "anchor_class_id": 3
      }
    }
  }
}
```

`backend` 只接受 `cpu`（默认）与 `cvi_npu`。其它取值在启动时报错；配置 `cvi_npu` 而未编入 NPU 后端时同样在启动时报错，不会退回 CPU。

### 必填字段

`model_path`、`width`、`height`、`fx_px`、`fy_px`、`cx_px`、`cy_px`、`distortion`（5 个）、`small_object_points_m`（4 个三维点）、`large_object_points_m`（4 个三维点）、`object_points_definition`、`camera_to_body_rotation`（3×3）、`camera_to_body_translation_m`（3 个）、`position_variance_m2`、`my_color` 必须显式给出，缺字段即配置失败。可选字段为 `library_path`、`score_threshold`、`nms_threshold`、`allowed_class_ids`、`anchor_class_id`。

### 字段语义

`width`/`height` 是过程图像尺寸，必须与送入检测的 PPM 一致；`fx_px`/`fy_px`/`cx_px`/`cy_px` 是同一标定的像素内参；`distortion` 是 Brown-Conrady 5 参数 `(k1,k2,p1,p2,k3)`。这三个数值组、请求里随帧下发的相机参数与 worker 内保存的标定必须完全一致，任一不一致该帧不产生位置。

`small_object_points_m` 与 `large_object_points_m` 是板平面对象点，单位 m，`z` 必须为 0（容差 1e-9 m），顺序为项目点序：左下、左上、右上、右下；对象系 x 向右、y 向下。按检测到的装甲板 `size` 选择：小装甲板用 `small_object_points_m`，大装甲板（类别 1、7）用 `large_object_points_m`。

对象点坐标原点就是 PnP 返回、并被跟踪使用的参考点，必须与目标参考点定义一致。`object_points_definition` 记录该物理点定义，随配置保留；它不参与计算，但改动对象点时必须同步更新。

`camera_to_body_rotation` 与 `camera_to_body_translation_m` 是相机系（右、下、前）到机体系（前、左、上）的显式外参。旋转必须是行列式为 +1 的正交矩阵。相机到世界不再假定相机与机体对齐。

`position_variance_m2` 是位置测量的显式方差，单位 m²，必须为正有限值。世界观测协方差由该值与曝光位姿协方差经雅可比传播得到，不沿用其它来源的默认方差。

`my_color` 必须显式给出：`0` 表示我方红色（丢弃红色装甲板），`1` 表示我方蓝色（丢弃蓝色装甲板），`2` 表示明确保留红蓝双方，仅用于离线回放。缺字段不会自动保留双方目标。底层解码选项自身的离线默认值不参与该判断。

`allowed_class_ids` 为空时不做类别筛选，否则只有该集合内的类别参与 PnP。`anchor_class_id` 用于静态地标关联，见下节。

## 逐帧处理链

1. 解码候选按置信度稳定降序遍历；
2. 按 `allowed_class_ids` 过滤；
3. 按 `size` 选择对象点，并把关键点重排到项目点序；
4. 用显式内参与畸变做四角 PnP，保留最高分的有效解；
5. 有效 PnP 的相机系位置经显式外参换算到机体系，再旋到世界系；
6. 世界位置与协方差写入该帧结果。

候选筛选与 PnP 只使用 NPU 解码输出，不调用 CPU 灯条检测或已知平面回退。无效 PnP 不产生深度：`range_valid` 保持 false。

绿色引导依赖相机与机体对齐的像素假设，NPU 后端不提供该合同。启用 `green_guide` 时该组合在启动阶段被拒绝；worker 收到带引导请求的帧也直接拒绝。

## 装甲模式控制观测

`armor` 模式下主 runner 不再把二维检测直接当控制目标。有效曝光的板参考点世界位置（ENU）在视觉帧到达时缓存，每个控制 tick 用当前估计位姿把它与当前位置之差转到仅偏航的水平机体系：

- 偏航误差 `atan2(左, 前)`；
- 竖向误差 `atan2(世界高度差, 前)`：只取世界高度差，机身横滚/俯仰不进入该变换；
- 前向深度为世界位移在水平机体系下的前向分量。

依据：本机 PX4 `99c40407ffd7ac184e2d7b4b293f36f10fe561ef` 的 `src/modules/mavlink/mavlink_receiver.cpp` 对 `MAV_FRAME_BODY_NED` 速度参考只用航向旋转水平分量、垂向直接传递（L987-1012），主 runner 发送的速度参考也在该帧。因此竖向误差取世界高度差，机身倾斜不得混入。

世界目标落在前向之后（前向分量 `<=0`）、位姿或世界位置非有限、没有有效 PnP、曝光已过期、或新帧的 PnP/世界观测无效时，该观测无效，主 runner 不进入引导模式，也不沿用上一帧的有效目标。二维框只用于日志。

`armor` 模式下只有 `mission.explorer_vehicle` 使用视觉引导。其它机号的实时观测（含 NPU 观测）在进入控制前一律置为无效，因此不会通过 NPU 路径进入引导。

`pnp_body_m` 仍按显式外参给出机体系位置，供静态地标融合使用。

## 静态地标关联

`static_armor_localization` 把视觉观测与一个固定世界 anchor 融合，前提是该帧观测确实对应那个地标。NPU 可能同时检出多个兵种与类别，因此：

- 启用 `static_armor_localization` 时必须显式给出 `anchor_class_id`，否则启动阶段拒绝该组合；不会沿用 CPU 的单目标假设；
- 该帧只有恰好一个 `anchor_class_id` 类别的候选，且被选中的就是它，才认为关联唯一并参与融合；同类多候选时该帧不融合，其它类别不影响该判定；
- 融合使用的测量方差取自 `position_variance_m2`，与其它 NPU 位置测量同一数据源；
- 融合本身沿用 `fuseStaticLandmark` 现有的时效与创新门限，未放宽。

类别唯一性只排除同帧歧义，不等于完成了目标身份识别；跨帧的身份关联仍待建立。

## 日志与计时

主日志每帧记录后端、来源、检测数、选中类别与分数，以及下列耗时（单位 ms；-1 表示本帧没有该步的可用计时）：

| 字段 | 含义 |
| --- | --- |
| `npu_stage_ms[0..3]` | 预处理、前向、输出拷贝、解码 |
| `npu_pnp_ms` | 候选筛选与四角 PnP 解算 |
| `npu_world_ms` | 世界投影与协方差 |
| `compute_ms` | 该帧完整处理耗时，取自同一帧的处理计时 |

`npu_pnp_ms` 与 `npu_world_ms` 在视觉线程内测量。CPU 后端原有的三阶段统计定义不变，NPU 计时字段单独命名。

`visual_pose` 事件的 `measurement` 字段区分 `npu_pnp`、`blue_pnp` 与 `green_rail_plane`。

`visual_gate` 的 `pixel_age_s` 在 NPU 模式下由真实曝光时戳计算；没有可用帧时为 `null`，不用 0 冒充新鲜。曝光过期后二维日志状态同样置为无效。

## 校验与拒绝

启动或配置解析阶段拒绝：路径为空；宽高非正；内参非有限或焦距非正；畸变非有限；对象点非有限、不在 z=0 平面、或非凸非退化；`object_points_definition` 为空；旋转非正交、行列式不为 +1 或残差非有限；平移非有限；`position_variance_m2` 非正或非有限；阈值不在 [0,1]；颜色枚举非法或未给出；类别编号越界；`anchor_class_id` 未列入 `allowed_class_ids`；整数型字段超出 32 位有符号范围。

逐帧拒绝分两类。

前置拒绝，不进入检测，NPU 阶段计时保持 -1：图像内注释的曝光时间戳或帧序号与请求不一致；图像尺寸或请求相机参数与标定不一致；带引导请求。

后置拒绝，检测已执行并保留该帧已返回的计时：解码结果为空；没有通过筛选的有效 PnP（`npu_pnp_ms` 有值，`npu_world_ms` 为 -1）；世界投影或协方差无效（`npu_pnp_ms` 与 `npu_world_ms` 都有值）。

运行库或前向失败会抛出，适配层不返回部分阶段计时，`npu_stage_ms` 因此保持 -1。此时 -1 只表示本帧没有可用的适配层计时，不代表对应阶段没有执行。

## 测试

`test_npu_vision` 覆盖：由 OpenCV `projectPoints` 生成的非对称位姿小/大装甲板四点与非零畸变，经伪运行库张量文件走完整链路，检查位姿复原、显式外参换算、世界位置与协方差、尺寸与颜色、类别筛选、无目标与无有效 PnP、尺寸与标定不符、引导拒绝、库与前向异常、异步最新替换与曝光过期、以及配置校验。控制观测测试调用真实的 `makeControlIntention`，检查非零且方向正确的偏航与距离，以及 PnP 失效或前向深度非正时的拒绝。

fixture 按上游固定点序 LT/LB/RB/RT 字面写入关键点，不通过生产重排常量生成输入，并断言投影几何满足左下/右下在下、左侧在左。

## 限制

- 本阶段只在主机上用伪运行库验证管线，相机与 ToF 未接入，未在板端 NPU 或真实相机上运行，因此上述测试不构成精度或性能结论。
- 四角 PnP 的重投影 RMS 门限只用于拒绝拟合过差的解，不能说明实际测量精度；实际精度取决于标定、检测质量与标定畸变的适用性。
- 类别唯一性不构成目标身份识别，静态地标的身份关联仍需在标定与地图侧建立。
