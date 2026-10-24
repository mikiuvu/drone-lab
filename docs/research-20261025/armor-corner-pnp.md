# 四角 PnP 入口使用合同

日期：2026-10-25。

`companion::solveRmArmorCorners` 由四个原图像素点与对应平面对象点求 IPPE PnP，返回对象坐标系原点在相机坐标下的位置与四角重投影 RMS。本文件描述接口、参数、拒绝条件与合成验证；实机标定、物理点定义与传感器测量仍未具备，条件见 `docs/research-20261025/camera-pnp-readiness.md`。

## 接口

```cpp
struct RmCornerPnpConfig {
  CameraConfig camera;  // 只用 fx_px/fy_px/cx_px/cy_px
  std::array<Eigen::Vector3d, 4> object_points_m{      // 板平面对象点，m，z=0
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};  // 默认全零几何，一律拒绝
  std::array<double, 5> distortion{0.0, 0.0, 0.0, 0.0, 0.0};  // Brown-Conrady (k1,k2,p1,p2,k3)
};

RmArmorDetection solveRmArmorCorners(const std::array<Eigen::Vector2d, 4>& pixels_px,
                                     const RmCornerPnpConfig& config);
```

`pixels_px[i]` 与 `config.object_points_m[i]` 描述同一物理点，逐点对应。接口不识别点的物理含义，也不重排顺序。返回 `RmArmorDetection`：`position_camera_m` 是对象坐标系原点在相机坐标（右、下、前）的位置 m，`reprojection_error_px` 是四角重投影 RMS px，`corners` 按输入像素顺序原样回填；需要板中心位置的调用方须以板中心为对象坐标系原点。`CameraConfig::width`、`height`、`strip_center_separation_m` 不参与计算。

## 参数

| 参数 | 要求 |
| --- | --- |
| 内参 | fx_px、fy_px、cx_px、cy_px 有限，fx_px、fy_px 为正 |
| distortion | 5 个系数 (k1,k2,p1,p2,k3) 全部有限；全零表示无畸变 |
| object_points_m | 单位 m，z 必须为 0（允许 \|z\| ≤ 1e-9 m 的数值误差）；必须构成凸、非退化、非共线四边形；不提供 135 mm、225 mm 等默认尺寸 |
| pixels_px | 原图像素，必须构成凸、非退化、非自交四边形 |

图像状态由调用方声明：未去畸变原图配该图标定内参与真实畸变，已去畸变图配去畸变后的新内参与全零畸变。接口不推断图像状态；两者不匹配时解算位置会偏移。

## 拒绝条件

任一条件不满足时返回 `valid=false` 且不抛出异常：内参或畸变非有限、焦距非正、像素或对象点非有限、对象点偏离 z=0 平面、对象点或像素退化、共线、自交，IPPE 无全部对象点正深度解，最小重投影 RMS 超过 3.0 px。OpenCV 断言在入口内收敛为无效结果。

## 点序换算

模型四点顺序（左上、左下、右下、右上）到项目顺序（左下、左上、右上、右下）的换算沿用 `simulation/research/npu_armor_decode.hpp:268` 的 `kArmorToProjectCornerOrder{1,0,3,2}` 与 `armorPlateCornersInProjectOrder`。调用方把重排后的像素与同样重排后的对象点一并传入；接口不再重排，也不会按点序推断物理含义。

## 与 detectRmArmor 的关系

`detectRmArmor` 的 IPPE 解算与 `solveRmArmorCorners` 共用同一内核（IPPE 双解、全部对象点正深度、最小重投影 RMS、3.0 px 上限）。它的对象点按 `strip_center_separation_m`、`strip_height_m`、`bottom_separation_m` 在板中心为原点时构造，畸变为零，像素为灯条中心线端点，顺序为左下、左上、右上、右下。

数值对照：把提交 `4e92273be70c16765db3200c79fb7385bb6f1c2b` 的 `simulation/companion/src/rm_auto_aim.cpp` 提取为 `legacy_companion` 命名空间副本，与当前实现同进程比较同一合成灯条输入（距离 0.4、0.6、1.0、2.0 m，倾角 0、25、62.5°，偏航 -10、0、10°，另加一组梯形灯条），共 37 例，`valid`、`position_camera_m`、`reprojection_error_px`、`corners` 逐项数值完全一致。样例：

| 用例 | 位置 m（旧 = 新） | RMS px（旧 = 新） |
| --- | --- | --- |
| 1.0 m，25°，10° | -8.9868473740714573e-05, -0.00012128546494600057, 1.0022732337137352 | 0.13784928276826058 |
| 梯形灯条 | -6.1762265927856378e-05, -0.00050299613472843752, 0.7969134033857167 | 0.071083180077115171 |

## 合成验证

`simulation/tests/test_armor_corner_pnp.cpp`（CTest `armor_corner_pnp`）以 OpenCV `projectPoints` 由明确合成的平面标定几何生成像素，覆盖：

| 用例 | 结果 |
| --- | --- |
| 非对称位姿复原（无畸变） | 位置 0.031, -0.024, 0.76 m，RMS 2.84e-14 px |
| 非零畸变复原 | 位置误差 5.9e-12 m，RMS 4.92e-10 px |
| 同一畸变像素配零畸变 | 位置误差 0.005 m，说明内参与畸变必须与图像匹配 |
| 对象原点平移 | 位置按 -R·offset 变化，与 -R·offset 一致到 1e-6 m |
| 同一像素配两倍物理尺寸对象点 | 平移相应加倍，RMS < 1e-6 px |
| 模型点序重排 | 重排后位置复原；未重排配对应错位被拒绝 |
| 拒绝条件 | 缺几何、零焦距、NaN/Inf 内参、NaN 畸变、NaN 像素、NaN 对象点、共线对象点、非平面对象点、超出平面容差、重合对象点、自交像素、重复像素全部 `valid=false` 且无有限残留；位移像素无可用解 |

这些几何是合成的标定数据，不是模型输出，也不是实机相机或传感器测量。

## 接入前仍需补齐

按 `docs/research-20261025/camera-pnp-readiness.md`：四点物理定义（灯条中心线端点、灯条外角或装甲外框角点）、小/大装甲板米制尺寸与尺寸标志映射、实机内参与畸变标定、去畸变所在级、相机到机体的外参、以及与 IMU/估计器对齐的时间戳与时钟域。
