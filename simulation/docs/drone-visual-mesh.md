# 真实机体外观接入

把 SolidWorks 里的 RMUC 整机换成 Gazebo 里的机体视觉。只替换外观，不动物理。

## 已接入的模型

2026-10-06 已用 AgentCAD 导出的 `rmuc无人机_full.step` 完成接入，实测数据：

| 项目 | 数值 |
| --- | --- |
| 整机尺寸 | **128.4 × 138.2 × 89.2 mm** |
| 零件实体 | 159 个（剔除 1 个杂散球体后 158 个） |
| 网格规模 | 100,175 面 / 5.0 MB |
| 缩放 | 自动判定毫米→米，0.001 |
| 机头映射 | 绕 Z 轴 +90°，见下方「机头方向」 |

对比：占位模型的保护圈外径是 104 mm，真实机体 128 × 138 mm，同一量级；场地里的装甲板
灯条间距是 184 mm，机体尺寸与撞击目标的比例合理。

## STEP 里混着杂散实体

`rmuc无人机_full.step` 里有一个**直径约 190 mm 的球体**，体积 1.3e-3 m³，比第二大的零件
大 30 倍。它把包围盒从真实的 128 mm 撑到 215 mm。剔除前后：

```
剔除前  尺寸 215.0 × 242.6 × 207.6 mm   体 159 个
剔除后  尺寸 128.5 × 138.2 ×  89.2 mm   体 158 个
```

先列表找出它，再按稳定下标剔除：

```bash
python scripts/step_to_mesh.py 模型.step --list-solids --measure-only
python scripts/step_to_mesh.py 模型.step --out 模型.stl --drop-oversize-m 0.20
```

`--drop-solid N` 可按 `--list-solids` 给出的下标精确剔除，可重复使用。

## 完整流程

```bash
# 1. 量尺寸并找出杂散实体
python scripts/step_to_mesh.py rmuc无人机_full.step --list-solids --measure-only

# 2. 转成 STL（剔除任一轴超过 200 mm 的大件）
python scripts/step_to_mesh.py rmuc无人机_full.step \
  --out rmuc_drone.stl --drop-oversize-m 0.20 --deflection-m 0.0015

# 3. 接入模型（--visual-mesh-pose 的最后一个数是偏航角）
python simulation/models/generate_sensor_models.py \
  --dynamics micro \
  --output simulation/models/generated_micro \
  --vehicle-count 4 \
  --visual-mesh rmuc_drone.stl \
  --visual-mesh-pose 0 0 0 0 0 1.5707963267948966
```

`step_to_mesh.py` 依赖 OpenCASCADE 的 Python 绑定，wheel 自带内核，不需要系统装 FreeCAD：

```bash
python -m pip install cadquery-ocp
```

## 机头方向

SolidWorks 的坐标系由建模者决定，和机体系 FLU（X 前、Y 左、Z 上）没有约定关系。
生成器会把网格包围盒中心平移到机体原点，但**不会自动转正机头**。

当前接入用的是**绕 Z 轴 +90°**（`--visual-mesh-pose` 最后一个数 1.5707963267948966），
依据是装配里相机模块与相机安装板都聚在 CAD 的 -Y 一侧，+90° 旋转后正好落在机体系 +X。
机体四旋翼近似对称，从正交投影上无法百分之百断定，请在 Gazebo 里看一眼机头是否朝前。

如果朝反了，改成 -90°（`-1.5707963267948966`）重新生成即可。也可以用同一个参数微调
高度或俯仰。

## 接入后发生了什么

生成器会：

1. 量出网格包围盒，自动判定单位（任一轴超过 1 视为毫米）并打印缩放后的尺寸；
2. 把网格装到 `simulation/models/generated_micro/drone_visual.stl`，四机用相对 URI 共用一份；
3. 把 `base_link` 的 `body_visual` 从占位方块换成该网格，位姿自动居中；
4. 在 `sensor_contract.json` 里记下 `visual_mesh` 的来源、缩放、面数。

**碰撞体、质量、惯量、旋翼几何全部不变**——那些决定 PX4 的分配矩阵和飞行特性。保护圈圆柱
仍是碰撞体，所以接触判定和撞机测试结果不受外观影响。

其他可用参数：

| 参数 | 用途 |
| --- | --- |
| `--visual-mesh-scale` | 显式指定缩放，覆盖自动判定 |
| `--visual-mesh-pose X Y Z ROLL PITCH YAW` | 在自动居中基础上追加机体系平移与旋转（m、rad） |
| `--visual-mesh-transparency` | 网格透明度 0..1，用来同时看到内部结构 |

## 验证

```bash
pytest tests/test_visual_mesh.py -q          # 解析、缩放、居中、SDF 接线，10 个用例
python3 simulation/tests/sensor_smoke.py     # 真实 Gazebo 加载一次模型
python3 simulation/launch_linux.py --gui --mission team_contact   # 带 GUI 看外观
```

`tests/test_visual_mesh.py` 覆盖二进制/ASCII STL 与 OBJ、毫米与米两种单位、显式覆盖参数、
不指定网格时保持占位方块、以及重跑时清理上次残留的网格文件。

Gazebo 加载做过正反对照：网格 URI 正确时 `gz sim -s` 零报错，故意写坏 URI 会明确报
`uri [../nope.stl] could not be resolved` + `Failed to load a world`。

## 恢复占位方块

去掉 `--visual-mesh` 重新生成即可；生成器会顺手删掉残留的 `drone_visual.stl`。生成的模型
目录不进版本库（`.gitignore` 里的 `simulation/models/generated*/`）。

## 其它格式

`step_measure.py` 只扫 STEP 文本里的 `CARTESIAN_POINT`，装配体的摆放变换不会展开，量装配
体时 Z 向会出错——它只适合量单个零件（例如 `运算平台拓展板.step` 量出 63.0 × 54.5 × 11.7 mm）。
量装配体请用 `step_to_mesh.py`，它走完整的 CAD 内核。
