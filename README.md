# Drone Lab 无人机算法实验台

面向 DM-FC01、LicheeRV Nano 的桌面采集、算法研究和 Gazebo/PX4 多机物理仿真。
双击 **Drone Lab 实验台.lnk** 启动；初次操作从“⑤ 从这里开始”进入。

**阅读源码先看 [项目源码阅读路线](docs/code-reading.html)**：介绍模块关系、数据流、坐标系、滤波变量和阅读顺序。

## 三条运行链路

| 链路 | 用途 | 入口 |
| --- | --- | --- |
| 真机调试 | 机载定位、视觉检测、飞控姿态直连、Nano 配对与无线配网 | app/main.py → app/onboard_panel.py → onboard/main.cpp |
| 离线预研 | 计算负载、时间错配和失效恢复状态机模型 | scripts/run_research.py → research/runner.py |
| 物理仿真 | Gazebo 传感器 → 伴随定位 → PX4 控制 → 多机任务 | simulation/launch_linux.py → simulation/companion/src/runner.cpp |

## 图形界面

- “真机调试”：2D 场地定位、NPU 视觉与 AprilTag 调试、飞控姿态直连与日志回放。
- “多机仿真”：选择场地、机群数量和任务；“飞行数据曲线”显示轨迹、速度、误差及同步回放。
- “设备与配网”：Nano 局域网发现、免密配对与信标部署、无线 Wi-Fi 配置和外设体检。
- “软件工具”：外部程序与目录快捷入口，以及 `drone-beacon` 编译日志。

机载主控 `onboard/` 提供通用多 ToF 接口（支持 `0..N` 颗传感器）；物理仿真使用三颗 ToF 和成品光流速度接口，高度由仿真直接提供。

## 开发入口

1. [源码阅读路线](docs/code-reading.html)：从界面入口读到定位与任务调度。
2. [仿真操作说明](simulation/docs/team-mission.html)：场地、起飞点、四机快速任务和可视化。
3. [传感器接口](simulation/docs/sensor-interfaces.html)：光流与机群配置。
4. simulation/companion/include/companion/types.hpp：数据类型、状态量、单位。
5. simulation/companion/src/estimator.cpp：预测、ToF/光流融合。
6. simulation/companion/src/team_mission.cpp：任务阶段、接触轮次、共同返航。

在 VS Code 打开整个目录，选择“Drone Lab 图形实验台”运行配置。测试位于 tests/、onboard/tests/ 和 simulation/tests/；C++ 构建入口为 onboard/CMakeLists.txt、nano/CMakeLists.txt、simulation/companion/CMakeLists.txt 与 simulation/gazebo/CMakeLists.txt。

第三方源码和许可证位于 vendor/，历史下载来源与 SHA256 记录于 docs/archive/download-results.json。simulation/runtime/ 保存运行配置和日志；生成模型应从生成脚本修改。 .codegraph/ 是本地工具索引，不纳入提交。
