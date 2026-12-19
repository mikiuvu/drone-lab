# LicheeRV Nano 装甲板视觉分支 (`nano-vision`)

本分支仅保留 **LicheeRV Nano（SG2002 / CV181x）开发板程序与装甲板 NPU 视觉处理**所需的全部源码、构建脚本与标定资料（不含桌面图形界面、Gazebo 仿真与历史预研数据）。

## 目录结构

| 路径 | 作用 |
| --- | --- |
| `third_party/nano-armor-vision/` | 独立 C++17 NPU 视觉库子模块（CVI 运行时封装、letterbox 预处理、RVV0.7 加速、v8-21 解码、IPPE 四角 PnP、异步 ROI 跟踪与通用 ONNX 转换脚本 `scripts/convert_armor_model.py`） |
| `onboard/` | 机载主控（`drone-onboard`）与 GC4653 相机采集守护进程（`camera/cvi_camera_daemon.c`），详细参数见 [onboard/README.md](onboard/README.md) |
| `nano/` | Nano 局域网自动发现信标（`drone-beacon`） |
| `scripts/` | 构建与板端部署工具：`build_onboard.py`、`build_nano.py`、`nano_cli.py`、`prepare_toolchain.py` |
| `app/` | 无界面 SSH / 局域网发现 / Wi-Fi 配置底层模块（供 `scripts/nano_cli.py` 调用） |
| `docs/calibration/` | 可打印 9×6 棋盘格与 AprilTag 标定板 PDF |
| `models/reference/` | 参考模型说明与 SHA-256 指纹（权重二进制不进 Git） |
| `vendor/mavlink/` | 飞控通信所需的最小 MAVLink C 头文件 |

---

## 1. 拉取代码（含视觉库子模块）

```bash
git clone --single-branch -b nano-vision --recursive https://github.com/mikiuvu/drone-lab.git
cd drone-lab
```

如果克隆时漏加 `--recursive`，补拉子模块：

```bash
git submodule update --init --recursive
```

---

## 2. 环境准备（Windows + WSL2 `Ubuntu-22.04`）

1. **Windows 侧 Python（用于 `nano_cli.py` 与构建调度）**：
   ```powershell
   python -m venv .venv
   .venv\Scripts\python.exe -m pip install -r requirements.txt
   ```
2. **WSL2 `Ubuntu-22.04` 侧基础编译依赖**：
   ```bash
   sudo apt update
   sudo apt install -y cmake ninja-build build-essential libeigen3-dev libopencv-dev nlohmann-json3-dev python3-venv
   ```
3. **WSL2 侧模型转换环境（TPU-MLIR）**：
   ```bash
   python3 -m venv ~/tpumlir-venv
   ~/tpumlir-venv/bin/pip install tpu-mlir==1.30.2 onnx opencv-python-headless
   ```
4. **交叉编译离线依赖（向队内获取压缩包解压到对应位置）**：
   - RISC-V 工具链放到 `tools/host-tools/gcc/riscv64-linux-musl-x86_64` 后运行 `.venv\Scripts\python.exe scripts\prepare_toolchain.py`（自动生成 `config/toolchain.json`）；
   - 预编译板端依赖放到 `build/nano-opencv/` 与 `build/cvi-mmf-sdk/`；
   - 参考 `.cvimodel` 放到 `models/reference/`。

---

## 3. 宿主测试与板端交叉编译

```powershell
# 1) Python CLI 单元测试
.venv\Scripts\python.exe -m pytest -q

# 2) WSL 宿主编译 + 单元测试（含 NanoArmorVision mock NPU 与 UBSan）
.venv\Scripts\python.exe scripts\build_onboard.py test

# 3) RISC-V 交叉编译（生成 build/onboard-riscv64/drone-onboard 与 drone-camera）
.venv\Scripts\python.exe scripts\build_onboard.py cross
```

---

## 4. 转换你们自己的装甲板 ONNX 模型（WSL 中执行）

使用 `third_party/nano-armor-vision/scripts/convert_armor_model.py`（详见 `--help`）：

```bash
# 第一步：先转 native BF16 基线对齐精度（自动识别 ONNX 尺寸）
~/tpumlir-venv/bin/python third_party/nano-armor-vision/scripts/convert_armor_model.py \
  --onnx-path /path/to/your_armor.onnx \
  --variant bf16in \
  --tpu-mlir-bin ~/tpumlir-venv/bin \
  --work-dir work/your-armor-bf16

# 第二步：导出 MLIR 算子名清单，编写自己的混合精度 qtable.txt
~/tpumlir-venv/bin/python third_party/nano-armor-vision/scripts/convert_armor_model.py \
  --onnx-path /path/to/your_armor.onnx \
  --stop-after transform \
  --tpu-mlir-bin ~/tpumlir-venv/bin \
  --work-dir work/your-armor-ops

# 第三步：用实拍图目录（或视频）一键自动校准并转混合精度 INT8
~/tpumlir-venv/bin/python third_party/nano-armor-vision/scripts/convert_armor_model.py \
  --onnx-path /path/to/your_armor.onnx \
  --variant int8 \
  --calibration-images /path/to/real_camera_frames \
  --calibration-count 64 \
  --qtable /path/to/your_qtable.txt \
  --strategy 1 \
  --tpu-mlir-bin ~/tpumlir-venv/bin \
  --work-dir work/your-armor-int8
```

> 默认解码器遵循 **v8-21 契约**（输入 `1×3×H×W` RGB `/255`、letterbox 填充 `124`；输出 `1×21×N`：4 颜色 + 9 类别 + 4 角点）。若自研模型改动了输出结构，转换时加 `--allow-custom-output` 并同步修改 `third_party/nano-armor-vision/src/armor_decode.cpp`。

---

## 5. 开发板配对、部署与纯视觉联调

```powershell
# 扫描 USB / 局域网在线 Nano 并自动写入连接配置
.venv\Scripts\python.exe scripts\nano_cli.py discover --use

# 首次免密配对并检查外设
.venv\Scripts\python.exe scripts\nano_cli.py pair
.venv\Scripts\python.exe scripts\nano_cli.py inspect

# 部署编好的程序并运行单帧 / 实时视觉自检
.venv\Scripts\python.exe scripts\nano_cli.py deploy --program onboard
.venv\Scripts\python.exe scripts\nano_cli.py vision-test --model /root/models/your_model.cvimodel
```

板端离线单帧测试、相机共享内存直读联调与配置字段说明请直接查阅 [onboard/README.md](onboard/README.md)。
