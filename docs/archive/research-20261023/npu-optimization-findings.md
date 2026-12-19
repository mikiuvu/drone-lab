# 无人机装甲检测 NPU 输入路径优化

## 结论

把 cvimodel 的输入张量改为 native bf16（`model_deploy --quant_input` 去掉图首 f32→bf16 cast），
并让调用方按固定舍入契约把 letterbox 结果直接写进该张量，模型权重、输入分辨率 640×480 与 BF16
计算路径保持不变。同批次同输入下，整链由 152.168 ms / 6.572 Hz 变为 126.628 ms / 7.897 Hz，
进程 CPU 占单核由 25.618% 降至 11.892%，进程峰值 RSS 由 8384 KiB 降至 4748 KiB；6 个验证帧的
板端输出张量与基线逐位相同，检测结果逐项一致。

| 项 | 基线 BF16（f32 输入、staged 写出） | 候选 native BF16（bf16 输入、direct 写出） | 差 |
| --- | ---: | ---: | ---: |
| 预处理 平均 ms | 36.594 | 12.698 | −23.896 |
| TPU 前向 平均 ms | 113.451 | 111.813 | −1.638 |
| 解码 平均 ms | 1.574 | 1.572 | −0.002 |
| 输出拷贝 平均 ms | 0.539 | 0.535 | −0.004 |
| 阶段和 平均 ms | 152.158 | 126.619 | −25.539 |
| 整链 平均帧 ms | 152.168 | 126.628 | −25.540 |
| 整链 Hz | 6.572 | 7.897 | +1.325（+20.2%） |
| 进程 CPU 占单核 | 25.618% | 11.892% | −13.726 个百分点 |
| 进程峰值 RSS KiB | 8384 | 4748 | −3636 |
| 输入张量 | f32 921600 元素 / 3,686,400 B | bf16 921600 元素 / 1,843,200 B | −1,843,200 B |

同批次同一 runner 的对照：f32 输入改 direct 写出（只去掉 3.6 MB 拷贝、保留模型内 cast）为
148.748 ms / 6.723 Hz，比基线快 2.2%，即拷贝消除本身有效但只占小部分；候选相对基线快
25.540 ms，主要减少在预处理（23.896 ms，不再产生 float 中间结果、写入字节减半），
1.638 ms 来自前向（图首 cast 移除）。

## 输入舍入契约

基线模型内部把 f32 输入转 bf16 的实际行为是**截断**（取 f32 高 16 位），不是四舍五入，也不是
final.mlir 里 `tpu.Cast` 属性写的 `HalfAwayFromZero`。判据是主机 cmodel 同输入配对：
同一帧 f32 输入下，基线模型输出与「候选模型接收按截断规则生成的 bf16」输出逐位相同；
按 round-to-nearest-even 生成则不同（6 帧上每帧 4.3 万–4.5 万个元素不同，关键点最大差 5–11 px，
由同一验证脚本的 `--negative-control` 复现）。该规则与官方转换工具的参考实现一致
（`tpu_mlir/python/utils/lowering.py` 的 `fp32_to_bf16` 取高 2 字节）。

预处理只产生 u8 归一化值（等比直通、双线性缩放与 124 填充都先得到 u8，再经 `From(uint8_t)`），
取值只有 0..255 共 256 种，因此用 256 项 u8→bf16 表即可精确覆盖整个输入域：逐像素只有一次
表查表，没有浮点归一化运算。双线性缩放仍在预处理内按 u8 域完成，转换表本身在首次调用时按公式
构建一次。
表中第 k 项等于 `float(k) / 255.0f` 的高 16 位。

## 实现

转换：`scripts/convert_npu_armor.py --variants bf16in` 在独立子目录 `quantinput/` 构建，避免与
bf16 的中间文件、layer group 缓存互相影响；默认 `bf16` 产物与命令不变。

调用侧：`simulation/research/npu_armor_decode` 新增 `writeArmorInputRgbBf16` /
`writeArmorInputRgbBf16To`（直写调用方缓冲）与 `armorBf16InputLut`，与既有 u8/float 版本共用同一
letterbox 模板，等比直通、居中 padding、双线性缩放与奇数 padding 分支语义完全一致。转换表指针在
每次预处理开始时取一次，元素循环内只有表加载。

runner：`--input-write auto|staged|direct`（`auto` 为 f32 张量 staged、bf16 张量 direct）。写张量
前校验 dtype、shape `1,3,480,640`、元素数 921600 与字节数（f32 3686400、bf16 1843200），不满足即
拒绝运行。`--input-f32` 原始张量路径按同一截断规则转换。原先 runner 内的 round-to-nearest-even
转换函数已删除，避免在 native bf16 候选上误用。

计时口径：离线固定帧回放、单进程常驻、200 次循环与 10 次预热；输出张量拷贝单独计时（`output_copy`），
报告给出 `stage_sum_mean_ms`（预处理+前向+解码+输出拷贝）与 `other_overhead_ms`
（整链平均帧 − 阶段和）；两条路径的 other_overhead 均约 0.01 ms，闭合成立。

## 主机验证

用 tpu-mlir 自带的 x86 `libcviruntime.so`（`pyruntime_cvi`，与 `model_runner` 运行 cvimodel 同一路径）
加载两个模型：基线输入张量 `images` 为 f32 / 921600 元素 / 3,686,400 B，候选为 bf16 / 921600 元素 /
1,843,200 B，两者输出都是 `graph_output_cast_0_Concat_f32` / 132300 元素。

判定用 float32 位模式（含负零）而非仅数值相等：6 个验证帧每帧 132300 个元素全部逐位相同
（`bit_different=0`，全部有限）；另有 480×640×3、含 0..255 全部取值的合成帧同样逐位相同，
覆盖输入域的每个可能取值。每帧输入 RGB 的 SHA256 与 ONNX 参考对比同时记录在
`docs/research-20261023/results/npu-optimization-20261024/host/bf16-input-verification.json`。
候选与基线的 `baseline_vs_onnx` 分组指标完全相同，检测数与类别 argmax 一致。

## 板端测量

同一 runner、同一批次（`logs/research-20261023/npu-optimization/20261024-160555/auto-both`）
顺序测量基线与候选，上传文件全部经远端 SHA256 校验；窗口前后采样温度 61.6 → 65.1 °C（基线）
与 65.1 → 66.8 °C（候选），窗口前后 loadavg 1 分钟均值 3.09–3.18，ION carveout 高水位恒为
16,650,240 B。

阶段尾延迟（候选 / 基线，ms）：预处理 p99 12.957 / 37.472、max 13.221 / 42.611；前向 p99
111.952 / 113.567、max 112.118 / 113.623；输出拷贝 p99 0.593 / 0.605。

固定帧回放第 842 帧检测结果在两侧完全一致：`class 3 / 颜色 0 / 0.9648`、`class 4 / 颜色 0 / 0.9531`、
`class 1 / 颜色 0 / 0.9219`，四角原图像素坐标逐项相同。6 个验证帧检测数为 3、3、2、3、3、3，
两侧输出张量 SHA256 与位模式完全一致。

## 汇编证据

转换表原先由 `armorBf16InputLut()` 的 function-local static 提供，预处理每个分量都经该访问，
其线程安全 guard 检查位于元素循环内：旧 runner 的 `writeLetterboxRgbTo<Bf16Traits>` 展开体内有
8 处 `__cxa_guard_acquire` 调用点（静态初始化完成后实际只执行 guard 读取与分支，不进入慢路径）。
改为每次预处理取一次表指针后，板端 RISC-V 汇编中表基址一次载入寄存器（`19078: addi s10,gp,-1264`），
guard 检查在循环外执行一次（`1907c: lbu a5,0(s10)`、`19092: beqz a5,19272`），元素循环内只剩
`lhu` 表加载，慢路径仍在函数末尾且至多执行一次。

该改动在板端的直接效果：同一候选模型下，预处理平均由 18.147 ms 降至 12.698 ms。两批 binary
分别为 `f69affac…`（日志 `20261024-155626`）与 `b747afac…`（日志 `20261024-160555`），两批 6 帧
输出均与各自基线逐位相同。

## 局限

- 未达到 15 Hz：本批串行配置下前向本身 111.813 ms（对应约 8.9 Hz）由 TPU 侧主导，本次只优化输入路径；该数字只描述本批配置。
- 未验证检测标签级精度：输出张量位级一致只说明本候选与基线等价，不说明相对真值的精度。
- 结论限于该装甲模型、640×480 输入与单进程离线回放；未覆盖相机链路、多帧序列与飞控闭环。
- 主机 x86 `libcviruntime.so` 与板端为不同构建，输入 bf16 的板端行为以本页板端测量为准。
- PnP 未接入：模型训练物理点定义与既有接口的对应关系尚未核实，本批全部帧的 PnP 阶段均未运行。
- INT8 与混合精度路径未在本次复测；其失效结论见 `npu-findings.md`。

## 复现入口

| 用途 | 命令 |
| --- | --- |
| 转换候选模型 | `python scripts/convert_npu_armor.py --variants bf16in --work-dir build/npu-handoff/tpumlir-opt-20261024` |
| 交叉编译 runner | `python scripts/build_npu_runner.py` |
| 主机配对验证 | `wsl -d Ubuntu-22.04 --exec /home/devcontainers/tpumlir-venv/bin/python "/mnt/d/Robomaster code/drone/scripts/verify_npu_bf16_input.py" --baseline-model <bf16.cvimodel> --candidate-model <BF16_quantinput.cvimodel> --validation-dir <validation> --output <json>`（参数接受 Windows 盘符路径；加 `--negative-control` 复现舍入对照） |
| 板端配对测量 | `python scripts/run_npu_forward.py --models bf16=<bf16.cvimodel>,bf16in=<BF16_quantinput.cvimodel> --input-write auto --output logs/research-20261023/npu-optimization/<stamp>/auto-both` |
| 汇总固定证据 | `python scripts/summarize_npu_optimization.py --board-run <批次目录> --host-verification <主机验证 json> --conversion-report <转换报告> --control f32-direct=<控制组目录> --output docs/research-20261023/npu-optimization-evidence.json` |

## 证据与产物

| 内容 | 路径 |
| --- | --- |
| 集成用固定证据（本页数值来源，由脚本读原始 JSON 生成） | `docs/research-20261023/npu-optimization-evidence.json` |
| 主机 cmodel 配对验证 | `docs/research-20261023/results/npu-optimization-20261024/host/bf16-input-verification.json` |
| 板端原始计时、输出张量、设备与远端哈希记录 | `logs/research-20261023/npu-optimization/20261024-160555/` |
| 候选 cvimodel 与转换报告 | `build/npu-handoff/tpumlir-opt-20261024/quantinput/`、`build/npu-handoff/tpumlir-opt-20261024/conversion-report.json` |
| 板端 runner（riscv64 musl，84600 B） | `build/npu-handoff/tpumlir/npu_forward_runner`，SHA256 `b747afacf61e44322db31ecedd6b3eeae0b1d6556096acbe39b1248141480cdd` |
| 候选 cvimodel（7,664,408 B） | SHA256 `dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88` |
| 基线 cvimodel（7,675,896 B） | SHA256 `75ad536cfd395481061023f900dc902e57f19f019901c221cdaca4bc8ae46e1a` |
