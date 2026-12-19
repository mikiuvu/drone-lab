# CV181X 独立 BF16 预处理与 Candidate C 串接评估

## 结论

8 组输入数值一致，但串接耗时增加 30.614%，候选未采用。

候选 BF16 prefix 为 `1f501e8ecc03b1b4f88d6f1372438ed69235b8c8aa17227b09355aac0d630e8c`，
原 Candidate C detector 为
`60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a`。
在 RGB 写入开始到同一个 C model forward 返回的相同范围内，A 为
`35.430133 ms`，B 为 `46.276800 ms`；B 增加 `10.846667 ms`，相对回退
`30.614%`。两组的三个单跑范围完全分离。

## 数值合同

prefix 模型由原四步 BF16 归一化链生成：

```text
uint8 -> BF16 -> mask/ReLU -> add -> depthwise 1x1 scale 2^-8
```

正式接口为：

| 边界 | dtype / shape | 量化 |
| --- | --- | --- |
| prefix 输入 | `images_raw`，uint8，`1x3x480x640` | qscale 1，qzero 0，RGB_PLANAR |
| prefix 输出 | `scaled_input_Conv`，BF16，`1x3x480x640` | qscale 1，qzero 0 |
| detector 输入 | `images`，BF16，`1x3x480x640` | qscale 1，qzero 0 |
| detector 输出 | FP32，每 case 132300 个元素 | qscale 1，qzero 0 |

使用 `--quant_output` 与 `--quant_output_bf16` 后，tensor map 的 prefix 输出直接为
BF16，不再经过中间的 FP32 shared buffer 和再次 BF16 cast。模型信息见
[`model-info.txt`](results/two-model-preprocess/model-info.txt)。

数值门使用 7 张固定 PPM 和 1 个三通道异色全 256 合成输入。真实帧从 PPM 解码为
RGB HWC，再按 `reshape(480,640,3).transpose(2,0,1)` 转为 NCHW；PPM、HWC 和 NCHW
的 SHA-256 分别绑定。

板端实际调用生产 `writeArmorInputRgbBf16To`，并以它的 `uint16` 输出作为参照：

- 生产 writer 对 CPU 截断 BF16：8 case 合计 0 个差异，每 case 921600 个元素。
- prefix 输出对生产 writer：0 个 BF16 位差。
- prefix 到 detector 的交接：0 个 BF16 位差。
- A/B 的 C 输出：8 case 合计 0 个 uint32 差异，每 case 132300 个元素。
- 非有限值：0。

`frame_000006` 的代表性指纹如下：

| 对象 | 字节 | SHA-256 |
| --- | ---: | --- |
| 生产 writer BF16 uint16 | 1843200 | `950fa50ed78e21a45fb0a50312bd3a7d1bade528bef752372b478057e694d190` |
| 生产 writer 扩展 FP32 | 3686400 | `ae921de28b121c02fcb2213ebe2e4bea9b670b2cad29ae073bc936e7b896ce18` |
| C A 输出 | 529200 | `fa4aa92fb59ba766eac012286f330f7ca873eedbfda3dcfe7c06bcfd6a85e420` |
| C B 输出 | 529200 | `fa4aa92fb59ba766eac012286f330f7ca873eedbfda3dcfe7c06bcfd6a85e420` |

全部 8 case 和 7 类中间/最终 raw 的尺寸与 SHA-256 见
[`key-raw-fingerprints.json`](results/two-model-preprocess/key-raw-fingerprints.json)，
完整板端门回执见
[`numeric-gate-final.json`](results/two-model-preprocess/numeric-gate-final.json)。
该结果说明指定输入链和同一 C model 的位级一致，不代表检测精度、位姿精度或全片
绝对精度通过。

## 串接阶段耗时

微基准按 `A B B A A B` 顺序执行，每跑 10 次 warmup、100 次测量。六次运行分别
启动独立进程；每个进程均注册一份 prefix 和两份相同的 C 检测模型，A/B 使用各自的
C 实例。A 为生产 CPU RGB→BF16 写入后调用 C forward；B 为 CPU RGB→uint8 写入、
prefix forward、memmove 交接，再调用该 case 的 C forward。

| case | run 1 | run 2 | run 3 | 均值 |
| --- | ---: | ---: | ---: | ---: |
| A total (ms) | 35.4370 | 35.4264 | 35.4270 | 35.430133 |
| B total (ms) | 46.2820 | 46.2782 | 46.2702 | 46.276800 |

B 的分项均值为：

| 阶段 | 均值 (ms) |
| --- | ---: |
| uint8 输入写入 | 6.871027 |
| prefix forward | 5.074200 |
| memmove 交接 | 1.202577 |
| C forward | 33.115833 |

即使把 uint8 写入和 memmove 交接降为 0，prefix 与 C forward 合计仍为
`38.190033 ms`，比 A 的 `35.430133 ms` 慢 `2.759900 ms`，因此不继续研究这条
CPU 拷贝路径。六次进程真实 exit 均为 0，原始结果见
[`microbench-summary.json`](results/two-model-preprocess/microbench-summary.json)
和 [`exit-statuses.json`](results/two-model-preprocess/exit-statuses.json)。

该计时从 RGB 输入写入开始，到相同的 C forward 返回为止，包含 CPU 写入和交接
拷贝，不包含 PPM 载入、输出 checksum、decode、PnP 或模型加载。结果表示串接阶段
耗时，不能作为端到端视觉 FPS。作为完整管线参照，既有
[26.316516 FPS](../../research-20261102/npu-aim/compiler-scheduling-followup.md)
来自相机 30 Hz、ToF 每路 15 Hz、`frames_preload=1`、`pipeline_slots=1` 的完整
20 秒回放，与本次微基准不可直接换算。

六次运行的 aggregate output checksum 均为 `4553780080197114`。原始 JSON 键名为
`aggregate_output_fnv1a64`；其 offset 常量不是标准 64-bit FNV offset basis，
因此正文只把它称为 aggregate output checksum，不把它作为标准 FNV-1a 结果。

## 编译与运行环境

板端原型在 line 2 include `npu_armor_decode.hpp`，真实编译命令同时把
`two_model_preprocess.cpp` 与
`simulation/research/npu_armor_decode.cpp` SHA-256
`bef4b9b233ed12c41c8996edcd0f71cfb242339e7f2a040c15e78282c211f6b0`
作为两个 translation unit 直接编译，不产生 `.o` 或 `.a` 中间文件。编译器参数为：

```text
-std=c++17
-O3
-mcpu=c906fdv
-DNPU_ARMOR_DECODE_C906_RVV07
```

编译器为 Xuantie GCC 10.2.0，完整 argv、文件 SHA-256 和 ELF 证据见
[`compile-receipt.json`](results/two-model-preprocess/compile-receipt.json)。
binary SHA-256 为
`60860ad7b11af0884ebfd2c126d30b5cbec6b5850d3eda5782b56744722c6254`。
ELF 属性包含 `v0p7_zvamo0p7_zvlsseg0p7`；生产 writer 反汇编包含
`vlseg3e.v`、三次 widen、三次 shift、三次 LUT gather、三次 store 和六条
`vsetvli`。因此参照不是 scalar BF16 实现。

已有生产预处理基准使用相同源文件、`-O3 -mcpu=c906fdv` 和 RVV 0.7 宏；
该基准额外使用 `-DNDEBUG` 和 `-Wpedantic`。当前源文件没有 `assert` 调用，
这些差异不构成标量/RVV 代码生成差异。

板端 runtime SHA-256 为
`805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f`。
known_hosts 为原文件 SHA-256
`7635cc51f0a6c2ac51a13b875d47369179587d008ea7c931b5f5847dd8b18ea1`，
远端 ed25519 指纹与可信本地记录一致。

## 复现材料

- [评估汇总](results/two-model-preprocess/evaluation-summary.json)
- [prefix 与 C 的离线 8 case](results/two-model-preprocess/prefix-quant-output-c-offline-8case.json)
- [BF16 数值锚](results/two-model-preprocess/numeric-anchor-audit.json)
- [板端数值门](results/two-model-preprocess/numeric-gate-final.json)
- [串接微基准](results/two-model-preprocess/microbench-summary.json)
- [key raw 指纹](results/two-model-preprocess/key-raw-fingerprints.json)
- [编译与 RVV 回执](results/two-model-preprocess/compile-receipt.json)
- [direct BF16 prefix 部署回执](results/two-model-preprocess/model-deploy-quant-output-receipt.json)
- [生产 writer 反汇编](results/two-model-preprocess/prototype-writer-disassembly.txt)
- [原始构建记录](results/two-model-preprocess/build-commands-original.json)
- [更正后的 ONNX 命令](results/two-model-preprocess/build-commands-corrected.json)
- [ONNX 生成脚本](results/two-model-preprocess/make_prep_only_dwconv_onnx.py)
- [比较脚本](results/two-model-preprocess/compare_two_model_prefix.py)
- [direct BF16 variant 比较脚本](results/two-model-preprocess/compare_two_model_prefix_quant_output.py)
- [板端执行脚本](results/two-model-preprocess/run_board_gate_and_bench.py)
- [板端原型源码](results/two-model-preprocess/two_model_preprocess.cpp)

`compare_two_model_prefix_quant_output.py` 是当前正式
`1f501e8e...` direct-BF16 输出 variant 的 8 case 比较 wrapper；原
`compare_two_model_prefix.py` 保留为早期含 FP32 中转的 BF16 输出版本记录，不能
单独用于验证当前 variant。
