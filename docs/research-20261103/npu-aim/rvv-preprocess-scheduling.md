# RVV 预处理调度试验

日期：2026-11-03

范围：640×480 RGB HWC `uint8` 输入，转换为 RGB NCHW BF16 bits，对应
`StoreBf16RgbRvv` 的无缩放预处理路径。

## 结论

候选 grouped m2 调度被拒绝。它保持了输出字节一致，但生产预处理 microbench
稳定变慢，因此没有进入 20 s 整管线或 1684 帧实验，也不产生新的 FPS 数据。
当前 26.316516 FPS 的 Candidate C strategy1 结果保持不变。

公共入口在图像数据指针或输出指针为空、box 无效或容量不足时返回 `false`；
合法输入在 RVV fastpath 不适用时走原有通用实现。本次改动仅涉及 RVV
fastpath。

## 合法性

`vlseg3e8_v_u8m4` 的最小 C906 编译探针返回 exit 1，当前工具链头文件不提供该
intrinsic。该形式对应 `NFIELDS × LMUL = 12`，超过标准 RVV segmented 操作
允许的 `NFIELDS × EMUL ≤ 8`，因此没有生成或板测 `e8m4` 指令。

实现保留三个通道的 `e8m2` segmented load，先集中完成三次 widen，再完成
三次 LUT gather 和三次 store。生产函数反汇编显示每 chunk 的内层
`vsetvli` 从 6 次降到 2 次，包含 1 次 `vlseg3e.v`、3 次 widen、3 次 LUT
gather 和 3 次 store；未观察到向量栈访问或 spill。

## 正确性

- Host 定向测试 exit 0。
- C906 上 33 个 supported equivalence cases 的 old prototype、new prototype
  和实际 grouped 生产实现输出逐字节一致；另有一个 `15×2` unaligned
  prototype-fastpath rejection case。该 rejection case 不验证生产 resize 或
  padding fallback。
- `640×480` benchmark 输出 FNV-1a 为 `16769546571030694188`；
  guard/canary 检查通过。
- 板端 runtime SHA-256 为
  `805bc676d86923653d0693257d420e5980019b38f6f354774b19d352883b244f`。

等价测试的口径见
[`results/rvv-preprocess-scheduling/equivalence-scope-clarification.md`](results/rvv-preprocess-scheduling/equivalence-scope-clarification.md)：
`equivalence.json` 中 old/new 是 work-only prototype，并非两份生产库。

## 生产预处理性能

测试使用 ABBAAB 顺序，每跑 500 次测量、20 次 warmup，六次进程真实 exit
均为 0，输出 hash 完全一致。

| 轮次 | baseline（ms） | grouped（ms） |
| --- | ---: | ---: |
| 1 | 2.31264 | 2.50603 |
| 2 | 2.31869 | 2.50773 |
| 3 | 2.31661 | 2.51115 |
| 均值 | 2.31598 | 2.508303333 |

grouped 比 baseline 平均增加 `0.192323333 ms`，相对回退
`8.304188%`。所有 grouped run 均慢于所有 baseline run，未达到“不得变慢”
的进入门槛，因此拒绝候选项。

原始机器回执：
[`final-result.json`](results/rvv-preprocess-scheduling/final-result.json)、
[`hardware-stage.json`](results/rvv-preprocess-scheduling/hardware-stage.json)。

## 源码状态

生产文件
`simulation/research/npu_armor_decode.cpp` 已恢复原实现，SHA-256 为
`bef4b9b233ed12c41c8996edcd0f71cfb242339e7f2a040c15e78282c211f6b0`，
target diff 为 0。grouped 源码、diff、原/新 object、lib、完整 binary、
反汇编、测试回执和构建参数保存在 work 实验目录中。

构建来源和文件指纹见
[`source-fingerprints.json`](results/rvv-preprocess-scheduling/source-fingerprints.json)。
