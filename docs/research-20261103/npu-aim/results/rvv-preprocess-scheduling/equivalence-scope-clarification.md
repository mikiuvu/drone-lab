# Equivalence 口径说明

本说明补充 `equivalence.json`，不修改该原始回执。

## 两个 prototype

`equivalence.json` 的 `old` 是 work-only prototype
`WriteRgbBf16ThreeVlse`，每通道使用 strided `vlse`，20 次测量均值为
`3.866374 ms`。`new` 是 work-only prototype `WriteRgbBf16OneVlseg3`，
每 chunk 使用一次 segmented load 后逐通道转换，均值为 `2.519060 ms`。
这两个值只用于 prototype 间比较，均不是实际生产 lib 的性能。

生产预处理 microbench 的 baseline 是另一次 production build，均值为
`2.31598 ms`；不得把 prototype 的 `3.866374 ms` 当作生产 old 性能，也不得
把 prototype 的 `2.519060 ms` 与生产 grouped 的 `2.508303333 ms` 混为同一
对照。

## 33 个 production comparisons

33 个 supported cases 比较的是：

- old reference：work-only prototype `WriteRgbBf16ThreeVlse`；
- production implementation：grouped 源码中的
  `writeArmorInputRgbBf16To`。

测试程序直接编译 grouped 生产源码，没有通过
`libnpu_armor_decode.grouped.a` 链接。两侧输出逐字节一致，但这证明的是
该 reference 与直接编译的 grouped 实现等价，不是两份生产库之间的 ABI 或
构建产物比较。

33 个 case 的组成是：

- 1 个 `640×480` case，输入覆盖每个通道的 `0..255`；
- 宽度 `{16, 32, 48, 64, 80, 96, 128, 160}` 与高度 `{1, 2, 3, 7}` 的
  32 个组合；
- 不计入 supported cases 的 `15×2` unaligned prototype-fastpath rejection
  case。

这 33 个 case 覆盖上述无缩放尺寸、尾部向量和有效/无效 capacity guard，
不覆盖 production resize 或 padding。`15×2` rejection 只确认两个 work-only
prototype fastpath 对不适用输入返回未执行，不验证生产 fallback。不能把这份
结果描述为整条 letterbox 预处理链或生产 resize/padding fallback 的等价证明。
