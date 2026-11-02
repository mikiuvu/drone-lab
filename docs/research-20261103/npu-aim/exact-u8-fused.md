# CV181X exact-u8 融合预处理验证

## 结论

当前全局 INT8 的融合预处理路径未保持数值合同，不能用于 Candidate C strategy1 的 exact-u8 输入。初版模型外部合同失败；修复版虽满足 `images_raw/u8/qscale=1/qzero=0/RGB_PLANAR`，但原检测网络前仍存在 INT8 查找表，完整 8 case 输出比较全部失败。仅把 `--fuse-preprocess` 的独立 `mode` 从 `INT8` 改为 `BF16`，TPU MLIR 与修复版逐字节相同。

该结论限定于已测试的全局 INT8 融合路径，不表示所有 uint8 输入方案均不可行。未产生新 FPS。

## 数值与接口合同

CPU 侧目标值为：

```text
trunc_bf16(float32(pixel) / 255.0)
```

融合模型必须提供 `images_raw`、uint8、`1x3x480x640`、`qscale=1`、`qzero=0`、`RGB_PLANAR`，进入原检测网络前须等于上述 CPU 截断 BF16 值，并输出 FP32 `1x21x6300x1`。完整输出应逐 uint32 等于当前 Cstrategy1 `60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a`。

历史 BF16 prefix-only 模型 `bfa4788b324fb49aef68f184bf76b237760278eb41f486e38713bb18a2973507` 在 RGB 异色的全 256 输入上得到 0/921600 完整 FP32 位模式差异。该结果仅印证历史 BF16 前缀链，不能作为当前 INT8 Candidate C 候选的通过依据。

## 结果

初版转换把外部张量生成为 `images_raw_raw`，最终 MLIR 的首边界量化仍为 INT8（`1.0078740157480315`），未进入数值比较。

修复版外部接口正确，但首个转换仍是：

```text
u8 qscale=1 -> tpu.Lut -> i8 qscale=0.0076413874015748033 -> tpu.Cast(with_scale) -> BF16
```

这是已确认的前缀合同不符处：进入 BF16 归一化链之前已经经过 INT8 查找表。真实 Add/ReLU、第二个 Add 和 depthwise 1×1 Conv 虽为 BF16，但不是所需的直接 uint8 到截断 BF16 边界。完整输出比较失败；现有证据未通过独立隔离证明该 INT8 LUT 是全部输出差异的唯一原因。

修正后的 8 case 使用 7 个固定 PPM 和 1 个 RGB 异色全 256 合成帧。真实帧先解析为 RGB HWC `480x640x3`，再转置为 NCHW `3x480x640`；PPM SHA、源 HWC SHA 和派生 NCHW SHA 分别记录。旧模型输入由 `trunc_bf16(float32(x)/255)` 生成，每个 case 的 BF16 输入位差均为 0。

每个 case 有 132300 个输出元素，8 case 合计 1058400 个元素。

| Case | uint32 差异 | 非有限值 | 原始 FP32 输出最大绝对差 |
|---|---:|---:|---:|
| `frame_000006` | 125642 | 0 | 136.0 |
| `frame_000300` | 126514 | 0 | 136.0 |
| `frame_000700` | 126149 | 0 | 148.5 |
| `frame_000842` | 126427 | 0 | 145.0 |
| `frame_001100` | 126395 | 0 | 134.0 |
| `frame_001400` | 126349 | 0 | 134.0 |
| `frame_001600` | 126003 | 0 | 130.0 |
| RGB 全 256 sweep | 127079 | 0 | 108.0 |

8/8 case 失败，真实进程退出码为 1。

repair1 的实际脚本已执行 `reshape(480,640,3).transpose(2,0,1)`，并非把 HWC 直接重解释为 NCHW。原回执将源 HWC `.bin` 路径误标为 NCHW 来源，并把 HWC payload SHA 写入 `input_sha256`；修正版已分别记录 PPM、源 HWC 和派生 NCHW。该回执修正不改变失败结论。

repair2 从原 top MLIR 重新执行 native passes，仅将：

```text
--fuse-preprocess=mode=INT8 customization_format=RGB_PLANAR align=False
--fuse-preprocess=mode=BF16 customization_format=RGB_PLANAR align=False
```

三段 native pass 均 exit 0，但生成的 TPU MLIR 与 repair1 相同，SHA-256 为 `cd8ceb29cd4c8f749c3c9f3949f75372e675d08366d569cbe32abf884f681a32`，INT8 LUT 仍存在。修正绑定后的 8 case 仍为 8/8 失败。

## 证据

- [终结结果](results/exact-u8-fused/terminal-result.json)
- [输入布局核对](results/exact-u8-fused/fixture-layout-audit.json)
- [修正后的 8 case 报告](results/exact-u8-fused/corrected-8case-report.json)
- [native pass 参数](results/exact-u8-fused/native-pass-commands.json)
- [native pass 执行记录](results/exact-u8-fused/native-pass-execution.json)
- [关键 lowering 前缀](results/exact-u8-fused/lowered-prefix.txt)
- [输入 qtable](results/exact-u8-fused/input-qtable.txt)
- [来源指纹](results/exact-u8-fused/source-fingerprints.json)
- [8 case 比较脚本](results/exact-u8-fused/compare_full_cstrategy1_repair2.py)
- [8 case 真实退出码](results/exact-u8-fused/corrected-8case.exit.txt)
- [8 case stdout](results/exact-u8-fused/corrected-8case.stdout.txt)
