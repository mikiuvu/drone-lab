# CV181X `--op_divide` 对照构建

## 结论

在 Candidate C strategy1 模型 `60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a` 的原构建参数上仅增加 `--op_divide`。编译进程退出码为 0，但编译器报告 `tg-op-divide op set failed`。实际提取的 TPU cmdbuf 和 weight section 与原模型逐字节相同，因此该开关没有产生新的运行载荷，也没有新增 FPS 数据；默认模型和 BF16 基线不变，未上板。

## 输入与构建合同

四项输入与原构建逐项相同：

| 输入 | SHA-256 |
|---|---|
| `infantry_v8n.mlir` | `4410f6f4247eab90ba532eaa1b69de359c609db89c1204daaf74a34f8068c28a` |
| `infantry_v8n_top_f32_all_weight.npz` | `bd6884258ac5e6b403588e2174068e8b2198cc30a1f3eb427736cf4d0a697976` |
| `infantry_v8n_cv181x_cali_table` | `ad86f5856ed73d01c3d6686d7132f1de1ebf0355fcc7324193f5c209a78f90a0` |
| `int8_bf16io_qtable.txt` | `39b1b3298de392ef2b91e25026ff6e960090db62dfa3ce8c5280e56800087d10` |

实验使用原 `wsl.exe`、TPU-MLIR `v1.30.2-20260831` 和原解析器入口。新增后实际部署参数为：

```text
model_deploy --op_divide --mlir infantry_v8n.mlir --chip cv181x --quantize INT8 \
  --calibration_table infantry_v8n_cv181x_cali_table \
  --quantize_table int8_bf16io_qtable.txt --quant_input \
  --shape_secs_search_strategy 1 \
  --model infantry_v8n_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel
```

实际 `tpuc-opt` 日志包含 `--op-divide`，同时保留原 `layer-group="opt=2 ... compress_mode=none"`。CV181X 的压缩模式由工具链强制为 `none`。

## 编译结果

`model_deploy` 退出码为 0，stderr SHA-256 为 `f3d4cbc4338f928b29043c0002549fba36a251a19ef20d42334d1fd61ed3c213`。除 `tg-op-divide op set failed` 外，原校准数据的 `inf in calibration result` 警告仍存在。

`sym_tpu.mlir`、addressed weights、tensor_info、weight map 和 layer-group 配置与原构建同 SHA。最终 MLIR 的原始 diff 保留两处有序调度属性变化：

```text
self_up_overlap_op [0, 2, 1] -> [0, 1, 2]
self_up_overlap_op [1, 2, 0] -> [1, 0, 2]
```

这两处变化不通过排序归一化视为等价。归一化 MLIR 仅用于定位差异，不能单独证明计算相同。

## 实际载荷对比

使用当前 `model_tool` 的 cvimodel 合同命令 `model_tool --extract <cvimodel>` 分别提取两侧载荷，两次退出码均为 0。结果逐字节相同：

| Section | 大小 | SHA-256 |
|---|---:|---|
| TPU cmdbuf | 295944 B | `4712a547c506446109710b01247f9c142b49cb21e650b1e7425d97bc2dd2695c` |
| weight | 3296816 B | `5b0fc72f9466d98ad09e65cc0613bf51fe0d8ddc12130aa291367940a48f154e` |

新模型输入仍为 `images`、BF16、`1x3x480x640`、qscale `1.0`、`io_mem`；输出仍为 `graph_output_cast_0_Concat_f32`、FP32、`1x21x6300x1`、qscale `1.0`、`io_mem`。

## 证据

- [原始结果回执](results/op-divide/result.json)
- [基线 argv](results/op-divide/baseline-model_deploy.argv.json)
- [op_divide argv](results/op-divide/model_deploy.argv.json)
- [编译退出回执](results/op-divide/model_deploy.exit.json)
- [原始最终 MLIR diff](results/op-divide/final-mlir.diff)
- [输入、日志、MLIR 与载荷 SHA 指纹](results/op-divide/evidence-fingerprints.json)
