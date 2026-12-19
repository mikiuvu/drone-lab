# 参考视觉模型 (`models/reference/`)

本目录保留了已验证的参考装甲板模型（基于上游 `Infantry-v8n` 的 v8-21 契约，目标芯片 `cv181x` / LicheeRV Nano），用于新板快速冒烟测试和帧率/精度对标。权重二进制文件由 `.gitignore` 排除，不进入 Git 仓库；如需在另一台电脑复现，可直接复制本目录或从 SeaDrive 归档 `D:\SeaDrive\SyncRoot\liu\我的资料库\nas\drone-cleanup-20261220\` 取回。

| 文件 | 输入尺寸 | 精度模式 | 大小 (B) | SHA-256 |
| --- | --- | --- | ---: | --- |
| `Infantry-v8n-fp16-20260726-D1.8w-B16.onnx` | 640×480 | FP16 ONNX | 6,429,469 | `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e` |
| `infantry_v8n_cv181x_INT8_bf16input_v2.cvimodel` | 640×480 | 混合 INT8（BF16 输入） | 3,573,792 | `01b512b47031c4f73ec1194ab13e10a887b1f53dc6a4a2fd7b63e1b642ebfb47` |
| `infantry_v8n_roi256x256_cv181x_BF16_quantinput_strategy1.cvimodel` | 256×256 | Native BF16 | 6,756,496 | `730094398124446ca30f6517d09a176b7fb14e5968503ac00faafe630d8dc596` |
| `infantry_v8n_roi256x256_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel` | 256×256 | 混合 INT8（Candidate C） | 3,400,744 | `4b235787325f357bcf9c8b3afd658d06c10e08f2df646c33412f096fa696775c` |
| `infantry_v8n_roi192x192_cv181x_INT8_bf16input_C_p3stem_silu_strategy1.cvimodel` | 192×192 | 混合 INT8（Candidate C） | 3,383,152 | `bdaa5d33488cfd4ca5b861c0e59225ab5ae1dfef5e4fa035a50de3312e6795f6` |

转换你们自己的 ONNX 装甲板模型，请使用兄弟仓库的通用转换脚本 `../nano-armor-vision/scripts/convert_armor_model.py`（运行 `--help` 查看常用命令）。
