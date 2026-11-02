# CV181X Candidate C BF16 输出与 RVV 扩展评估

## 结论

Candidate C strategy1 的末端 BF16→FP32 cast 可以移除，候选输出与当前 FP32 输出在
离线 8 case 和板端网络中逐 bit 一致。但检测器当前直接消费 FP32，BF16 输出必须扩展
为 FP32。标量扩展使检测串接总耗时增加 `0.896500 ms`；RVV 扩展将该阶段降至
`0.301002 ms`，仍比 NPU forward 节省的 `0.245000 ms` 多，因此总耗时增加
`0.058467 ms`，相对 A 为 `+0.165%`。该候选不进入完整管线。

## 模型与输出合同

基线 Candidate C 为
`60c11309bf124c8fb978b15dd9fa46c993620c2b0db5b2aa539fd5fc38c8648a`。
在完全相同的 top MLIR、权重、calibration、qtable、strategy1 和工具链上仅增加
`--quant_output --quant_output_bf16`，生成候选
`5ab0e73d3506d404c9353296d025c1674d221d0f69cce075e955ad34c30d11ef`。

| 模型 | 输出 | 大小 | qscale / qzero |
| --- | --- | ---: | --- |
| 原 Candidate C | `graph_output_cast_0_Concat_f32`，FP32 | 529200 B | 1 / 0 |
| BF16 候选 | `graph_output_cast_0_Concat`，BF16 | 264600 B | 1 / 0 |

候选最终 MLIR 直接返回 BF16 `Concat`。两侧 weight payload 均为 `3296816 B` 且
SHA-256 相同；TPU command payload 从 `295944 B` 变为 `293328 B`，其中 `3093 B`
不同，说明并非仅删除文件元数据。

## 数值结果

离线阶段使用当前 7 张固定 PPM 和 1 个 RGB 异色 all-256 输入。真实帧按 PPM
RGB HWC 转为 NCHW，并由生产 truncated-BF16 合同写入模型。候选 BF16 以
`uint16 << 16` 扩展后，与原 FP32 输出逐 `uint32` 比较：8/8 case 通过，
`1058400` 个元素零差异、零非有限值。

RVV v2d 板端 final gate 使用 8 case，A/B 输入都直接来自生产
`writeArmorInputRgbBf16To`。A 使用原模型 FP32 输出；B 使用候选 BF16 输出，
并写入预分配的 `std::vector<float>` scratch。input `u16` 差异为 0，输出 FP32
位模式差异为 0，A/B 非有限值均为 0。该结果证明 RVV 路径把候选 BF16 位模式扩展
为 FP32 后，与原模型输出逐 bit 一致。

更早的 scalar 板端运行使用独立的 `std::vector<uint8_t>` scratch 和逐元素
`memcpy` 扩展，仅用于 scalar 性能对照；其数值门同样通过，但不是
`std::vector<float>` 性能记录。v2e 只补充完整前/后 sentinel 覆盖与负向探测，
没有新的性能记录。

## 板端耗时

微基准按 `A B B A A B` 执行，每跑 10 次 warmup、100 次测量。六次运行分别启动
进程，每个进程注册原 Candidate C 和 BF16 候选两份检测模型。计时从生产 BF16
输入写入开始，到输出可在 CPU 消费为止；B 的完整 `132300` 元素扩展计入 total。

| 实现 | A total (ms) | B total (ms) | B forward 节省 (ms) | B 扩展 (ms) | B-A (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 标量逐元素扩展 | 35.425000 | 36.321500 | 0.248467 | 1.140737 | +0.896500 |
| RVV 扩展 | 35.434533 | 35.493000 | 0.245000 | 0.301002 | +0.058467 |

RVV 最终三次 A total 为 `35.4367 / 35.4329 / 35.4340 ms`，三次 B total 为
`35.4896 / 35.4953 / 35.4941 ms`。两组范围分离，结果不支持采用该候选。

上述数值是检测串接阶段耗时，不包含 PPM 载入、decode、PnP 或模型加载，不能作为
端到端视觉 FPS。

## RVV 转换与边界门

工具链正式头确认并编译通过以下 RVV 0.7 路径：

```text
vle16_v_u16m2
vwcvtu_x_x_v_u32m4
vsll_vx_u32m4
vreinterpret_v_u32m4_f32m4
vse32_v_f32m4
```

转换循环用 `vsetvl_e16m2(count - offset)` 取真实 VL，目标为预分配的
`std::vector<float>`，无浮点算术、舍入或字符缓冲区 reinterpret。

板端独立转换测试覆盖全部 65536 个 BF16 位模式，并覆盖
`1,2,3,5,7,15,31,33,63,127,257,1023,4093` 个元素、源/目标 offset 和真实 tail。
最终报告为：65,536 模式 0 bit diff、13/13 tail case 0 bit diff、guard 0 diff；
13/13 前哨兵末格破坏和 13/13 后哨兵首格破坏均被检出，还原后 guard diff 为 0。

测试布局曾先后出现 NaN sentinel 和错误前缀区间，转换有效区在所有失败记录中仍为
0 bit diff。最终布局为 `8 guard + offset + length + 8 guard`；测试修复只修改
harness，未修改转换实现。

## Checksum 范围

标量版的 `aggregate_output_fnv1a64` 实际在每帧重新初始化，只覆盖最后一帧；该结果
保留，但不作为 100 帧 aggregate 通过声明。数值 gate 不依赖该字段。

RVV 版改为在计时外对 100 个测量帧滚动更新 FNV。六次运行均记录
`measured_frame_count=100`，并得到同一滚动值 `c3067297d2cdfca6`。

## 范围与复现

现有解码器消费 FP32；结论只针对 BF16 输出后立即完整扩展为 FP32 的路径，不排除
其他输出消费方式。

最终 testfix 运行的 42 个远端命令和独立 guard 覆盖运行的 9 个远端命令均有独立
stdout、stderr 和真实 exit；两组非零退出均为 0，前后 `ps` 未发现本次推理进程残留。

- [最终汇总](results/output-bf16/rvv-final-result.json)
- [RVV 编译回执](results/output-bf16/rvv-compile-receipt.json)
- [RVV 网络 gate](results/output-bf16/rvv-testfix-numeric-gate-final.json)
- [RVV 微基准](results/output-bf16/rvv-testfix-microbench-summary.json)
- [RVV 板端原始运行](results/output-bf16/rvv-testfix-board-run.json)
- [完整 guard 覆盖](results/output-bf16/rvv-guard-coverage-final.json)
- [guard 覆盖原始报告](results/output-bf16/rvv-guard-coverage-report.json)
- [guard 覆盖 wrapper 原始记录](results/output-bf16/rvv-guard-coverage-wrapper-raw.json)
- [guard 覆盖命令退出码](results/output-bf16/rvv-guard-coverage-command.exit)
- [测试 harness 布局差异](results/output-bf16/rvv-test-harness-layout.diff)
- [测试 harness 覆盖差异](results/output-bf16/rvv-guard-coverage.diff)
- [首版 guard 失败记录](results/output-bf16/rvv-v2-nan-guard-conversion-test.json)
- [第二版 guard 区间失败记录](results/output-bf16/rvv-v2b-guard-range-conversion-test.json)
- [固定布局前的有效区通过记录](results/output-bf16/rvv-v2c-pre-guard-layout-conversion-test.json)
- [RVV 性能源码](results/output-bf16/rvv-performance-source-v2d.cpp)
- [RVV guard 覆盖源码](results/output-bf16/rvv-guard-coverage-source-v2e.cpp)
- [标量板端原始运行](results/output-bf16/scalar-board-run.json)
- [标量微基准](results/output-bf16/scalar-microbench-summary.json)
- [标量 checksum 范围更正](results/output-bf16/scalar-checksum-scope-correction.json)
- [标量原型](results/output-bf16/scalar-prototype.cpp)
- [标量编译回执](results/output-bf16/scalar-compile-receipt.json)
- [标量编译退出码](results/output-bf16/scalar-compile.exit.txt)
- [RVV 编译退出码](results/output-bf16/rvv-compile.exit.txt)
- [离线 8 case](results/output-bf16/stage1-offline-8case.json)
- [模型合同审计](results/output-bf16/stage1-audit.json)
- [构建参数](results/output-bf16/stage1-build-plan.json)
- [构建参数来源澄清](results/output-bf16/stage1-build-plan-clarification.json)
- [候选模型构建 argv](results/output-bf16/stage1-candidate-model-deploy.argv.json)
- [原 Candidate C 实际 argv](results/output-bf16/stage1-baseline-model-deploy.argv.json)
- [最终模型部署 stdout](results/output-bf16/stage1-model-deploy.stdout.txt)
- [最终模型部署 stderr](results/output-bf16/stage1-model-deploy.stderr.txt)
- [最终模型部署退出码](results/output-bf16/stage1-model-deploy.exit.txt)
- [载荷比较](results/output-bf16/stage1-payload-compare.json)
- [RVV testfix 执行脚本](results/output-bf16/run_board_output_bf16_rvv_testfix.py)
- [独立 guard 测试脚本](results/output-bf16/run_conversion_test_only.py)
