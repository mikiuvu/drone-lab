"""@file make_prep_only_onnx.py
@brief 生成 preprocess-only 诊断 ONNX：外部 uint8 输入直接经过归一化链输出。

归一化链与候选 fused-identity 模型的前端一致：
  Cast(u8->f32) -> Sub(254) -> Relu -> Add(原值, 掩码) -> Mul(2^-8) -> 输出。
对整数 k∈[0,255]，ReLU(k-254) 恰为 k==255 的 0/1 掩码；中间整数 [-254,1] 在 bf16 中精确，
乘以 2^-8 为指数平移。图输出即归一化结果，形状保持 1x3x480x640，不做任何下采样。
"""

import argparse
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


SHAPE = [1, 3, 480, 640]
INPUT_NAME = "images"
OUTPUT_NAME = "scaled_input"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()

    inputs = [helper.make_tensor_value_info(INPUT_NAME, TensorProto.UINT8, SHAPE)]
    outputs = [helper.make_tensor_value_info(OUTPUT_NAME, TensorProto.FLOAT, SHAPE)]

    initializer = [
        numpy_helper.from_array(np.array([254.0], dtype=np.float32), name="const_254"),
        numpy_helper.from_array(np.array([2.0 ** -8], dtype=np.float32), name="const_2p8"),
    ]

    nodes = [
        helper.make_node("Cast", [INPUT_NAME], ["u8_as_f32"], name="front_cast_u8_f32",
                         to=TensorProto.FLOAT),
        helper.make_node("Sub", ["u8_as_f32", "const_254"], ["shifted_254"], name="front_sub_254"),
        helper.make_node("Relu", ["shifted_254"], ["mask_relu"], name="front_relu"),
        helper.make_node("Add", ["u8_as_f32", "mask_relu"], ["sum_u8_mask"], name="front_add_mask"),
        helper.make_node("Mul", ["sum_u8_mask", "const_2p8"], [OUTPUT_NAME], name="front_mul_2p8"),
    ]

    value_info = [
        helper.make_tensor_value_info("u8_as_f32", TensorProto.FLOAT, SHAPE),
        helper.make_tensor_value_info("shifted_254", TensorProto.FLOAT, SHAPE),
        helper.make_tensor_value_info("mask_relu", TensorProto.FLOAT, SHAPE),
        helper.make_tensor_value_info("sum_u8_mask", TensorProto.FLOAT, SHAPE),
    ]

    graph = helper.make_graph(nodes, "prep_only", inputs, outputs,
                              initializer=initializer, value_info=value_info)
    model = helper.make_model(graph, producer_name="npu-normalization-isolation",
                              opset_imports=[helper.make_opsetid("", 13)])
    model.ir_version = 8

    onnx.checker.check_model(model)
    print("onnx.checker: OK")

    args.out.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(args.out))
    print("wrote", args.out, "bytes", args.out.stat().st_size)
    print("input:", inputs[0].name, "uint8", SHAPE)
    print("output:", outputs[0].name, "float", SHAPE)
    print("nodes:", [(n.op_type, list(n.input), list(n.output)) for n in nodes])


if __name__ == "__main__":
    main()
