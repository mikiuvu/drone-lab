"""@file make_prep_only_dwconv_onnx.py
@brief 生成 preprocess-only 候选 ONNX：把最后的 MulConst(2^-8) 换成显式 1x1 depthwise Conv。

前端与候选 fused-identity 一致：Cast(u8->f32) -> Sub(254) -> Relu -> Add(原值, 掩码)。
末端用 Conv(group=3, kernel=1x1, weight=2^-8, bias=0) 完成缩放，权重 2^-8 在 bf16 中精确，
避免 MulConst 被 lower 成 tpu.LutBF16(slope)。分辨率保持 1x3x480x640，不改变输入布局。
"""

import argparse
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


SHAPE = [1, 3, 480, 640]
INPUT_NAME = "images"
OUTPUT_NAME = "scaled_input"
SCALE = np.float32(2.0 ** -8)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()

    inputs = [helper.make_tensor_value_info(INPUT_NAME, TensorProto.UINT8, SHAPE)]
    outputs = [helper.make_tensor_value_info(OUTPUT_NAME, TensorProto.FLOAT, SHAPE)]

    initializer = [
        numpy_helper.from_array(np.array([254.0], dtype=np.float32), name="const_254"),
        numpy_helper.from_array(np.full((3, 1, 1, 1), SCALE, dtype=np.float32), name="dw_weight"),
        numpy_helper.from_array(np.zeros((3,), dtype=np.float32), name="dw_bias"),
    ]

    nodes = [
        helper.make_node("Cast", [INPUT_NAME], ["u8_as_f32"], name="front_cast_u8_f32",
                         to=TensorProto.FLOAT),
        helper.make_node("Sub", ["u8_as_f32", "const_254"], ["shifted_254"], name="front_sub_254"),
        helper.make_node("Relu", ["shifted_254"], ["mask_relu"], name="front_relu"),
        helper.make_node("Add", ["u8_as_f32", "mask_relu"], ["sum_u8_mask"], name="front_add_mask"),
        helper.make_node("Conv", ["sum_u8_mask", "dw_weight", "dw_bias"], [OUTPUT_NAME],
                         name="front_scale_dwconv", group=3,
                         kernel_shape=[1, 1], pads=[0, 0, 0, 0], strides=[1, 1]),
    ]

    value_info = [
        helper.make_tensor_value_info("u8_as_f32", TensorProto.FLOAT, SHAPE),
        helper.make_tensor_value_info("shifted_254", TensorProto.FLOAT, SHAPE),
        helper.make_tensor_value_info("mask_relu", TensorProto.FLOAT, SHAPE),
        helper.make_tensor_value_info("sum_u8_mask", TensorProto.FLOAT, SHAPE),
    ]

    graph = helper.make_graph(nodes, "prep_only_dwconv", inputs, outputs,
                              initializer=initializer, value_info=value_info)
    model = helper.make_model(graph, producer_name="npu-normalization-isolation",
                              opset_imports=[helper.make_opsetid("", 13)])
    model.ir_version = 8

    onnx.checker.check_model(model)
    print("onnx.checker: OK")
    print("dwconv weight bf16 bits:", "%04X" % int(np.float32(SCALE).view(np.uint32) >> 16))

    args.out.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(args.out))
    print("wrote", args.out, "bytes", args.out.stat().st_size)
    print("nodes:", [(n.op_type, list(n.input), list(n.output)) for n in nodes])


if __name__ == "__main__":
    main()
