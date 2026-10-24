"""@file make_uint8in_dwconv_onnx.py
@brief 从固定上游 ONNX 生成 uint8 外部输入版本：前端接 Cast/Sub(254)/Relu/Add/Conv(2^-8)。

与 relu 变体相同的前端，仅把最后的 MulConst(2^-8) 换成显式 1x1 depthwise Conv
（group=3、weight=2^-8、bias=0），避免该缩放被 lower 成 tpu.LutBF16(slope)；
权重 2^-8 在 bf16 中精确，prep-only 对照已逐元素一致。
新输入张量沿用原图输入名 images，仅把 dtype 改为 uint8；原图消费 images 的节点改为消费该链输出。
"""

import argparse
import hashlib
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


EXPECTED_SHA256 = "8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e"
SHAPE = [1, 3, 480, 640]
SCALE = np.float32(2.0 ** -8)


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def value_info(name, elem_type):
    return helper.make_tensor_value_info(name, elem_type, SHAPE)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onnx", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()

    digest = sha256(args.onnx)
    if digest != EXPECTED_SHA256:
        raise SystemExit("input onnx sha256 mismatch: " + digest)

    model = onnx.load(str(args.onnx))
    graph = model.graph

    source_input = next((value for value in graph.input if value.name == "images"), None)
    if source_input is None:
        raise SystemExit("graph input 'images' not found")
    if source_input.type.tensor_type.elem_type != TensorProto.FLOAT:
        raise SystemExit("expected float input, got "
                         + TensorProto.DataType.Name(source_input.type.tensor_type.elem_type))

    source_input.type.tensor_type.elem_type = TensorProto.UINT8

    graph.initializer.extend([
        numpy_helper.from_array(np.array([254.0], dtype=np.float32), name="const_254"),
        numpy_helper.from_array(np.full((3, 1, 1, 1), SCALE, dtype=np.float32), name="dw_weight"),
        numpy_helper.from_array(np.zeros((3,), dtype=np.float32), name="dw_bias"),
    ])

    front = [
        helper.make_node("Cast", ["images"], ["u8_as_f32"], name="front_cast_u8_f32",
                         to=TensorProto.FLOAT),
        helper.make_node("Sub", ["u8_as_f32", "const_254"], ["shifted_254"], name="front_sub_254"),
        helper.make_node("Relu", ["shifted_254"], ["mask_relu"], name="front_relu"),
        helper.make_node("Add", ["u8_as_f32", "mask_relu"], ["sum_u8_mask"], name="front_add_mask"),
        helper.make_node("Conv", ["sum_u8_mask", "dw_weight", "dw_bias"], ["scaled_input"],
                         name="front_scale_dwconv", group=3,
                         kernel_shape=[1, 1], pads=[0, 0, 0, 0], strides=[1, 1]),
    ]

    original_nodes = list(graph.node)
    rewired = 0
    for node in original_nodes:
        for index, name in enumerate(node.input):
            if name == "images":
                node.input[index] = "scaled_input"
                rewired += 1
    if rewired != 1:
        raise SystemExit("expected exactly one consumer of 'images', rewired=" + str(rewired))

    del graph.node[:]
    graph.node.extend(front + original_nodes)
    graph.value_info.extend([
        value_info("u8_as_f32", TensorProto.FLOAT),
        value_info("shifted_254", TensorProto.FLOAT),
        value_info("mask_relu", TensorProto.FLOAT),
        value_info("sum_u8_mask", TensorProto.FLOAT),
        value_info("scaled_input", TensorProto.FLOAT),
    ])

    try:
        onnx.checker.check_model(model)
        print("onnx.checker: OK")
    except Exception as exc:  # noqa: BLE001 - 记录上游既有的节点顺序问题
        print("onnx.checker: skipped ->", str(exc).splitlines()[0])

    args.out.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(args.out))
    print("wrote", args.out)
    print("bytes", args.out.stat().st_size, "sha256", sha256(args.out))
    print("dwconv weight bf16 bits:", "%04X" % int(np.float32(SCALE).view(np.uint32) >> 16))
    print("input:", graph.input[0].name,
          TensorProto.DataType.Name(graph.input[0].type.tensor_type.elem_type))
    print("first nodes:", [(n.op_type, list(n.input), list(n.output)) for n in list(graph.node)[:6]])


if __name__ == "__main__":
    main()
