"""@file inspect_onnx.py
@brief 打印固定上游 ONNX 的输入/输出、opset 与起始节点，供构造 uint8 前端链参考。
"""

import argparse
from pathlib import Path

import onnx
from onnx import TensorProto


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onnx", required=True, type=Path)
    parser.add_argument("--nodes", type=int, default=12)
    args = parser.parse_args()

    model = onnx.load(str(args.onnx))
    graph = model.graph
    print("ir_version:", model.ir_version)
    print("opset:", [(item.domain or "ai.onnx", item.version) for item in model.opset_import])
    print("producer:", model.producer_name, model.producer_version)
    print("inputs:")
    for value in graph.input:
        dims = [d.dim_value if d.HasField("dim_value") else d.dim_param for d in value.type.tensor_type.shape.dim]
        print("  ", value.name, TensorProto.DataType.Name(value.type.tensor_type.elem_type), dims)
    print("outputs:")
    for value in graph.output:
        dims = [d.dim_value if d.HasField("dim_value") else d.dim_param for d in value.type.tensor_type.shape.dim]
        print("  ", value.name, TensorProto.DataType.Name(value.type.tensor_type.elem_type), dims)
    print("initializer count:", len(graph.initializer))
    print("first {} nodes:".format(args.nodes))
    for node in list(graph.node)[: args.nodes]:
        print("  ", node.op_type, "| in:", list(node.input), "| out:", list(node.output))


if __name__ == "__main__":
    main()
