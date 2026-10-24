"""@file probe_io_dtypes.py
@brief 只读读取各 cvimodel 的运行时输入/输出 dtype 与元素数（x86 pyruntime_cvi，不连板）。
"""

import sys

import numpy as np

sys.path.insert(0, "/home/devcontainers/tpumlir-venv/lib/python3.10/site-packages/tpu_mlir/python")
import pyruntime_cvi as cvi  # noqa: E402


MODELS = {
    "baseline_f32": "/mnt/d/Robomaster code/drone/build/npu-handoff/tpumlir/infantry_v8n_cv181x_BF16.cvimodel",
    "bf16_quantinput": "/mnt/d/Robomaster code/drone/build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel",
    "relu_default": "/mnt/d/Robomaster code/drone/build/npu-preprocess-exact-20261024/relu/infantry_v8n_cv181x_BF16_uint8in_relu.cvimodel",
    "relu_quantinput": "/mnt/d/Robomaster code/drone/build/npu-preprocess-exact-20261024/relu/infantry_v8n_cv181x_BF16_uint8in_relu_quantinput.cvimodel",
    "relu_fused_identity": "/mnt/d/Robomaster code/drone/build/npu-preprocess-exact-20261024/relu/fused-identity/infantry_v8n_cv181x_BF16_relu_fusedid.cvimodel",
}


def main():
    for label, path in MODELS.items():
        model = cvi.Model(path, output_all_tensors=False)
        print("==", label)
        for tensor in model.inputs:
            print("   IN  %-12s %-5s %8d qscale=%s qzero=%s data=%s %s"
                  % (tensor.name, tensor.dtype, tensor.size, tensor.qscale, tensor.qzero_point,
                     np.asarray(tensor.data).dtype, np.asarray(tensor.data).shape))
        for tensor in model.outputs:
            print("   OUT %-12s %-5s %8d qscale=%s qzero=%s data=%s %s"
                  % (tensor.name, tensor.dtype, tensor.size, tensor.qscale, tensor.qzero_point,
                     np.asarray(tensor.data).dtype, np.asarray(tensor.data).shape))
    return 0


if __name__ == "__main__":
    sys.exit(main())
