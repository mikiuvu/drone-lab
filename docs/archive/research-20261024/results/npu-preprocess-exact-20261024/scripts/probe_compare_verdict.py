"""@file probe_compare_verdict.py
@brief 用现有比较报告与构造的契约错误，验证 compare_outputs_nchw.py 的失败判定。

不重新运行网络：直接调用归档比较器的 verdict() 与 check_contract()。
"""

import importlib.util
import json
import sys
from pathlib import Path

sys.dont_write_bytecode = True

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("compare_outputs_nchw", HERE / "compare_outputs_nchw.py")
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: probe_compare_verdict.py <compare-report.json>")
    report = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))

    failures = MODULE.verdict(report)
    expected = [case["input"] for case in report["cases"]
                if case["comparison"]["bit_diff"] or case["comparison"]["nonfinite"]]
    print("report cases:", len(report["cases"]))
    print("verdict failures:", failures)
    print("expected failures:", expected)
    ok = bool(failures) and sorted(failures) == sorted(expected)

    wrong_contract = {
        "inputs": [{"name": "images", "dtype": "f32", "size": 921600}],
        "outputs": [{"name": "graph_output_cast_0_Concat_f32", "dtype": "f32", "size": 132300}],
    }
    try:
        MODULE.check_contract("probe", wrong_contract, "u8", "images_raw")
        print("check_contract rejected wrong input: False")
        ok = False
    except SystemExit as error:
        print("check_contract rejected wrong input:", error.code, "(进程退出码 1)")

    print("verdict_ok:", ok)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
