"""@file selftest_guard_asserts.py
@brief 用构造的违规样本验证 guard_analysis_20261025 的配对前提断言确实会失败，
       并验证真值插值在采样区间外返回空值而非外推。
"""

import importlib.util
import os
import sys


def load_module(path):
    spec = importlib.util.spec_from_file_location("guard_analysis_20261025", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_pair(input_line=1, fusion_line=2, exposure=1000, accepted=True, reason="terrain_ok",
              before_stamp=1000, after_stamp=1000):
    source = {
        "sim_time_us": exposure,
        "accepted": accepted,
        "reason": reason,
        "estimate_before": {"sim_time_us": before_stamp},
        "estimate_after": {"sim_time_us": after_stamp},
    }
    fusion = {"sim_time_us": exposure, "accepted": accepted, "reason": reason, "sensor_kind": "tof"}
    return {"input_line": input_line, "fusion_line": fusion_line, "input": source, "fusion": fusion}


def main():
    module = load_module(sys.argv[1])
    results = []

    def expect_ok(name, pairs, unpaired=None, overwritten=None, dangling=None):
        module.check_pairing(pairs, unpaired or [], overwritten or [], dangling)
        results.append((name, "ok"))

    def expect_fail(name, pairs, unpaired=None, overwritten=None, dangling=None):
        try:
            module.check_pairing(pairs, unpaired or [], overwritten or [], dangling)
        except AssertionError as error:
            results.append((name, "assertion fired: %s" % str(error).splitlines()[0]))
            return
        raise AssertionError("%s 未触发断言" % name)

    expect_ok("clean pair", [make_pair()])
    bad_exposure = make_pair()
    bad_exposure["fusion"]["sim_time_us"] = 1001
    expect_fail("exposure mismatch", [bad_exposure])
    bad_acceptance = make_pair()
    bad_acceptance["fusion"]["accepted"] = False
    expect_fail("accepted mismatch", [bad_acceptance])
    bad_reason = make_pair()
    bad_reason["fusion"]["reason"] = "terrain_support_retention_gate"
    expect_fail("reason mismatch", [bad_reason])
    expect_fail("state stamp mismatch", [make_pair(after_stamp=1001)])
    expect_fail("missing state stamp", [make_pair(before_stamp=0)])
    expect_fail("duplicate input line", [make_pair(input_line=1, fusion_line=2),
                                         make_pair(input_line=1, fusion_line=3)])
    expect_fail("duplicate fusion line", [make_pair(input_line=1, fusion_line=2),
                                          make_pair(input_line=3, fusion_line=2)])
    expect_fail("input/fusion line overlap", [make_pair(input_line=2, fusion_line=2)])
    expect_fail("pending overwritten", [make_pair()],
                overwritten=[{"input_line": 9, "replaced_by_line": 11}])
    expect_fail("pending dangling at eof", [make_pair()],
                dangling={"input_line": 9, "sim_time_us": 1000})

    truth = [{"sim_time_us": 1000, "x_m": 0.0, "y_m": 0.0, "z_m": 0.0},
             {"sim_time_us": 2000, "x_m": 1.0, "y_m": 1.0, "z_m": 1.0}]
    times = [row["sim_time_us"] for row in truth]
    inside, fraction = module.interpolate_truth(truth, times, 1500)
    assert inside is not None and abs(fraction - 0.5) < 1e-12, "区间内插值结果不符"
    results.append(("truth interpolation inside range", "fraction=%.3f" % fraction))
    before_range, _ = module.interpolate_truth(truth, times, 999)
    after_range, _ = module.interpolate_truth(truth, times, 2001)
    assert before_range is None and after_range is None, "区间外未返回空值"
    results.append(("truth interpolation outside range", "returns None, no extrapolation"))

    for name, outcome in results:
        print("%-32s %s" % (name, outcome))
    print("all %d checks behaved as expected" % len(results))


if __name__ == "__main__":
    main()
