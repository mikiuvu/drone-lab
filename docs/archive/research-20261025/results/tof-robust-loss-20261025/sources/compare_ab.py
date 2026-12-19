"""@file compare_ab.py
@brief 汇总 ToF 地形观测损失 A/B：同一输入字节下 baseline 与 candidate 的逐 case 对比。
"""

import hashlib
import json
import os
import sys

COMPARED = ["accepted", "gated", "degenerate", "rank", "reason", "prior_xy_error",
            "candidate_dx", "candidate_dy", "candidate_dyaw", "candidate_xy_error",
            "posterior_xy_error", "posterior_xy_uncertainty",
            "support", "inliers", "rms", "rms_prior", "rms_candidate",
            "obs_prior", "obs_candidate", "sensor2_reason", "sensor2_accepted"]
COMPARED += ["obs0_prior", "obs0_candidate", "rms0_prior", "rms0_candidate", "check"]
NUMERIC = {"accepted", "gated", "degenerate", "rank", "prior_xy_error", "candidate_dx",
           "candidate_dy", "candidate_dyaw", "candidate_xy_error", "posterior_xy_error",
           "posterior_xy_uncertainty", "inliers", "rms", "rms_prior", "rms_candidate",
           "obs_prior", "obs_candidate", "sensor2_accepted",
           "obs0_prior", "obs0_candidate", "rms0_prior", "rms0_candidate"}


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def parse(path):
    cases, notes = {}, []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            if line.startswith("note="):
                notes.append(line)
                continue
            fields = dict(item.split("=", 1) for item in line.split(" ") if "=" in item)
            name = fields.pop("case")
            for key in list(fields):
                if key in NUMERIC:
                    fields[key] = float(fields[key])
            cases[name] = fields
    return cases, notes


def main():
    work = sys.argv[1]
    base, base_notes = parse(os.path.join(work, "run_base-metrics.txt"))
    candidate, candidate_notes = parse(os.path.join(work, "run_candidate-metrics.txt"))
    assert set(base) == set(candidate), "两个版本 case 集合不一致"
    assert base_notes == candidate_notes, "两个版本 note 行不一致"

    inputs_base = sha256(os.path.join(work, "run_base-inputs.txt"))
    inputs_candidate = sha256(os.path.join(work, "run_candidate-inputs.txt"))
    assert inputs_base == inputs_candidate, "两个版本的输入字节不一致"

    cases = []
    for name in base:
        entry = {"case": name, "baseline": {}, "candidate": {}, "delta": {}}
        for key in COMPARED:
            entry["baseline"][key] = base[name].get(key)
            entry["candidate"][key] = candidate[name].get(key)
        for key in ("candidate_xy_error", "posterior_xy_error", "posterior_xy_uncertainty",
                    "rms", "support", "inliers"):
            if key == "support":
                left = [float(x) for x in base[name][key].split("/")]
                right = [float(x) for x in candidate[name][key].split("/")]
                entry["delta"]["support_retained"] = right[0] - left[0]
            else:
                entry["delta"][key] = float(candidate[name][key]) - float(base[name][key])
        entry["reason_changed"] = base[name]["reason"] != candidate[name]["reason"]
        entry["accepted_changed"] = base[name]["accepted"] != candidate[name]["accepted"]
        cases.append(entry)

    report = {
        "experiment": "ToF 地形观测损失 A/B：baseline huber(r,sigma)/sigma² 对 candidate 1/(sigma²+r²)",
        "sigma_m": 0.035,
        "unchanged": ["terrain_range_gate_m", "terrain_plane_gate_m", "80% 支持保留门限",
                      "非地形（点到线）分支权重", "接口与状态维度"],
        "inputs_identical": {
            "run_base-inputs.txt": inputs_base,
            "run_candidate-inputs.txt": inputs_candidate,
            "identical": True,
        },
        "weights_at_residual_0p11_m": {
            "huber_factor": 2.5 / (0.11 / 0.035),
            "cauchy_factor_relative_to_sigma": (0.035 ** 2) / (0.035 ** 2 + 0.11 ** 2),
        },
        "notes": base_notes,
        "field_applicability": {
            "sensor2_reason": "仅 sparse-12cell-* 适用；单帧 case 为 null",
            "sensor2_accepted": "仅 sparse-12cell-* 适用；单帧 case 为 null",
            "obs0_prior": "仅 sparse-12cell-* 适用，为该 case 中 sensor 0 单帧小表；单帧 case 为 null",
            "obs0_candidate": "仅 sparse-12cell-* 适用；单帧 case 为 null",
            "rms0_prior": "仅 sparse-12cell-* 适用；单帧 case 为 null",
            "rms0_candidate": "仅 sparse-12cell-* 适用；单帧 case 为 null",
            "check": "仅 sparse-12cell-* 适用，独立重算 count==report.inliers 且 RMS 一致；单帧 case 为 null",
            "obs_prior/obs_candidate/rms_prior/rms_candidate": "该 case 实际缓存帧的合计重算；单帧 case 即该帧",
        },
        "cases": cases,
    }
    target = os.path.join(work, "ab-comparison.json")
    temporary = target + ".tmp"
    with open(temporary, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    with open(temporary, encoding="utf-8") as handle:
        json.load(handle)
    os.replace(temporary, target)

    header = "%-34s %-8s %-12s %-24s %-24s" % (
        "case", "acc b->c", "support b->c", "candidate_xy b->c", "posterior_xy b->c")
    print(header)
    for entry in cases:
        b, c = entry["baseline"], entry["candidate"]
        print("%-34s %-8s %-12s %-24s %-24s" % (
            entry["case"], "%d/%d" % (b["accepted"], c["accepted"]),
            "%s->%s" % (b["support"], c["support"]),
            "%.9g -> %.9g" % (b["candidate_xy_error"], c["candidate_xy_error"]),
            "%.9g -> %.9g" % (b["posterior_xy_error"], c["posterior_xy_error"])))
    print("reason changed: %s" % [e["case"] for e in cases if e["reason_changed"]])
    print("accepted changed: %s" % [e["case"] for e in cases if e["accepted_changed"]])
    print("wrote %s" % target)


if __name__ == "__main__":
    main()
