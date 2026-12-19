"""本地解析、命令构造与输入完整性检查；不调用板端入口。"""
import hashlib
import json
import runpy
import shlex
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
driver = HERE / "run_board_coexistence_phase.py"
module = runpy.run_path(str(driver), run_name="local_check")
reference = json.loads((ROOT / "work/tof-bvh-sah-20261024/board-co-cand/manifest.json").read_text(encoding="utf-8"))
inputs = reference["inputs"]
binary = HERE / "build-riscv64/phase_replay_riscv"
digest = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert digest(binary) == "ddf437284709e62c28274fdbaf1faf0c29426d75d4cb479520a47ef78d07f5a8"
assets = {}
for key in ("npu_forward_runner", "model.cvimodel", "terrain.rmtmap", "truth.jsonl", "timing_frame.bin"):
    item = inputs[key]
    actual = digest(item["path"])
    assert actual == item["sha256"], key
    assets[key] = {"path": item["path"], "sha256": actual}
assert assets["npu_forward_runner"]["sha256"].startswith("59b0")
assert assets["model.cvimodel"]["sha256"].startswith("cc601")
files, commands = [], []
for seed in (2027, 4099, 6151):
    for mode, phase in (("sync", 0.0), ("phase", 1 / 3)):
        path = HERE.parent / "measurements" / f"{mode}-s{seed}.jsonl"
        header, *records = [json.loads(s) for s in path.read_text(encoding="utf-8").splitlines()]
        assert header["seed"] == seed and header["start_s"] == 7 and header["seconds"] == 9.99
        assert header["tof_hz"] == 15 and header["vehicles"] == 1 and header["profile"] == "nominal"
        assert header.get("tof_phase_frac", 0) == phase
        assert len(records) == 450 and Counter(r["sensor"] for r in records) == {0: 150, 1: 150, 2: 150}
        expected = [(round((7 + (i + sensor * phase) / 15) * 1e6), i, sensor) for i in range(150) for sensor in range(3)]
        assert [(r["sim_time_us"], r["i"], r["sensor"]) for r in records] == expected
        assert all(r["vehicle"] == 0 and len(r["distance_m"]) == len(r["valid"]) == 64 for r in records)
        assert all(7000000 <= r["sim_time_us"] <= 16990000 for r in records)
        assert expected[-1][0] <= 16990000 < round((7 + 150 / 15) * 1e6)
        files.append({"path": str(path.relative_to(ROOT)), "sha256": digest(path), "seed": seed,
                      "phase": phase, "frames": len(records), "per_sensor": [150] * 3,
                      "first_stamp_us": records[0]["sim_time_us"], "last_stamp_us": records[-1]["sim_time_us"],
                      "ticks": 1000, "start_s": 7, "seconds": 9.99, "schedule_match": True})
        if seed != 2027:
            continue
        argv = [str(driver), "--localization-binary", str(binary), "--measurements", str(path),
                "--npu-runner", assets["npu_forward_runner"]["path"], "--model", assets["model.cvimodel"]["path"],
                "--map", assets["terrain.rmtmap"]["path"], "--trajectory", assets["truth.jsonl"]["path"],
                "--timing-frame", assets["timing_frame.bin"]["path"], "--output", str(HERE / "runs" / mode),
                "--tof-phase-frac", str(phase), "--start", "7", "--seconds", "9.99", "--eval-start", "3",
                "--tof-hz", "15", "--seed", "2027", "--vehicles", "1", "--paced", "1",
                "--iters", "40", "--warmup", "5", "--my-color", "2", "--image-width", "640",
                "--image-height", "480", "--input-write", "direct"]
        sys.argv = argv
        args = module["parse_args"]()
        assert args.tof_phase_frac == phase and args.seconds == 9.99
        for branch in ("solo", "co"):
            cmd = module["build_localization_command"]("/local/phase_replay_riscv", "/local/map", "/local/truth", "/local/" + path.name, "/local/" + branch + ".json", "/local/" + branch + "-events.jsonl", args)
            tokens = shlex.split(cmd)
            assert tokens.count("--tof-phase-frac") == 1
            assert tokens[tokens.index("--tof-phase-frac") + 1] == str(phase)
            npu = module["build_npu_command"]("/local/npu_forward_runner", "/local/model", "/local/frame", "/local/output", "/local/events", args)
            nt = shlex.split(npu)
            for flag, value in (("--iters", "40"), ("--warmup", "5"), ("--my-color", "2"), ("--image-width", "640"), ("--image-height", "480"), ("--input-write", "direct")):
                assert nt[nt.index(flag) + 1] == value
            assert "--tof-phase-frac" not in nt
            commands.append({"mode": mode, "branch": branch, "loc": cmd, "npu": npu, "argv": argv})
result = {"status": "ready-local", "binary_sha256": digest(binary), "driver_sha256": digest(driver),
          "assets": assets, "measurements": files, "commands": commands, "board_executed": False}
out = HERE / "local-ready.json"
out.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
print(f"PASS: 4 loc commands; 6 files x 450 frames; assets match; evidence {out}")
