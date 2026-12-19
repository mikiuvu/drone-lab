"""@file summarize_baseline.py
@brief Build the machine-readable version/acceptance/shutdown records and the ToF input
coverage record for the landing baseline evidence package.
@note Reads the run directory and the task work records; writes two JSON files next to the
package README.
"""

import collections
import hashlib
import json
from pathlib import Path

RUN = Path(r"D:\Robomaster code\drone\simulation\runtime\run_20261025_133204")
WORK = Path(r"D:\Robomaster code\drone\work\landing-current-20261025")
HERE = Path(__file__).resolve().parents[1]

TRIAL = {
    "command": ("wsl -d Ubuntu-22.04 --exec /usr/bin/env DRONE_RECORD_LANDING_INPUT=1 /usr/bin/python3 "
                "'/mnt/d/Robomaster code/drone/simulation/tests/bounded_trial.py' "
                "--map '/mnt/d/Robomaster code/drone/simulation/maps/rmuc_2027.json' "
                "--sim-seconds 220 --mission team_contact"),
    "exit_code": 0,
}
SHUTDOWN = {"checked_by": "build/rmuc2027/verify_shutdown.py", "manager_stopped": True, "alive": [],
            "leftover_pgrep": "no match (exit 1) for gz sim|px4|drone_companion_runner|team_coordinator|sensor_gateway|evaluate_linux"}
PHYSICS = {
    "world_sdf": "<physics name=\"calibration_physics\" type=\"ignored\"><max_step_size>0.001</max_step_size>"
                 "<real_time_factor>1</real_time_factor></physics>",
    "plugin": "<plugin filename=\"gz-sim-physics-system\" name=\"gz::sim::systems::Physics\" />",
    "engine_selection": "world.sdf 未在 <physics> 中声明引擎，Physics 插件也未传 engine 参数，"
                        "使用该插件默认引擎；<physics type=\"ignored\"> 表示该配置档名不选择引擎。",
    "gravity": "0 0 -9.80665",
}
HOST_BINARIES = {
    "drone_companion_runner": {"sha256": "50ed6d639332456276c84097e3a39a7fbccfa4296db8657fd71c1a9be7b10721",
                               "rebuilt_from_current_source": True,
                               "note": "relinked from current source before the trial"},
    "team_coordinator": {"sha256": "e6b4fab91e97775f5b7a5f4fc2a8887f5c54463cc60d586717699155f2595765",
                         "rebuilt_from_current_source": False,
                         "note": "cmake reported up-to-date; no recompile, binary unchanged"},
}
SENSORS = {
    "manager_command": [
        "/home/devcontainers/drone-sim/build-sensors/sensor_gateway",
        "--runtime-dir", "<run_dir>/camera",
        "--vehicle-count", "4",
    ],
    "noise_arguments_passed": [],
    "profile": "sensor_gateway 自带缺省剖面；未传任何研究噪声参数，不是 nominal 噪声实验。",
    "binary": {
        "path": "/home/devcontainers/drone-sim/build-sensors/sensor_gateway",
        "sha256": "ec820dbc836b65aea230182033d227d0a36c86628c67ebfb752b9f445ef0d311",
        "bytes": 1518960,
        "mtime": "2026-10-06 05:18:33.355898026 +0800",
        "rebuilt_from_current_source": False,
    },
    "binary_usage_defaults": {
        "tof-noise-std-m": 0.003,
        "tof-invalid-probability": 0.03,
        "tof-mixed-pixel-probability": 0.05,
        "tof-mixed-pixel-threshold-m": 0.10,
        "seed": "0x544f465f53494d",
    },
    "binary_usage_probe": {
        "command": "/home/devcontainers/drone-sim/build-sensors/sensor_gateway --help",
        "exit_code": 2,
        "exit_code_note": "Configure 帮助约定；该次记录实际退出码，不视为失败。",
        "stdout": [
            "sensor_gateway [options]",
            "  --runtime-dir PATH",
            "  --tof-topic TEMPLATE   default /simulation/vehicle_{i}/tof_{s}/depth_image",
            "  --camera-topic TEMPLATE default /simulation/vehicle_{i}/camera/image",
            "  --udp-host IPv4        default 127.0.0.1",
            "  --udp-base-port N      default 16000",
            "  --tof-noise-std-m M    default 0.003",
            "  --tof-invalid-probability P default 0.03",
            "  --tof-mixed-pixel-probability P default 0.05",
            "  --tof-mixed-pixel-threshold-m M default 0.10",
            "  --seed N                default 0x544f465f53494d",
        ],
    },
    "binary_usage_missing_options": [
        "--tof-range-sigma-per-m", "--tof-bias-bound-m", "--tof-scale-bound",
        "--tof-frame-bias-std-m", "--tof-research-schema",
    ],
    "source_working_tree_sha256": {
        "simulation/gazebo/src/sensor_gateway.cc": "9E45254B0D3BAD6429310D6712AEB663FF9588C477F355515768D47BB63BB679",
        "simulation/research/tof_error_model.hpp": "149F752C9C386C0F3ECCDF6616584087AA32742E66B7D3407B6751C17B7CFFCA",
    },
    "shared_defaults_in_current_source": {
        "kDefaultTofNoiseStdM": 0.003,
        "kDefaultTofDropProbability": 0.03,
        "kDefaultTofMixedPixelProbability": 0.05,
        "kDefaultTofMixedPixelThresholdM": 0.10,
        "kDefaultTofMinRangeM": 0.02,
        "tofMaxM": 4.0,
        "tofRangeSigmaPerM": 0.0,
        "tofBiasBoundM": 0.0,
        "tofScaleBound": 0.0,
        "tofFrameBiasStdM": 0.0,
    },
    "note": ("as-run 二进制（2026-10-06）早于当前源码；其自身 usage 未列出 range-sigma/bias/scale/"
             "frame-bias 选项，说明该二进制只做白噪声、失效与混合像素处理。当前源码把这些项作为共享"
             "缺省加入且默认 0.0。两者可核范围仅限此处记录，未重建二进制。"),
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    mapping = json.loads((RUN / "map.json").read_text(encoding="utf-8"))
    mission = mapping["team_mission"]
    summary = {
        "run": RUN.name,
        "run_dir": str(RUN),
        "trial": TRIAL,
        "bounded_trial": json.loads((RUN / "bounded_trial.json").read_text(encoding="utf-8")),
        "team_status": {key: json.loads((RUN / "team_status.json").read_text(encoding="utf-8"))[key]
                        for key in ("aborted", "complete", "phase", "mission_phase", "reason",
                                    "flight_elapsed_s", "completed", "skipped")},
        "acceptance": json.loads((WORK / "team-physical-validation.json").read_text(encoding="utf-8")),
        "shutdown": SHUTDOWN,
        "physics": PHYSICS,
        "host_binaries": HOST_BINARIES,
        "sensors": SENSORS,
        "configuration": {key: mission[key] for key in
                          ("landing_alignment_height_m", "descent_speed_mps", "landing_order",
                           "landing_alignment_tolerance_m", "landing_alignment_stable_s",
                           "landing_require_structural", "bounded_landing_relocalization",
                           "home_ground_z_m")},
        "terrain": {name: sha256(Path(r"D:\Robomaster code\drone\simulation\models\terrain\rmuc_2027") / name)
                    for name in ("terrain.sah.rmtmap", "terrain.sah.rmtmap.manifest.json",
                                 "terrain_triangles.f32")},
    }
    (HERE / "baseline-summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    rows = []
    with (RUN / "companion_0.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("vehicle") == 0:
                rows.append(row)
    kinds = collections.Counter(row["kind"] for row in rows)
    tof = sorted((row for row in rows if row["kind"] == "tof_input"), key=lambda row: row["sim_time_us"])
    windows = {}
    for label, begin, end in (("108.5_111.5", 108_500_000, 111_500_000),
                              ("108.5_110.5", 108_500_000, 110_500_000),
                              ("110.0_111.5", 110_000_000, 111_500_000)):
        sel = [row for row in tof if begin <= row["sim_time_us"] <= end]
        valid = [sum(1 for cell in row["distance_m"] if cell > 0) for row in sel]
        windows[label] = {
            "frames": len(sel),
            "per_sensor": dict(collections.Counter(row["sensor"] for row in sel)),
            "max_valid_cells": max(valid) if valid else 0,
            "accepted_frames": sum(1 for row in sel if row.get("accepted")),
        }
    coverage = {
        "run": RUN.name,
        "vehicle": 0,
        "kinds": dict(kinds),
        "recorder": {
            "env": "DRONE_RECORD_LANDING_INPUT=1",
            "gate": "mission_phase in {LAND_ALL, COMPLETE} and team_enabled",
            "gate_opened_s": 80.917,
            "gate_closed_s": 145.333,
            "fields": sorted(tof[0].keys()) if tof else [],
            "estimate_fields": sorted(tof[0]["estimate_before"].keys()) if tof else [],
            "peers_per_frame": len(tof[0]["peers"]) if tof else 0,
        },
        "coverage_note": ("记录自 mission_phase=LAND_ALL 起，不含起飞与巡航段，也不含估计器内部缓存与"
                          "线性化中间量；estimate_before/after 可定位单次错误更新，不是逐位完整 EKF 重放输入。"),
        "tof_input_span_s": [tof[0]["sim_time_us"] / 1e6, tof[-1]["sim_time_us"] / 1e6] if tof else None,
        "tof_input_frames": len(tof),
        "windows": windows,
    }
    (HERE / "tof-input-coverage.json").write_text(
        json.dumps(coverage, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"summary": str(HERE / "baseline-summary.json"),
                      "coverage": str(HERE / "tof-input-coverage.json"),
                      "kinds": dict(kinds), "windows": windows}, ensure_ascii=False))


if __name__ == "__main__":
    main()
