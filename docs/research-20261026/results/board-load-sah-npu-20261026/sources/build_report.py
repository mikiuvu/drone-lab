from __future__ import annotations

import datetime as dt
import hashlib
import json
import re
from pathlib import Path


HERE = Path(__file__).resolve().parent
REPORT_ROOT = HERE.parent if HERE.name == "sources" else HERE
ROOT = REPORT_ROOT.parents[3]
if not (ROOT / "scripts/run_board_coexistence.py").is_file():
    raise SystemExit(f"unexpected repository root: {ROOT}")

P5A = "raw/phase5/algorithm-full"
P5 = "raw/phase5"
P6 = "raw/phase6"
P7 = "raw/phase7"
HOST = "raw/host"

SAH_MAP_SHA256 = "97c4700f0225c21f7d50f19362a382adbc8333e3fbf045a86139de0fd26fedb6"
OLD_MAP_SHA256 = "fe0c3b9dc13444feefa8c2a75ad630d33314f4fe715b1835cd1c999bef03dceb"
LOC_BINARY_SHA256 = "db3146a0caca4e01e16426bba04f449e58696ea08c40415fe64488c31c13d0f0"
NPU_RUNNER_SHA256 = "849391a17808fbf88f9b72af717fdd69be0028b77bb825053861a6d6def3ead4"
LEGACY_RUNNER_SHA256 = "55bb42cd5fd2b37a567cbe466e92edc1457e4106a6e8d3d905cd921be7c24666"
SOURCE_REVISION = "ec058584f7c29b7df6200a6149641b539e15f2be"
EQUIVALENCE_SHA256 = "ed2a87f36ea71bbba07b8b1d834e7dcd7edff943562d64284a7724c43281a875"
TRACE_SHA256 = "7d17b90140ec982a1d5d47055118c196150045f080aaea3443bc4927206c2c12"

PROVENANCE = {
    f"{P5A}/algorithm-full-analysis.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/algorithm-full-analysis.json",
    f"{P5A}/manifest.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/algorithm-full/manifest.json",
    f"{P5A}/camera-5hz.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/algorithm-full/camera-5hz.json",
    f"{P5A}/camera-15hz.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/algorithm-full/camera-15hz.json",
    f"{P5A}/camera-30hz.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/algorithm-full/camera-30hz.json",
    f"{P5A}/sustained-15hz.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/algorithm-full/sustained-15hz.json",
    f"{P5}/coexistence-analysis.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/coexistence-analysis.json",
    f"{P5}/coexistence/manifest.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/coexistence/manifest.json",
    f"{P5}/coexistence/solo-loc.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/coexistence/solo-loc.json",
    f"{P5}/coexistence/co-loc.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/coexistence/co-loc.json",
    f"{P5}/coexistence/solo-output.bin.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/coexistence/solo-output.bin.json",
    f"{P5}/coexistence/co-output.bin.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/runs/coexistence/co-output.bin.json",
    f"{P5}/board-auth-identity.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/phase5-board-auth-identity.json",
    f"{P5}/npu-util-probe.json": "work/uwb-free-validation-20261026/board/phase5-ssh-auth-20261026/board-phase5-npu-util-probe.json",
    f"{P6}/build-receipt.json": "work/uwb-free-validation-20261026/board/phase6-npu-rebuild/build-receipt.json",
    f"{P6}/test-receipt.json": "work/uwb-free-validation-20261026/board/phase6-npu-rebuild/phase6-test-receipt.json",
    f"{P6}/cleanup-recheck.json": "work/uwb-free-validation-20261026/board/phase6-npu-rebuild/cleanup-recheck.json",
    f"{P6}/runs/20261026-192141/manifest.json": "work/uwb-free-validation-20261026/board/phase6-npu-rebuild/runs/20261026-192141/manifest.json",
    f"{P6}/runs/20261026-192141/co-loc.json": "work/uwb-free-validation-20261026/board/phase6-npu-rebuild/runs/20261026-192141/co-loc.json",
    f"{P6}/runs/20261026-192141/solo-output.bin.json": "work/uwb-free-validation-20261026/board/phase6-npu-rebuild/runs/20261026-192141/solo-output.bin.json",
    f"{P6}/runs/20261026-192141/co-output.bin.json": "work/uwb-free-validation-20261026/board/phase6-npu-rebuild/runs/20261026-192141/co-output.bin.json",
    f"{P7}/receipt.json": "work/uwb-free-validation-20261026/board/phase7-sah-map/phase7-receipt.json",
    f"{P7}/summary.json": "work/uwb-free-validation-20261026/board/phase7-sah-map/phase7-summary.json",
    f"{P7}/solo/manifest.json": "work/uwb-free-validation-20261026/board/phase7-sah-map/runs/20261026-192612/solo/manifest.json",
    f"{P7}/solo/solo-loc.json": "work/uwb-free-validation-20261026/board/phase7-sah-map/runs/20261026-192612/solo/solo-loc.json",
    f"{P7}/solo/solo-samples.jsonl": "work/uwb-free-validation-20261026/board/phase7-sah-map/runs/20261026-192612/solo/solo-samples.jsonl",
    f"{P7}/co/manifest.json": "work/uwb-free-validation-20261026/board/phase7-sah-map/runs/20261026-192612/co/manifest.json",
    f"{P7}/co/co-loc.json": "work/uwb-free-validation-20261026/board/phase7-sah-map/runs/20261026-192612/co/co-loc.json",
    f"{P7}/co/co-output.bin.json": "work/uwb-free-validation-20261026/board/phase7-sah-map/runs/20261026-192612/co/co-output.bin.json",
    f"{P7}/co/co-samples.jsonl": "work/uwb-free-validation-20261026/board/phase7-sah-map/runs/20261026-192612/co/co-samples.jsonl",
    f"{HOST}/equivalence-receipt.json": "work/uwb-free-validation-20261026/tof-performance-review/map-only-probe/equivalence-receipt.json",
    f"{HOST}/RESULTS.md": "work/uwb-free-validation-20261026/tof-performance-review/map-only-probe/RESULTS.md",
    f"{HOST}/median.trace.jsonl": "work/uwb-free-validation-20261026/tof-performance-review/map-only-probe/runs/median.trace.jsonl",
    f"{HOST}/sah.trace.jsonl": "work/uwb-free-validation-20261026/tof-performance-review/map-only-probe/runs/sah.trace.jsonl",
    "sources/rmuc_2027.json": "simulation/maps/rmuc_2027.json",
    "sources/terrain.sah.rmtmap.manifest.json": "simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap.manifest.json",
    "sources/toolchain.json": "config/toolchain.json",
}

EXTERNAL_SOURCES = [
    ("build/board-coexistence-riscv64/loc/board_localization_replay", LOC_BINARY_SHA256, "localization binary used by every board localization run"),
    ("build/board-localization-20261024/terrain_rmuc2027.rmtmap", OLD_MAP_SHA256, "old median BVH map; 40 MB, not copied"),
    ("simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap", SAH_MAP_SHA256, "current SAH BVH map; 40 MB, not copied"),
    ("build/localization-realtime-host/recompute/frames.jsonl", "ee7ca242a004e7aff7e6f44b8d071e29db85511e6680fd8e72a5a4a1e94729f5", "ToF measurement replay input"),
    ("simulation/runtime/run_20261016_215504/truth_evaluation_only.jsonl", "245328ffa0a9c9afd68b72ca09754f258128549fae1f7e4138cd335d66cd54aa", "trajectory fixture and offline evaluation truth"),
    ("build/npu-handoff/tpumlir-opt-20261024/quantinput/infantry_v8n_cv181x_BF16_quantinput.cvimodel", "dab544c5f8ff986d2afd937b7b9211ea10e4854546a097d6289d02df6e531d88", "BF16 model; 7.6 MB, not copied"),
    ("build/npu-handoff/tpumlir/armor_frame_rgb.bin", "62c47fe710194f8382e7e9252e27ac7c345f48163abe97fe21dec7c7a42e432f", "offline RGB frame replayed 40 times"),
    ("build/nano-algorithms/algorithm_load_test", "7504d47064aba51de2ab46beedca00f96aacb1895815374b7a3ec0cb155f1fbd", "algorithm replay binary"),
    (f"{PROVENANCE[f'{P6}/build-receipt.json'].rsplit('/', 1)[0]}/npu_forward_runner", NPU_RUNNER_SHA256, "clean-source NPU runner built at ec05858"),
]


def load(relpath: str) -> dict:
    return json.loads((REPORT_ROOT / relpath).read_text(encoding="utf-8"))


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def read_rc(relpath: str) -> int:
    return int((REPORT_ROOT / relpath).read_text(encoding="utf-8").strip())


_DOCS: dict[str, dict] = {}


def doc(relpath: str) -> dict:
    if relpath not in _DOCS:
        _DOCS[relpath] = load(relpath)
    return _DOCS[relpath]


def parse_pointer(pointer: str) -> list[tuple[str, object]]:
    """Split a dotted pointer into ("key", name) and ("index", int) steps.

    Keys containing dots are written as ["model.cvimodel"] so that file names
    in the raw manifests stay unambiguous.
    """
    steps: list[tuple[str, object]] = []
    index = 0
    length = len(pointer)
    while index < length:
        char = pointer[index]
        if char == ".":
            index += 1
            continue
        if char == "[":
            end = pointer.find("]", index)
            if end < 0:
                raise ValueError(f"unterminated bracket in {pointer!r}")
            inner = pointer[index + 1:end]
            if len(inner) >= 2 and inner[0] == inner[-1] and inner[0] in "\"'":
                steps.append(("key", inner[1:-1]))
            else:
                steps.append(("index", int(inner)))
            index = end + 1
            continue
        end = index
        while end < length and pointer[end] not in ".[":
            end += 1
        steps.append(("key", pointer[index:end]))
        index = end
    if not steps:
        raise ValueError(f"empty pointer {pointer!r}")
    return steps


def resolve(node, pointer: str):
    for kind, value in parse_pointer(pointer):
        if kind == "index":
            node = node[value]
        elif isinstance(node, list):
            node = node[int(value)]
        else:
            if value not in node:
                raise KeyError(f"{pointer}: missing {value}")
            node = node[value]
    return node


TRACE: list[dict] = []


def trace(table: str, row: str, metric: str, relpath: str, pointer: str, note: str | None = None):
    value = resolve(doc(relpath), pointer)
    entry = {
        "table": table,
        "row": row,
        "metric": metric,
        "file": relpath,
        "pointer": pointer,
        "value": value,
    }
    if note:
        entry["note"] = note
    TRACE.append(entry)
    return value


phase5_analysis = load(f"{P5A}/algorithm-full-analysis.json")
phase5_co = load(f"{P5}/coexistence-analysis.json")
phase6_receipt = load(f"{P6}/test-receipt.json")
phase6_build = load(f"{P6}/build-receipt.json")
phase7_receipt = load(f"{P7}/receipt.json")
phase7_summary = load(f"{P7}/summary.json")
phase7_solo_manifest = load(f"{P7}/solo/manifest.json")
phase7_co_manifest = load(f"{P7}/co/manifest.json")
host = load(f"{HOST}/equivalence-receipt.json")

PROFILE_FILES = [
    ("5 Hz", f"{P5A}/camera-5hz.json", 0),
    ("15 Hz", f"{P5A}/camera-15hz.json", 1),
    ("30 Hz", f"{P5A}/camera-30hz.json", 2),
    ("sustained 15 Hz", f"{P5A}/sustained-15hz.json", 3),
]

profiles = []
for label, relpath, index in PROFILE_FILES:
    source = phase5_analysis["profiles"][index]
    profile = {
        "profile": source["profile"],
        "profile_file": relpath,
        "requested_camera_hz": source["requested_camera_hz"],
        "elapsed_s": source["elapsed_s"],
        "achieved_camera_hz": source["achieved_camera_hz"],
        "completed_ticks": source["completed_ticks"],
        "skipped_ticks": source["skipped_ticks"],
        "deadline_misses": source["deadline_misses"],
        "process_cpu_percent": source["process_cpu_percent"],
        "process_cpu_seconds": source["process_cpu_seconds"],
        "peak_rss_kib": source["peak_rss_kib"],
        "tick_work_mean_ms": source["tick_work_mean_ms"],
        "tick_work_p99_ms": source["tick_work_p99_ms"],
        "tick_work_max_ms": source["tick_work_max_ms"],
        "vision_submitted": source["vision_submitted"],
        "vision_completed": source["vision_completed"],
        "vision_pending_replaced": source["vision_pending_replaced"],
        "vision_detect_pnp_mean_ms": source["vision_detect_pnp_mean_ms"],
        "vision_detect_pnp_p99_ms": source["vision_detect_pnp_p99_ms"],
        "periodic_model_ready": source["periodic_model_ready"],
        "periodic_samples": source["periodic_samples"],
        "periodic_event_count": source["periodic_event_count"],
        "periodic_reject": source["periodic_reject"],
        "temp_first_c": source["temp_first_c"],
        "temp_last_c": source["temp_last_c"],
        "available_mem_kib_min": source["available_mem_kib_min"],
        "stopped_early": source["stopped_early"],
    }
    profiles.append(profile)
    trace("5", label, "requested_camera_hz", relpath, "camera_hz")
    trace("5", label, "achieved_camera_hz", relpath, "vision_pipeline.completed",
          "derived: completed vision frames divided by elapsed_s")
    trace("5", label, "elapsed_s", relpath, "elapsed_s")
    trace("5", label, "completed_ticks", relpath, "completed_ticks")
    trace("5", label, "process_cpu_percent", relpath, "process_cpu_percent")
    trace("5", label, "peak_rss_kib", relpath, "peak_rss_kib")
    trace("5", label, "tick_work_p99_ms", relpath, "tick_work.p99_ms")
    trace("5", label, "tick_work_max_ms", relpath, "tick_work.max_ms")
    trace("5", label, "deadline_misses", relpath, "deadline_misses")
    trace("5", label, "skipped_ticks", relpath, "skipped_ticks")
    trace("5", label, "vision_pending_replaced", relpath, "vision_pipeline.pending_replaced")
    trace("5", label, "vision_submitted", relpath, "vision_pipeline.submitted")
    trace("5", label, "vision_completed", relpath, "vision_pipeline.completed")
    trace("5", label, "vision_detect_pnp_mean_ms", relpath, "stages.vision_detect_pnp.mean_ms")
    trace("5", label, "vision_detect_pnp_p99_ms", relpath, "stages.vision_detect_pnp.p99_ms")
    trace("5", label, "temp_first_c", relpath, "resources[0].temperatures_c.thermal_zone0")
    trace("5", label, "temp_last_c", relpath, "resources[-1].temperatures_c.thermal_zone0")
    trace("5", label, "periodic_model_ready", relpath, "periodic_model_ready")
    trace("5", label, "periodic_samples", relpath, "periodic_samples")
    trace("5", label, "periodic_reject", relpath, "periodic_reject")
    trace("5", label, "periodic_background_completed", relpath, "periodic_background.completed")
    trace("5", label, "periodic_background_submitted", relpath, "periodic_background.submitted")
    trace("5", label, "motion_reset_error_m", relpath, "periodic_events[-1].reset_error_m")
    trace("5", label, "motion_reset_us", relpath, "periodic_events[-1].reset_boundary_us")

trace("5", "suite", "suite_exit_status", f"{P5A}/algorithm-full-analysis.json", "watch.suite_exit")
trace("5", "suite", "thermal_millideg_c_min", f"{P5A}/algorithm-full-analysis.json", "watch.thermal_millideg_c_min")
trace("5", "suite", "thermal_millideg_c_max", f"{P5A}/algorithm-full-analysis.json", "watch.thermal_millideg_c_max")
trace("5", "suite", "memavailable_kib_min", f"{P5A}/algorithm-full-analysis.json", "watch.memavailable_kib_min")
trace("5", "suite", "stop_reason", f"{P5A}/algorithm-full-analysis.json", "watch.stop_reason")
trace("5", "suite", "thermal_stop_rule", f"{P5A}/algorithm-full-analysis.json", "watch.stop_rules.thermal_millideg_c_ge")
trace("5", "suite", "mem_stop_rule", f"{P5A}/algorithm-full-analysis.json", "watch.stop_rules.memavailable_kib_le")
trace("5", "inputs", "armor_ppm_sha256", f"{P5A}/manifest.json", "inputs[0].sha256")
trace("5", "inputs", "guide_ppm_sha256", f"{P5A}/manifest.json", "inputs[1].sha256")
trace("5", "inputs", "terrain_f32_sha256", f"{P5A}/manifest.json", "inputs[2].sha256")
trace("5", "inputs", "poses_json_sha256", f"{P5A}/manifest.json", "inputs[3].sha256")
trace("5", "inputs", "algorithm_binary_sha256", f"{P5A}/manifest.json", "inputs[4].sha256")

PHASE5_TEMP_SOURCE = f"{P5}/coexistence-analysis.json"
phase5_temp = [
    int(trace("6.1", "phase5", "temp_min_millideg_c", PHASE5_TEMP_SOURCE, "cpu_and_memory.thermal_millideg_c_min")),
    int(trace("6.1", "phase5", "temp_max_millideg_c", PHASE5_TEMP_SOURCE, "cpu_and_memory.thermal_millideg_c_max")),
]
phase5_machine_busy = trace(
    "6.2", "phase5", "machine_busy_percent", PHASE5_TEMP_SOURCE,
    "cpu_and_memory.whole_run.machine_busy_percent_over_sampling_window",
)
phase6_co_temp = [
    trace("6.1", "phase6", "temp_min_millideg_c", f"{P6}/test-receipt.json", "resource_sampling.co_thermal_millideg_c.min"),
    trace("6.1", "phase6", "temp_max_millideg_c", f"{P6}/test-receipt.json", "resource_sampling.co_thermal_millideg_c.max"),
]
phase7_solo_temp = [
    min(phase7_solo_manifest["resource_summary"]["thermal_millideg_c"]),
    max(phase7_solo_manifest["resource_summary"]["thermal_millideg_c"]),
]
trace("6.1", "phase7-solo", "temp_range_millideg_c", f"{P7}/solo/manifest.json", "resource_summary.thermal_millideg_c",
      "range is min/max of this sampler array")
phase7_co_temp = [
    min(phase7_co_manifest["npu_resource_summary"]["thermal_millideg_c"]),
    max(phase7_co_manifest["npu_resource_summary"]["thermal_millideg_c"]),
]
trace("6.1", "phase7-co", "temp_range_millideg_c", f"{P7}/co/manifest.json", "npu_resource_summary.thermal_millideg_c",
      "range is min/max of this sampler array")


def localization_case(
    name: str,
    relpath: str,
    *,
    exit_status: int,
    temp_millideg_c: list[int],
    temp_scope: str,
    total_ms_override: float | None = None,
    attempted_mean_override: float | None = None,
) -> dict:
    report = load(relpath)
    tof = report["timing"]["tof_fuse_ms"]
    ticks = report["samples"]
    frames = report["tof"]["frames"]
    total_ms = tof["mean"] * ticks if total_ms_override is None else total_ms_override
    attempted_mean = total_ms / frames if attempted_mean_override is None else attempted_mean_override
    row = name
    trace("6.1", row, "wall_s", relpath, "loop.wall_s")
    trace("6.1", row, "samples", relpath, "samples")
    trace("6.1", row, "ticks_per_second", relpath, "loop.ticks_per_second")
    trace("6.1", row, "process_cpu_fraction_of_wall", relpath, "timing.cpu_fraction_of_wall")
    trace("6.1", row, "peak_rss_kib", relpath, "memory.peak_rss_kib")
    trace("6.1", row, "compute_over_budget_ticks", relpath, "timing.over_budget_ticks")
    trace("6.1", row, "schedule_deadline_misses", relpath, "timing.schedule_deadline_misses")
    trace("6.1", row, "max_schedule_lag_ms", relpath, "timing.schedule_lag_ms.max")
    trace("6.1", row, "tof_tick_p50_ms", relpath, "timing.tof_fuse_ms.p50")
    trace("6.1", row, "tof_tick_mean_ms", relpath, "timing.tof_fuse_ms.mean")
    trace("6.1", row, "tof_tick_p95_ms", relpath, "timing.tof_fuse_ms.p95")
    trace("6.1", row, "tof_attempted_frames", relpath, "tof.frames")
    trace("6.1", row, "tof_accepted_frames", relpath, "tof.fused_accepted")
    trace("6.1", row, "xy_rmse_m", relpath, "xy_rmse_m")
    trace("6.1", row, "max_xy_error_m", relpath, "max_xy_error_m")
    trace("6.1", row, "xy_valid_fraction", relpath, "xy_valid_fraction")
    trace("6.1", row, "input_fingerprint_fnv1a64", relpath, "measurement.input_fingerprint_fnv1a64")
    trace("6.1", row, "tof_fingerprint_fnv1a64", relpath, "measurement.tof_fingerprint_fnv1a64")
    trace("6.1", row, "map_load_s", relpath, "map.load_s")
    if total_ms_override is None:
        trace("6.1", row, "tof_total_fusion_ms", relpath, "timing.tof_fuse_ms.mean",
              "derived: per-tick mean multiplied by samples")
    return {
        "name": name,
        "report": relpath,
        "exit_status": exit_status,
        "wall_s": report["loop"]["wall_s"],
        "ticks": ticks,
        "ticks_per_second": report["loop"]["ticks_per_second"],
        "process_cpu_fraction_of_wall": report["timing"]["cpu_fraction_of_wall"],
        "process_cpu_user_plus_sys_s": report["timing"]["cpu_user_plus_sys_s"],
        "peak_rss_kib": report["memory"]["peak_rss_kib"],
        "compute_budget_ms": report["timing"]["budget_ms"],
        "compute_over_budget_ticks": report["timing"]["over_budget_ticks"],
        "schedule_deadline_misses": report["timing"]["schedule_deadline_misses"],
        "max_schedule_lag_ms": report["timing"]["schedule_lag_ms"]["max"],
        "tof_tick_mean_ms": tof["mean"],
        "tof_tick_p50_ms": tof["p50"],
        "tof_tick_p95_ms": tof["p95"],
        "tof_tick_p99_ms": tof["p99"],
        "tof_total_fusion_ms": total_ms,
        "tof_attempted_frames": frames,
        "tof_accepted_frames": report["tof"]["fused_accepted"],
        "tof_attempted_mean_ms": attempted_mean,
        "tof_percentile_scope": (
            "per-tick aggregation including ticks with zero ToF work; "
            "per-call percentiles are not available from this report"
        ),
        "xy_rmse_m": report["xy_rmse_m"],
        "max_xy_error_m": report["max_xy_error_m"],
        "xy_valid_fraction": report["xy_valid_fraction"],
        "input_fingerprint_fnv1a64": report["measurement"]["input_fingerprint_fnv1a64"],
        "tof_fingerprint_fnv1a64": report["measurement"]["tof_fingerprint_fnv1a64"],
        "map_path": report["map"]["path"],
        "map_load_s": report["map"]["load_s"],
        "map_triangles": report["map"]["triangles"],
        "temp_millideg_c_range": temp_millideg_c,
        "temp_millideg_c_scope": temp_scope,
    }


trace("6.1", "phase5-solo", "tof_total_fusion_ms", PHASE5_TEMP_SOURCE, "tof_fusion.solo_total_fusion_ms")
trace("6.1", "phase5-solo", "tof_attempted_mean_ms", PHASE5_TEMP_SOURCE, "tof_fusion.solo_mean_per_attempted_frame_ms",
      "total divided by attempted frames")
trace("6.1", "phase5-co", "tof_total_fusion_ms", PHASE5_TEMP_SOURCE, "tof_fusion.concurrent_total_fusion_ms")
trace("6.1", "phase5-co", "tof_attempted_mean_ms", PHASE5_TEMP_SOURCE, "tof_fusion.concurrent_mean_per_attempted_frame_ms",
      "total divided by attempted frames")

P5_CO_RUNS = f"{P5}/coexistence/manifest.json"


def phase5_run_exit(run: str) -> int:
    return int(doc(P5_CO_RUNS)["runs"][run]["exit_status"])


localization_runs = [
    localization_case(
        "phase5_old_map_solo_no_npu",
        f"{P5}/coexistence/solo-loc.json",
        exit_status=phase5_run_exit("solo_localization"),
        temp_millideg_c=phase5_temp,
        temp_scope="coexistence session sampler covering the solo and concurrent localization runs",
        total_ms_override=phase5_co["tof_fusion"]["solo_total_fusion_ms"],
        attempted_mean_override=phase5_co["tof_fusion"]["solo_mean_per_attempted_frame_ms"],
    ),
    localization_case(
        "phase5_old_map_coexistence",
        f"{P5}/coexistence/co-loc.json",
        exit_status=phase5_run_exit("concurrent_localization"),
        temp_millideg_c=phase5_temp,
        temp_scope="coexistence session sampler covering the solo and concurrent localization runs",
        total_ms_override=phase5_co["tof_fusion"]["concurrent_total_fusion_ms"],
        attempted_mean_override=phase5_co["tof_fusion"]["concurrent_mean_per_attempted_frame_ms"],
    ),
    localization_case(
        "phase6_new_helper_old_map_coexistence",
        f"{P6}/runs/20261026-192141/co-loc.json",
        exit_status=phase6_receipt["coexistence"]["localization_exit_status"],
        temp_millideg_c=phase6_co_temp,
        temp_scope="resource sampler range during the coexistence run (0.5 s interval)",
    ),
    localization_case(
        "phase7_new_helper_sah_solo",
        f"{P7}/solo/solo-loc.json",
        exit_status=phase7_summary["solo_localization"]["exit_status"],
        temp_millideg_c=phase7_solo_temp,
        temp_scope="resource sampler range during the solo localization run (0.5 s interval)",
    ),
    localization_case(
        "phase7_new_helper_sah_coexistence",
        f"{P7}/co/co-loc.json",
        exit_status=phase7_summary["coexistence"]["localization_exit_status"],
        temp_millideg_c=phase7_co_temp,
        temp_scope="resource sampler range during the coexistence run (0.5 s interval)",
    ),
]

loc_cases = {case["name"]: case for case in localization_runs}


def npu_case(name: str, relpath: str, *, exit_status: int, temp_scope: str) -> dict:
    report = load(relpath)
    stage = report["stage_ms"]
    row = name
    trace("6.2", row, "forward_ms_mean", relpath, "stage_ms.forward.mean")
    trace("6.2", row, "forward_ms_p95", relpath, "stage_ms.forward.p95")
    trace("6.2", row, "preprocess_ms_mean", relpath, "stage_ms.preprocess.mean")
    trace("6.2", row, "decode_ms_mean", relpath, "stage_ms.decode.mean")
    trace("6.2", row, "output_copy_ms_mean", relpath, "stage_ms.output_copy.mean")
    trace("6.2", row, "end_to_end_hz", relpath, "end_to_end.hz")
    trace("6.2", row, "process_cpu_percent_of_wall", relpath, "process_cpu.percent_of_wall")
    trace("6.2", row, "peak_rss_kb", relpath, "rss_kb.peak")
    trace("6.2", row, "thermal_millideg_c", relpath, "sampled_points_not_peaks.thermal_millideg_c")
    trace("6.2", row, "warmup", relpath, "warmup")
    trace("6.2", row, "iterations", relpath, "iterations")
    trace("6.3", row, "model_target", relpath, "model_target")
    trace("6.3", row, "pnp_ran", relpath, "pnp.ran")
    trace("6.3", row, "detection_count", relpath, "detection_count")
    return {
        "name": name,
        "report": relpath,
        "process_exit_status": exit_status,
        "model_target": report["model_target"],
        "model_version": [report["model_version_major"], report["model_version_minor"]],
        "runtime_library": report["runtime_library"],
        "warmup_calls_completed": report["warmup"],
        "measured_calls_completed": report["iterations"],
        "total_calls_completed": report["warmup"] + report["iterations"],
        "measured_forward_success_count": report["iterations"],
        "per_call_return_codes": (
            "runner JSON does not record per-call return codes; a non-zero CVI_NN_Forward throws "
            "inside npu_runtime.cpp, so completion of all calls plus process exit 0 is the "
            "available success evidence"
        ),
        "forward_ms": stage["forward"],
        "preprocess_ms": stage["preprocess"],
        "decode_ms": stage["decode"],
        "output_copy_ms": stage["output_copy"],
        "stage_sum_mean_ms": report["stage_sum_mean_ms"],
        "end_to_end": report["end_to_end"],
        "process_cpu_percent_of_wall": report["process_cpu"]["percent_of_wall"],
        "peak_rss_kb": report["rss_kb"]["peak"],
        "machine_cpu_busy_percent_during_run": report["machine_cpu"]["busy_percent"],
        "temp_millideg_c_range": report["sampled_points_not_peaks"]["thermal_millideg_c"],
        "temp_millideg_c_scope": temp_scope,
        "detection_count": report["detection_count"],
        "pnp_ran": report["pnp"]["ran"],
    }


npu_runs = [
    npu_case(
        "phase5_old_helper_solo",
        f"{P5}/coexistence/solo-output.bin.json",
        exit_status=phase5_run_exit("solo_npu"),
        temp_scope="inside-run sampler points recorded by the NPU process itself",
    ),
    npu_case(
        "phase5_old_helper_coexistence",
        f"{P5}/coexistence/co-output.bin.json",
        exit_status=phase5_run_exit("concurrent_npu"),
        temp_scope="inside-run sampler points recorded by the NPU process itself",
    ),
    npu_case(
        "phase6_new_helper_solo",
        f"{P6}/runs/20261026-192141/solo-output.bin.json",
        exit_status=phase6_receipt["solo_npu"]["exit_status"],
        temp_scope="resource sampler range during the solo NPU run (0.5 s interval)",
    ),
    npu_case(
        "phase6_new_helper_old_map_coexistence",
        f"{P6}/runs/20261026-192141/co-output.bin.json",
        exit_status=phase6_receipt["coexistence"]["npu_exit_status"],
        temp_scope="resource sampler range during the coexistence run (0.5 s interval)",
    ),
    npu_case(
        "phase7_new_helper_sah_coexistence",
        f"{P7}/co/co-output.bin.json",
        exit_status=phase7_summary["coexistence"]["npu_exit_status"],
        temp_scope="resource sampler range during the coexistence run (0.5 s interval)",
    ),
]

npu_cases = {case["name"]: case for case in npu_runs}


def overlap_case(loc_name: str, npu_name: str, machine_busy_override: float | None = None) -> dict:
    loc = load(loc_cases[loc_name]["report"])
    npu = load(npu_cases[npu_name]["report"])
    loc_rel = loc_cases[loc_name]["report"]
    npu_rel = npu_cases[npu_name]["report"]
    loc_begin, loc_end = loc["loop"]["begin_ns"], loc["loop"]["end_ns"]
    npu_begin, npu_end = npu["end_to_end"]["begin_ns"], npu["end_to_end"]["end_ns"]
    clipped = max(0, min(loc_end, npu_end) - max(loc_begin, npu_begin))
    row = npu_name
    trace("6.2-overlap", row, "localization_loop_s", loc_rel, "loop.wall_s")
    trace("6.2-overlap", row, "npu_measured_loop_s", npu_rel, "end_to_end.loop_wall_s")
    trace("6.2-overlap", row, "localization_begin_ns", loc_rel, "loop.begin_ns")
    trace("6.2-overlap", row, "localization_end_ns", loc_rel, "loop.end_ns")
    trace("6.2-overlap", row, "npu_begin_ns", npu_rel, "end_to_end.begin_ns")
    trace("6.2-overlap", row, "npu_end_ns", npu_rel, "end_to_end.end_ns")
    trace("6.2-overlap", row, "localization_process_cpu_percent", loc_rel, "timing.cpu_fraction_of_wall")
    trace("6.2-overlap", row, "npu_process_cpu_percent", npu_rel, "process_cpu.percent_of_wall")
    if machine_busy_override is None:
        trace("6.2-overlap", row, "machine_busy_percent", npu_rel, "machine_cpu.busy_percent")
        machine_scope = "/proc/stat sampling window recorded with the NPU process report"
    else:
        machine_scope = "whole-run sampling window recorded in the coexistence analysis"
    return {
        "localization_run": loc_name,
        "npu_run": npu_name,
        "localization_loop_s": loc["loop"]["wall_s"],
        "npu_measured_loop_s": npu["end_to_end"]["loop_wall_s"],
        "measured_overlap_s": clipped / 1e9,
        "npu_window_inside_localization_window": loc_begin <= npu_begin and npu_end <= loc_end,
        "localization_process_cpu_percent_of_wall": loc["timing"]["cpu_fraction_of_wall"] * 100,
        "npu_process_cpu_percent_of_wall": npu["process_cpu"]["percent_of_wall"],
        "machine_busy_percent": machine_busy_override if machine_busy_override is not None else npu["machine_cpu"]["busy_percent"],
        "machine_busy_percent_scope": machine_scope,
        "interpretation": (
            "each process percentage is measured over its own loop window; machine CPU is "
            "/proc/stat sampling around the NPU run only and is not NPU utilization"
        ),
    }


overlap = {
    "phase5_old_helper_old_map": overlap_case(
        "phase5_old_map_coexistence",
        "phase5_old_helper_coexistence",
        machine_busy_override=phase5_machine_busy,
    ),
    "phase6_new_helper_old_map": overlap_case(
        "phase6_new_helper_old_map_coexistence", "phase6_new_helper_old_map_coexistence"
    ),
    "phase7_new_helper_sah": overlap_case(
        "phase7_new_helper_sah_coexistence", "phase7_new_helper_sah_coexistence"
    ),
}

phase5_solo_case = loc_cases["phase5_old_map_solo_no_npu"]
phase6_co_case = loc_cases["phase6_new_helper_old_map_coexistence"]
phase7_solo_case = loc_cases["phase7_new_helper_sah_solo"]
phase7_co_case = loc_cases["phase7_new_helper_sah_coexistence"]


def map_case(case: dict, map_sha256: str, branch: str) -> dict:
    row = case["name"]
    for metric, pointer in (
        ("ticks_per_second", "loop.ticks_per_second"),
        ("cpu_fraction_of_wall", "timing.cpu_fraction_of_wall"),
        ("compute_over_budget_ticks", "timing.over_budget_ticks"),
        ("schedule_deadline_misses", "timing.schedule_deadline_misses"),
        ("max_schedule_lag_ms", "timing.schedule_lag_ms.max"),
        ("tof_tick_mean_ms", "timing.tof_fuse_ms.mean"),
        ("tof_tick_p95_ms", "timing.tof_fuse_ms.p95"),
        ("peak_rss_kib", "memory.peak_rss_kib"),
        ("map_load_s", "map.load_s"),
    ):
        trace("8.1", row, metric, case["report"], pointer)
    return {
        "report": case["report"],
        "wall_s": case["wall_s"],
        "ticks_per_second": case["ticks_per_second"],
        "process_cpu_fraction_of_wall": case["process_cpu_fraction_of_wall"],
        "compute_over_budget_ticks": case["compute_over_budget_ticks"],
        "schedule_deadline_misses": case["schedule_deadline_misses"],
        "max_schedule_lag_ms": case["max_schedule_lag_ms"],
        "tof_tick_mean_ms": case["tof_tick_mean_ms"],
        "tof_tick_p95_ms": case["tof_tick_p95_ms"],
        "tof_attempted_mean_ms": case["tof_attempted_mean_ms"],
        "peak_rss_kib": case["peak_rss_kib"],
        "map_sha256": map_sha256,
        "map_load_s": case["map_load_s"],
        "accepted_frames": f"{case['tof_accepted_frames']}/{case['tof_attempted_frames']}",
        "branch": branch,
    }


map_causality = {
    "fixed_inputs": {
        "localization_binary_sha256": LOC_BINARY_SHA256,
        "npu_helper_sha256": phase6_receipt["build"]["binary_sha256"],
        "model_sha256": resolve(phase6_receipt, 'inputs.local["model.cvimodel"].sha256'),
        "timing_frame_sha256": resolve(phase6_receipt, 'inputs.local["timing_frame.bin"].sha256'),
        "truth_sha256": resolve(phase6_receipt, 'inputs.local["truth.jsonl"].sha256'),
        "measurements_sha256": resolve(phase6_receipt, 'inputs.local["measurements.jsonl"].sha256'),
        "parameters": phase7_receipt["experiment"]["unchanged_parameters"],
    },
    "solo_old_map_phase5_no_npu": map_case(phase5_solo_case, OLD_MAP_SHA256, "phase5 solo, no NPU"),
    "solo_sah_phase7": map_case(phase7_solo_case, SAH_MAP_SHA256, "phase7 solo"),
    "coexistence_old_map_phase6": map_case(phase6_co_case, OLD_MAP_SHA256, "phase6 coexistence"),
    "coexistence_sah_phase7": map_case(phase7_co_case, SAH_MAP_SHA256, "phase7 coexistence"),
    "core_projection_equal_to_phase6_old_map": phase7_co_manifest["localization_core_equal_to_phase6_old_map"],
    "core_projection_sha256": phase7_co_manifest["localization_comparison_to_phase6_old_map"]["core_projection_sha256"],
    "realtime_pass": False,
    "not_established": [
        "100 Hz real-time operation without deadline misses",
        "per-call ToF fusion percentiles",
    ],
}

for metric, pointer in (
    ("phase6_model_sha256", 'inputs.local["model.cvimodel"].sha256'),
    ("phase6_frame_sha256", 'inputs.local["timing_frame.bin"].sha256'),
    ("phase6_truth_sha256", 'inputs.local["truth.jsonl"].sha256'),
    ("phase6_measurements_sha256", 'inputs.local["measurements.jsonl"].sha256'),
    ("phase6_old_map_sha256", 'inputs.local["terrain.rmtmap"].sha256'),
    ("phase6_localization_binary_sha256", 'inputs.local["board_localization_replay"].sha256'),
    ("phase6_npu_helper_sha256", "build.binary_sha256"),
):
    trace("8.1-fixed-inputs", "phase6", metric, f"{P6}/test-receipt.json", pointer)

trace("8", "phase7", "map_sha256", f"{P7}/summary.json", "map.new_sha256")
trace("8", "phase7", "old_map_sha256", f"{P7}/summary.json", "map.old_sha256")
trace("8", "phase7", "core_projection_equal", f"{P7}/co/manifest.json", "localization_core_equal_to_phase6_old_map")
trace("8", "phase7", "core_projection_sha256", f"{P7}/co/manifest.json",
      "localization_comparison_to_phase6_old_map.core_projection_sha256")
trace("8", "phase7", "coexistence_npu_output_sha256", f"{P7}/summary.json", "coexistence.npu_output_sha256")

for metric, pointer in (
    ("trace_rows", "trace_coverage.rows"),
    ("tof_call_rows", "trace_coverage.tof_call_rows"),
    ("tick_rows", "trace_coverage.tick_rows"),
    ("median_trace_sha256", "runs[0].trace.sha256"),
    ("sah_trace_sha256", "runs[1].trace.sha256"),
    ("trace_bytes_each", "runs[0].trace.bytes"),
    ("compare_exit", "compare.exit"),
    ("cmp_exit", "cmp.exit"),
    ("trace_byte_identical", "equivalence.trace_byte_identical"),
    ("first_difference", "equivalence.first_difference"),
    ("host_build_revision", "repo_head"),
    ("board_cross_check_binary_sha256", "calibration_vs_board.board_binary_sha256"),
):
    trace("8.2", "host", metric, f"{HOST}/equivalence-receipt.json", pointer)

equivalence = {
    "receipt": f"{HOST}/equivalence-receipt.json",
    "receipt_bytes": (REPORT_ROOT / f"{HOST}/equivalence-receipt.json").stat().st_size,
    "receipt_sha256": EQUIVALENCE_SHA256,
    "host_build_source_revision": host["repo_head"],
    "scope": host["scope"],
    "trace_binary_sha256": host["binary"]["sha256"],
    "trace_rows": host["trace_coverage"]["rows"],
    "tof_call_rows": host["trace_coverage"]["tof_call_rows"],
    "tick_rows": host["trace_coverage"]["tick_rows"],
    "median_trace_sha256": host["runs"][0]["trace"]["sha256"],
    "sah_trace_sha256": host["runs"][1]["trace"]["sha256"],
    "trace_bytes_each": host["runs"][0]["trace"]["bytes"],
    "compare_exit": host["compare"]["exit"],
    "compare_stdout": " / ".join(host["compare"]["stdout"]),
    "cmp_exit": host["cmp"]["exit"],
    "first_difference": host["equivalence"]["first_difference"],
    "trace_byte_identical": host["equivalence"]["trace_byte_identical"],
    "summary_fields_equal": host["equivalence"]["summary_fields_equal"],
    "summary_fields_differing": host["equivalence"]["summary_fields_differing"],
    "board_cross_check": {
        "board_binary_sha256": host["calibration_vs_board"]["board_binary_sha256"],
        "equal_counts": host["calibration_vs_board"]["equal_counts"],
        "equal_flags": host["calibration_vs_board"]["equal_flags"],
        "numeric_deltas": host["calibration_vs_board"]["numeric_deltas"],
        "scope": "board reports summary fields only; the per-call and per-tick trace is host-only",
    },
    "limitations": host["limits"],
}

trace("3", "build", "git_head", f"{P6}/build-receipt.json", "source_revision.git_head")
trace("3", "build", "started_utc", f"{P6}/build-receipt.json", "build.started_utc")
trace("3", "build", "finished_utc", f"{P6}/build-receipt.json", "build.finished_utc")
trace("3", "build", "exit_status", f"{P6}/build-receipt.json", "build.exit_status")
trace("3", "build", "compiler", f"{P6}/build-receipt.json", "toolchain.compiler")
trace("3", "build", "runner_sha256", f"{P6}/build-receipt.json", "output.sha256")
trace("3", "build", "runner_elf", f"{P6}/build-receipt.json", "output.elf")
trace("3", "build", "runner_interpreter", f"{P6}/build-receipt.json", "output.interpreter")
trace("3", "build", "runner_bytes", f"{P6}/build-receipt.json", "output.bytes")
trace("3", "build", "forward_failure_policy", f"{P6}/build-receipt.json", "output.forward_failure_policy")
trace("3", "build", "source_file_sha256", f"{P6}/build-receipt.json", "source_revision.files[0].sha256")
trace("3", "build", "sdk_header_sha256", f"{P6}/build-receipt.json", "source_revision.sdk_header_origin.files[0].sha256")

npu_execution = {
    "model_target": "cv181x",
    "model_version": [1, 4],
    "runtime_library": phase6_receipt["board"]["libcviruntime"]["path"],
    "runtime_library_sha256": phase6_receipt["board"]["libcviruntime"]["sha256"],
    "device_node": "/dev/cvi-tpu0",
    "device_major_minor": "246:0",
    "device_driver": "soph_tpu",
    "cvi_symbols": phase6_build["output"]["cvi_symbol_strings"],
    "forward_failure_policy": phase6_build["output"]["forward_failure_policy"],
    "cpu_fallback": False,
    "call_evidence": "45 total calls completed per run with process exit 0; a non-zero CVI_NN_Forward throws",
    "per_call_return_codes_available": False,
    "utilization_measurable": False,
    "utilization_evidence": (
        "/proc/tpu/usage_profiling reports 'profiling is disabled'; "
        "/sys/class/cvi-tpu/cvi-tpu0 exposes device identity only"
    ),
    "pnp_ran": False,
    "input_frame_reused": True,
    "runtime_library_evidence": f"{P6}/test-receipt.json",
    "utilization_evidence_files": [f"{P5}/npu-util-probe.json", f"{P7}/summary.json"],
}
trace("6.3", "runtime", "libcviruntime_sha256", f"{P6}/test-receipt.json", "board.libcviruntime.sha256")
trace("6.3", "runtime", "utilization_probe_stdout", f"{P6}/test-receipt.json", "resource_sampling.npu_utilization.stdout")

legacy = {
    "old_helper": {
        "sha256": LEGACY_RUNNER_SHA256,
        "version_label": "stage5 legacy runner",
        "source_attribution": "no source build receipt; not attributable to ec05858",
        "solo_forward_mean_ms": phase5_co["npu"]["solo"]["forward_ms"]["mean"],
        "solo_e2e_hz": phase5_co["npu"]["solo"]["end_to_end_hz"],
        "concurrent_forward_mean_ms": phase5_co["npu"]["concurrent"]["forward_ms"]["mean"],
        "concurrent_e2e_hz": phase5_co["npu"]["concurrent"]["end_to_end_hz"],
        "output_sha256": phase5_co["npu"]["output_equivalence"]["solo_output_sha256"],
    },
    "new_helper": {
        "sha256": phase6_receipt["build"]["binary_sha256"],
        "version_label": "clean-source build at ec05858",
        "build_exit_status": phase6_build["build"]["exit_status"],
        "source_revision": phase6_build["source_revision"]["git_head"],
        "solo_forward_mean_ms": phase6_receipt["solo_npu"]["forward_ms"]["mean"],
        "solo_e2e_hz": phase6_receipt["solo_npu"]["end_to_end"]["hz"],
        "concurrent_forward_mean_ms": phase6_receipt["coexistence"]["npu"]["forward_ms"]["mean"],
        "concurrent_e2e_hz": phase6_receipt["coexistence"]["npu"]["end_to_end"]["hz"],
    },
    "output_sha256": phase6_receipt["solo_npu"]["output"]["new_sha256"],
    "output_bytes": phase6_receipt["solo_npu"]["output"]["new_bytes"],
    "output_element_count": phase6_receipt["solo_npu"]["output"]["numeric_comparison"]["element_count"],
    "output_all_finite": phase6_receipt["solo_npu"]["output"]["numeric_comparison"]["all_finite"],
    "output_changed_elements": phase6_receipt["solo_npu"]["output"]["numeric_comparison"]["changed_element_count"],
    "output_bitwise_equal": phase6_receipt["solo_npu"]["output"]["bitwise_equal"],
    "detections_equal": phase6_receipt["solo_npu"]["detections_equal_to_stage5_55bb"],
}
trace("7", "old_helper", "solo_forward_mean_ms", f"{P5}/coexistence-analysis.json", "npu.solo.forward_ms.mean")
trace("7", "old_helper", "co_forward_mean_ms", f"{P5}/coexistence-analysis.json", "npu.concurrent.forward_ms.mean")
trace("7", "old_helper", "output_sha256", f"{P5}/coexistence-analysis.json", "npu.output_equivalence.solo_output_sha256")
trace("7", "new_helper", "solo_forward_mean_ms", f"{P6}/test-receipt.json", "solo_npu.forward_ms.mean")
trace("7", "new_helper", "co_forward_mean_ms", f"{P6}/test-receipt.json", "coexistence.npu.forward_ms.mean")
trace("7", "new_helper", "output_sha256", f"{P6}/test-receipt.json", "solo_npu.output.new_sha256")
trace("7", "new_helper", "changed_element_count", f"{P6}/test-receipt.json",
      "solo_npu.output.numeric_comparison.changed_element_count")
trace("7", "new_helper", "bitwise_equal", f"{P6}/test-receipt.json", "solo_npu.output.bitwise_equal")
trace("7", "new_helper", "detections_equal", f"{P6}/test-receipt.json", "solo_npu.detections_equal_to_stage5_55bb")

wrapper_diagnostics = {
    "phase5_algorithm_suite": {
        "suite_exit_status": phase5_analysis["watch"]["suite_exit"],
        "stop_reason": phase5_analysis["watch"]["stop_reason"],
    },
    "phase5_coexistence": {
        "exit_statuses": {
            run: phase5_run_exit(run)
            for run in ("solo_localization", "solo_npu", "concurrent_localization", "concurrent_npu")
        },
        "manifest": f"{P5}/coexistence/manifest.json",
    },
    "phase6": {
        "raw_manifest_declared_status": phase6_receipt["raw_run"]["declared_status"],
        "raw_manifest_error": phase6_receipt["raw_run"]["declared_error"],
        "actual_solver_exit_codes": {
            "solo_npu": phase6_receipt["solo_npu"]["exit_status"],
            "coexistence_localization": phase6_receipt["coexistence"]["localization_exit_status"],
            "coexistence_npu": phase6_receipt["coexistence"]["npu_exit_status"],
        },
        "effective_status": phase6_receipt["raw_run"]["effective_run_status"],
        "cause": phase6_receipt["raw_run"]["declared_status_reason"],
        "cleanup_recheck": phase6_receipt["cleanup"]["result"],
    },
    "phase7": {
        "status": phase7_receipt["status"],
        "solo_localization_exit": phase7_summary["solo_localization"]["exit_status"],
        "coexistence_localization_exit": phase7_summary["coexistence"]["localization_exit_status"],
        "coexistence_npu_exit": phase7_summary["coexistence"]["npu_exit_status"],
        "cleanup": phase7_receipt["cleanup"],
    },
}
trace("wrapper", "phase6", "declared_status", f"{P6}/test-receipt.json", "raw_run.declared_status")
trace("wrapper", "phase6", "effective_status", f"{P6}/test-receipt.json", "raw_run.effective_run_status")
trace("wrapper", "phase6", "solo_npu_exit", f"{P6}/test-receipt.json", "solo_npu.exit_status")
trace("wrapper", "phase6", "co_localization_exit", f"{P6}/test-receipt.json", "coexistence.localization_exit_status")
trace("wrapper", "phase6", "co_npu_exit", f"{P6}/test-receipt.json", "coexistence.npu_exit_status")
trace("wrapper", "phase7", "status", f"{P7}/receipt.json", "status")
for p5_run in ("solo_localization", "solo_npu", "concurrent_localization", "concurrent_npu"):
    trace("wrapper", "phase5", f"{p5_run}_exit", P5_CO_RUNS, f"runs.{p5_run}.exit_status")

build = {
    "source_revision": phase6_build["source_revision"]["git_head"],
    "started_utc": phase6_build["build"]["started_utc"],
    "finished_utc": phase6_build["build"]["finished_utc"],
    "exit_status": phase6_build["build"]["exit_status"],
    "outer_argv": phase6_build["build"]["outer_argv"],
    "compiler_argv": phase6_build["build"]["compiler_argv"],
    "toolchain": phase6_build["toolchain"],
    "output": phase6_build["output"],
    "source_files": phase6_build["source_revision"]["files"],
    "sdk_header_origin": phase6_build["source_revision"]["sdk_header_origin"],
    "build_receipt": f"{P6}/build-receipt.json",
}

facts = [
    "All listed board runs used one physical board and boot ID ba9d0ef2-8154-4b4e-bfaa-fa662bb9c73b.",
    "The new NPU helper 849391... was built from clean ec05858 sources with compiler exit 0.",
    "SAH improved the phase6-to-phase7 map-only coexistence localization result but retained 54 over-budget ticks and 64 deadline misses.",
    "The host trace proves per-call and per-tick equivalence between the two maps for one host build and the current inputs.",
    "The two NPU helpers produced bitwise-identical output and identical detections in the recorded runs.",
]

not_established = [
    "Live camera or ToF behaviour: both unconnected, all inputs are file replays",
    "PnP inside the NPU runner did not run",
    "NPU utilization percentage is not measurable",
    "100 Hz real-time operation without deadline or compute-budget misses",
    "Per-call CVI_NN_Forward return codes",
    "Median/SAH per-call and per-tick equivalence beyond one host build, the current inputs and scheduling window",
]

summary = {
    "schema": "board-load-sah-npu-research/v1",
    "title": "LicheeRV Nano 定位 SAH 与 NPU 单模型负载预研",
    "source_revision": SOURCE_REVISION,
    "scope": {
        "camera_connected": False,
        "tof_connected": False,
        "inputs": "file replay and one offline NPU timing frame",
        "algorithm_replay": "CPU vision/PnP algorithm suite over recorded camera, terrain and poses",
        "localization": "ToF file replay through the board localization binary",
        "npu": "single armor-detection model repeated on one offline RGB frame",
        "npu_runner_pnp_ran": False,
        "truth_control_usage": "trajectory truth generates the replay fixture and offline evaluation only; flight control does not read evaluator truth",
    },
    "platform": {
        "host": "10.132.85.1",
        "hostname": "licheervnano-8455",
        "arch": phase5_co["arch"],
        "kernel": "Linux 5.10.4-tag- #14 PREEMPT Thu Jan 22 14:08:28 CST 2026",
        "os": "Buildroot 2023.11.2",
        "cpu_isa": "rv64imafdvcsu",
        "mem_total_kib": 130868,
        "model": "LicheeRv Nano",
        "compatible": "cvitek,cv181x",
        "boot_id": phase5_co["boot_id"],
        "ssh_host_key_fingerprint": "SHA256:SlxnDOeQoFunLSOMW9tch6nRiAfVplHvDZpmRXuMOfQ",
        "host_key_policy": "project known_hosts with RejectPolicy",
        "identity_evidence": f"{P5}/board-auth-identity.json",
    },
    "build": build,
    "algorithm_replay": {
        "suite_exit_status": phase5_analysis["watch"]["suite_exit"],
        "measurement_scope": phase5_analysis["measurement_scope"],
        "profiles": profiles,
        "resource_range": {
            "thermal_millideg_c_min": phase5_analysis["watch"]["thermal_millideg_c_min"],
            "thermal_millideg_c_max": phase5_analysis["watch"]["thermal_millideg_c_max"],
            "memavailable_kib_min": phase5_analysis["watch"]["memavailable_kib_min"],
            "stop_reason": phase5_analysis["watch"]["stop_reason"],
            "kill_actions": phase5_analysis["watch"]["kill_actions"],
            "stop_rules": phase5_analysis["watch"]["stop_rules"],
        },
        "periodic_ready_explanation": phase5_analysis["periodic_model_ready_explanation"],
    },
    "localization_runs": localization_runs,
    "npu_runs": npu_runs,
    "coexistence_overlap": overlap,
    "map_causality": map_causality,
    "host_map_equivalence": equivalence,
    "npu_execution_evidence": npu_execution,
    "helper_version_comparison": legacy,
    "wrapper_diagnostics": wrapper_diagnostics,
    "map_integration": {
        "config": "sources/rmuc_2027.json",
        "config_sha256": sha256(REPORT_ROOT / "sources/rmuc_2027.json"),
        "terrain_index_file": load("sources/rmuc_2027.json")["terrain_index_file"],
        "sah_map_sha256": SAH_MAP_SHA256,
        "localization_entry_resolves_default": True,
        "coexistence_map_argument": "required; no default value; reproduction passes the SAH path explicitly",
        "example_commit": "2ae5cf47dce703a8021751a63c4cbf77815f350a",
    },
    "facts": facts,
    "not_established": not_established,
}

for metric, pointer in (
    ("boot_id", "boot_id"),
    ("arch", "arch"),
):
    trace("2", "board", metric, f"{P5}/coexistence-analysis.json", pointer)
trace("2", "board", "server_key_fingerprint", f"{P5}/board-auth-identity.json", "server_key_fingerprint")
trace("9", "map", "terrain_index_file", "sources/rmuc_2027.json", "terrain_index_file")

(REPORT_ROOT / "summary.json").write_text(
    json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
    encoding="utf-8",
)


def role_for(relpath: str) -> str:
    if relpath == ".gitattributes":
        return "byte-preserving git attributes for this evidence bundle"
    if relpath == "README.md":
        return "report"
    if relpath == "reproduce.ps1":
        return "reproduction script"
    if relpath == "summary.json":
        return "curated summary"
    if relpath == "sources/build_report.py":
        return "generator for summary.json and this manifest"
    if relpath.startswith("sources/"):
        return "source parameter file"
    if relpath.startswith("raw/phase5/algorithm-full/"):
        return "phase5 algorithm run raw report"
    if relpath.startswith("raw/phase5/"):
        return "phase5 raw analysis, report or manifest"
    if relpath.startswith("raw/phase6/"):
        return "phase6 raw build receipt, report or manifest"
    if relpath.startswith("raw/phase7/"):
        return "phase7 raw receipt, report, manifest or sampler log"
    if relpath.startswith("raw/host/"):
        return "host map-only trace or equivalence receipt"
    return "report file"


files = []
for path in sorted(REPORT_ROOT.rglob("*")):
    if not path.is_file():
        continue
    relpath = path.relative_to(REPORT_ROOT).as_posix()
    if relpath == "manifest.json":
        continue
    record = {
        "path": relpath,
        "role": role_for(relpath),
        "bytes": path.stat().st_size,
        "sha256": sha256(path),
    }
    if relpath in PROVENANCE:
        original_rel = PROVENANCE[relpath]
        original = ROOT / original_rel
        record["copied_from"] = original_rel
        if original.is_file():
            original_sha = sha256(original)
            if original_sha != record["sha256"]:
                raise SystemExit(f"copy differs from original: {relpath} vs {original_rel}")
            record["original_sha256"] = original_sha
            record["byte_identical_to_original"] = True
        else:
            record["original_sha256"] = record["sha256"]
            record["original_present_locally"] = False
    files.append(record)

external = []
for relpath, expected, note in EXTERNAL_SOURCES:
    path = ROOT / relpath
    present = path.is_file()
    entry = {
        "path": relpath,
        "sha256": expected,
        "note": note,
        "copied": False,
        "present_locally": present,
    }
    if present:
        entry["bytes"] = path.stat().st_size
        actual = sha256(path)
        entry["present_sha256"] = actual
        if actual != expected:
            raise SystemExit(f"external source hash mismatch: {relpath}")
    external.append(entry)

manifest = {
    "schema": "board-load-sah-npu-report-manifest/v2",
    "recorded_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z"),
    "source_revision": SOURCE_REVISION,
    "report_root": "docs/research-20261026/results/board-load-sah-npu-20261026",
    "files": files,
    "external_sources": external,
    "traceability": {
        "instructions": (
            "Every main-table value maps to a file inside this report and to a dotted JSON pointer. "
            "Pointer segments accept an optional [index]; a negative index counts from the end. "
            "Entries marked derived state their formula in note."
        ),
        "entries": TRACE,
    },
    "precision": {
        "summary_json": "full source precision",
        "readme_tables": "Hz 3 decimals, percent and milliseconds 2 decimals, RMSE 4 decimals",
        "raw_copies": "byte-identical to the original work files; no rounding",
    },
    "manifest_self_hash": "excluded because a file cannot contain its own SHA-256",
}
(REPORT_ROOT / "manifest.json").write_text(
    json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
    encoding="utf-8",
)

print(f"files={len(files)} raw={sum(1 for f in files if f['path'].startswith('raw/'))} trace={len(TRACE)}")
