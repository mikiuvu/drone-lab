"""Write terrain-fixture-provenance.json for the board replay evidence set.

Reads repository fixtures read-only and records formats, hashes and geometry
ranges so the report can state where the ToF/positioning cost was measured.
"""
import array
import hashlib
import json
import struct
import sys
from datetime import datetime, timezone
from pathlib import Path

RUN_DIR = Path(sys.argv[1]).resolve()
REPO = Path(__file__).resolve().parents[5]


def digest(path):
    hasher = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


def little_endian_array(payload):
    values = array.array("f")
    values.frombytes(payload)
    if sys.byteorder != "little":
        values.byteswap()
    return values


def raw_triangle_info(path):
    payload = path.read_bytes()
    if len(payload) % 36:
        raise SystemExit(f"{path} is not a whole number of Nx3x3 float32 faces")
    values = little_endian_array(payload)
    faces = len(values) // 9
    low = [min(values[axis::3]) for axis in range(3)]
    high = [max(values[axis::3]) for axis in range(3)]
    return {"bytes": len(payload), "sha256": digest(path), "faces": faces,
            "bounds_m": {"x": [low[0], high[0]], "y": [low[1], high[1]], "z": [low[2], high[2]]}}


def compact_triangle_info(path):
    with open(path, "rb") as handle:
        header = handle.read(40)
        if header[:8] != b"RMTMAP1\0":
            raise SystemExit(f"{path} is not a RMTMAP1 compact terrain")
        version, triangles, nodes, leaf_limit, flags = struct.unpack_from("<IIIII", header, 8)
        body = handle.read()
    expected = triangles * 36 + nodes * 32 + triangles * 8
    if len(body) != expected:
        raise SystemExit(f"{path} compact body size mismatch: {len(body)} != {expected}")
    values = little_endian_array(body[: triangles * 36])
    low = [min(values[axis::3]) for axis in range(3)]
    high = [max(values[axis::3]) for axis in range(3)]
    return {"bytes": path.stat().st_size, "sha256": digest(path),
            "header": {"magic": header[:7].decode("ascii"), "version": version,
                       "triangles": triangles, "nodes": nodes,
                       "leaf_limit": leaf_limit, "flags": flags,
                       "body_bytes": len(body)},
            "bounds_m": {"x": [low[0], high[0]], "y": [low[1], high[1]], "z": [low[2], high[2]]}}


raw_rel = Path("simulation/runtime/run_20261010_201647/original_base/terrain_fixed.f32")
raw_path = REPO / raw_rel
map_rel = Path("simulation/runtime/run_20261010_201647/map.json")
map_json = json.loads((REPO / map_rel).read_text(encoding="utf-8"))
deployed = RUN_DIR / "stage/terrain_fixed.f32"
if not deployed.is_file():
    raise SystemExit("stage/terrain_fixed.f32 is missing")
raw_info = raw_triangle_info(raw_path)
if digest(deployed) != raw_info["sha256"]:
    raise SystemExit("deployed terrain_fixed.f32 does not match the recorded repository source")

poses_source = json.loads((RUN_DIR.parents[1] / "phase1-npu-backend/host-inputs.json").read_text(encoding="utf-8"))

rmuc_map_rel = Path("simulation/maps/rmuc_2027.json")
rmuc_map = json.loads((REPO / rmuc_map_rel).read_text(encoding="utf-8"))
rmtmap_rel = Path("simulation/models/terrain/rmuc_2027/terrain.sah.rmtmap")

record = {
    "generated_utc": datetime.now(timezone.utc).isoformat(),
    "fixture": {
        "deployed_path": "stage/terrain_fixed.f32",
        "repository_source": raw_rel.as_posix(),
        "format": "无头小端 float32 N×3×3 三角面，36 B/面",
        "faces": raw_info["faces"],
        "bytes": raw_info["bytes"],
        "sha256": raw_info["sha256"],
        "geometry_bounds_m": raw_info["bounds_m"],
        "source_map": {
            "path": map_rel.as_posix(),
            "name": map_json["name"],
            "label": map_json["label"],
            "official_field": map_json["official_field"],
            "provenance": map_json["provenance"],
            "configured_bounds_m": map_json["bounds"],
        },
    },
    "poses_fixture": {
        "path": "stage/poses.json",
        "sha256": poses_source["poses_fixture"]["sha256"],
        "poses": poses_source["poses_fixture"]["poses"],
        "sources": poses_source["poses_fixture"]["sources"],
    },
    "current_rmuc2027": {
        "map_config": rmuc_map_rel.as_posix(),
        "map_name": rmuc_map["name"],
        "configured_bounds_m": rmuc_map["bounds"],
        "terrain_index_file": rmtmap_rel.as_posix(),
        "terrain": compact_triangle_info(REPO / rmtmap_rel),
        "spawns": rmuc_map["spawns"],
        "mission": {
            "cruise_z_m": rmuc_map["team_mission"]["cruise_z_m"],
            "assembly": rmuc_map["team_mission"]["assembly"],
            "approach": rmuc_map["team_mission"]["approach"],
            "target": rmuc_map["team_mission"]["target"],
        },
    },
    "workload_geometry": {
        "source": "simulation/companion/src/algorithm_load_test.cpp",
        "initial_pose_m": {"x": 10.6, "y": 0.0, "z": 1.44, "line": 580},
        "tof_ray_origin_m": {"x": 10.6, "y": 0.0, "z": 1.44, "line": 207},
        "tof_mounts": {
            "count": 3,
            "yaw_deg": [0, 120, 240],
            "horizontal_fov_rad": 0.7853981633974483,
            "vertical_fov_rad": 0.7853981633974483,
            "cells_per_mount": 64,
            "grid": "8x8",
            "translation_body_m": [0.0, 0.0, 0.0],
            "pitch_down_rad": 0.0,
            "min_range_m": 0.05,
            "max_range_m": 4.0,
            "frame_build_ray_range_m": 4.0,
            "lines": [202, 210, 583, 584],
        },
        "height_assist_m": {"value": 1.44, "line": 230},
        "mission_fixture": {
            "homes": "x=0, y=0.5*id, z=0.55",
            "assembly": "x=8.8, y=0.5*id, z=1.5355",
            "approach": {"x": 10.6, "y": 0.0, "z": 1.5355},
            "target": {"x": 11.58, "y": 0.0, "z": 1.5355},
            "cruise_z_m": 1.5355,
            "lines": [590, 592],
        },
    },
}
(RUN_DIR / "terrain-fixture-provenance.json").write_text(
    json.dumps(record, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")
print(f"wrote {RUN_DIR / 'terrain-fixture-provenance.json'}")
