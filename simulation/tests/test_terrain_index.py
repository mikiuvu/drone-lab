"""预建地形索引的构建缓存与伴随程序启动校验测试。

真实小 fixture 端到端：原始 float32 网格 → terrain_compact_tool 导出紧凑地形 → 构建脚本
（可选 SAH 重建）→ 伴随程序按 manifest 校验并加载。使用主机侧工具
simulation/research/build/terrain_compact_tool、build/terrain-sah-build/terrain_sah_tool 与
DRONE_COMPANION_BIN 指定的伴随程序（默认 /home/devcontainers/drone-sim/build-companion/
drone_companion_runner）；缺失的二进制只跳过依赖它的用例。WSL 内运行时命令直接执行，
Windows 上经 wsl.exe 转发。

工具路径可用 TERRAIN_COMPACT_TOOL、TERRAIN_SAH_TOOL 覆盖，正式验收应指向本次构建的产物。
"""

import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
DISTRO = "Ubuntu-22.04"
RUNNER = Path(os.environ.get(
    "DRONE_COMPANION_BIN", "/home/devcontainers/drone-sim/build-companion/drone_companion_runner"))
COMPACT_TOOL = Path(os.environ.get(
    "TERRAIN_COMPACT_TOOL", REPO_ROOT / "simulation" / "research" / "build" / "terrain_compact_tool"))
SAH_TOOL = Path(os.environ.get(
    "TERRAIN_SAH_TOOL", REPO_ROOT / "build" / "terrain-sah-build" / "terrain_sah_tool"))
BUILDER = REPO_ROOT / "simulation" / "build_terrain_index.py"
BUILD_COMMAND = "build_terrain_index.py"
MANIFEST_BUILDER = "simulation/build_terrain_index.py"
FNV_OFFSET_BASIS = 14695981039346656037
FNV_PRIME = 1099511628211
VEHICLE = 239


def posix(path):
    """Windows 路径改写成 WSL 可见的 /mnt/<drive> 形式；其余平台原样返回。"""
    text = str(path)
    if os.name != "nt":
        return text
    drive, rest = os.path.splitdrive(text)
    if len(drive) == 2 and drive[1] == ":":
        return "/mnt/" + drive[0].lower() + rest.replace("\\", "/")
    return text.replace("\\", "/")


def wsl_argv(arguments):
    """在 WSL 内执行命令；已在 Linux 内运行时直接执行。"""
    if os.name != "nt":
        return [str(argument) for argument in arguments]
    return ["wsl.exe", "-d", DISTRO, "--exec", *[posix(argument) for argument in arguments]]


def run_wsl(arguments, timeout=120):
    result = subprocess.run(wsl_argv(arguments), capture_output=True, text=True,
                            encoding="utf-8", errors="replace", timeout=timeout)
    return result.returncode, result.stdout or "", result.stderr or ""


def fnv1a64_file(path):
    digest = FNV_OFFSET_BASIS
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            for byte in block:
                digest ^= byte
                digest = (digest * FNV_PRIME) & 0xFFFFFFFFFFFFFFFF
    return "{:016x}".format(digest)


def write_raw_floor(path, z_m=0.5):
    """两块三角形组成的水平地面，法向朝上，原始 float32 顶点数组。"""
    vertices = [
        (-20.0, -20.0, z_m), (20.0, -20.0, z_m), (20.0, 20.0, z_m),
        (-20.0, -20.0, z_m), (20.0, 20.0, z_m), (-20.0, 20.0, z_m),
    ]
    path.write_bytes(b"".join(struct.pack("<f", value) for triangle in vertices for value in triangle))
    return path


def write_manifest(index, raw, schema=1, builder=MANIFEST_BUILDER, index_name=None,
                   index_fnv=None, source_bytes=None):
    """按构建脚本的字段写 manifest；可选注入损坏字段。"""
    manifest = {
        "schema": schema,
        "builder": builder,
        "source": {"name": raw.name, "bytes": raw.stat().st_size if source_bytes is None else source_bytes,
                   "fnv1a64": fnv1a64_file(raw)},
        "index": {"name": index_name or index.name, "bytes": index.stat().st_size,
                  "fnv1a64": index_fnv or fnv1a64_file(index)},
    }
    path = Path(str(index) + ".manifest.json")
    path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return path


def write_map(path, raw_value=None, index_value=None):
    config = {"name": "fixture", "spawns": [{"id": VEHICLE, "x": 0, "y": 0, "z": 0.5}], "walls": []}
    if raw_value is not None:
        config["terrain_triangles_file"] = raw_value
    if index_value is not None:
        config["terrain_index_file"] = index_value
    path.write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")
    return path


@pytest.fixture()
def scene(tmp_path):
    """原始网格、紧凑索引、伴随程序配置与运行目录。"""
    if not COMPACT_TOOL.is_file():
        pytest.skip("terrain_compact_tool required")
    if not RUNNER.is_file():
        pytest.skip("drone_companion_runner required")
    root = tmp_path / "scene"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    index = root / "terrain.sah.rmtmap"
    code, stdout, stderr = run_wsl([COMPACT_TOOL, "export", raw, index])
    assert code == 0, stderr or stdout
    config = root / "config.json"
    config.write_text(json.dumps({"mission": {"mode": "localization"}}), encoding="utf-8")
    return {"root": root, "raw": raw, "index": index, "config": config, "runtime": root / "runtime"}


def run_runner(scene, map_path, runtime=None):
    """按 --duration 0.03 跑一次伴随程序启动；返回 (退出码, stderr)。"""
    arguments = [RUNNER, "--vehicle", str(VEHICLE), "--map", map_path,
                 "--config", scene["config"], "--runtime", runtime or scene["runtime"],
                 "--duration", "0.03"]
    result = subprocess.run(wsl_argv(arguments), capture_output=True, text=True,
                            encoding="utf-8", errors="replace", timeout=120)
    return result.returncode, result.stderr or ""


@pytest.fixture()
def tools_dir(tmp_path):
    """把真实地形工具复制到一个目录，供构建脚本以 --tools 使用。"""
    if not COMPACT_TOOL.is_file() or not SAH_TOOL.is_file():
        pytest.skip("terrain tools required")
    directory = tmp_path / "tools"
    directory.mkdir()
    for source in (COMPACT_TOOL, SAH_TOOL):
        target = directory / source.name
        shutil.copyfile(source, target)
        target.chmod(0o755)
    return directory


def build_index(map_path, tools, work_dir, extra=()):
    """调用构建脚本；返回 (退出码, stdout, stderr)。"""
    command = [sys.executable, str(BUILDER), "--map", str(map_path), "--tools", str(tools),
               "--work-dir", str(work_dir), "--build-dir", str(work_dir / "build"), *extra]
    result = subprocess.run(command, capture_output=True, text=True, encoding="utf-8",
                            errors="replace", cwd=str(REPO_ROOT), timeout=600)
    return result.returncode, result.stdout or "", result.stderr or ""


def test_raw_grid_is_used_without_index_key(scene):
    map_path = write_map(scene["root"] / "raw-only.json", raw_value=scene["raw"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 0, stderr


def test_declared_index_is_loaded_in_compact_format(scene):
    """声明的索引只按紧凑格式加载：magic 损坏且 manifest 相配时也不退回原始网格解析。"""
    broken = scene["root"] / "broken.rmtmap"
    data = bytearray(scene["index"].read_bytes())
    data[0] = ord("X")
    broken.write_bytes(bytes(data))
    write_manifest(broken, scene["raw"])
    map_path = write_map(scene["root"] / "index.json", raw_value=scene["raw"].name,
                         index_value=broken.name)
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert "compact terrain magic or version mismatch" in stderr, stderr


def test_relative_index_resolves_next_to_the_source(scene):
    write_manifest(scene["index"], scene["raw"])
    map_path = write_map(scene["root"] / "map.json", raw_value=scene["raw"].name,
                         index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 0, stderr


def test_copied_runtime_map_resolves_against_the_absolute_source(scene):
    """运行目录副本把原始网格改成绝对路径时，相对索引取值仍解析到同一目录。"""
    write_manifest(scene["index"], scene["raw"])
    run_dir = scene["root"] / "run"
    run_dir.mkdir()
    map_path = write_map(run_dir / "map.json", raw_value=posix(scene["raw"]),
                         index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path, runtime=run_dir / "runtime")
    assert code == 0, stderr


def test_absolute_index_value_is_used(scene):
    write_manifest(scene["index"], scene["raw"])
    map_path = write_map(scene["root"] / "absolute.json", raw_value=scene["raw"].name,
                         index_value=posix(scene["index"]))
    code, stderr = run_runner(scene, map_path)
    assert code == 0, stderr


def test_missing_index_reports_the_build_command(scene):
    map_path = write_map(scene["root"] / "missing.json", raw_value=scene["raw"].name,
                         index_value="absent.rmtmap")
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert "terrain index missing" in stderr and BUILD_COMMAND in stderr, stderr


def test_missing_manifest_is_rejected(scene):
    map_path = write_map(scene["root"] / "no-manifest.json", raw_value=scene["raw"].name,
                         index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert "terrain index manifest missing" in stderr and BUILD_COMMAND in stderr, stderr


def test_source_change_is_rejected(scene):
    write_manifest(scene["index"], scene["raw"])
    with scene["raw"].open("ab") as handle:
        handle.write(b"\0" * 36)
    map_path = write_map(scene["root"] / "stale.json", raw_value=scene["raw"].name,
                         index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert "source size mismatch" in stderr, stderr


def test_index_corruption_is_rejected(scene):
    write_manifest(scene["index"], scene["raw"])
    data = bytearray(scene["index"].read_bytes())
    data[-1] ^= 0xFF
    scene["index"].write_bytes(bytes(data))
    map_path = write_map(scene["root"] / "corrupt.json", raw_value=scene["raw"].name,
                         index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert "index fingerprint mismatch" in stderr, stderr


@pytest.mark.parametrize("schema,builder,expected", [
    (2, MANIFEST_BUILDER, "schema unsupported"),
    (4294967297, MANIFEST_BUILDER, "schema unsupported"),
    (1, "other/tool.py", "builder mismatch"),
])
def test_manifest_schema_and_builder_are_strict(scene, schema, builder, expected):
    write_manifest(scene["index"], scene["raw"], schema=schema, builder=builder)
    map_path = write_map(scene["root"] / "strict.json", raw_value=scene["raw"].name,
                         index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert expected in stderr, stderr


def test_manifest_index_name_mismatch_is_rejected(scene):
    write_manifest(scene["index"], scene["raw"], index_name="other.rmtmap")
    map_path = write_map(scene["root"] / "name.json", raw_value=scene["raw"].name,
                         index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert "index name mismatch" in stderr, stderr


def test_index_key_without_raw_key_is_rejected(scene):
    map_path = write_map(scene["root"] / "index-only.json", index_value=scene["index"].name)
    code, stderr = run_runner(scene, map_path)
    assert code == 2, stderr
    assert "requires terrain_triangles_file" in stderr, stderr


def test_builder_rebuilds_then_serves_cache(tmp_path, tools_dir):
    root = tmp_path / "build-scene"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    index = root / "terrain.sah.rmtmap"
    map_path = write_map(root / "map.json", raw_value=raw.name, index_value=index.name)
    work = tmp_path / "work"

    code, stdout, stderr = build_index(map_path, tools_dir, work)
    assert code == 0, stderr or stdout
    assert json.loads(stdout)["status"] == "rebuilt"
    assert index.is_file()
    manifest = json.loads(Path(str(index) + ".manifest.json").read_text(encoding="utf-8"))
    assert manifest["index"]["name"] == index.name
    assert manifest["index"]["fnv1a64"] == fnv1a64_file(index)
    assert manifest["source"]["fnv1a64"] == fnv1a64_file(raw)
    assert manifest["index"]["leaf_limit"] == 8

    stamp = index.stat().st_mtime_ns
    code, stdout, stderr = build_index(map_path, tools_dir, work)
    assert code == 0, stderr or stdout
    assert json.loads(stdout)["status"] == "up-to-date"
    assert index.stat().st_mtime_ns == stamp


def test_builder_rebuilds_when_source_changes(tmp_path, tools_dir):
    root = tmp_path / "source-change"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    index = root / "terrain.sah.rmtmap"
    map_path = write_map(root / "map.json", raw_value=raw.name, index_value=index.name)
    work = tmp_path / "work"
    assert build_index(map_path, tools_dir, work)[0] == 0

    write_raw_floor(raw, z_m=0.25)
    code, stdout, stderr = build_index(map_path, tools_dir, work)
    assert code == 0, stderr or stdout
    assert json.loads(stdout)["status"] == "rebuilt"
    assert json.loads(stdout)["source"]["fnv1a64"] == fnv1a64_file(raw)


def test_builder_rebuilds_when_index_is_corrupted(tmp_path, tools_dir):
    root = tmp_path / "index-change"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    index = root / "terrain.sah.rmtmap"
    map_path = write_map(root / "map.json", raw_value=raw.name, index_value=index.name)
    work = tmp_path / "work"
    assert build_index(map_path, tools_dir, work)[0] == 0

    data = bytearray(index.read_bytes())
    data[-1] ^= 0xFF
    index.write_bytes(bytes(data))
    code, stdout, stderr = build_index(map_path, tools_dir, work)
    assert code == 0, stderr or stdout
    assert json.loads(stdout)["status"] == "rebuilt"
    manifest = json.loads(Path(str(index) + ".manifest.json").read_text(encoding="utf-8"))
    assert manifest["index"]["fnv1a64"] == fnv1a64_file(index)


def test_builder_rebuilds_when_manifest_tools_change(tmp_path, tools_dir):
    root = tmp_path / "tools-change"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    index = root / "terrain.sah.rmtmap"
    map_path = write_map(root / "map.json", raw_value=raw.name, index_value=index.name)
    work = tmp_path / "work"
    assert build_index(map_path, tools_dir, work)[0] == 0

    manifest_path = Path(str(index) + ".manifest.json")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    key = sorted(manifest["tools"])[0]
    manifest["tools"][key] = "0" * 64
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    code, stdout, stderr = build_index(map_path, tools_dir, work)
    assert code == 0, stderr or stdout
    assert json.loads(stdout)["status"] == "rebuilt"
    assert json.loads(manifest_path.read_text(encoding="utf-8"))["tools"][key] != "0" * 64


def test_builder_rejects_index_aliasing_the_source(tmp_path, tools_dir):
    """索引取值指向原始网格时必须拒绝，安装不能覆盖源文件。"""
    root = tmp_path / "alias"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    map_path = write_map(root / "map.json", raw_value=raw.name, index_value=raw.name)
    before = fnv1a64_file(raw)
    code, stdout, stderr = build_index(map_path, tools_dir, tmp_path / "work")
    assert code != 0
    assert "resolves to the source mesh" in stderr, stderr
    assert fnv1a64_file(raw) == before


def test_builder_keeps_old_artifacts_when_a_tool_fails(tmp_path, tools_dir):
    root = tmp_path / "tool-failure"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    index = root / "terrain.sah.rmtmap"
    map_path = write_map(root / "map.json", raw_value=raw.name, index_value=index.name)
    work = tmp_path / "work"
    assert build_index(map_path, tools_dir, work)[0] == 0
    manifest_path = Path(str(index) + ".manifest.json")
    index_before = index.read_bytes()
    manifest_before = manifest_path.read_bytes()

    stub = tools_dir / "terrain_compact_tool"
    stub.write_text("#!/usr/bin/env python3\nraise SystemExit(3)\n", encoding="utf-8")
    stub.chmod(0o755)
    code, stdout, stderr = build_index(map_path, tools_dir, work, extra=["--force"])
    assert code != 0
    assert stderr.strip(), "expected a failure message"
    assert index.read_bytes() == index_before
    assert manifest_path.read_bytes() == manifest_before
    assert not list(root.glob(".*.tmp"))


def test_builder_requires_both_map_keys(tmp_path, tools_dir):
    root = tmp_path / "keys"
    root.mkdir()
    raw = write_raw_floor(root / "terrain_triangles.f32")
    map_path = write_map(root / "map.json", raw_value=raw.name)
    code, stdout, stderr = build_index(map_path, tools_dir, tmp_path / "work")
    assert code != 0
    assert "terrain_index_file" in stderr, stderr
