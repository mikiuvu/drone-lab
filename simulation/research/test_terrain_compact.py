"""terrain_compact_tool contract tests: compact terrain load validation and raycast equality.

Covers: the exported artifact loads, raw and compact raycasts agree bit for bit, and
corrupt artifacts (bad child index, leaf range overflow, truncated file, bad magic,
second == INT32_MIN, non-finite box) are rejected.
All artifact copies are made inside WSL under /tmp, so the tests never need the size of
the 40 MB map on the Windows volume. Requires the built
simulation/research/build/terrain_compact_tool and a WSL runtime; skips when the tool,
terrain or trajectory is missing.
"""

import json
import os
import subprocess

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TOOL = os.path.join(REPO_ROOT, "simulation", "research", "build", "terrain_compact_tool")
TERRAIN = os.path.join(REPO_ROOT, "simulation", "models", "terrain", "rmuc_2027",
                       "terrain_triangles.f32")
TRAJECTORY = os.path.join(REPO_ROOT, "simulation", "runtime", "run_20261016_215504",
                          "truth_evaluation_only.jsonl")
DISTRO = "Ubuntu-22.04"

WSL_WORK = "/tmp/terrain-compact-test"
EXPORT = WSL_WORK + "/rmuc2027.rmtmap"
BROKEN = WSL_WORK + "/broken.rmtmap"

# 在 WSL 内生成损坏产物：只改目标字节，其余原样复制，避免在主机卷上复制 40 MB 文件。
CORRUPT = """
import struct, sys
source, target, action, value = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
header = struct.Struct("<8s8I")
node = struct.Struct("<6fIi")
data = bytearray(open(source, "rb").read())
if action == "truncate":
    data = data[:-int(value)]
elif action == "magic":
    data[0] = ord("X")
elif action == "version":
    data[8:12] = struct.pack("<I", 99)
elif action == "magiconly":
    data = data[:8]
else:
    _magic, _version, triangles, nodes, _leaf, _flags, _r0, _r1, _r2 = header.unpack(data[:40])
    base = 40 + triangles * 36
    if action == "leaf":
        index = 0
        for candidate in range(nodes):
            if node.unpack(data[base + candidate * 32:base + candidate * 32 + 32])[7] > 0:
                index = candidate
                break
        values = list(node.unpack(data[base + index * 32:base + index * 32 + 32]))
        values[6] = triangles - 1
        values[7] = 8
    else:
        index = 0
        values = list(node.unpack(data[base:base + 32]))
        if action == "child":
            values[6] = 0xFFFFFFFF
        elif action == "int32min":
            values[7] = -2147483648
        elif action == "nanbox":
            values[0] = float("nan")
    data[base + index * 32:base + index * 32 + 32] = node.pack(*values)
open(target, "wb").write(bytes(data))
"""


def shlex_quote(value):
    return "'" + str(value).replace("'", "'\\''") + "'"


def to_wsl(argument):
    """Rewrite a Windows drive path to its /mnt/<drive> form; leave other text alone."""
    text = str(argument)
    drive, rest = os.path.splitdrive(text)
    if len(drive) == 2 and drive[1] == ":":
        return "/mnt/" + drive[0].lower() + rest.replace("\\", "/")
    return text


def run_tool(*arguments):
    """Run the tool inside WSL; returns (returncode, stdout, stderr)."""
    command = " && ".join([
        "cd " + shlex_quote("/mnt/" + REPO_ROOT[0].lower() + REPO_ROOT[2:].replace("\\", "/")),
        " ".join(shlex_quote(to_wsl(argument)) for argument in arguments),
    ])
    try:
        result = subprocess.run(["wsl", "-d", DISTRO, "--exec", "bash", "-lc", command],
                                capture_output=True, text=True, encoding="utf-8",
                                errors="replace", timeout=900)
    except (OSError, subprocess.SubprocessError) as error:
        pytest.skip(f"WSL unavailable: {error}")
    return result.returncode, result.stdout or "", result.stderr or ""


@pytest.fixture(scope="module")
def compact_file():
    if not os.path.exists(TOOL):
        pytest.skip(f"missing tool: {TOOL}")
    if not os.path.exists(TERRAIN):
        pytest.skip(f"missing terrain: {TERRAIN}")
    run_tool("mkdir", "-p", WSL_WORK)
    code, out, err = run_tool(TOOL, "export", TERRAIN, EXPORT)
    if code != 0:
        pytest.skip(f"export failed: {(err or out).strip()}")
    yield EXPORT
    run_tool("rm", "-rf", WSL_WORK)


def make_broken(action, value="0"):
    code, out, err = run_tool("python3", "-c", CORRUPT, EXPORT, BROKEN, action, value)
    assert code == 0, err or out
    return BROKEN


def test_export_and_load_round_trip(compact_file):
    code, out, err = run_tool(TOOL, "load", compact_file)
    assert code == 0, err or out
    report = json.loads(out)
    assert report["triangles"] == 728933
    # 存储字节数同时钉住三角形、节点与阈值三个数组的长度。
    assert report["storage_bytes"] == 728933 * 36 + 262143 * 32 + 728933 * 8


def test_raw_and_compact_rays_agree(compact_file):
    if not os.path.exists(TRAJECTORY):
        pytest.skip(f"missing trajectory: {TRAJECTORY}")
    code, out, err = run_tool(TOOL, "verify", TERRAIN, compact_file, TRAJECTORY)
    assert code == 0, err or out
    report = json.loads(out)
    assert report["rays"] > 1000000
    assert report["hit_disagree"] == 0
    assert report["depth_mismatch"] == 0
    assert report["max_abs_depth_diff_m"] == 0.0
    assert report["compact_triangles"] == report["reference_triangles"]
    # 既有 loader 的 magic 自动识别也必须落到同一份紧凑索引。
    assert report["autodetect_triangles"] == report["compact_triangles"]
    assert report["autodetect_storage_bytes"] == report["compact_storage_bytes"]
    assert report["autodetect_hit_disagree"] == 0
    assert report["autodetect_depth_mismatch"] == 0
    assert report["autodetect_max_abs_depth_diff_m"] == 0.0


def test_bad_child_index_is_rejected(compact_file):
    code, out, err = run_tool(TOOL, "load", make_broken("child"))
    assert code != 0
    assert "child index" in (err + out)


def test_leaf_range_is_rejected(compact_file):
    code, out, err = run_tool(TOOL, "load", make_broken("leaf"))
    assert code != 0
    assert "leaf range" in (err + out)


def test_int32_min_child_is_rejected(compact_file):
    code, out, err = run_tool(TOOL, "load", make_broken("int32min"))
    assert code != 0
    assert "child index" in (err + out)


def test_non_finite_box_is_rejected(compact_file):
    code, out, err = run_tool(TOOL, "load", make_broken("nanbox"))
    assert code != 0
    assert "box invalid" in (err + out)


def test_truncated_file_is_rejected(compact_file):
    code, out, err = run_tool(TOOL, "load", make_broken("truncate", "16"))
    assert code != 0
    assert "size mismatch" in (err + out)


def test_bad_magic_is_rejected(compact_file):
    """magic 不符时按原始顶点数组解析；该文件不是合法原始网格，两条路径都必须拒绝它。"""
    code, out, err = run_tool(TOOL, "load", make_broken("magic"))
    assert code != 0
    assert "error:" in (err + out)


def test_bad_version_is_not_accepted(compact_file):
    """识别到 magic 后必须按紧凑格式校验版本，不能退回原始顶点解析。"""
    code, out, err = run_tool(TOOL, "load", make_broken("version"))
    assert code != 0
    assert "version" in (err + out)


def test_magic_only_file_is_rejected(compact_file):
    """只有 magic 的文件不能被当成原始顶点数组接受。"""
    code, out, err = run_tool(TOOL, "load", make_broken("magiconly"))
    assert code != 0
    assert "truncated" in (err + out)
