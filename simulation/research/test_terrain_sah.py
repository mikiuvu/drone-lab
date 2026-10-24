"""terrain_sah_tool contract tests: SAH rebuild through the real CLI on small binary fixtures.

Covers byte-preserved (triangle, threshold) record pairs, leaf size <= 8, a connected preorder
tree whose parent boxes contain the children, complete leaf coverage, deterministic output,
median fallback on degenerate centroids, small signed planar coordinates, summary path
escaping, and rejection of truncated, bad-magic, bad-flag, bad-child-index, non-finite-vertex,
negative-threshold, existing-output, existing-summary and input-equals-output cases.

Set TERRAIN_SAH_TOOL to the built terrain_sah_tool binary to enable the suite, and run it in
the runtime that can execute that binary. Fixtures are a few hundred bytes, so the suite never
needs the 40 MB production map.
"""

import json
import math
import os
import struct
import subprocess

import pytest

TOOL = os.environ.get("TERRAIN_SAH_TOOL")

pytestmark = pytest.mark.skipif(
    not TOOL or not os.path.exists(TOOL),
    reason="set TERRAIN_SAH_TOOL to the built terrain_sah_tool binary",
)

HEADER = struct.Struct("<8s8I")
NODE = struct.Struct("<6fIi")
TRIANGLE = struct.Struct("<9f")
THRESHOLD = struct.Struct("<d")

MAGIC = b"RMTMAP1\x00"
VERSION = 1
FLAGS = 1
LEAF_LIMIT = 8


def spread_triangles(count):
    """Distinct 3D triangles with separated centroids, so SAH can always pick a split."""
    triangles = []
    for index in range(count):
        x = 0.3 * index
        y = 0.2 * (index % 5)
        z = -0.1 * (index % 7)
        triangles.append((x, y, z, x + 0.2, y + 0.1, z, x, y, z + 0.25))
    return triangles


def thresholds_for(count):
    return [(index + 1) * 1e-9 for index in range(count)]


def _bounds(triangles, begin, end):
    low = [math.inf] * 3
    high = [-math.inf] * 3
    for index in range(begin, end):
        values = triangles[index]
        for k in range(3):
            for axis in range(3):
                value = values[3 * k + axis]
                low[axis] = min(low[axis], value)
                high[axis] = max(high[axis], value)
    return low, high


def build_nodes(triangles):
    """Median-split preorder BVH over the stored triangle array, leaves <= LEAF_LIMIT."""
    nodes = []

    def build(begin, end):
        low, high = _bounds(triangles, begin, end)
        index = len(nodes)
        nodes.append([low, high, begin, end - begin])
        if end - begin > LEAF_LIMIT:
            mid = (begin + end) // 2
            left = build(begin, mid)
            right = build(mid, end)
            nodes[index][2] = left
            nodes[index][3] = -right
        return index

    build(0, len(triangles))
    return nodes


def pack_map(triangles, thresholds):
    nodes = build_nodes(triangles)
    header = HEADER.pack(MAGIC, VERSION, len(triangles), len(nodes), LEAF_LIMIT, FLAGS, 0, 0, 0)
    body = b"".join(TRIANGLE.pack(*triangle) for triangle in triangles)
    node_bytes = b"".join(
        NODE.pack(low[0], low[1], low[2], high[0], high[1], high[2], first, second)
        for low, high, first, second in nodes
    )
    threshold_bytes = b"".join(THRESHOLD.pack(value) for value in thresholds)
    return header + body + node_bytes + threshold_bytes


def write_map(path, triangles, thresholds):
    path.write_bytes(pack_map(triangles, thresholds))
    return path


def read_map(path):
    data = path.read_bytes()
    magic, version, triangles, nodes, leaf_limit, flags, *_ = HEADER.unpack_from(data, 0)
    triangle_base = HEADER.size
    node_base = triangle_base + triangles * TRIANGLE.size
    threshold_base = node_base + nodes * NODE.size
    return {
        "magic": magic,
        "version": version,
        "flags": flags,
        "leaf_limit": leaf_limit,
        "triangles": triangles,
        "nodes": nodes,
        "size": len(data),
        "triangle_bytes": [
            data[triangle_base + i * TRIANGLE.size:triangle_base + (i + 1) * TRIANGLE.size]
            for i in range(triangles)
        ],
        "threshold_bytes": [
            data[threshold_base + i * THRESHOLD.size:threshold_base + (i + 1) * THRESHOLD.size]
            for i in range(triangles)
        ],
        "node_records": [
            (
                (record[0], record[1], record[2]),
                (record[3], record[4], record[5]),
                record[6],
                record[7],
            )
            for record in (NODE.unpack_from(data, node_base + i * NODE.size) for i in range(nodes))
        ],
    }


def run_tool(*arguments, expect_success=True):
    result = subprocess.run(
        [TOOL, *[str(argument) for argument in arguments]],
        capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=120,
    )
    if expect_success:
        assert result.returncode == 0, result.stderr or result.stdout
    return result


def test_record_pairs_are_preserved(tmp_path):
    triangles = spread_triangles(20)
    source = write_map(tmp_path / "in.rmtmap", triangles, thresholds_for(20))
    output = tmp_path / "out.rmtmap"
    run_tool(source, output)

    before = read_map(source)
    after = read_map(output)
    assert after["version"] == VERSION
    assert after["flags"] == FLAGS
    assert after["leaf_limit"] == LEAF_LIMIT
    assert after["triangles"] == before["triangles"]
    assert after["size"] == HEADER.size + before["triangles"] * (TRIANGLE.size + THRESHOLD.size) + \
        after["nodes"] * NODE.size

    # Triangle bytes are unique, so they identify the permutation; each output threshold
    # must come from the same source record as its triangle.
    index_of = {record: index for index, record in enumerate(before["triangle_bytes"])}
    assert len(index_of) == before["triangles"]
    seen = set()
    for position, triangle_record in enumerate(after["triangle_bytes"]):
        index = index_of[triangle_record]
        assert index not in seen
        seen.add(index)
        assert after["threshold_bytes"][position] == before["threshold_bytes"][index]
    assert seen == set(range(before["triangles"]))


def test_structure_leaf_limit_boxes_and_coverage(tmp_path):
    triangles = spread_triangles(64)
    source = write_map(tmp_path / "in.rmtmap", triangles, thresholds_for(64))
    output = tmp_path / "out.rmtmap"
    run_tool(source, output)
    before = read_map(source)
    after = read_map(output)
    nodes = after["node_records"]
    triangle_count = after["triangles"]

    covered = []
    visited = set()
    stack = [0]
    while stack:
        index = stack.pop()
        assert index not in visited
        visited.add(index)
        low, high, first, second = nodes[index]
        if second > 0:
            assert 0 < second <= LEAF_LIMIT
            assert first + second <= triangle_count
            covered.extend(range(first, first + second))
            continue
        left, right = first, -second
        assert index < left < len(nodes)
        assert index < right < len(nodes)
        for child in (left, right):
            child_low, child_high = nodes[child][0], nodes[child][1]
            # Child boxes are min/max over subsets of the same float32 vertices, so the
            # containment comparison is exact.
            assert all(child_low[axis] >= low[axis] for axis in range(3))
            assert all(child_high[axis] <= high[axis] for axis in range(3))
            stack.append(child)
    assert visited == set(range(len(nodes)))
    assert sorted(covered) == list(range(triangle_count))

    # Compare against the float32 vertices as stored in the input map, not the Python doubles
    # used to build the fixture, so the root box is checked without tolerance.
    root_low, root_high = nodes[0][0], nodes[0][1]
    for triangle_record in before["triangle_bytes"]:
        values = TRIANGLE.unpack(triangle_record)
        for k in range(3):
            for axis in range(3):
                assert root_low[axis] <= values[3 * k + axis] <= root_high[axis]


def test_output_is_deterministic(tmp_path):
    source = write_map(tmp_path / "in.rmtmap", spread_triangles(37), thresholds_for(37))
    first = tmp_path / "first.rmtmap"
    second = tmp_path / "second.rmtmap"
    run_tool(source, first)
    run_tool(source, second)
    assert first.read_bytes() == second.read_bytes()


def test_degenerate_centroids_use_median_fallback(tmp_path):
    # Every triangle has an exactly zero vertex sum (scaled by powers of two, so still exact),
    # so all centroids sit on the origin and SAH cannot split on any axis.
    base = (
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (-1.0, -1.0, 0.0)),
        ((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (1.0, -1.0, 0.0)),
        ((-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (1.0, 1.0, 0.0)),
        ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (-1.0, 1.0, 0.0)),
    )
    triangles = [
        tuple(scale * component for vertex in triangle for component in vertex)
        for scale in (1.0, 2.0, 4.0)
        for triangle in base
    ]
    assert len(triangles) == 12
    source = write_map(tmp_path / "in.rmtmap", triangles, thresholds_for(len(triangles)))
    output = tmp_path / "out.rmtmap"
    summary_path = tmp_path / "summary.json"
    run_tool(source, output, summary_path)

    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assert summary["tree"]["median_splits"] > 0
    assert summary["tree"]["sah_splits"] == 0
    records = read_map(output)
    for _low, _high, _first, second in records["node_records"]:
        if second > 0:
            assert second <= LEAF_LIMIT


def test_signed_planar_coordinates(tmp_path):
    triangles = []
    for index in range(10):
        x = -0.4 + 0.08 * index
        triangles.append((x, -0.05, 0.0, x + 0.02, 0.03, 0.0, x - 0.01, -0.02, 0.0))
    source = write_map(tmp_path / "in.rmtmap", triangles, thresholds_for(10))
    output = tmp_path / "out.rmtmap"
    summary_path = tmp_path / "summary.json"
    run_tool(source, output, summary_path)

    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    # z centroids are degenerate, so the split must come from x or y.
    assert summary["tree"]["sah_splits"] > 0
    assert summary["tree"]["median_splits"] == 0
    assert read_map(output)["triangles"] == 10


def test_summary_escapes_paths(tmp_path):
    directory = tmp_path / 'quote " and space dir'
    directory.mkdir()
    source = write_map(directory / "in.rmtmap", spread_triangles(9), thresholds_for(9))
    output = directory / "out.rmtmap"
    summary_path = directory / "summary.json"
    run_tool(source, output, summary_path)

    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assert summary["input_map"]["path"] == str(source)
    assert summary["output_map"]["path"] == str(output)
    assert summary["permutation"]["count"] == 9
    assert summary["permutation"]["bijection"] is True
    assert summary["permutation"]["record_mismatches"] == 0


def test_rejects_corrupt_inputs(tmp_path):
    triangles = spread_triangles(20)
    thresholds = thresholds_for(20)
    base = pack_map(triangles, thresholds)
    nodes = build_nodes(triangles)
    triangle_base = HEADER.size
    node_base = triangle_base + len(triangles) * TRIANGLE.size
    threshold_base = node_base + len(nodes) * NODE.size
    leaf_index = next(index for index, node in enumerate(nodes) if node[3] > 0)
    leaf_offset = node_base + leaf_index * NODE.size

    cases = {
        "truncated": (lambda data: data[:-16], "size mismatch"),
        "bad_magic": (lambda data: b"X" + data[1:], "magic"),
        "bad_flags": (lambda data: data[:24] + struct.pack("<I", 2) + data[28:], "flags"),
        "bad_child_index": (
            lambda data: data[:node_base + 24] + struct.pack("<I", 0xFFFFFFFF) + data[node_base + 28:],
            "child index",
        ),
        "non_finite_vertex": (
            lambda data: data[:triangle_base] + struct.pack("<f", float("nan")) + data[triangle_base + 4:],
            "vertex invalid",
        ),
        "negative_threshold": (
            lambda data: data[:threshold_base] + struct.pack("<d", -1.0) + data[threshold_base + 8:],
            "threshold invalid",
        ),
        "leaf_range": (
            lambda data: data[:leaf_offset + 24] + struct.pack("<II", len(triangles), 1) + data[leaf_offset + 32:],
            "leaf range",
        ),
    }
    for name, (mutate, expected) in cases.items():
        broken = tmp_path / f"{name}.rmtmap"
        rejected_output = tmp_path / f"{name}.out.rmtmap"
        broken.write_bytes(mutate(base))
        result = run_tool(broken, rejected_output, expect_success=False)
        assert result.returncode != 0, name
        assert expected in (result.stderr + result.stdout), name
        assert not rejected_output.exists(), name


def test_existing_output_is_not_overwritten(tmp_path):
    source = write_map(tmp_path / "in.rmtmap", spread_triangles(12), thresholds_for(12))
    output = tmp_path / "out.rmtmap"
    run_tool(source, output)
    before = output.read_bytes()

    result = run_tool(source, output, expect_success=False)
    assert result.returncode != 0
    assert "already exists" in (result.stderr + result.stdout)
    assert output.read_bytes() == before


def test_existing_summary_is_not_overwritten(tmp_path):
    source = write_map(tmp_path / "in.rmtmap", spread_triangles(12), thresholds_for(12))
    output = tmp_path / "out.rmtmap"
    summary_path = tmp_path / "summary.json"
    summary_path.write_text("{}", encoding="utf-8")

    result = run_tool(source, output, summary_path, expect_success=False)
    assert result.returncode != 0
    assert "summary already exists" in (result.stderr + result.stdout)
    assert not output.exists()
    assert summary_path.read_text(encoding="utf-8") == "{}"


def test_output_must_differ_from_input(tmp_path):
    source = write_map(tmp_path / "in.rmtmap", spread_triangles(12), thresholds_for(12))
    before = source.read_bytes()

    result = run_tool(source, source, expect_success=False)
    assert result.returncode != 0
    assert "equals input path" in (result.stderr + result.stdout)
    assert source.read_bytes() == before


def test_help_and_usage(tmp_path):
    help_result = run_tool("--help")
    assert "usage" in help_result.stdout.lower()

    no_args = run_tool(expect_success=False)
    assert no_args.returncode == 2
    assert "usage" in no_args.stderr.lower()
