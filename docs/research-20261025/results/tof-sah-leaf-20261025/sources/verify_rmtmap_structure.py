"""独立读回 RMTMAP1 紧凑地图，核对节点结构与三角形/阈值记录置换。

对给定地图逐节点检查：头部 magic/版本/flags/leaf_limit、文件长度与计数一致、节点数不超树上界、
叶子上限与范围、子节点索引（前序且大于父节点）、树连通、叶子对三角形的完整覆盖、子盒包含于
父盒、最大节点深度；并把 (36 B 三角形, 8 B 阈值) 记录对与输入地图做多重集比较，确认只发生置换。
与 simulation/research/test_terrain_sah.py 的结构检查同一口径，用于 40 MB 级成品地图。

用法：
  python3 verify_rmtmap_structure.py <input.rmtmap> <map.rmtmap> <build_leaf_cap>
"""

import hashlib
import struct
import sys

HEADER = struct.Struct("<8s8I")
NODE = struct.Struct("<6fIi")
MAGIC = b"RMTMAP1\x00"
NODE_BYTES = NODE.size
TRIANGLE_BYTES = 36
THRESHOLD_BYTES = 8
MAX_NODE_DEPTH = 64
NOMINAL_LEAF_LIMIT = 8


def read_map(path):
    with open(path, "rb") as handle:
        data = handle.read()
    magic, version, triangles, nodes, leaf_limit, flags, *_ = HEADER.unpack_from(data, 0)
    assert magic == MAGIC, f"{path}: magic"
    assert version == 1, f"{path}: version"
    assert flags == 1, f"{path}: flags"
    assert leaf_limit == NOMINAL_LEAF_LIMIT, f"{path}: header leaf_limit {leaf_limit} != {NOMINAL_LEAF_LIMIT}"
    triangle_base = HEADER.size
    node_base = triangle_base + triangles * TRIANGLE_BYTES
    threshold_base = node_base + nodes * NODE_BYTES
    assert len(data) == threshold_base + triangles * THRESHOLD_BYTES, f"{path}: file size"
    assert nodes <= 2 * triangles - 1, f"{path}: node count exceeds tree bound"
    return {
        "bytes": len(data),
        "triangles": triangles,
        "nodes": nodes,
        "leaf_limit": leaf_limit,
        "node_records": [NODE.unpack_from(data, node_base + i * NODE_BYTES) for i in range(nodes)],
        "triangle_bytes": [data[triangle_base + i * TRIANGLE_BYTES:triangle_base + (i + 1) * TRIANGLE_BYTES]
                           for i in range(triangles)],
        "threshold_bytes": [data[threshold_base + i * THRESHOLD_BYTES:threshold_base + (i + 1) * THRESHOLD_BYTES]
                            for i in range(triangles)],
    }


def check_structure(records, triangles, leaf_cap, label):
    covered = bytearray(triangles)
    seen = bytearray(len(records))
    depth = [0] * len(records)
    stack = [0]
    visited = 0
    leaves = 0
    max_leaf = 0
    max_depth = 0
    while stack:
        index = stack.pop()
        assert not seen[index], f"{label}: node {index} reached twice"
        seen[index] = 1
        visited += 1
        low, high, first, second = records[index][0:3], records[index][3:6], records[index][6], records[index][7]
        max_depth = max(max_depth, depth[index])
        if second > 0:
            leaves += 1
            max_leaf = max(max_leaf, second)
            assert second <= leaf_cap, f"{label}: leaf {index} size {second} > cap {leaf_cap}"
            assert first + second <= triangles, f"{label}: leaf {index} range"
            for triangle in range(first, first + second):
                assert not covered[triangle], f"{label}: triangle {triangle} covered twice"
                covered[triangle] = 1
            continue
        left, right = first, -second
        assert index < left < len(records) and index < right < len(records), f"{label}: child index at {index}"
        for child in (left, right):
            child_low, child_high = records[child][0:3], records[child][3:6]
            assert all(child_low[axis] >= low[axis] for axis in range(3)), f"{label}: child {child} low outside parent"
            assert all(child_high[axis] <= high[axis] for axis in range(3)), f"{label}: child {child} high outside parent"
            depth[child] = depth[index] + 1
            stack.append(child)
    assert visited == len(records), f"{label}: visited {visited} != {len(records)}"
    assert all(covered), f"{label}: some triangle is not covered"
    assert max_depth < MAX_NODE_DEPTH, f"{label}: max node depth {max_depth} >= {MAX_NODE_DEPTH}"
    return {"leaves": leaves, "internal_nodes": visited - leaves, "max_leaf_size": max_leaf,
            "max_node_depth": max_depth}


def main():
    if len(sys.argv) != 4:
        print(__doc__.strip())
        return 2
    input_path, map_path, leaf_cap = sys.argv[1], sys.argv[2], int(sys.argv[3])
    source = read_map(input_path)
    target = read_map(map_path)
    assert target["triangles"] == source["triangles"], "triangle count changed"
    structure = check_structure(target["node_records"], target["triangles"], leaf_cap, map_path)
    # 记录对多重集必须一致：输出记录是输入记录的一个置换，三角形与阈值成对移动。
    # 网格存在完全相同的记录对，因此按多重集比较，而不是要求记录对唯一。
    pairs = sorted(zip(target["triangle_bytes"], target["threshold_bytes"]))
    expected = sorted(zip(source["triangle_bytes"], source["threshold_bytes"]))
    assert pairs == expected, "record-pair multiset differs from input"
    duplicates = len(expected) - len(set(expected))
    print(f"{map_path}")
    print(f"  bytes={target['bytes']} triangles={target['triangles']} nodes={target['nodes']} "
          f"header_leaf_limit={target['leaf_limit']} build_leaf_cap={leaf_cap}")
    print(f"  leaves={structure['leaves']} internal_nodes={structure['internal_nodes']} "
          f"max_leaf_size={structure['max_leaf_size']} max_node_depth={structure['max_node_depth']}")
    print(f"  node_bytes={target['nodes'] * NODE_BYTES} duplicate_record_pairs={duplicates}")
    print("  connectivity=ok coverage=ok parent_bounds=ok leaf_range=ok child_range=ok record_pairs=ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
