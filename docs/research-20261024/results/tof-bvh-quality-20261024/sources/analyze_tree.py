"""只读解析 .rmtmap 紧凑地形，输出 BVH 结构与包围盒重叠的静态统计。

相交判定用各轴有符号交集长度 signed[a] = min(hi_L,hi_R) - max(lo_L,lo_R)：
  any(signed < 0)        -> disjoint，交集为空，面积与体积都记 0；
  all(signed >= 0)       -> 非空交集；其中 any(signed == 0) 为 touch（面/棱/点接触），
                             all(signed > 0) 为正体积重叠。
clamp 到 0 之后算面积只能用于“已确认非空”的交集；不能用 area>0 反推是否相交，
否则 x 分离但 y/z 重叠的两盒会被误判相交。
薄面/平面几何的包围盒体积为 0，体积比在这些节点上无定义，单独计数排除；表面积比始终有定义。
用法：python3 analyze_tree.py <terrain.rmtmap> [out.json] | python3 analyze_tree.py --selftest
"""
import json
import struct
import sys
from array import array


def histogram(values, upper_bounds):
    """非累积桶：每个桶为 (lower_exclusive, upper_inclusive]，最后一桶 upper_inclusive 为 null 表示上溢。"""
    counts = [0] * (len(upper_bounds) + 1)
    for v in values:
        for i, bound in enumerate(upper_bounds):
            if v <= bound:
                counts[i] += 1
                break
        else:
            counts[-1] += 1
    out = []
    lower = None
    for i, bound in enumerate(upper_bounds):
        out.append({"lower_exclusive": lower, "upper_inclusive": bound, "count": counts[i]})
        lower = bound
    out.append({"lower_exclusive": upper_bounds[-1], "upper_inclusive": None, "count": counts[-1]})
    return out


def stats(values):
    if not values:
        return {"count": 0}
    ordered = sorted(values)
    n = len(ordered)

    def pct(p):
        return ordered[min(n - 1, int(round(p * (n - 1))))]

    return {
        "count": n,
        "mean": sum(ordered) / n,
        "p50": pct(0.50),
        "p95": pct(0.95),
        "p99": pct(0.99),
        "max": ordered[-1],
    }


def box_volume(ext):
    return ext[0] * ext[1] * ext[2]


def box_area(ext):
    return 2.0 * (ext[0] * ext[1] + ext[1] * ext[2] + ext[2] * ext[0])


def classify_pair(l_low, l_high, r_low, r_high):
    """按有符号交集长度判定两 AABB 关系，并给出非空交集的面积与体积。"""
    signed = [min(l_high[a], r_high[a]) - max(l_low[a], r_low[a]) for a in range(3)]
    if any(s < 0.0 for s in signed):
        return {"kind": "disjoint", "signed": signed, "area": 0.0, "volume": 0.0}
    clamped = [max(0.0, s) for s in signed]
    kind = "positive_overlap" if all(s > 0.0 for s in signed) else "touch"
    return {"kind": kind, "signed": signed, "area": box_area(clamped), "volume": box_volume(clamped)}


def selftest():
    cases = [
        ("x_separated_yz_overlap", (0, 0, 0), (1, 2, 2), (2, 0, 0), (3, 2, 2), "disjoint"),
        ("y_separated_xz_overlap", (0, 0, 0), (2, 1, 2), (0, 2, 0), (2, 3, 2), "disjoint"),
        ("touch_face_x", (0, 0, 0), (1, 2, 2), (1, 0, 0), (2, 2, 2), "touch"),
        ("positive_overlap", (0, 0, 0), (2, 2, 2), (1, 1, 1), (3, 3, 3), "positive_overlap"),
    ]
    failures = []
    for name, l_low, l_high, r_low, r_high, expect in cases:
        got = classify_pair(l_low, l_high, r_low, r_high)
        ok = got["kind"] == expect and (expect != "disjoint" or (got["area"] == 0.0 and got["volume"] == 0.0))
        print("%-24s signed=%s kind=%s expect=%s %s" % (name, got["signed"], got["kind"], expect, "OK" if ok else "FAIL"))
        if not ok:
            failures.append(name)
    if failures:
        print("selftest FAILED: %s" % ", ".join(failures))
        return 1
    print("selftest passed")
    return 0


def main():
    path = sys.argv[1]
    with open(path, "rb") as handle:
        header = handle.read(40)
        magic, version, triangles, nodes, leaf_limit, flags = struct.unpack("<8sIIIII", header[:28])
        tri_blob = handle.read(triangles * 36)
        node_blob = handle.read(nodes * 32)
    if magic[:8] != b"RMTMAP1\x00":
        raise SystemExit("unexpected magic: %r" % magic)

    tris = array("f")
    tris.frombytes(tri_blob)
    node_values = array("f")
    node_values.frombytes(node_blob)

    def node(i):
        base = i * 8
        low = (node_values[base], node_values[base + 1], node_values[base + 2])
        high = (node_values[base + 3], node_values[base + 4], node_values[base + 5])
        first = struct.unpack_from("<I", node_blob, i * 32 + 24)[0]
        second = struct.unpack_from("<i", node_blob, i * 32 + 28)[0]
        return low, high, first, second

    def extents(low, high):
        return [max(0.0, high[a] - low[a]) for a in range(3)]

    def triangle_area(first, count):
        total = 0.0
        for t in range(first, first + count):
            b = t * 9
            ax, ay, az = tris[b], tris[b + 1], tris[b + 2]
            bx, by, bz = tris[b + 3], tris[b + 4], tris[b + 5]
            cx, cy, cz = tris[b + 6], tris[b + 7], tris[b + 8]
            ux, uy, uz = bx - ax, by - ay, bz - az
            vx, vy, vz = cx - ax, cy - ay, cz - az
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            total += 0.5 * (nx * nx + ny * ny + nz * nz) ** 0.5
        return total

    depth = [0] * nodes
    leaf_sizes = []
    leaf_depths = []
    internal_depths = []
    zero_volume_nodes = 0
    zero_volume_leaves = 0
    zero_area_nodes = 0
    leaf_box_areas = []
    leaf_tightness = []
    overlap_area_ratio = []
    overlap_vol_ratio = []
    tightness_area = []
    internal_count = 0
    siblings_disjoint = 0
    siblings_touch = 0
    siblings_positive = 0
    area_ratio_excluded = 0
    vol_ratio_excluded = 0
    root_ext = None

    for i in range(nodes):
        low, high, first, second = node(i)
        ext = extents(low, high)
        if i == 0:
            root_ext = ext
        if second > 0:
            leaf_depths.append(depth[i])
            leaf_sizes.append(second)
            area = box_area(ext)
            leaf_box_areas.append(area)
            if box_volume(ext) == 0.0:
                zero_volume_leaves += 1
                zero_volume_nodes += 1
            if area == 0.0:
                zero_area_nodes += 1
            tri_area = triangle_area(first, second)
            if tri_area > 0.0 and area > 0.0:
                leaf_tightness.append(area / tri_area)
            continue
        internal_count += 1
        internal_depths.append(depth[i])
        if box_volume(ext) == 0.0:
            zero_volume_nodes += 1
        if box_area(ext) == 0.0:
            zero_area_nodes += 1
        left = first
        right = -second
        depth[left] = depth[i] + 1
        depth[right] = depth[i] + 1
        l_low, l_high, _, _ = node(left)
        r_low, r_high, _, _ = node(right)
        l_ext, r_ext = extents(l_low, l_high), extents(r_low, r_high)
        pair = classify_pair(l_low, l_high, r_low, r_high)
        if pair["kind"] == "disjoint":
            siblings_disjoint += 1
        else:
            if pair["kind"] == "touch":
                siblings_touch += 1
            else:
                siblings_positive += 1
            l_area, r_area = box_area(l_ext), box_area(r_ext)
            denom = min(l_area, r_area)
            if denom > 0.0:
                overlap_area_ratio.append(pair["area"] / denom)
            else:
                area_ratio_excluded += 1
            if pair["kind"] == "positive_overlap":
                l_vol, r_vol = box_volume(l_ext), box_volume(r_ext)
                denom_v = min(l_vol, r_vol)
                if denom_v > 0.0:
                    overlap_vol_ratio.append(pair["volume"] / denom_v)
                else:
                    vol_ratio_excluded += 1
        parent_area = box_area(ext)
        if parent_area > 0.0:
            tightness_area.append((box_area(l_ext) + box_area(r_ext)) / parent_area)

    report = {
        "source": path,
        "header": {
            "magic": "RMTMAP1",
            "version": version,
            "triangles": triangles,
            "nodes": nodes,
            "leaf_limit": leaf_limit,
            "flags": flags,
        },
        "tree": {
            "internal_nodes": internal_count,
            "leaves": nodes - internal_count,
            "root_depth": 0,
            "max_internal_depth": max(internal_depths) if internal_depths else 0,
            "max_leaf_depth": max(leaf_depths) if leaf_depths else 0,
            "leaf_depth_histogram": histogram(leaf_depths, [16, 17, 18, 19, 20]),
            "leaf_size_histogram": histogram(leaf_sizes, [1, 2, 4, 6, 8]),
            "leaf_size_mean": sum(leaf_sizes) / len(leaf_sizes) if leaf_sizes else 0.0,
            "histogram_note": "桶为非累积区间 (lower_exclusive, upper_inclusive]；upper_inclusive 为 null 表示上溢。",
        },
        "degenerate_boxes": {
            "note": "体积为 0 的节点包围盒（薄面/平面几何）；体积重叠比在这些节点上无定义",
            "zero_volume_nodes": zero_volume_nodes,
            "zero_volume_leaves": zero_volume_leaves,
            "zero_area_nodes": zero_area_nodes,
            "root_extent_m": root_ext,
        },
        "leaf_box": {
            "surface_area_m2": stats(leaf_box_areas),
            "box_area_over_triangle_area": stats(leaf_tightness),
        },
        "sibling_overlap": {
            "classification_note": "按各轴有符号交集长度判定；disjoint 的 any<0，touch 的 any==0，positive_overlap 的 all>0。",
            "internal_nodes": internal_count,
            "sibling_boxes_disjoint": siblings_disjoint,
            "sibling_boxes_touch": siblings_touch,
            "sibling_boxes_positive_overlap": siblings_positive,
            "disjoint_fraction": siblings_disjoint / internal_count if internal_count else 0.0,
            "intersection_area_note": "交集 AABB 面积 2*(ix*iy+iy*iz+iz*ix)，仅对非空交集计算；touch 时即接触面/棱面积。",
            "area_overlap_ratio_intersect_min_child": stats(overlap_area_ratio),
            "area_overlap_ratio_excluded_min_child_zero_area": area_ratio_excluded,
            "volume_overlap_ratio_positive_overlap_min_child": stats(overlap_vol_ratio),
            "volume_overlap_ratio_excluded_min_child_zero_volume": vol_ratio_excluded,
            "child_area_sum_over_parent_area": stats(tightness_area),
        },
    }
    out_path = sys.argv[2] if len(sys.argv) > 2 else None
    text = json.dumps(report, indent=2, ensure_ascii=False)
    if out_path:
        with open(out_path, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
    else:
        print(text)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--selftest":
        sys.exit(selftest())
    main()
