"""@file step_to_mesh.py
@brief 把 STEP 转成 Gazebo 可读的 STL，可先剔除混在装配里的杂散实体。

STEP 是 B-rep 文本格式。直接扫 CARTESIAN_POINT（见 step_measure.py）只能拿到零件的
局部坐标，装配体的摆放变换不会展开，尺寸会量错。本工具走 OpenCASCADE：先用
STEPControl_Reader 读入并展开装配，再用 BRepMesh_IncrementalMesh 做显示三角化。
这条路径对不完美的 CAD 容忍度高，比通用网格器稳健。

实测 RMUC 整机的 STEP 里混着一个直径约 190 mm 的球体，体积比第二大的零件大 30 倍，
会把包围盒从真实的约 150 mm 撑到 215 mm。因此提供 --list-solids 查看、--drop-solid
与 --drop-oversize-m 剔除。

依赖 OpenCASCADE 的 Python 绑定（wheel 自带内核，不需要系统装 FreeCAD）：
    python -m pip install cadquery-ocp

用法：
    python scripts/step_to_mesh.py 模型.step --list-solids --measure-only
    python scripts/step_to_mesh.py 模型.step --out 模型.stl --drop-solid 0
"""

import argparse
import pathlib
import sys


def read_unit_scale(path):
    """@brief 从 STEP 文本读出长度单位到米的换算系数。
    @param path STEP 文件路径。
    @return 换算系数；无法判断时返回 1.0。
    @note OpenCASCADE 按文件自身单位返回坐标，所以必须自己换算，否则毫米导出会被当成米。
          单位声明可能出现在文件很靠后的位置（实测这份 39 MB 的 STEP 在前 400 KB 里没有），
          因此必须全文扫描。
    """
    import re

    text = path.read_bytes().decode("utf-8", errors="replace")
    match = re.search(r"SI_UNIT\s*\(\s*(\.?[A-Z]*\.?|\$)\s*,\s*\.METRE\.\s*\)", text)
    if not match:
        return 1.0
    prefix = match.group(1).strip(". ")
    return {
        "MILLI": 1e-3, "CENTI": 1e-2, "DECI": 1e-1, "KILO": 1e3, "": 1.0, "$": 1.0
    }.get(prefix, 1.0)


def read_shape(path):
    """@brief 读取 STEP 并展开装配。
    @param path STEP 文件路径。
    @return (shape, 单位换算系数) 二元组；系数把文件坐标换算成米。
    """
    from OCP.STEPControl import STEPControl_Reader
    from OCP.IFSelect import IFSelect_RetDone

    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"STEP 读取失败：{path}")
    reader.TransferRoots()
    return reader.OneShape(), read_unit_scale(path)


def collect_solids(shape):
    """@brief 按遍历顺序收集所有实体。
    @param shape OpenCASCADE 拓扑形状。
    @return 实体列表，下标稳定，供 --drop-solid 使用。
    """
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    solid_of = getattr(TopoDS, "Solid_s", None) or TopoDS.Solid
    solids = []
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    while explorer.More():
        solids.append(solid_of(explorer.Current()))
        explorer.Next()
    return solids


def solid_stats(solid, scale):
    """@brief 量一个实体的体积与包围盒。
    @param solid OpenCASCADE 实体。
    @param scale 文件坐标到米的换算系数。
    @return (体积 m³, 尺寸三元组 m, 中心三元组 m) 三元组。
    """
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp

    box = Bnd_Box()
    if hasattr(BRepBndLib, "Add_s"):
        BRepBndLib.Add_s(solid, box)
    else:
        BRepBndLib.Add(solid, box)
    low, high = box.CornerMin(), box.CornerMax()
    extent = tuple((high.Coord(i) - low.Coord(i)) * scale for i in range(1, 4))
    center = tuple((high.Coord(i) + low.Coord(i)) / 2 * scale for i in range(1, 4))
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, props)
    return abs(props.Mass()) * scale ** 3, extent, center


def build_compound(solids):
    """@brief 把若干实体合成一个复合体，保留各自的摆放位置。
    @param solids 实体列表。
    @return TopoDS_Compound。
    """
    from OCP.BRep import BRep_Builder
    from OCP.TopoDS import TopoDS_Compound

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for solid in solids:
        builder.Add(compound, solid)
    return compound


def report_bounds(shape, scale, label):
    """@brief 打印包围盒与实体数。
    @param shape OpenCASCADE 拓扑形状。
    @param scale 文件坐标到米的换算系数。
    @param label 输出前缀。
    @return 尺寸三元组，单位米。
    """
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib

    box = Bnd_Box()
    if hasattr(BRepBndLib, "Add_s"):
        BRepBndLib.Add_s(shape, box)
    else:
        BRepBndLib.Add(shape, box)
    # 该绑定下 Get() 返回 Bnd_Box::Limits 结构体，用角点更稳。
    low, high = box.CornerMin(), box.CornerMax()
    xmin, xmax = low.X() * scale, high.X() * scale
    ymin, ymax = low.Y() * scale, high.Y() * scale
    zmin, zmax = low.Z() * scale, high.Z() * scale
    extent = (xmax - xmin, ymax - ymin, zmax - zmin)
    print(f"{label} 包围盒 min [{xmin:.4f}, {ymin:.4f}, {zmin:.4f}] "
          f"max [{xmax:.4f}, {ymax:.4f}, {zmax:.4f}]")
    print(f"{label} 尺寸 {extent[0] * 1000:.1f} × {extent[1] * 1000:.1f} × "
          f"{extent[2] * 1000:.1f} mm")
    return extent


def list_solids(solids, scale, limit):
    """@brief 按体积从大到小列出实体，附稳定下标。
    @param solids 实体列表。
    @param scale 文件坐标到米的换算系数。
    @param limit 最多列出多少个。
    """
    stats = [solid_stats(solid, scale) for solid in solids]
    order = sorted(range(len(stats)), key=lambda i: -stats[i][0])
    print(f"实体共 {len(solids)} 个，按体积排序（下标为 --drop-solid 使用的稳定下标）：")
    print("   下标      体积 m³        尺寸 mm            中心 mm")
    for index in order[:limit]:
        volume, extent, center = stats[index]
        print("   {:>4}  {:>12.3e}  {:6.1f}×{:6.1f}×{:6.1f}  "
              "({:7.1f},{:7.1f},{:7.1f})".format(
                  index, volume, extent[0] * 1000, extent[1] * 1000, extent[2] * 1000,
                  center[0] * 1000, center[1] * 1000, center[2] * 1000))
    if len(order) > limit:
        print(f"   …… 其余 {len(order) - limit} 个体积更小，省略")


def count_triangles(shape):
    """@brief 统计所有面的三角化片数。
    @param shape OpenCASCADE 拓扑形状。
    @return 三角面数。
    """
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location

    total = 0
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    # 不同绑定的静态方法命名不一致：有的带 _s 后缀，有的直接用类名。
    face_of = getattr(TopoDS, "Face_s", None) or TopoDS.Face
    triangulation_of = getattr(BRep_Tool, "Triangulation_s", None) or BRep_Tool.Triangulation
    while explorer.More():
        face = face_of(explorer.Current())
        location = TopLoc_Location()
        triangulation = triangulation_of(face, location)
        if triangulation is not None:
            total += triangulation.NbTriangles()
        explorer.Next()
    return total


def tessellate(shape, scale, output, deflection_m):
    """@brief 做显示三角化并写出 STL。
    @param shape OpenCASCADE 拓扑形状。
    @param scale 文件坐标到米的换算系数。
    @param output 输出 STL 路径。
    @param deflection_m 线性偏差，单位米；越小越精细。
    @return 三角面数。
    """
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.StlAPI import StlAPI_Writer

    # 偏差要按文件单位给出，因此除以换算系数还原回文件坐标。
    BRepMesh_IncrementalMesh(shape, deflection_m / scale, False, 0.5, True).Perform()
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    if not writer.Write(shape, str(output)):
        raise RuntimeError(f"STL 写出失败：{output}")
    return count_triangles(shape)


def main(argv=None):
    """@brief 解析参数、读取 STEP、剔除指定实体，可选地三角化并写出。
    @param argv 命令行参数；None 表示取 sys.argv。
    @return 成功为 0，参数或运行错误为非 0。
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", help="输入 STEP 文件")
    parser.add_argument("--out", help="输出 STL 路径")
    parser.add_argument(
        "--deflection-m",
        type=float,
        default=0.0015,
        help="显示三角化的线性偏差（米），默认 0.0015；越小越精细也越慢",
    )
    parser.add_argument(
        "--measure-only", action="store_true", help="只报告尺寸，不做三角化"
    )
    parser.add_argument(
        "--list-solids", action="store_true", help="按体积列出各实体及其稳定下标"
    )
    parser.add_argument(
        "--list-limit", type=int, default=25, help="--list-solids 最多列出多少条"
    )
    parser.add_argument(
        "--drop-solid",
        type=int,
        action="append",
        default=[],
        metavar="N",
        help="剔除下标为 N 的实体，可重复；下标见 --list-solids",
    )
    parser.add_argument(
        "--drop-oversize-m",
        type=float,
        help="剔除任一轴尺寸超过该值（米）的实体，用于清掉混入的大件",
    )
    args = parser.parse_args(argv)

    source = pathlib.Path(args.step)
    if not source.exists():
        print(f"找不到 {source}", file=sys.stderr)
        return 2
    try:
        shape, scale = read_shape(source)
    except ImportError:
        print("缺少 OpenCASCADE 绑定：python -m pip install cadquery-ocp", file=sys.stderr)
        return 3

    solids = collect_solids(shape)
    if args.list_solids:
        list_solids(solids, scale, args.list_limit)

    kept = list(solids)
    if args.drop_solid or args.drop_oversize_m:
        stats = [solid_stats(solid, scale) for solid in solids]
        drop = set(args.drop_solid)
        if args.drop_oversize_m:
            limit = args.drop_oversize_m
            drop |= {i for i, (_, extent, _) in enumerate(stats) if max(extent) > limit}
        for index in sorted(drop):
            if 0 <= index < len(solids):
                _, extent, center = stats[index]
                print(f"剔除实体 {index}：尺寸 {extent[0] * 1000:.1f}×{extent[1] * 1000:.1f}×"
                      f"{extent[2] * 1000:.1f} mm，中心 ({center[0] * 1000:.1f},"
                      f"{center[1] * 1000:.1f},{center[2] * 1000:.1f}) mm")
        kept = [solid for i, solid in enumerate(solids) if i not in drop]
        print(f"保留 {len(kept)} / {len(solids)} 个实体")
        if not kept:
            print("全部实体都被剔除，请放宽条件", file=sys.stderr)
            return 4
    shape = build_compound(kept) if len(kept) != len(solids) else shape

    report_bounds(shape, scale, f"[{source.name}]")
    if args.measure_only or not args.out:
        return 0
    triangles = tessellate(shape, scale, args.out, args.deflection_m)
    size_mb = pathlib.Path(args.out).stat().st_size / 1e6
    print(f"已写出 {args.out}：{triangles:,} 面，{size_mb:.1f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
