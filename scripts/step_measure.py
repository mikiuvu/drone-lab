"""@file step_measure.py
@brief 直接解析 STEP 文本里的 CARTESIAN_POINT，量出零件或装配体的坐标包围盒。

不依赖任何 CAD 内核，只用标准库正则扫描文本。用途是在没有 SolidWorks/FreeCAD 的
机器上，先从导出的 STEP 拿到可信的尺寸，再决定 Gazebo 模型里的网格缩放与安装位置。

用法：
    python scripts/step_measure.py 模型.step [模型2.step ...]

@note 单个零件的包围盒是准确的；对**装配体**，各零部件在 STEP 里由
      AXIS2_PLACEMENT_3D 摆放，本工具不展开这些变换，因此得到的是所有零件在各自
      局部坐标系下点集的并集，只能当作量级估计。装配体请导出为单件或先做布尔合并。
"""

import pathlib
import re
import sys
from collections import Counter

# 匹配 CARTESIAN_POINT ( '名称', ( x, y[, z] ) )，允许任意空白与换行。
POINT_PATTERN = re.compile(
    r"CARTESIAN_POINT\s*\(\s*'[^']*'\s*,\s*\(\s*([-\d.eE+]+(?:\s*,\s*[-\d.eE+]+)*)\s*\)\s*\)"
)
ENTITY_PATTERN = re.compile(r"^\s*#\d+\s*=\s*([A-Z_0-9]+)", re.M)


def parse_units(text):
    """@brief 从 STEP 头部推断长度单位。
    @param text STEP 文件全文。
    @return (单位名, 到米的换算系数) 二元组；无法判断时返回 ('未知', 1.0)。
    """
    # 形如 SI_UNIT ( .MILLI., .METRE. ) 或 SI_UNIT ( $, .METRE. )。
    match = re.search(
        r"SI_UNIT\s*\(\s*(\.?[A-Z]*\.?|\\$)\s*,\s*\.METRE\.\s*\)", text
    )
    if not match:
        return "未知", 1.0
    prefix = match.group(1).strip(". ")
    scales = {"MILLI": 1e-3, "CENTI": 1e-2, "DECI": 1e-1, "KILO": 1e3, "": 1.0, "$": 1.0}
    return prefix or "无前缀", scales.get(prefix, 1.0)


def measure(path):
    """@brief 统计一个 STEP 文件的点集包围盒。
    @param path STEP 文件路径。
    @return 统计字典；没有点或解析失败时返回 None。
    """
    text = path.read_text(encoding="utf-8", errors="replace")
    unit_name, scale = parse_units(text)
    kinds = Counter(ENTITY_PATTERN.findall(text))

    points = []
    for match in POINT_PATTERN.finditer(text):
        values = [float(v) for v in match.group(1).split(",")]
        if len(values) == 3:
            points.append(tuple(values))
        elif len(values) == 2:
            points.append((values[0], values[1], 0.0))
    if not points:
        return None

    axes = list(zip(*points))
    low = [min(a) for a in axes]
    high = [max(a) for a in axes]
    return {
        "points": len(points),
        "kinds": kinds,
        "unit": unit_name,
        "scale": scale,
        "low": low,
        "high": high,
        "extent": [high[i] - low[i] for i in range(3)],
    }


def main(argv):
    """@brief 逐个文件打印包围盒与主要实体构成。
    @param argv 命令行参数，除程序名外均为 STEP 路径。
    @return 全部成功为 0，否则为 1。
    """
    if len(argv) < 2:
        print(__doc__)
        return 1
    failed = 0
    for name in argv[1:]:
        path = pathlib.Path(name)
        print(f"\n=== {path.name} ===")
        if not path.exists():
            print("  文件不存在")
            failed = 1
            continue
        result = measure(path)
        if result is None:
            print("  没有解析到 CARTESIAN_POINT")
            failed = 1
            continue
        scale = result["scale"]
        print(f"  单位 {result['unit']}（×{scale:g} m） 点数 {result['points']:,}")
        print(
            "  包围盒 min [{:.2f}, {:.2f}, {:.2f}]  max [{:.2f}, {:.2f}, {:.2f}]".format(
                *result["low"], *result["high"]
            )
        )
        print(
            "  尺寸 {:.2f} × {:.2f} × {:.2f} {}".format(
                *result["extent"], result["unit"]
            )
        )
        if scale != 1.0:
            print(
                "  换算成米 {:.4f} × {:.4f} × {:.4f} m".format(
                    *(value * scale for value in result["extent"])
                )
            )
        top = ", ".join(f"{k}×{v}" for k, v in result["kinds"].most_common(5))
        print(f"  主要实体 {top}")
    return failed


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
