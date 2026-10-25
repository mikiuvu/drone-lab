# @file build_terrain_index.py
# @brief 离线生成地图声明的预建地形索引，并写入源与索引的指纹 manifest。

"""用法：
  python simulation/build_terrain_index.py [--map simulation/maps/rmuc_2027.json] [--force]

读取地图 JSON 的 terrain_triangles_file 与 terrain_index_file，在 WSL 内构建
simulation/research 的地形工具，依次执行紧凑地形导出与 SAH 重建，把结果原子替换到索引路径，
最后写入 <索引文件名>.manifest.json。

manifest 记录源与索引的字节数、SHA-256 与 FNV-1a 64 指纹，以及决定索引内容的工具依赖源码
SHA-256。缓存命中（源、工具依赖与既有产物全部一致）时不重建；产物缺失、损坏或过期时重建。

索引与 manifest 都先落同目录临时文件再原子替换，且安装前拒绝索引、manifest 与原始网格同路或
互为别名。工具失败或校验失败都保留原有完整产物；两次原子替换之间被中断时留下的是新索引与旧
manifest，启动校验会因指纹不符而拒绝加载，不会静默使用过期索引。构建工具与中间文件都在 work
目录，不写入源码目录，也不做任何远端操作。
"""

import argparse
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
MANIFEST_SUFFIX = ".manifest.json"
MANIFEST_SCHEMA = 1
MANIFEST_BUILDER = "simulation/build_terrain_index.py"
FNV_OFFSET_BASIS = 14695981039346656037
FNV_PRIME = 1099511628211
COMPACT_HEADER = struct.Struct("<8s8I")
# 紧凑格式头部的 magic 字段是 8 字节固定宽度，短于它的字面量后面跟 NUL。
COMPACT_MAGIC = b"RMTMAP1\x00"
COMPACT_VERSION = 1
COMPACT_FLAGS_THRESHOLDS_FLOAT64 = 1
# 决定索引内容的工具与实现：工具源码、被复用的 companion 地形实现、manifest 契约与本文档脚本。
TOOL_SOURCES = (
    "simulation/research/terrain_compact_tool.cpp",
    "simulation/research/terrain_sah_tool.cpp",
    "simulation/companion/src/terrain.cpp",
    "simulation/companion/include/companion/terrain.hpp",
    "simulation/companion/include/companion/terrain_index.hpp",
    "simulation/build_terrain_index.py",
)
DEFAULT_MAP = REPO_ROOT / "simulation/maps/rmuc_2027.json"
DEFAULT_WORK_DIR = REPO_ROOT / "work/terrain-index"
BLOCK = 1 << 20


def sha256_file(path):
    """流式计算文件 SHA-256。"""
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(BLOCK), b""):
            digest.update(block)
    return digest.hexdigest()


def fnv1a64_file(path):
    """流式计算 FNV-1a 64，返回固定 16 位小写十六进制。"""
    digest = FNV_OFFSET_BASIS
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(BLOCK), b""):
            for byte in block:
                digest ^= byte
                digest = (digest * FNV_PRIME) & 0xFFFFFFFFFFFFFFFF
    return "{:016x}".format(digest)


def file_record(path):
    """源或索引文件在 manifest 中的记录：名称、字节数、SHA-256 与 FNV-1a 64。"""
    return {
        "name": path.name,
        "bytes": path.stat().st_size,
        "sha256": sha256_file(path),
        "fnv1a64": fnv1a64_file(path),
    }


def compact_header(path):
    """读取 RMTMAP1 头部并做格式校验。"""
    with open(path, "rb") as handle:
        raw = handle.read(COMPACT_HEADER.size)
    if len(raw) != COMPACT_HEADER.size:
        raise RuntimeError("compact terrain is truncated: " + str(path))
    magic, version, triangles, nodes, leaf_limit, flags, *_rest = COMPACT_HEADER.unpack(raw)
    if magic != COMPACT_MAGIC:
        raise RuntimeError("compact terrain magic mismatch: " + str(path))
    if version != COMPACT_VERSION:
        raise RuntimeError("compact terrain version mismatch: " + str(path))
    if flags != COMPACT_FLAGS_THRESHOLDS_FLOAT64:
        raise RuntimeError("compact terrain flags unsupported: " + str(path))
    return {"format": "RMTMAP1", "version": version, "triangles": triangles, "nodes": nodes,
            "leaf_limit": leaf_limit}


def resolve_index(raw, value):
    """索引取值相对 terrain_triangles_file 的父目录，绝对路径原样使用。"""
    candidate = Path(value)
    return candidate if candidate.is_absolute() else raw.parent / candidate


def manifest_path(index):
    """manifest 路径：索引文件同目录的 <索引文件名>.manifest.json。"""
    return index.parent / (index.name + MANIFEST_SUFFIX)


def assert_distinct_paths(raw, index, manifest):
    """拒绝索引或 manifest 与原始网格同路或互为别名；安装会原子替换目标，不能覆盖源。"""
    resolved_raw = raw.resolve()
    resolved_index = index.resolve()
    resolved_manifest = manifest.resolve()
    if resolved_raw.is_dir() or index.is_dir():
        raise RuntimeError("terrain source or index path is a directory")
    if resolved_index == resolved_raw:
        raise RuntimeError("terrain_index_file resolves to the source mesh: " + str(index))
    if resolved_manifest == resolved_raw or resolved_manifest == resolved_index:
        raise RuntimeError("terrain index manifest resolves to another artifact: " + str(manifest))
    if index.exists():
        raw_stat = os.stat(resolved_raw)
        index_stat = os.stat(resolved_index)
        if (raw_stat.st_dev, raw_stat.st_ino) == (index_stat.st_dev, index_stat.st_ino):
            raise RuntimeError("terrain index is a hard link of the source mesh: " + str(index))


def repo_relative(path):
    """仓库内文件写成 POSIX 相对路径，仓库外保留原路径。"""
    try:
        return path.resolve().relative_to(REPO_ROOT).as_posix()
    except ValueError:
        return str(path.resolve())


def tools_record():
    """工具依赖源码的 SHA-256；缺文件即失败，避免用不完整的依赖集合判定缓存。"""
    record = {}
    for relative in TOOL_SOURCES:
        path = REPO_ROOT / relative
        if not path.is_file():
            raise RuntimeError("tool source missing: " + str(path))
        record[relative] = sha256_file(path)
    return record


def posix_path(path):
    """把 Windows 路径改写成 WSL 可见的 /mnt/<drive> 形式；非 Windows 平台原样返回。"""
    text = str(path)
    if os.name != "nt":
        return text
    drive, rest = os.path.splitdrive(text)
    if len(drive) == 2 and drive[1] == ":":
        return "/mnt/" + drive[0].lower() + rest.replace("\\", "/")
    return text.replace("\\", "/")


class Shell:
    """在 WSL 内执行工具命令；已在 Linux 内运行时直接执行。"""

    def __init__(self, distro, repo_root):
        self._distro = distro
        self._repo = repo_root

    def argv(self, arguments):
        arguments = [posix_path(argument) for argument in arguments]
        if os.name != "nt":
            return arguments
        return ["wsl.exe", "-d", self._distro, "--cd", posix_path(self._repo), "--exec", *arguments]

    def run(self, arguments):
        command = self.argv(arguments)
        result = subprocess.run(command, capture_output=True, text=True, encoding="utf-8",
                                errors="replace")
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or "").strip()
            raise RuntimeError("command failed ({}): {}\n{}".format(
                result.returncode, " ".join(command), detail))
        return result.stdout or ""


def build_tools(shell, build_dir):
    """在 WSL 内 Release 构建地形工具。"""
    shell.run(["cmake", "-S", REPO_ROOT / "simulation/research", "-B", build_dir, "-G", "Ninja",
               "-DCMAKE_BUILD_TYPE=Release"])
    shell.run(["cmake", "--build", build_dir, "--target", "terrain_compact_tool", "terrain_sah_tool"])


def cache_decision(index, source_record, tools):
    """判定既有产物是否可直接使用；返回 (是否命中, 原因)。"""
    manifest = manifest_path(index)
    if not index.is_file() or not manifest.is_file():
        return False, "missing artifact"
    try:
        recorded = json.loads(manifest.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        return False, "unreadable manifest: {}".format(error)
    if not isinstance(recorded, dict):
        return False, "manifest is not an object"
    if recorded.get("schema") != MANIFEST_SCHEMA:
        return False, "manifest schema"
    if recorded.get("builder") != MANIFEST_BUILDER:
        return False, "manifest builder"
    if recorded.get("source") != source_record:
        return False, "source changed"
    if recorded.get("tools") != tools:
        return False, "tools changed"
    recorded_index = recorded.get("index")
    if not isinstance(recorded_index, dict):
        return False, "manifest index record"
    # 逐字段核对整条索引记录：启动校验会拒绝名称或指纹损坏的 manifest，缓存不能跳过它。
    for key, value in file_record(index).items():
        if recorded_index.get(key) != value:
            return False, "index " + key
    return True, "up to date"


def rebuild(shell, map_path, raw, index, source_record, tools, tools_dir, work_dir, distro):
    """重建索引并返回 manifest 内容；失败时抛异常，调用方保留原有产物。"""
    stage = work_dir / "stage"
    stage.mkdir(parents=True, exist_ok=True)
    median = stage / (index.stem + ".median.rmtmap")
    staged = stage / (index.name + ".new")
    summary_path = stage / "sah-summary.json"
    for path in (median, staged, summary_path):
        path.unlink(missing_ok=True)
    compact_tool = tools_dir / "terrain_compact_tool"
    sah_tool = tools_dir / "terrain_sah_tool"
    for tool in (compact_tool, sah_tool):
        if not tool.is_file():
            raise RuntimeError("terrain tool missing: " + str(tool))
    # 已存在的输出不会被覆盖：工具拒绝写入既有路径，这里只清理本脚本自己的临时文件。
    shell.run([compact_tool, "export", raw, median])
    shell.run([sah_tool, median, staged, summary_path])
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    load_report = json.loads(shell.run([compact_tool, "load", staged]))

    header = compact_header(staged)
    source_faces = source_record["bytes"] // 36
    if header["triangles"] != load_report["triangles"]:
        raise RuntimeError("staged index triangle count differs from the loader report")
    if not 0 < header["triangles"] <= source_faces:
        raise RuntimeError("staged index triangle count is out of range for the source mesh")
    if summary["input_map"]["triangles"] != summary["output_map"]["triangles"]:
        raise RuntimeError("SAH rebuild changed the triangle count")
    if header["triangles"] != summary["output_map"]["triangles"]:
        raise RuntimeError("staged index triangle count differs from the SAH summary")
    if summary["output_map"]["nodes"] != header["nodes"] or summary["output_map"]["leaf_limit"] != header["leaf_limit"]:
        raise RuntimeError("staged index header differs from the SAH summary")
    if summary["permutation"]["bijection"] is not True or summary["permutation"]["record_mismatches"] != 0:
        raise RuntimeError("SAH rebuild did not preserve records as a bijection")
    if summary["tree"]["max_leaf_size"] > header["leaf_limit"]:
        raise RuntimeError("SAH rebuild exceeded the leaf limit")
    if summary["tree"]["max_internal_depth"] > 62 or summary["tree"]["max_leaf_depth"] > 62:
        raise RuntimeError("SAH rebuild exceeded the traversal depth bound")

    # 索引与 manifest 都先落同目录临时文件再原子替换：中途失败不会留下半成品。
    index.parent.mkdir(parents=True, exist_ok=True)
    index_temp = index.parent / ("." + index.name + ".tmp")
    manifest_temp = manifest_path(index).with_name(manifest_path(index).name + ".tmp")
    try:
        shutil.copyfile(staged, index_temp)
        if sha256_file(index_temp) != sha256_file(staged):
            raise RuntimeError("staged copy does not match the built index")
        index_record = file_record(index_temp)
        # 记录用最终文件名：启动校验按索引文件名比对 manifest，临时文件名会直接被拒绝。
        index_record["name"] = index.name
        manifest = {
            "schema": MANIFEST_SCHEMA,
            "builder": MANIFEST_BUILDER,
            "map": repo_relative(map_path),
            "source": source_record,
            "index": dict(index_record, **header),
            "tools": tools,
            "build": {
                "distro": distro,
                "tools_dir": posix_path(tools_dir),
                "sah_splits": summary["tree"]["sah_splits"],
                "median_splits": summary["tree"]["median_splits"],
                "max_internal_depth": summary["tree"]["max_internal_depth"],
                "max_leaf_depth": summary["tree"]["max_leaf_depth"],
                "bijection": summary["permutation"]["bijection"],
                "record_mismatches": summary["permutation"]["record_mismatches"],
            },
        }
        manifest_temp.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
                                 encoding="utf-8")
        # 先索引后 manifest：中断只会留下新索引与旧 manifest 的不一致状态，启动校验必然拒绝。
        os.replace(index_temp, index)
        os.replace(manifest_temp, manifest_path(index))
    finally:
        for leftover in (index_temp, manifest_temp):
            leftover.unlink(missing_ok=True)
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP, help="地图 JSON")
    parser.add_argument("--distro", default="Ubuntu-22.04", help="WSL 发行版")
    parser.add_argument("--work-dir", type=Path, default=DEFAULT_WORK_DIR, help="中间文件目录")
    parser.add_argument("--build-dir", type=Path, default=None, help="工具构建目录")
    parser.add_argument("--tools", type=Path, default=None, help="既有工具目录，提供时不再构建")
    parser.add_argument("--no-build-tools", action="store_true", help="跳过工具构建")
    parser.add_argument("--force", action="store_true", help="忽略缓存强制重建")
    args = parser.parse_args(argv)

    map_path = args.map.resolve()
    config = json.loads(map_path.read_text(encoding="utf-8"))
    for key in ("terrain_triangles_file", "terrain_index_file"):
        if key not in config:
            raise RuntimeError("map must declare {}: {}".format(key, map_path))
    raw = (map_path.parent / config["terrain_triangles_file"]).resolve()
    index = resolve_index(raw, config["terrain_index_file"])
    if not raw.is_file():
        raise RuntimeError("terrain source missing: " + str(raw))
    assert_distinct_paths(raw, index, manifest_path(index))
    work_dir = args.work_dir.resolve()
    build_dir = (args.build_dir or (work_dir / "build")).resolve()

    source_record = file_record(raw)
    tools = tools_record()
    if not args.force:
        hit, reason = cache_decision(index, source_record, tools)
        if hit:
            print(json.dumps({"status": "up-to-date", "reason": reason, "map": str(map_path),
                              "source": source_record, "index": file_record(index),
                              "manifest": str(manifest_path(index))}, ensure_ascii=False, indent=2))
            return 0
    else:
        reason = "forced rebuild"

    shell = Shell(args.distro, REPO_ROOT)
    if args.tools is not None:
        tools_dir = args.tools.resolve()
    else:
        tools_dir = build_dir
        if not args.no_build_tools:
            build_tools(shell, build_dir)
    manifest = rebuild(shell, map_path, raw, index, source_record, tools, tools_dir, work_dir, args.distro)
    print(json.dumps({"status": "rebuilt", "reason": reason, "map": str(map_path),
                      "source": manifest["source"], "index": manifest["index"],
                      "manifest": str(manifest_path(index)), "tools_dir": posix_path(tools_dir),
                      "stage": str(work_dir / "stage")}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as error:  # 失败保留原有产物，退出码非零并给出原因。
        print("build_terrain_index: {}".format(error), file=sys.stderr)
        sys.exit(1)
