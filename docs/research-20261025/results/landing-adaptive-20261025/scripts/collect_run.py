"""@file collect_run.py
@brief 把本次 SITL 的 runtime 运行目录与 WSL PX4 ULog 目录按字节复制到任务 work 目录，
逐文件校验 SHA-256 并写出复制清单。
@note 源目录只读不移动；目标已存在时拒绝覆盖。
"""

import hashlib
import json
import shutil
import sys
from pathlib import Path

WORK_ROOT = Path("/mnt/d/Robomaster code/drone/work/landing-adaptive-20261025")
LOCAL_ROOT = Path("/mnt/d/Robomaster code/drone/simulation/runtime")
WSL_ROOT = Path("/home/devcontainers/drone-sim/runtime")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def under(child, root):
    child, root = child.resolve(), root.resolve()
    return child == root or root in child.parents


def copy_tree(src, dst, entries):
    src, dst = src.resolve(), dst.resolve()
    if not src.is_dir():
        raise SystemExit(f"source missing: {src}")
    if not under(dst, WORK_ROOT):
        raise SystemExit(f"destination escapes work root: {dst}")
    if dst.exists():
        raise SystemExit(f"destination already exists, refusing to overwrite: {dst}")
    shutil.copytree(src, dst)
    for path in sorted(p for p in src.rglob("*") if p.is_file()):
        rel = path.relative_to(src)
        target = dst / rel
        if not target.is_file():
            raise SystemExit(f"copy incomplete: {target}")
        source_hash, target_hash = sha256(path), sha256(target)
        if source_hash != target_hash:
            raise SystemExit(f"sha256 mismatch for {rel}: {source_hash} != {target_hash}")
        entries.append({"relative_path": str(rel), "bytes": path.stat().st_size,
                        "sha256": source_hash, "source": str(path), "destination": str(target)})
    return dst


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: collect_run.py <run_name>")
    run = sys.argv[1]
    entries = []
    local_dst = copy_tree(LOCAL_ROOT / run, WORK_ROOT / run, entries)
    wsl_dst = copy_tree(WSL_ROOT / run, WORK_ROOT / "wsl-px4" / run, entries)
    manifest = {
        "run": run,
        "work_root": str(WORK_ROOT.resolve()),
        "copies": [
            {"kind": "run_dir", "source": str((LOCAL_ROOT / run).resolve()),
             "destination": str(local_dst)},
            {"kind": "px4_ulog_dir", "source": str((WSL_ROOT / run).resolve()),
             "destination": str(wsl_dst)},
        ],
        "file_count": len(entries),
        "total_bytes": sum(row["bytes"] for row in entries),
        "verified": "sha256 per file, source vs destination, after copy",
        "files": entries,
    }
    out = WORK_ROOT / "collect-manifest.json"
    if out.exists():
        raise SystemExit(f"manifest already exists, refusing to overwrite: {out}")
    out.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"run": run, "files": len(entries), "bytes": manifest["total_bytes"],
                      "manifest": str(out)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
