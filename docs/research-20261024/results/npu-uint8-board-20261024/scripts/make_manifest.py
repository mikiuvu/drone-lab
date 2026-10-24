"""@file make_manifest.py
@brief 生成本目录归档清单：逐文件记录字节数与 SHA-256，路径统一用 '/' 分隔。
@note 清单文件 archive_manifest.json 自身不入清单。
"""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "archive_manifest.json"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    paths = sorted(path for path in ROOT.rglob("*") if path.is_file() and path != MANIFEST)
    entries = [{"path": path.relative_to(ROOT).as_posix(),
                "bytes": path.stat().st_size,
                "sha256": sha256(path)} for path in paths]
    manifest = {
        "root": ROOT.name,
        "file_count": len(entries),
        "total_bytes": sum(entry["bytes"] for entry in entries),
        "note": "archive_manifest.json 自身不在清单内",
        "files": entries,
    }
    MANIFEST.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
                        encoding="utf-8")
    print(f"files={manifest['file_count']} total_bytes={manifest['total_bytes']} "
          f"manifest={MANIFEST}")


if __name__ == "__main__":
    main()
