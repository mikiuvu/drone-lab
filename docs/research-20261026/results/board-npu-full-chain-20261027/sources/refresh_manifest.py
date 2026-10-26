"""Refresh sizes, hashes and file list of evidence-manifest.json for one run directory."""
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

RUN_DIR = Path(sys.argv[1]).resolve()
MANIFEST = RUN_DIR / "evidence-manifest.json"
manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))


def digest(path):
    hasher = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


for entry in manifest["files"]:
    path = RUN_DIR / entry["path"]
    if not path.is_file():
        raise SystemExit(f"manifest entry missing on disk: {entry['path']}")
    entry["bytes"] = path.stat().st_size
    entry["sha256"] = digest(path)

known = {entry["path"] for entry in manifest["files"]}
for path in sorted(RUN_DIR.rglob("*")):
    if not path.is_file():
        continue
    relative = path.relative_to(RUN_DIR).as_posix()
    if relative == MANIFEST.name or relative in known:
        continue
    known.add(relative)
    manifest["files"].append({"path": relative, "bytes": path.stat().st_size, "sha256": digest(path)})
manifest["files"].sort(key=lambda item: item["path"])

tool_dir = RUN_DIR.parent
known_tools = {entry["name"] for entry in manifest["tools"]}
for name in ("terrain_provenance.py", "refresh_manifest.py", "verify_report_numbers.py"):
    if name not in known_tools:
        manifest["tools"].append({"name": name, "bytes": 0, "sha256": ""})
        known_tools.add(name)
for entry in manifest["tools"]:
    path = tool_dir / entry["name"]
    if not path.is_file():
        raise SystemExit(f"tool missing on disk: {entry['name']}")
    entry["bytes"] = path.stat().st_size
    entry["sha256"] = digest(path)

manifest["generated_utc"] = datetime.now(timezone.utc).isoformat()
MANIFEST.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8", newline="\n")
print(f"refreshed {MANIFEST} with {len(manifest['files'])} files and {len(manifest['tools'])} tools")
