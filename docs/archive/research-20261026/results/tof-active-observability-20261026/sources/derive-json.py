"""Derive strict JSON-lines results from a probe capture.

The source is either a raw mixed capture (stdout and stderr merged with 2>&1, so the WSL proxy
warning can appear as UTF-16 bytes) or a pure-stdout capture from the separated-stream runs.
This script keeps only lines that parse as JSON and reports the dropped non-JSON line count;
no sensor conclusion may be drawn from the garbled prefix.
"""

import json
import sys
from pathlib import Path


def derive(source, target):
    raw = Path(source).read_bytes().decode("utf-8", errors="replace")
    kept, dropped = [], 0
    for line in raw.splitlines():
        text = line.strip()
        if not text.startswith("{"):
            if text:
                dropped += 1
            continue
        try:
            json.loads(text)
        except Exception:
            dropped += 1
            continue
        kept.append(text)
    Path(target).write_text("\n".join(kept) + "\n", encoding="utf-8")
    print(f"{Path(source).name} -> {Path(target).name}: kept={len(kept)} dropped_non_json={dropped}")


if __name__ == "__main__":
    derive(sys.argv[1], sys.argv[2])
