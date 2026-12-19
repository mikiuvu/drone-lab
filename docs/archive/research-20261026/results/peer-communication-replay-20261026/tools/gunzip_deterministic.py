"""Decompress one gzip member, verify its SHA-256 and then create the output.

Usage:
    python gunzip_deterministic.py <input.gz> <output> [expected_sha256]

The output file is created exclusively. An existing output path is never
overwritten or truncated.

Exit codes: 0 verified and written, 3 usage error, 4 output already exists,
8 SHA-256 mismatch (nothing written), 9 read/decompress error.
"""

import gzip
import hashlib
import json
import os
import sys


def main():
    if len(sys.argv) not in (3, 4):
        print(__doc__)
        return 3
    source, dest = sys.argv[1], sys.argv[2]
    expected = sys.argv[3] if len(sys.argv) == 4 else None
    if os.path.exists(dest):
        print("refusing to overwrite existing output: %s" % dest, file=sys.stderr)
        return 4
    try:
        with open(source, "rb") as handle:
            data = gzip.decompress(handle.read())
    except (OSError, EOFError, gzip.BadGzipFile) as error:
        print("decompress failed: %s" % error, file=sys.stderr)
        return 9
    digest = hashlib.sha256(data).hexdigest()
    if expected is not None and digest != expected:
        print("sha256 mismatch: expected %s got %s" % (expected, digest), file=sys.stderr)
        return 8
    try:
        with open(dest, "xb") as handle:
            handle.write(data)
    except FileExistsError:
        print("refusing to overwrite existing output: %s" % dest, file=sys.stderr)
        return 4
    print(json.dumps({"source": source, "output": dest, "bytes": len(data), "sha256": digest}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
