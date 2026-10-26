"""Verify the comm-pairing evidence package against MANIFEST.json.

Every packaged file except MANIFEST.json itself is listed in the manifest with
its byte size and SHA-256; README.md, this verifier and .gitattributes are
listed too. The verifier also rejects unlisted files, asserts gzip header
mtime=0, xfl=2, os=255, and compares each decompressed member with the
recorded original SHA-256.
"""

import gzip
import hashlib
import json
import os
import sys


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    root = os.path.dirname(os.path.abspath(__file__))
    manifest_path = os.path.join(root, "MANIFEST.json")
    manifest = json.load(open(manifest_path, encoding="utf-8"))
    errors = []
    listed = set()
    gzip_members = 0
    for entry in manifest["files"]:
        path = os.path.join(root, entry["path"])
        listed.add(entry["path"].replace(os.sep, "/"))
        if not os.path.isfile(path):
            errors.append("missing " + entry["path"])
            continue
        if os.path.getsize(path) != entry["packaged_bytes"]:
            errors.append("size mismatch " + entry["path"])
        if sha256_file(path) != entry["packaged_sha256"]:
            errors.append("sha256 mismatch " + entry["path"])
        if entry["mode"] == "gzip":
            gzip_members += 1
            with open(path, "rb") as handle:
                header = handle.read(10)
            if header[:4] != b"\x1f\x8b\x08\x00":
                errors.append("unexpected gzip magic or flags " + entry["path"])
            if int.from_bytes(header[4:8], "little") != 0:
                errors.append("gzip mtime not zero " + entry["path"])
            if header[8] != 2 or header[9] != 255:
                errors.append("gzip xfl/os not 2/255 " + entry["path"])
            with open(path, "rb") as handle:
                data = gzip.decompress(handle.read())
            if len(data) != entry["original_bytes"]:
                errors.append("original size mismatch " + entry["path"])
            if sha256_bytes(data) != entry["original_sha256"]:
                errors.append("original sha256 mismatch " + entry["path"])
    for required in ("README.md", "verify-package.py", ".gitattributes"):
        if required not in listed:
            errors.append("manifest does not list " + required)
    if "MANIFEST.json" in listed:
        errors.append("manifest must not list itself")
    attributes_path = os.path.join(root, ".gitattributes")
    if os.path.isfile(attributes_path):
        with open(attributes_path, "rb") as handle:
            attributes = handle.read()
        if attributes != b"* -text whitespace=cr-at-eol\n":
            errors.append(".gitattributes content is not the scoped byte-preserving rule")
    for base, _, names in os.walk(root):
        for name in names:
            rel = os.path.relpath(os.path.join(base, name), root).replace(os.sep, "/")
            if rel != "MANIFEST.json" and rel not in listed:
                errors.append("unlisted file " + rel)
    total = sum(os.path.getsize(os.path.join(root, entry["path"])) for entry in manifest["files"])
    total_on_disk = 0
    for base, _, names in os.walk(root):
        for name in names:
            total_on_disk += os.path.getsize(os.path.join(base, name))
    print(json.dumps({"files": len(manifest["files"]), "gzip_members": gzip_members,
                      "files_bytes": total, "total_on_disk": total_on_disk,
                      "errors": len(errors)}, ensure_ascii=False))
    for message in errors:
        print(message, file=sys.stderr)
    return 0 if not errors else 9


if __name__ == "__main__":
    sys.exit(main())
