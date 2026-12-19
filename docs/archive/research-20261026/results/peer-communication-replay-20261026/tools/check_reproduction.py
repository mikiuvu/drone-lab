"""Check a reproduced comm-pairing run against the packaged results.

The reproduction run directory must contain compare-r2.json produced by
tools/compare_arms.py and score-primary/score-full-prefix summaries produced by
scoring/score_comm_pair.py from the stored traces and truth file.

Usage:
    python check_reproduction.py --package <package root> --run <run dir> --out <json>

Exit code 0 only when the regenerated comparison equals the packaged
comparison apart from the two arm directory strings, both scoring windows
reproduce the packaged sample sets, and the regenerated pairs.csv files hash to
the packaged value.
"""

import argparse
import hashlib
import json
import os
import sys


PAIRS_SHA256 = "488b8748ef36eeddd392bd0e3c7fbe54fd8eab2f7b0aa138943ffbd2332be5c4"


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def load_json(path):
    with open(path, encoding="utf-8") as handle:
        return json.load(handle)


def first_difference(left, right, prefix=""):
    if type(left) is not type(right):
        return prefix or "<root>"
    if isinstance(left, dict):
        for key in sorted(set(left) | set(right)):
            if key not in left or key not in right:
                return prefix + "." + key
            found = first_difference(left[key], right[key], prefix + "." + key)
            if found:
                return found
        return None
    if isinstance(left, list):
        if len(left) != len(right):
            return prefix + ".length"
        for index, (one, other) in enumerate(zip(left, right)):
            found = first_difference(one, other, "%s[%d]" % (prefix, index))
            if found:
                return found
        return None
    return None if left == right else (prefix or "<root>")


def normalized_compare(document):
    copy = dict(document)
    copy["off_dir"] = "<off>"
    copy["on_dir"] = "<on>"
    return copy


def add_check(checks, errors, name, passed, detail=None):
    checks[name] = {"pass": bool(passed)}
    if detail is not None:
        checks[name]["detail"] = detail
    if not passed:
        errors.append(name + ((": " + str(detail)) if detail is not None else ""))
    return bool(passed)


def check_compare(package, run, checks, errors):
    packaged_path = os.path.join(package, "results", "compare-r2.json")
    generated_path = os.path.join(run, "compare-r2.json")
    packaged = load_json(packaged_path)
    generated = load_json(generated_path)
    difference = first_difference(normalized_compare(packaged), normalized_compare(generated))
    add_check(checks, errors, "compare_matches_packaged_apart_from_arm_paths",
              difference is None, difference)
    add_check(checks, errors, "compare_pass", generated.get("pass") is True, generated.get("pass"))
    add_check(checks, errors, "state_records_compared",
              generated.get("state_records_compared") == 19278,
              generated.get("state_records_compared"))
    add_check(checks, errors, "state_mismatches",
              generated.get("state_mismatches") == 0, generated.get("state_mismatches"))
    add_check(checks, errors, "local_input_checksum_equal",
              generated.get("local_input_checksum_equal") is True,
              generated.get("local_input_checksum_equal"))
    add_check(checks, errors, "control_slots",
              generated.get("control_slots") == 4504, generated.get("control_slots"))
    add_check(checks, errors, "avoidance_off_on",
              (generated.get("control_avoidance_off"), generated.get("control_avoidance_on")) == (0, 3125),
              [generated.get("control_avoidance_off"), generated.get("control_avoidance_on")])
    add_check(checks, errors, "control_intent_diff_unexpected",
              generated.get("control_intent_diff_unexpected") == 0,
              generated.get("control_intent_diff_unexpected"))
    return generated


def check_scoring(package, run, label, checks, errors):
    packaged_summary = load_json(os.path.join(package, "scoring", "out", label, "summary.json"))
    generated_dir = os.path.join(run, "score-" + ("primary" if label == "primary" else "full-prefix"))
    generated_summary = load_json(os.path.join(generated_dir, "summary.json"))
    generated_pairs = os.path.join(generated_dir, "pairs.csv")
    packaged_pairs = os.path.join(package, "scoring", "out", label, "pairs.csv")
    pairs_sha = sha256_file(generated_pairs)
    expected_sha = sha256_file(packaged_pairs)
    add_check(checks, errors, label + "_pairs_sha256",
              pairs_sha == expected_sha == PAIRS_SHA256, pairs_sha)
    add_check(checks, errors, label + "_arms_equal",
              generated_summary.get("arms") == packaged_summary.get("arms"),
              first_difference(packaged_summary.get("arms"), generated_summary.get("arms")))
    add_check(checks, errors, label + "_deltas_equal",
              generated_summary.get("deltas_on_minus_off") == packaged_summary.get("deltas_on_minus_off"),
              first_difference(packaged_summary.get("deltas_on_minus_off"),
                               generated_summary.get("deltas_on_minus_off")))
    add_check(checks, errors, label + "_row_reconciliation_equal",
              generated_summary.get("publish_row_reconciliation") == packaged_summary.get("publish_row_reconciliation"),
              first_difference(packaged_summary.get("publish_row_reconciliation"),
                               generated_summary.get("publish_row_reconciliation")))
    if label == "primary":
        gates = generated_summary.get("gates") or {}
        add_check(checks, errors, label + "_gates_all_true",
                  bool(gates) and all(value is True for value in gates.values()), gates)
        add_check(checks, errors, label + "_scored_samples",
                  generated_summary.get("publish_row_reconciliation", {}).get("scored_samples") == 4121,
                  generated_summary.get("publish_row_reconciliation", {}).get("scored_samples"))
    else:
        reconciliation = generated_summary.get("publish_row_reconciliation", {})
        add_check(checks, errors, label + "_excluded_uncovered",
                  reconciliation.get("excluded_uncovered") == 383,
                  reconciliation.get("excluded_uncovered"))
        add_check(checks, errors, label + "_scored_samples",
                  reconciliation.get("scored_samples") == 4121,
                  reconciliation.get("scored_samples"))
    return generated_summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", required=True)
    parser.add_argument("--run", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    package = os.path.abspath(args.package)
    run = os.path.abspath(args.run)
    checks = {}
    errors = []
    generated_compare = check_compare(package, run, checks, errors)
    check_scoring(package, run, "primary", checks, errors)
    check_scoring(package, run, "pair", checks, errors)
    result = {
        "schema": "comm-pairing-reproduction-check/v1",
        "package": package,
        "run": run,
        "checks": checks,
        "generated_compare_pass": generated_compare.get("pass"),
        "errors": errors,
        "pass": not errors,
    }
    with open(os.path.abspath(args.out), "w", encoding="utf-8", newline="\n") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    print(json.dumps({"checks": len(checks), "errors": len(errors), "pass": result["pass"]},
                     ensure_ascii=False))
    for message in errors:
        print(message, file=sys.stderr)
    return 0 if not errors else 9


if __name__ == "__main__":
    sys.exit(main())
