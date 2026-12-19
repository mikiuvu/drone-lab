"""Run compare_arms.py against synthetic fixtures and record real exit codes.

This is a self-check of the comparator. The fixtures are synthetic and are not
replay or localization measurements.
"""

import hashlib
import json
import os
import subprocess
import sys


HERE = os.path.dirname(os.path.abspath(__file__))
COMPARE = os.path.join(os.path.dirname(HERE), "tools", "compare_arms.py")

CASE_EXPECTATIONS = {
    "empty-on-injection": {
        "exit": 5, "state_mismatches": 0, "schema_errors": 0,
        "on_requirements_failing": True, "exact_field_mismatches_empty": True,
    },
    "single-state-line-diff": {
        "exit": 5, "state_mismatches": 1, "schema_errors": 0,
        "on_requirements_failing": False, "exact_field_mismatches_empty": True,
    },
    "nonempty-exact-mismatch": {
        "exit": 5, "state_mismatches": 0, "schema_errors": 0,
        "on_requirements_failing": False, "exact_field_mismatches_empty": False,
    },
    "missing-summary-field": {"exit": 5, "schema_errors_min": 1},
    "wrong-type-exact-mismatch": {"exit": 5, "schema_errors_min": 1},
    "records-not-fully-compared": {
        "exit": 5, "state_mismatches": 0, "schema_errors": 0,
        "on_requirements_failing": False, "exact_field_mismatches_empty": True,
        "a_replay_gate_on_pass": False,
    },
    "control-should-pass": {
        "exit": 0, "state_mismatches": 0, "schema_errors": 0,
        "on_requirements_failing": False, "exact_field_mismatches_empty": True,
    },
}


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def run_case(name):
    root = os.path.join(HERE, "fixtures", name)
    out = os.path.join(root, "compare.json")
    completed = subprocess.run(
        [sys.executable, COMPARE, os.path.join(root, "off"), os.path.join(root, "on"), out],
        capture_output=True, text=True, encoding="utf-8")
    with open(out, encoding="utf-8") as handle:
        report = json.load(handle)
    return completed.returncode, report, completed.stdout.strip(), completed.stderr.strip()


def failing(dictionary):
    return sorted(key for key, value in dictionary.items() if not value)


def main():
    build = subprocess.run([sys.executable, os.path.join(HERE, "build_fixtures.py")],
                           capture_output=True, text=True, encoding="utf-8")
    if build.returncode != 0:
        raise SystemExit("fixture build failed: " + build.stderr)

    cases = {}
    problems = []
    for name, expected in CASE_EXPECTATIONS.items():
        code, report, stdout, stderr = run_case(name)
        on_failing = failing(report["on_requirements"])
        off_failing = failing(report["off_requirements"])
        cases[name] = {
            "exit": code,
            "pass": report["pass"],
            "schema_errors": report["schema_errors"],
            "stdout": stdout,
            "stderr": stderr,
            "state_mismatches": report["state_mismatches"],
            "local_input_checksum_equal": report["local_input_checksum_equal"],
            "a_replay_gate_off_pass": report["a_replay_gate"]["off"]["pass"],
            "a_replay_gate_on_pass": report["a_replay_gate"]["on"]["pass"],
            "exact_field_mismatches_empty_on": report["a_replay_gate"]["on"]["exact_field_mismatches_empty_object"],
            "on_failing_requirements": on_failing,
            "off_failing_requirements": off_failing,
            "control_intent_diff_unexpected": report["control_intent_diff_unexpected"],
        }
        if code != expected["exit"]:
            problems.append("%s expected exit %d, got %d" % (name, expected["exit"], code))
            continue
        if "schema_errors_min" in expected:
            if len(report["schema_errors"]) < expected["schema_errors_min"]:
                problems.append("%s expected a schema failure, got %r" % (name, report["schema_errors"]))
            if report["pass"]:
                problems.append("%s reported pass despite schema failure" % name)
            continue
        if report["state_mismatches"] != expected["state_mismatches"]:
            problems.append("%s expected %d state mismatches, got %d"
                            % (name, expected["state_mismatches"], report["state_mismatches"]))
        if len(report["schema_errors"]) != expected["schema_errors"]:
            problems.append("%s expected %d schema errors, got %r"
                            % (name, expected["schema_errors"], report["schema_errors"]))
        if bool(on_failing) != expected["on_requirements_failing"]:
            problems.append("%s on-arm peer requirements failing=%r, expected %r"
                            % (name, on_failing, expected["on_requirements_failing"]))
        if off_failing:
            problems.append("%s off-arm requirements unexpectedly failing: %r" % (name, off_failing))
        if report["a_replay_gate"]["on"]["exact_field_mismatches_empty_object"] != expected["exact_field_mismatches_empty"]:
            problems.append("%s exact_field_mismatches empty=%r, expected %r"
                            % (name, report["a_replay_gate"]["on"]["exact_field_mismatches_empty_object"],
                               expected["exact_field_mismatches_empty"]))
        if "a_replay_gate_on_pass" in expected and report["a_replay_gate"]["on"]["pass"] != expected["a_replay_gate_on_pass"]:
            problems.append("%s on-arm A-versus-log gate pass=%r, expected %r"
                            % (name, report["a_replay_gate"]["on"]["pass"], expected["a_replay_gate_on_pass"]))
        if expected["exact_field_mismatches_empty"] and not report["a_replay_gate"]["off"]["pass"]:
            problems.append("%s off-arm A-versus-log gate unexpectedly failed" % name)

    fingerprints = {}
    for name in cases:
        root = os.path.join(HERE, "fixtures", name)
        for arm in ("off", "on"):
            for file in ("state-trace.jsonl", "summary.json"):
                path = os.path.join(root, arm, file)
                fingerprints[os.path.relpath(path, HERE).replace(os.sep, "/")] = {
                    "sha256": sha256(path),
                    "bytes": os.path.getsize(path),
                }

    result = {
        "schema": "comm-pairing-comparator-fixtures/v1",
        "label": "synthetic comparator self-check; not replay or localization data",
        "compare_tool": os.path.relpath(COMPARE, os.path.dirname(HERE)).replace(os.sep, "/"),
        "compare_tool_sha256": sha256(COMPARE),
        "cases": cases,
        "expectations_met": not problems,
        "problems": problems,
        "fixture_files": fingerprints,
    }
    with open(os.path.join(HERE, "results.json"), "w", encoding="utf-8", newline="\n") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    print(json.dumps({name: {"exit": cases[name]["exit"], "pass": cases[name]["pass"]} for name in cases},
                     ensure_ascii=False))
    print("expectations_met", result["expectations_met"], "problems", problems)
    return 0 if not problems else 6


if __name__ == "__main__":
    raise SystemExit(main())
