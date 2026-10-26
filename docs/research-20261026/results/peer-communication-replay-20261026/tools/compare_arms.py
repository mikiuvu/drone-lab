"""Compare the off/on state traces produced by comm_pairing.cpp.

Usage:
    python compare_arms.py <off_dir> <on_dir> <output.json>

Exit code 0 only when every state record, both local input checksums and the
A-versus-log comparison gate are identical, and no control slot differs
without the on arm reporting avoidance.

The A-versus-log gate is exact: both summaries must report
comparison_records == records_ideal > 0, an empty exact_field_mismatches
object, and zero records_over_1e-6 / fields_over_1e-9. A summary that omits a
required field, or stores exact_field_mismatches as anything other than a JSON
object, fails the schema check and the comparison exits non-zero.
"""

import hashlib
import json
import sys


REQUIRED_SUMMARY_FIELDS = (
    "gyro_calls", "flow_calls", "height_calls", "tof_calls", "tof_suppressed", "estimate_rows",
    "baro_evaluated", "sequence_gaps", "implicit_advances", "state_time_regressions", "ground_reset_ticks",
    "comparison_records", "records_ideal", "records_over_1e-6", "fields_over_1e-9", "state_trace_records",
    "local_input_checksum_fnv1a64", "exact_field_mismatches",
    "peer_messages_loaded", "peer_delivered", "peer_parse_ok", "peer_parse_fail", "peer_cache_final",
    "peer_canonical_value_mismatch", "control_slots", "control_fresh_peer_slots", "control_avoidance_slots",
)


def validate_summary(arm, summary):
    errors = []
    for field in REQUIRED_SUMMARY_FIELDS:
        if field not in summary:
            errors.append("%s/summary.json missing %s" % (arm, field))
    value = summary.get("exact_field_mismatches")
    if "exact_field_mismatches" in summary and not isinstance(value, dict):
        errors.append("%s/summary.json exact_field_mismatches must be a JSON object, got %s"
                      % (arm, type(value).__name__))
    return errors


def exact_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


def a_replay_gate(summary):
    """Per-arm A-versus-log fidelity gate.

    The ideal comparison stream compares every field exactly, so a threshold
    pass alone is insufficient: the record count must be positive and fully
    accounted for, and the exact mismatch map must be an empty object.
    """
    comparison_records = summary.get("comparison_records")
    records_ideal = summary.get("records_ideal")
    exact = summary.get("exact_field_mismatches")
    records_over = summary.get("records_over_1e-6")
    fields_over = summary.get("fields_over_1e-9")
    gate = {
        "comparison_records": comparison_records,
        "records_ideal": records_ideal,
        "records_compared_equals_ideal_positive": (
            exact_int(comparison_records)
            and exact_int(records_ideal)
            and comparison_records == records_ideal
            and records_ideal > 0
        ),
        "exact_field_mismatches_empty_object": isinstance(exact, dict) and len(exact) == 0,
        "exact_field_mismatch_keys": sorted(exact) if isinstance(exact, dict) else None,
        "records_over_1e-6_zero": exact_int(records_over) and records_over == 0,
        "fields_over_1e-9_zero": exact_int(fields_over) and fields_over == 0,
    }
    gate["pass"] = all(value for value in gate.values() if isinstance(value, bool))
    return gate


def read_trace(path):
    states = []
    controls = []
    with open(path, encoding="utf-8") as handle:
        for number, line in enumerate(handle, 1):
            line = line.rstrip("\n")
            if not line:
                continue
            record = json.loads(line)
            if record["rec"] == "state":
                states.append((number, line, record))
            elif record["rec"] == "control":
                controls.append((number, record))
            else:
                raise SystemExit("unexpected record %r at line %d" % (record["rec"], number))
    return states, controls


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    off_dir, on_dir, out_path = sys.argv[1:4]
    off_states, off_controls = read_trace(off_dir + "/state-trace.jsonl")
    on_states, on_controls = read_trace(on_dir + "/state-trace.jsonl")

    mismatches = []
    if len(off_states) != len(on_states):
        raise SystemExit("state record count differs: off=%d on=%d" % (len(off_states), len(on_states)))
    for index, ((off_line, off_text, off_rec), (on_line, on_text, on_rec)) in enumerate(zip(off_states, on_states), 1):
        if off_rec["line"] != on_rec["line"] or off_rec["kind"] != on_rec["kind"]:
            mismatches.append({"index": index, "reason": "alignment",
                               "off": [off_rec["line"], off_rec["kind"]], "on": [on_rec["line"], on_rec["kind"]]})
            if len(mismatches) >= 20:
                break
            continue
        if off_text != on_text:
            mismatches.append({"index": index, "reason": "state_text", "line": off_rec["line"],
                               "kind": off_rec["kind"], "off": off_text[:400], "on": on_text[:400]})
            if len(mismatches) >= 20:
                break

    if len(off_controls) != len(on_controls):
        raise SystemExit("control record count differs: off=%d on=%d" % (len(off_controls), len(on_controls)))
    control_diff_unexpected = []
    control_diff_expected = 0
    avoidance_off = 0
    avoidance_on = 0
    for (off_line, off_rec), (on_line, on_rec) in zip(off_controls, on_controls):
        if off_rec["line"] != on_rec["line"]:
            raise SystemExit("control alignment differs at line %d/%d" % (off_line, on_line))
        if off_rec["intention"]["avoidance_active"]:
            avoidance_off += 1
        if on_rec["intention"]["avoidance_active"]:
            avoidance_on += 1
        if off_rec["intention"] != on_rec["intention"]:
            if on_rec["intention"]["avoidance_active"]:
                control_diff_expected += 1
            else:
                control_diff_unexpected.append({"line": off_rec["line"]})

    with open(off_dir + "/summary.json", encoding="utf-8") as handle:
        off_summary = json.load(handle)
    with open(on_dir + "/summary.json", encoding="utf-8") as handle:
        on_summary = json.load(handle)

    on_requirements = {
        "peer_messages_loaded_positive": (on_summary.get("peer_messages_loaded") or 0) > 0,
        "peer_delivered_positive": (on_summary.get("peer_delivered") or 0) > 0,
        "parse_ok_equals_delivered": on_summary.get("peer_parse_ok") == on_summary.get("peer_delivered"),
        "parse_fail_zero": on_summary.get("peer_parse_fail") == 0,
        "cache_final_positive": (on_summary.get("peer_cache_final") or 0) > 0,
        "fresh_peer_slots_positive": (on_summary.get("control_fresh_peer_slots") or 0) > 0,
        "canonical_value_mismatch_zero": on_summary.get("peer_canonical_value_mismatch") == 0,
    }
    off_requirements = {
        "peer_delivered_zero": (off_summary.get("peer_delivered") or 0) == 0,
        "cache_final_zero": (off_summary.get("peer_cache_final") or 0) == 0,
        "fresh_peer_slots_zero": (off_summary.get("control_fresh_peer_slots") or 0) == 0,
        "avoidance_zero": avoidance_off == 0 and (off_summary.get("control_avoidance_slots") or 0) == 0,
    }

    counter_fields = [
        "gyro_calls", "flow_calls", "height_calls", "tof_calls", "tof_suppressed", "estimate_rows",
        "baro_evaluated", "sequence_gaps", "implicit_advances", "state_time_regressions",
        "ground_reset_ticks", "comparison_records", "records_ideal", "records_over_1e-6",
        "fields_over_1e-9", "state_trace_records",
    ]
    counter_diffs = {}
    for field in counter_fields:
        if off_summary.get(field) != on_summary.get(field):
            counter_diffs[field] = [off_summary.get(field), on_summary.get(field)]

    schema_errors = validate_summary("off", off_summary) + validate_summary("on", on_summary)

    off_checksum = off_summary.get("local_input_checksum_fnv1a64")
    on_checksum = on_summary.get("local_input_checksum_fnv1a64")
    checksum_equal = isinstance(off_checksum, str) and off_checksum != "" and off_checksum == on_checksum

    off_gate = a_replay_gate(off_summary)
    on_gate = a_replay_gate(on_summary)
    a_comparison_equal = off_gate["pass"] and on_gate["pass"]

    result = {
        "schema": "comm-pairing-compare/v1",
        "off_dir": off_dir,
        "on_dir": on_dir,
        "state_records_compared": len(off_states),
        "state_mismatches": len(mismatches),
        "state_mismatch_examples": mismatches[:5],
        "local_input_checksum_off": off_checksum,
        "local_input_checksum_on": on_checksum,
        "local_input_checksum_equal": checksum_equal,
        "peer_checksum_on": on_summary.get("peer_checksum_fnv1a64"),
        "peer_delivered_on": on_summary.get("peer_delivered"),
        "peer_parse_ok_on": on_summary.get("peer_parse_ok"),
        "peer_parse_fail_on": on_summary.get("peer_parse_fail"),
        "peer_cache_final_on": on_summary.get("peer_cache_final"),
        "peer_canonical_byte_equal_on": on_summary.get("peer_canonical_byte_equal"),
        "peer_canonical_json_equal_on": on_summary.get("peer_canonical_json_equal"),
        "peer_canonical_value_mismatch_on": on_summary.get("peer_canonical_value_mismatch"),
        "on_requirements": on_requirements,
        "off_requirements": off_requirements,
        "control_slots": len(off_controls),
        "control_avoidance_off": avoidance_off,
        "control_avoidance_on": avoidance_on,
        "control_intent_diff_expected": control_diff_expected,
        "control_intent_diff_unexpected": len(control_diff_unexpected),
        "control_intent_diff_unexpected_examples": control_diff_unexpected[:5],
        "counter_diffs": counter_diffs,
        "a_replay_gate": {"off": off_gate, "on": on_gate},
        "a_replay_comparison_equal_both_arms": a_comparison_equal,
        "schema_errors": schema_errors,
        "state_trace_sha256": {
            "off": sha256(off_dir + "/state-trace.jsonl"),
            "on": sha256(on_dir + "/state-trace.jsonl"),
        },
    }
    result["pass"] = (
        not schema_errors
        and result["state_mismatches"] == 0
        and checksum_equal
        and a_comparison_equal
        and not counter_diffs
        and result["control_intent_diff_unexpected"] == 0
        and all(on_requirements.values())
        and all(off_requirements.values())
    )
    with open(out_path, "w", encoding="utf-8", newline="\n") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    print(json.dumps({key: result[key] for key in (
        "state_records_compared", "state_mismatches", "local_input_checksum_equal",
        "control_slots", "control_avoidance_on", "control_intent_diff_unexpected", "pass")}, ensure_ascii=False))
    if schema_errors:
        print("schema errors: " + "; ".join(schema_errors), file=sys.stderr)
    return 0 if result["pass"] else 5


if __name__ == "__main__":
    raise SystemExit(main())
